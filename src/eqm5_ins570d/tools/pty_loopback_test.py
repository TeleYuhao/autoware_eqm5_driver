#!/usr/bin/env python3
"""eqm5_ins570d 无硬件全链路验证：PTY 虚拟串口 + ROS2 话题断言。

用法（ROS2 humble 环境，编译完驱动后）：
    python3 tools/pty_loopback_test.py [--node-bin PATH] [--seconds 3] [--hz 150]

原理：os.openpty() 建立伪终端对，把从设备名传给 ins570d_node 当串口；
主设备按 --hz 写入合成 63/88 字节帧（含正确 XOR），同时用 rclpy 订阅四个
话题，断言数值与坐标系约定（FLU 取反、ENU 航向、NED→ENU 速度、协方差填充、
差分状态映射）。退出码 0 = 全部通过。
"""

import argparse
import math
import os
import pty
import signal
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)

from std_msgs.msg import Float64
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus

SYNC = b"\xbd\xdb\x0b"
G = 9.7883105
D2R = math.pi / 180.0


def build_frame(
    roll,
    pitch,
    yaw,
    gx,
    gy,
    gz,
    ax,
    ay,
    az,
    lat,
    lon,
    alt,
    vn,
    ve,
    vd,
    status,
    d1,
    d2,
    d3,
    typ,
    tow,
    week,
    is88=False,
    hp_lat=0,
    hp_lon=0,
    ngx=0,
    ngy=0,
    ngz=0,
):
    v = bytearray(88 if is88 else 63)
    v[0:3] = SYNC

    def p16(o, x):
        v[o] = x & 0xFF
        v[o + 1] = (x >> 8) & 0xFF

    def p32(o, x):
        for i in range(4):
            v[o + i] = (x >> (8 * i)) & 0xFF

    def p64(o, x):
        for i in range(8):
            v[o + i] = (x >> (8 * i)) & 0xFF

    def xf(a, b):
        x = 0
        for i in range(a, b):
            x ^= v[i]
        return x

    p16(3, roll)
    p16(5, pitch)
    p16(7, yaw)
    p16(9, gx)
    p16(11, gy)
    p16(13, gz)
    p16(15, ax)
    p16(17, ay)
    p16(19, az)
    p32(21, lat)
    p32(25, lon)
    p32(29, alt)
    p16(33, vn)
    p16(35, ve)
    p16(37, vd)
    v[39] = status
    p16(46, d1)
    p16(48, d2)
    p16(50, d3)
    p32(52, tow)
    v[56] = typ
    v[57] = xf(0, 57)
    p32(58, week)
    v[62] = xf(0, 62)
    if is88:
        p64(63, hp_lat)
        p64(71, hp_lon)
        v[79] = xf(0, 79)
        p16(80, ngx)
        p16(82, ngy)
        p16(84, ngz)
        v[86] = 0
    v[len(v) - 1] = xf(0, len(v) - 1)
    return bytes(v)


# ---- 发送侧的已知值（与断言对应）----
ROLL_RAW, PITCH_RAW, YAW_RAW = 1000, -800, 3000
GX, GY, GZ = 500, -250, 1000
AX, AY, AZ = 1234, -567, 8901
LAT_RAW, LON_RAW, ALT_RAW = 305000000, 1145000000, 23456
VN, VE, VD = 1000, -500, 250
HP_LAT_RAW, HP_LON_RAW = 3012345678, 11412345678

ROLL = ROLL_RAW * 360.0 / 32768.0  # deg 协议
PITCH = PITCH_RAW * 360.0 / 32768.0
YAW = YAW_RAW * 360.0 / 32768.0
FLU_ROLL = ROLL * D2R
FLU_PITCH = -PITCH * D2R  # pitch 取反
FLU_YAW = math.radians(90.0 - YAW)  # NED 航向 -> ENU 航向

cr, sr = math.cos(FLU_ROLL / 2), math.sin(FLU_ROLL / 2)
cp, sp = math.cos(FLU_PITCH / 2), math.sin(FLU_PITCH / 2)
cy, sy = math.cos(FLU_YAW / 2), math.sin(FLU_YAW / 2)
EXP_Q = (
    cr * cp * cy + sr * sp * sy,
    sr * cp * cy - cr * sp * sy,
    cr * sp * cy + sr * cp * sy,
    cr * cp * sy - sr * sp * cy,
)
EXP_AV = (
    GX * 300.0 / 32768.0 * D2R,
    -GY * 300.0 / 32768.0 * D2R,
    -GZ * 300.0 / 32768.0 * D2R,
)
EXP_LA = (AX * 12.0 / 32768.0 * G, -AY * 12.0 / 32768.0 * G, -AZ * 12.0 / 32768.0 * G)
EXP_LLA = (LAT_RAW * 1e-7, LON_RAW * 1e-7, ALT_RAW * 1e-3)
EXP_HP_LLA = (HP_LAT_RAW * 1e-8, HP_LON_RAW * 1e-8)
EXP_TWIST = (VE * 100.0 / 32768.0, VN * 100.0 / 32768.0, -VD * 100.0 / 32768.0)

# 轮询类型循环：0 定位精度 / 1 测速精度 / 2 姿态精度 / 22 温度 / 32 GPS / 33 轮速
POLL = [
    (0, -461, -230, 0),  # lat/lon/alt std = exp(-4.61), exp(-2.30), 1.0
    (1, -161, -161, -161),  # 速度 std
    (2, 69, 69, 461),  # 姿态 std deg
    (22, 2000, 0, 0),  # 温度
    (32, 48, 23, 49),  # L1_INT 定位 / 23 星 / WIDE_INT 定向
    (33, 0, 1, 0),  # 轮速可用
]
EXP_ATT_STD_RAD = (math.exp(0.69) * D2R, math.exp(0.69) * D2R, math.exp(4.61) * D2R)
EXP_LAT_STD = math.exp(-4.61)

FAILED = []


def expect(name, got, want, tol=1e-6):
    if abs(got - want) > tol * max(1.0, abs(want)):
        FAILED.append(f"{name}: got={got!r} want={want!r}")
        return False
    return True


class Verifier(Node):
    def __init__(self):
        super().__init__("pty_loopback_verifier")
        self.cnt = {"imu": 0, "imu_besteffort": 0, "fix": 0, "ori": 0, "twist": 0}
        self.imu_checked = False
        self.att_cov_seen = False
        self.pos_cov_seen = False
        self.gbas_seen = False
        self.hp_lat_seen = False
        # 主订阅镜像车端真实消费者 DistortionCorrectorComponent 的 QoS
        # （实测 RELIABLE/KEEP_LAST(100)/VOLATILE）——若发布端仍是 BEST_EFFORT，
        # 这个订阅一条都收不到（DDS 不兼容对），测试即失败。
        consumer_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(Imu, "/ins570d/imu_data", self.on_imu, consumer_qos)
        # 副订阅用 SensorDataQoS：证明 RELIABLE 发布对 BEST_EFFORT 订阅同样兼容
        self.create_subscription(
            Imu, "/ins570d/imu_data", self.on_imu_besteffort, qos_profile_sensor_data
        )
        self.create_subscription(NavSatFix, "/ins570d/gnss_fix", self.on_fix, 10)
        self.create_subscription(Float64, "/ins570d/heading_deg", self.on_hdg, 10)
        self.create_subscription(TwistStamped, "/ins570d/twist", self.on_twist, 10)

    def on_imu_besteffort(self, m):
        self.cnt["imu_besteffort"] += 1

    def on_imu(self, m):
        self.cnt["imu"] += 1
        if m.orientation_covariance[4] > 0.0:
            self.att_cov_seen = True
            expect(
                "imu ori cov[4]=pitch_std^2",
                m.orientation_covariance[4],
                EXP_ATT_STD_RAD[1] ** 2,
                1e-3,
            )
        if self.imu_checked:
            return
        self.imu_checked = True
        expect("imu q.w", m.orientation.w, EXP_Q[0])
        expect("imu q.x", m.orientation.x, EXP_Q[1])
        expect("imu q.y", m.orientation.y, EXP_Q[2])
        expect("imu q.z", m.orientation.z, EXP_Q[3])
        expect("imu av.x", m.angular_velocity.x, EXP_AV[0])
        expect("imu av.y(取反)", m.angular_velocity.y, EXP_AV[1])
        expect("imu av.z(取反)", m.angular_velocity.z, EXP_AV[2])
        expect("imu la.x", m.linear_acceleration.x, EXP_LA[0])
        expect("imu la.y(取反)", m.linear_acceleration.y, EXP_LA[1])
        expect("imu la.z(取反)", m.linear_acceleration.z, EXP_LA[2])
        expect("imu av cov[0]=-1", m.angular_velocity_covariance[0], -1.0)
        expect("imu la cov[0]=-1", m.linear_acceleration_covariance[0], -1.0)

    def on_fix(self, m):
        self.cnt["fix"] += 1
        expect("fix alt", m.altitude, EXP_LLA[2])
        if m.status.status == NavSatStatus.STATUS_GBAS_FIX:
            self.gbas_seen = True
            if abs(m.latitude - EXP_HP_LLA[0]) < 1e-6:
                # 差分固定解 + 88B 帧：使用 1e-8 高精度经纬度
                self.hp_lat_seen = True
                expect("fix lon(hp)", m.longitude, EXP_HP_LLA[1], 1e-9)
            else:
                # 63B 帧回退标准精度（设计行为，驱动同时打 WARN）
                expect("fix lat(std fallback)", m.latitude, EXP_LLA[0])
                expect("fix lon(std fallback)", m.longitude, EXP_LLA[1])
        if m.position_covariance_type == NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN:
            self.pos_cov_seen = True
            expect(
                "fix cov[4]=lat_std^2", m.position_covariance[4], EXP_LAT_STD**2, 1e-3
            )

    def on_hdg(self, m):
        self.cnt["ori"] += 1
        expect("heading_deg 罗盘角", m.data, YAW, 1e-6)

    def on_twist(self, m):
        self.cnt["twist"] += 1
        expect("twist x(east)", m.twist.linear.x, EXP_TWIST[0])
        expect("twist y(north)", m.twist.linear.y, EXP_TWIST[1])
        expect("twist z(up,取反)", m.twist.linear.z, EXP_TWIST[2])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--node-bin", default=None, help="ins570d_node 可执行文件路径")
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--hz", type=int, default=150)
    args = ap.parse_args()

    node_bin = args.node_bin
    if node_bin is None:
        cand = os.path.join(
            os.path.dirname(__file__),
            "..",
            "..",
            "..",
            "install",
            "eqm5_ins570d",
            "lib",
            "eqm5_ins570d",
            "ins570d_node",
        )
        node_bin = os.path.abspath(cand)
    if not os.path.exists(node_bin):
        print(
            f"node binary not found: {node_bin}（先 colcon build，或用 --node-bin 指定）"
        )
        return 2

    master, slave = pty.openpty()
    sname = os.ttyname(slave)
    print(f"[pty] slave = {sname}")

    rclpy.init()
    verifier = Verifier()
    node_log = open("/tmp/ins570d_node_pty.log", "w")
    proc = subprocess.Popen(
        [
            node_bin,
            "--ros-args",
            "-r",
            "__ns:=/ins570d",
            "-p",
            f"serial_port:={sname}",
            "-p",
            "baudrate:=115200",
        ],
        stdout=subprocess.DEVNULL,
        stderr=node_log,
    )
    time.sleep(1.0)  # 等节点起起来、串口打开

    # 后台线程 spin：主线程只管按帧率写串口
    spin_thread = threading.Thread(target=rclpy.spin, args=(verifier,), daemon=True)
    spin_thread.start()

    period = 1.0 / args.hz
    n_sent = 0
    t_end = time.monotonic() + args.seconds
    poll_i = 0
    is88 = False
    while time.monotonic() < t_end:
        typ, d1, d2, d3 = POLL[poll_i % len(POLL)]
        poll_i += 1
        is88 = not is88  # 63/88 交替，两种帧长都覆盖
        frame = build_frame(
            ROLL_RAW,
            PITCH_RAW,
            YAW_RAW,
            GX,
            GY,
            GZ,
            AX,
            AY,
            AZ,
            LAT_RAW,
            LON_RAW,
            ALT_RAW,
            VN,
            VE,
            VD,
            0x0F,
            d1,
            d2,
            d3,
            typ,
            123456789,
            2402,
            is88=is88,
            hp_lat=HP_LAT_RAW,
            hp_lon=HP_LON_RAW,
            ngx=100,
            ngy=-200,
            ngz=300,
        )
        os.write(master, frame)
        n_sent += 1
        time.sleep(period)

    time.sleep(0.5)  # 收尾在途消息
    rclpy.shutdown()
    spin_thread.join(timeout=2.0)
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
    verifier.destroy_node()
    node_log.close()
    # 打印驱动的链路统计行（解析帧率/XOR 失败计数）
    with open("/tmp/ins570d_node_pty.log") as f:
        for line in f:
            if "link:" in line:
                print("[node]", line.rstrip())

    print(f"[pty] sent {n_sent} frames; received {verifier.cnt}")
    min_recv = max(10, int(args.seconds * args.hz * 0.4))
    for k, v in verifier.cnt.items():
        if v < min_recv:
            FAILED.append(f"topic {k}: received {v} < {min_recv}")
    if not verifier.att_cov_seen:
        FAILED.append("attitude covariance never filled (Type=2)")
    if not verifier.pos_cov_seen:
        FAILED.append("position covariance never became DIAGONAL_KNOWN (Type=0)")
    if not verifier.gbas_seen:
        FAILED.append("NavSatFix status never reached GBAS_FIX (Type=32, d1=48)")
    if not verifier.hp_lat_seen:
        FAILED.append(
            "high-precision position never used with fixed solution (48 + 88B)"
        )

    if FAILED:
        print("FAIL:")
        for f in FAILED:
            print("  -", f)
        return 1
    print("PASS: PTY 全链路（串口读取/解析/四话题发布/坐标系与协方差约定）验证通过")
    print(
        f"     gbas_fix_seen={verifier.gbas_seen} hp_position_used={verifier.hp_lat_seen} "
        f"imu_reliable={verifier.cnt['imu']} imu_besteffort={verifier.cnt['imu_besteffort']} "
        f"att_cov={verifier.att_cov_seen} pos_cov={verifier.pos_cov_seen}"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
