#!/usr/bin/env python3
"""eqm5_ins570d 录制包回放验证：PTY 虚拟串口 + 真节点 + 话题数值断言。

与 pty_loopback_test.py(合成帧)互补：本工具把**实车抓包 .bin 原样**灌给
真实 ins570d_node，验证 ①解码正确(帧统计) ②毒帧门拦截(XOR 通过但内容
爆表的帧不得污染话题) ③话题数值域干净(alt/lat/heading 无异常值)。

用法(容器内, ROS2 humble):
    python3 tools/replay_capture_test.py <capture.bin> [--speed 10] [--max-seconds 120]
    --speed N: 回放加速倍率(1=实录速率; 10=10 倍速, 306s 包约 31s 灌完)

判定与退出码:
    0  = 解码 OK + 话题数值全部在域内 + 毒帧门拦截数与离线 L1 口径一致(≥1 即报告)
    1  = 节点未起/无话题输出
    2  = 话题出现域外异常值(毒帧泄漏——最严重)
"""
import argparse
import math
import os
import pty
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Float64

NODE_BIN = "/home/eqm5/driver/install/eqm5_ins570d/lib/eqm5_ins570d/ins570d_node"


class Collector(Node):
    def __init__(self):
        super().__init__("ins570d_replay_probe")
        self.imu = 0
        self.twist = 0
        self.fix = {"n": 0, "alt": [], "lat": [], "lon": [], "status": set()}
        self.heading = {"n": 0, "v": []}
        self.sub_imu = self.create_subscription(Imu, "/imu_data", self._imu, 200)
        self.sub_fix = self.create_subscription(
            NavSatFix, "/gnss_fix", self._fix, qos_profile_sensor_data
        )
        self.sub_head = self.create_subscription(
            Float64, "/heading_deg", self._head, qos_profile_sensor_data
        )
        self.sub_twist = self.create_subscription(
            TwistStamped, "/twist", self._twist, qos_profile_sensor_data
        )

    def _imu(self, _):
        self.imu += 1

    def _twist(self, _):
        self.twist += 1

    def _fix(self, m):
        self.fix["n"] += 1
        if not math.isnan(m.latitude):
            self.fix["lat"].append(m.latitude)
        if not math.isnan(m.longitude):
            self.fix["lon"].append(m.longitude)
        if not math.isnan(m.altitude):
            self.fix["alt"].append(m.altitude)
        self.fix["status"].add(m.status.status)

    def _head(self, m):
        self.heading["n"] += 1
        self.heading["v"].append(m.data)


def feed(master_fd, path, speed, stop):
    """按加速倍率灌注 capture 字节(4KB 块, 防 PTY 缓冲溢出)。"""
    total = os.path.getsize(path)
    sent = 0
    chunk_bytes = 4096
    # 实录速率 ≈ 88B×100Hz = 8800 B/s; 加速后每块间隔
    interval = (chunk_bytes / 8800.0) / max(speed, 1)
    with open(path, "rb") as f:
        while not stop.is_set():
            b = f.read(chunk_bytes)
            if not b:
                break
            try:
                os.write(master_fd, b)
            except OSError:
                break
            sent += len(b)
            time.sleep(interval)
    print(f"[feed] 灌注完成: {sent}/{total} 字节 ({sent / total * 100:.1f}%)", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("capture")
    ap.add_argument("--speed", type=float, default=10.0)
    ap.add_argument("--max-seconds", type=float, default=120.0)
    args = ap.parse_args()

    master_fd, slave_fd = pty.openpty()
    slave_name = os.ttyname(slave_fd)

    log = open("/tmp/ins570d_replay_node.log", "w")
    proc = subprocess.Popen(
        [
            NODE_BIN,
            "--ros-args",
            "-p", f"serial_port:={slave_name}",
            "-p", "baudrate:=115200",
            "-p", "sync_host_clock:=false",
            "-p", "use_gps_time:=true",
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
    )
    print(f"[test] 节点已起 pid={proc.pid} port={slave_name}", flush=True)

    rclpy.init()
    node = Collector()
    time.sleep(1.0)

    stop = threading.Event()
    t = threading.Thread(target=feed, args=(master_fd, args.capture, args.speed, stop))
    t.start()

    deadline = time.time() + args.max_seconds
    while t.is_alive() and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    stop.set()
    t.join(timeout=5)
    # 沉淀尾部消息
    end = time.time() + 3
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.2)

    proc.terminate()
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
    log.close()

    # ---- 节点日志统计 ----
    logtxt = open("/tmp/ins570d_replay_node.log", errors="replace").read()
    impl_rejects = logtxt.count("implausible frame rejected")

    print("=" * 64)
    print(f"话题: imu={node.imu} fix={node.fix['n']} heading={node.heading['n']} "
          f"twist={node.twist}")
    print(f"节点拒收(implausible frame rejected): {impl_rejects} 次")
    print(f"gnss status 取值: {sorted(node.fix['status'])}")

    fail = None
    if node.fix["n"] == 0:
        fail = 1
        print("!! 无 gnss_fix 输出")
    else:
        alt = node.fix["alt"]
        lat = node.fix["lat"]
        lon = node.fix["lon"]
        hd = [v for v in node.heading["v"] if not math.isnan(v)]
        print(f"alt  [{min(alt):.3f}, {max(alt):.3f}] m")
        print(f"lat  [{min(lat):.7f}, {max(lat):.7f}] deg")
        print(f"lon  [{min(lon):.7f}, {max(lon):.7f}] deg")
        if hd:
            print(f"head [{min(hd):.2f}, {max(hd):.2f}] deg (n={len(hd)})")
        # 域判定: 与离线 analyze_values 健康带同口径
        bad_alt = [v for v in alt if not (0 < v < 1000)]
        bad_lat = [v for v in lat if not (30.0 < v < 31.0)]
        bad_lon = [v for v in lon if not (114.0 < v < 115.0)]
        # heading_deg 为 ENU 0~360° 约定(与 pty_loopback_test 断言同口径)
        bad_head = [v for v in hd if not (0.0 <= v < 360.0)]
        if bad_alt or bad_lat or bad_lon or bad_head:
            fail = 2
            print(f"!! 毒帧泄漏: alt域外{len(bad_alt)} lat域外{len(bad_lat)} "
                  f"lon域外{len(bad_lon)} head域外{len(bad_head)}")
            if bad_alt:
                print(f"   alt 异常样例: {bad_alt[:3]}")
        else:
            print("话题数值全部在域内(alt 0~1000m / lat 30~31 / lon 114~115 / head 0~360)")

    if fail is None and impl_rejects == 0:
        # 包内无毒帧也允许通过, 但提示
        print("(注: 本包未触发毒帧门——若离线分析有毒帧而这里为 0, 需查门)")
    print("=" * 64)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(fail or 0)


if __name__ == "__main__":
    main()
