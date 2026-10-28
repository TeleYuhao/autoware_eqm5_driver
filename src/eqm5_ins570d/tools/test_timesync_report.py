#!/usr/bin/env python3
"""全传感器 δ 报告工具的合成数据测试（授时票 04）。

构造已知真值的 mcap（IMU 100Hz 网格 + 三个传感器）:
  lidar/front: δ 恒 +5ms；camera_01: δ 从 +8ms 起以 +1.2ms/min 漂移；
  radar/front: 落在 IMU 网格间隙, δ ∈ [4.5, 14.5)ms。
断言报告行: 维度齐全、常数维度 mean 正确、camera 漂移斜率 ≈+1.2ms/min。

用法: python3 test_timesync_report.py   （先 source /opt/ros/humble/setup.bash;
      缺 rosbag2_py 时打印 SKIP 并以 0 退出）
"""

import pathlib
import re
import shutil
import subprocess
import sys
import tempfile

import numpy as np

try:
    import cv2
    from rclpy.serialization import serialize_message
    from rosbag2_py import ConverterOptions, SequentialWriter, StorageOptions
    from rosbag2_py import TopicMetadata
    from sensor_msgs.msg import CompressedImage, Imu, PointCloud2
except ImportError as e:
    print(f"SKIP: 缺少依赖({e}), 需要 ROS 2 Humble")
    sys.exit(0)

HERE = pathlib.Path(__file__).resolve().parent
TOOL = HERE / "timesync_report.py"

T0_NS = 1_760_000_000_000_000_000
DUR_S = 700.0  # ≥600s: 启用漂移估计
IMU_HZ = 100.0

LIDAR_OFFSET_MS = 5.0
CAM_OFFSET_MS = 8.0
CAM_DRIFT_MS_PER_MIN = 1.2
RADAR_HZ = 12.0
RADAR_OFFSET_MS = 4.5


def stamp(msg, ns):
    msg.header.stamp.sec = ns // 1_000_000_000
    msg.header.stamp.nanosec = ns % 1_000_000_000


def radar_cdr(ns):
    """手工构造 RadarObjects CDR 头部（封装头 + stamp），后续字段补零。"""
    return (
        b"\x00\x01\x00\x00"
        + int(ns // 1_000_000_000).to_bytes(4, "little", signed=True)
        + int(ns % 1_000_000_000).to_bytes(4, "little")
        + b"\x00" * 32
    )


def build_bag(bag_dir):
    writer = SequentialWriter()
    writer.open(
        StorageOptions(uri=str(bag_dir), storage_id="mcap"), ConverterOptions("", "")
    )
    topics = {
        "imu": ("/sensing/imu/imu_data", "sensor_msgs/msg/Imu"),
        "lidar": (
            "/sensing/lidar/front/pointcloud_raw_ex",
            "sensor_msgs/msg/PointCloud2",
        ),
        "cam": (
            "/sensing/camera/camera_01/image/compressed",
            "sensor_msgs/msg/CompressedImage",
        ),
        "radar": (
            "/sensing/radar/front/radar_objects",
            "autoware_sensing_msgs/msg/RadarObjects",
        ),
    }
    for name, (topic, typ) in topics.items():
        writer.create_topic(
            TopicMetadata(name=topic, type=typ, serialization_format="cdr")
        )

    tiny_jpeg = None
    events = []
    n_imu = int(DUR_S * IMU_HZ)
    for k in range(n_imu):
        events.append((k / IMU_HZ, "imu", k))
    for k in range(int(DUR_S * 10)):  # lidar/camera 10Hz
        events.append((k / 10.0, "lidar", k))
        events.append((k / 10.0, "cam", k))
    for j in range(int(DUR_S * RADAR_HZ)):
        events.append((j / RADAR_HZ, "radar", j))
    events.sort(key=lambda e: e[0])

    for t, kind, k in events:
        if kind == "imu":
            ns = T0_NS + int(t * 1e9)
            m = Imu()
            stamp(m, ns)
            writer.write(topics["imu"][0], serialize_message(m), ns)
        elif kind == "lidar":
            ns = T0_NS + int(t * 1e9 + LIDAR_OFFSET_MS * 1e6)
            m = PointCloud2()
            stamp(m, ns)
            writer.write(topics["lidar"][0], serialize_message(m), ns)
        elif kind == "cam":
            # δ = 常数偏移 + 每秒 0.02ms(=1.2ms/min) 的线性漂移
            ns = T0_NS + int(
                t * 1e9 + (CAM_OFFSET_MS + t * CAM_DRIFT_MS_PER_MIN / 60.0) * 1e6
            )
            if tiny_jpeg is None:
                ok, buf = cv2.imencode(".jpg", np.zeros((8, 8), np.uint8))
                assert ok
                tiny_jpeg = buf.tobytes()
            m = CompressedImage()
            stamp(m, ns)
            m.format = "jpeg"
            m.data = tiny_jpeg
            writer.write(topics["cam"][0], serialize_message(m), ns)
        else:
            ns = T0_NS + int(t * 1e9 + RADAR_OFFSET_MS * 1e6)
            writer.write(topics["radar"][0], radar_cdr(ns), ns)


def main() -> int:
    tmp = pathlib.Path(tempfile.mkdtemp(prefix="ts_report_test_"))
    bag = tmp / "synth_bag"
    try:
        build_bag(bag)
        out = subprocess.run(
            [sys.executable, str(TOOL), str(bag)],
            capture_output=True,
            text=True,
            check=False,
        )
        print(out.stdout)
        if out.returncode != 0:
            print(f"FAIL: 工具退出码 {out.returncode}: {out.stderr}")
            return 1
        text = out.stdout
        fails = []
        # 维度齐全（清理掉死循环占位）
        for key in ("lidar/front", "camera_01(cam)", "radar/front"):
            if key not in text:
                fails.append(f"报告缺维度 {key}")
        m = re.search(r"lidar/front.*?mean=([+-]?[\d.]+)ms", text)
        if not m or abs(float(m.group(1)) - LIDAR_OFFSET_MS) > 1.0:
            fails.append(
                f"lidar mean 应≈{LIDAR_OFFSET_MS}ms, 实际 {m.group(1) if m else '无'}"
            )
        m = re.search(r"camera_01\(cam\).*?mean=([+-]?[\d.]+)ms", text)
        if not m:
            fails.append("camera 无 mean")
        else:
            # 原始 δ 口径: 漂移跨周期回绕后 mean 是模周期伪影(0..10 均值≈5)
            v = float(m.group(1))
            if not (3.0 <= v <= 7.0):
                fails.append(f"camera mean(原始, 模周期) 应≈5ms, 实际 {v}")
        m = re.search(r"camera_01\(cam\).*?漂移: ([+-]?[\d.]+)ms/min", text)
        if not m or abs(float(m.group(1)) - CAM_DRIFT_MS_PER_MIN) > 0.15:
            fails.append(
                f"camera 漂移应≈{CAM_DRIFT_MS_PER_MIN}ms/min, "
                f"实际 {m.group(1) if m else '未估'}"
            )
        if (
            "radar/front" in text
            and "周期非IMU整倍未估" not in text.split("radar/front")[1]
        ):
            fails.append("radar 漂移应标注周期非整倍未估")
        m = re.search(r"radar/front.*?max=([+-]?[\d.]+)ms", text)
        if not m or not (4.0 <= float(m.group(1)) <= 15.0):
            fails.append(
                f"radar max 应在[4.5,14.5]ms, 实际 {m.group(1) if m else '无'}"
            )
        for f in fails:
            print(f"FAIL: {f}")
        if fails:
            return 1
        print("结果: 合成报告测试全部通过")
        return 0
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
