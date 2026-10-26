#!/usr/bin/env python3
"""授时验证清单第 2 项：IMU-雷达时间对齐检查（docs/ins570d-授时与时基统一方案.md §4）。

用法（录包后）:
    python3 timesync_check.py /tmp/timesync_check

原理: IMU header.stamp 是 GPS 时基（INS570D 协议时间），雷达 pointcloud_raw_ex
是主机时基。逐雷达帧找时间上最近的 IMU 帧，统计 |Δ|——授时正确时两时基已合并，
|Δ| 应恒在几十 ms 内且不随时间线性增长（增长=时基在裂开）。

判定: max|Δ| < 50ms 且 首尾窗口均值差 < 20ms -> PASS
"""
import bisect
import pathlib
import sys

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sensor_msgs.msg import Imu, PointCloud2

IMU_TOPIC = "/sensing/imu/imu_data"
LIDAR_SUFFIX = "pointcloud_raw_ex"


def storage_id(bag_dir: str) -> str:
    meta = pathlib.Path(bag_dir) / "metadata.yaml"
    for line in meta.read_text().splitlines():
        if "storage_identifier:" in line:
            return line.split(":", 1)[1].strip()
    return "mcap"


def stamp_ns(msg) -> int:
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def main() -> int:
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=sys.argv[1], storage_id=storage_id(sys.argv[1])),
        ConverterOptions("", ""),
    )

    imu_ns, lidar_ns = [], []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == IMU_TOPIC:
            imu_ns.append(stamp_ns(deserialize_message(data, Imu)))
        elif topic.endswith(LIDAR_SUFFIX):
            lidar_ns.append(stamp_ns(deserialize_message(data, PointCloud2)))
    if not imu_ns or not lidar_ns:
        print(f"FAIL: bag 里找不到数据 imu={len(imu_ns)} lidar={len(lidar_ns)}")
        return 1
    imu_ns.sort()

    # 逐雷达帧取"早于它的最近一帧 IMU"的带符号差（+ = 雷达戳晚于该 IMU 戳）。
    # 用带符号的前向配对而非最近邻：最近邻会被 IMU 周期(10ms)掩盖恒定时基偏移，
    # 前向配对在两时基对齐时应稳定在 [0, IMU周期] ≈ 5ms 附近。
    deltas = []
    for t in lidar_ns:
        i = bisect.bisect_right(imu_ns, t) - 1
        if i >= 0:
            deltas.append(t - imu_ns[i])

    def window_mean(xs, frac_lo, frac_hi):
        lo, hi = int(len(xs) * frac_lo), int(len(xs) * frac_hi)
        return sum(xs[lo:hi]) / max(hi - lo, 1)

    span_s = (lidar_ns[-1] - lidar_ns[0]) / 1e9
    d_ms = [d / 1e6 for d in deltas]
    head = window_mean(d_ms, 0.0, 0.2)
    tail = window_mean(d_ms, 0.8, 1.0)
    ok_mag = max(d_ms) < 50.0
    ok_drift = abs(tail - head) < 20.0

    print(f"bag 覆盖 {span_s:.1f}s, imu={len(imu_ns)} 帧, lidar={len(lidar_ns)} 帧")
    print(f"|imu-lidar| 最近帧差: mean={sum(d_ms)/len(d_ms):.1f}ms  max={max(d_ms):.1f}ms")
    print(f"首 20% 窗口均值 {head:.1f}ms vs 尾 20% 窗口均值 {tail:.1f}ms (差 {tail-head:+.1f}ms)")
    print(("PASS" if ok_mag and ok_drift else "FAIL")
          + f" (max<50ms: {ok_mag}, 无漂移趋势: {ok_drift})")
    return 0 if ok_mag and ok_drift else 1


if __name__ == "__main__":
    sys.exit(main())
