#!/usr/bin/env python3
"""全传感器时间对齐单页报告（授时票 04，扩展版 δ 检查）。

用法（一条命令 + 录包路径）:
    python3 timesync_report.py /path/to/bag_dir [--imu /sensing/imu/imu_data]

对一次全传感器 mcap 录包输出单页报告：IMU 之外的每个传感器话题一行，
相对 IMU 的 δ（前向配对，与 timesync_check.py 同口径）的 mean/max、
首/尾 20% 窗口均值，覆盖 ≥10 分钟时另给线性漂移速率（评估步进阈值用）。

维度: 雷达点云 */pointcloud_raw_ex、相机 /sensing/camera/*/image/compressed、
毫米波 /sensing/radar/*/objects（2026-10-29 换官方驱动前旧包为 */radar_objects，
  两者后缀均以 objects 结尾，新旧录包都能解析）、（lidar−IMU 与既有 2026-10-26 实测
基准"mean≈5ms/max≈10ms/无漂移趋势"同口径，原脚本 timesync_check.py 保留不动）。

实现说明: 只读各消息头部的 header.stamp——rosbag2 CDR 序列化的消息前 12 字节
为 封装头(4B)+stamp.sec(4B LE)+stamp.nanosec(4B LE)，不反序列化整个消息
（快，且不依赖可选的消息包如 autoware_sensing_msgs）。
"""

import argparse
import bisect
import pathlib
import sys

LIDAR_SUFFIX = "pointcloud_raw_ex"
RADAR_SUFFIX = "objects"
CAMERA_MARK = "/image/compressed"
DRIFT_MIN_SPAN_S = 600.0  # 漂移估计要求的最短覆盖（票面 ≥10 分钟）


def storage_id(bag_dir: str) -> str:
    meta = pathlib.Path(bag_dir) / "metadata.yaml"
    for line in meta.read_text().splitlines():
        if "storage_identifier:" in line:
            return line.split(":", 1)[1].strip()
    return "mcap"


def cdr_stamp_ns(data: bytes):
    """从 CDR 序列化消息头部直接取 header.stamp（sec/nsec 均小端 @4/@8）。

    适用一切以 std_msgs/Header 开头的消息（Imu/PointCloud2/CompressedImage/
    RadarTracks 均是）。布局不符（如 TFF 或消息不以 Header 开头）返回 None。
    """
    if len(data) < 12 or data[0] != 0x00 or data[1] != 0x01:
        return None
    sec = int.from_bytes(data[4:8], "little", signed=True)
    nsec = int.from_bytes(data[8:12], "little")
    if not (0 <= nsec < 1_000_000_000):
        return None
    return sec * 1_000_000_000 + nsec


def dim_name(topic: str):
    if topic.endswith(LIDAR_SUFFIX):
        return "lidar/" + topic.split("/")[-2]
    if CAMERA_MARK in topic:
        return topic.split("/camera/")[1].split("/")[0] + "(cam)"
    if topic.endswith(RADAR_SUFFIX):
        return "radar/" + topic.split("/")[-2]
    return None


def read_stamps(bag_dir, imu_topic):
    """单遍读包 → (imu_ns 列表, {维度名: [stamp_ns]})。只抽戳不反序列化。"""
    from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions

    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=bag_dir, storage_id=storage_id(bag_dir)),
        ConverterOptions("", ""),
    )
    imu_ns = []
    dims = {}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == imu_topic:
            ns = cdr_stamp_ns(data)
            if ns is not None:
                imu_ns.append(ns)
            continue
        name = dim_name(topic)
        if name is None:
            continue
        ns = cdr_stamp_ns(data)
        if ns is not None:
            dims.setdefault(name, []).append(ns)
    return imu_ns, dims


def forward_pair_deltas(stamps, imu_ns):
    """δ = 戳 − 早于它的最近 IMU 戳（与 timesync_check.py 同口径，带符号 ms）。"""
    deltas = []
    for t in stamps:
        i = bisect.bisect_right(imu_ns, t) - 1
        if i >= 0:
            deltas.append((t - imu_ns[i]) / 1e6)
    return deltas


def unwrap_deltas(deltas_ms, imu_ns):
    """按 IMU 中位周期解回绕：漂移跨过 IMU 周期时前向配对 δ 会跳变 ±周期。
    只对"传感器周期≈IMU 周期整数倍"的序列有效（相位每帧不动，跳变只来自
    漂移回绕）；非整倍（如毫米波 12Hz vs 100Hz，相位每帧走格）会把锯齿相位
    误展开成假漂移，调用方须先检查 is_integer_multiple。"""
    if len(deltas_ms) < 3 or len(imu_ns) < 3:
        return deltas_ms
    diffs = sorted((b - a) / 1e6 for a, b in zip(imu_ns, imu_ns[1:]))
    period = diffs[len(diffs) // 2]
    out = [deltas_ms[0]]
    for d in deltas_ms[1:]:
        while d - out[-1] > period / 2:
            d -= period
        while out[-1] - d > period / 2:
            d += period
        out.append(d)
    return out


def median_period_ms(stamps_ns):
    s = sorted((b - a) / 1e6 for a, b in zip(stamps_ns, stamps_ns[1:]))
    return s[len(s) // 2] if s else 0.0


def is_integer_multiple(sensor_ms, imu_ms, tol=0.02):
    """传感器周期是否为 IMU 周期的整数倍（解回绕的前提）。"""
    if imu_ms <= 0 or sensor_ms <= 0:
        return False
    ratio = sensor_ms / imu_ms
    n = round(ratio)
    return n >= 1 and abs(ratio - n) <= tol


def lin_slope_ms_per_min(stamps_ns, deltas_ms):
    """δ 对时间的最小二乘斜率（ms/min）。"""
    t0 = stamps_ns[0]
    t = [(s - t0) / 1e9 / 60.0 for s in stamps_ns]
    n = len(t)
    st, sd = sum(t), sum(deltas_ms)
    stt = sum(x * x for x in t)
    std_ = sum(x * d for x, d in zip(t, deltas_ms))
    denom = n * stt - st * st
    if denom == 0:
        return 0.0
    return (n * std_ - st * sd) / denom


def window_mean(xs, lo, hi):
    a, b = int(len(xs) * lo), int(len(xs) * hi)
    return sum(xs[a:b]) / max(b - a, 1)


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("bag", help="rosbag2 目录(mcap)")
    ap.add_argument("--imu", default="/sensing/imu/imu_data")
    args = ap.parse_args()

    try:
        imu_ns, dims = read_stamps(args.bag, args.imu)
    except Exception as e:
        print(f"FAIL: 打不开录包({e})")
        return 1
    if len(imu_ns) < 100:
        print(f"FAIL: IMU 帧过少({len(imu_ns)}), 检查 --imu 话题")
        return 1
    imu_ns.sort()
    span_s = (imu_ns[-1] - imu_ns[0]) / 1e9
    drift_ok = span_s >= DRIFT_MIN_SPAN_S

    print("==== 全传感器 δ 报告 ====")
    print(f"bag={args.bag}")
    print(
        f"IMU {args.imu}: {len(imu_ns)} 帧, 覆盖 {span_s:.1f}s "
        f"(漂移估计需≥{DRIFT_MIN_SPAN_S:.0f}s: {'启用' if drift_ok else '未启用'})"
    )
    if not dims:
        print("FAIL: 包里没有雷达点云/相机/毫米波话题")
        return 1

    for name in sorted(dims):
        stamps = sorted(dims[name])
        raw = forward_pair_deltas(stamps, imu_ns)
        if len(raw) < 10:
            print(f"{name}: 帧过少({len(raw)}), 跳过")
            continue
        # 统计口径(与 timesync_check.py 一致)用原始 δ; 漂移斜率仅在传感器周期
        # 为 IMU 整数倍时用解回绕 δ(否则相位走格会伪装成漂移)
        mean = sum(raw) / len(raw)
        mx = max(raw, key=abs)
        head = window_mean(raw, 0.0, 0.2)
        tail = window_mean(raw, 0.8, 1.0)
        line = (
            f"{name}: {len(raw)} 帧  δ(vs IMU): mean={mean:+.1f}ms "
            f"max={mx:+.1f}ms  首/尾20%窗口: {head:+.1f}/{tail:+.1f}ms"
        )
        if not drift_ok:
            line += "  漂移: 覆盖不足未估"
        elif is_integer_multiple(median_period_ms(stamps), median_period_ms(imu_ns)):
            slope = lin_slope_ms_per_min(stamps, unwrap_deltas(raw, imu_ns))
            trend = "明显漂移" if abs(tail - head) > 20.0 else "无漂移趋势"
            line += f"  漂移: {slope:+.3f}ms/min ({trend})"
        else:
            line += "  漂移: 周期非IMU整倍未估(看首尾窗口差)"
        print(line)
    print(
        "口径: δ=戳−最近早于它的 IMU 戳(前向配对, 原始值); 漂移斜率按 IMU 周期"
        "解回绕(仅周期整倍维度); lidar−IMU 判定基准(2026-10-26 实车): "
        "mean≈5ms/max≈10ms/无漂移趋势"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
