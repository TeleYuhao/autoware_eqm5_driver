#!/usr/bin/env python3
"""相机曝光→时间戳固定延迟标定工具（授时票 03）。

用法（先 source ROS 2 Humble）:
    python3 calib_camera_latency.py BAG_DIR [--imu /sensing/imu/imu_data] \
        [--cameras camera_01,camera_02] [--max-lag-ms 200] [--grid-ms 10]

方法（备选中选定"图像特征-陀螺互相关"的运动能量变体）:
    逐相机解码压缩图像 → 帧间运动能量 m_cam(t_k)（缩略图灰度帧差）；
    IMU 角速度模长 s_imu(t) 作参考信号；两信号插值到统一网格后做互相关。
    峰值滞后即延迟常数 L：**L>0 = 时间戳晚于真实曝光**（stamp=曝光后打的），
    L<0 = 时间戳早于真实曝光。把 stamp 对齐曝光时刻应设:
        CAMERA_STAMP_OFFSET_NS = -L_ms × 1e6   （camera_publish.cpp 读取）
    参数配置（`stamp_offset_ns` / `CAMERA_STAMP_OFFSET_NS`）见 src/eqm5_camera/README.md。

质量与防护:
    - ρ(峰值归一化相关) < 0.15 → 激励不足/方法失效, 结果标记不可信;
    - 窗口内时钟步进检查: 相机−IMU 前向配对 δ 的首尾均值差 > 50ms →
      "疑似步进, 结果不可用, 换无步进窗口重测"（标定窗口不要跨越授时步进）。
"""

import argparse
import bisect
import pathlib
import sys

import numpy as np

try:
    import cv2
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
    from sensor_msgs.msg import CompressedImage, Imu
except ImportError as e:  # pragma: no cover
    print(
        f"FAIL: 缺少依赖({e})。请先: source /opt/ros/humble/setup.bash (还需 numpy/opencv)",
        file=sys.stderr,
    )
    raise SystemExit(2)

IMU_TOPIC_DEFAULT = "/sensing/imu/imu_data"
CAM_TOPIC_FMT = "/sensing/camera/{name}/image/compressed"
THUMB_W = 160  # 缩略图宽（高按比例）：足够捕捉运动能量, 解码快
MIN_RHO = 0.15  # 峰值相关低于此 → 不可信
STEP_GUARD_MS = 50.0  # 首尾 δ 差超过此值 → 疑似窗口内时钟步进


def storage_id(bag_dir: str) -> str:
    meta = pathlib.Path(bag_dir) / "metadata.yaml"
    for line in meta.read_text().splitlines():
        if "storage_identifier:" in line:
            return line.split(":", 1)[1].strip()
    return "mcap"


def stamp_ns(msg) -> int:
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def read_bag(bag_dir, imu_topic, cam_names):
    """返回 imu_ns/imu_w（角速度模长）与 {相机名: (cam_ns, m_energy)}。"""
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=bag_dir, storage_id=storage_id(bag_dir)),
        ConverterOptions("", ""),
    )
    cam_ns = {n: [] for n in cam_names}
    cam_energy = {n: [] for n in cam_names}
    prev_gray = {}
    prev_stamp = {}
    imu_ns, imu_w = [], []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == imu_topic:
            m = deserialize_message(data, Imu)
            imu_ns.append(stamp_ns(m))
            w = m.angular_velocity
            imu_w.append(float(np.sqrt(w.x * w.x + w.y * w.y + w.z * w.z)))
            continue
        name = (
            topic.split("/camera/")[1].split("/")[0]
            if "/camera/" in topic and topic.endswith("/image/compressed")
            else None
        )
        if name not in cam_ns:
            continue
        m = deserialize_message(data, CompressedImage)
        gray = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            continue
        h, w = gray.shape
        thumb = cv2.resize(gray, (THUMB_W, max(8, THUMB_W * h // w)))
        if name in prev_gray:
            # 帧间运动能量: 缩略图平均绝对差。能量来自相邻两次曝光的"之间",
            # 归属到两帧时间戳的中点, 否则会系统性多算半个帧间隔(+50ms@10Hz)。
            d = float(np.mean(cv2.absdiff(thumb, prev_gray[name])))
            cam_ns[name].append((stamp_ns(m) + prev_stamp[name]) // 2)
            cam_energy[name].append(d)
        prev_gray[name] = thumb
        prev_stamp[name] = stamp_ns(m)
    return np.asarray(imu_ns), np.asarray(imu_w), cam_ns, cam_energy


def forward_pair_delta(cam_stamps, imu_stamps):
    """相机戳 − 早于它的最近 IMU 戳（与 timesync_check.py 同口径）。"""
    deltas = []
    for t in cam_stamps:
        i = bisect.bisect_right(imu_stamps, t) - 1
        if i >= 0:
            deltas.append((t - imu_stamps[i]) / 1e6)
    return np.asarray(deltas)


def calibrate(cam_ns_arr, cam_e, imu_ns, imu_w, grid_ms, max_lag_ms):
    """互相关定延迟。返回 (lag_ms, rho) —— lag>0 = 时间戳晚于真实曝光。

    模型: 帧差能量 cam(t_k) ∝ |ω|(t_k − L)。直接在相机采样点上评估
        c(s) = Σ cam(t_k)·imu(t_k − s)   （IMU 100Hz 插值到移位后的相机时刻）
    不经过中间重采样网格——相机能量只有 10Hz, 先插到细网格再做相关会被
    阶梯平滑掉滞后结构。grid_ms 仅是 s 的扫描步长, 峰值再做抛物线亚步长插值。
    """
    if len(cam_ns_arr) < 10 or len(imu_ns) < 10:
        return None, 0.0
    zc = cam_e - cam_e.mean()
    if np.linalg.norm(zc) < 1e-9 or np.linalg.norm(imu_w) < 1e-9:
        return None, 0.0

    def corr(s):
        # Σ zc(t_k)·|ω|(t_k − s·step)；s 为候选 L 的扫描步数
        si = np.interp(cam_ns_arr - s * step_ns, imu_ns, imu_w)
        z = si - si.mean()
        if np.linalg.norm(z) < 1e-9:
            return -1.0
        return float(np.dot(zc, z)) / (np.linalg.norm(zc) * np.linalg.norm(z))

    step_ns = int(grid_ms * 1e6)
    max_s = int(max_lag_ms / grid_ms)
    rhos = {s: corr(s) for s in range(-max_s, max_s + 1)}
    s_star = max(rhos, key=rhos.get)
    # 抛物线顶点亚步长修正（网格 10ms 时可分辨到 ~2ms）
    delta = 0.0
    r_m, r_0, r_p = rhos.get(s_star - 1, -1.0), rhos[s_star], rhos.get(s_star + 1, -1.0)
    denom = r_m - 2.0 * r_0 + r_p
    if abs(denom) > 1e-12:
        delta = max(-1.0, min(1.0, 0.5 * (r_m - r_p) / denom))
    return (s_star + delta) * grid_ms, r_0


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("bag", help="rosbag2 目录(mcap)")
    ap.add_argument("--imu", default=IMU_TOPIC_DEFAULT)
    ap.add_argument(
        "--cameras",
        default=None,
        help="相机名逗号分隔(如 camera_01,camera_02); 缺省=自动检测全部",
    )
    ap.add_argument("--max-lag-ms", type=float, default=200.0)
    ap.add_argument("--grid-ms", type=float, default=10.0)
    ap.add_argument(
        "--json", action="store_true", help="额外输出单行 JSON 便于脚本解析"
    )
    args = ap.parse_args()

    # 先扫一遍元数据拿相机列表
    names = (
        [n.strip() for n in args.cameras.split(",") if n.strip()]
        if args.cameras
        else None
    )
    if names is None:
        meta = pathlib.Path(args.bag) / "metadata.yaml"
        found = []
        for line in meta.read_text().splitlines():
            if "/sensing/camera/" in line and "image/compressed" in line:
                found.append(line.split("/camera/")[1].split("/")[0])
        names = sorted(set(found))
    if not names:
        print("FAIL: bag 里没有 /sensing/camera/*/image/compressed 话题")
        return 1

    imu_ns, imu_w, cam_ns, cam_e = read_bag(args.bag, args.imu, names)
    if len(imu_ns) < 100:
        print(f"FAIL: IMU 帧过少({len(imu_ns)}), 检查 --imu 话题")
        return 1
    span_s = (imu_ns[-1] - imu_ns[0]) / 1e9
    imu_excited = float(imu_w.std()) if len(imu_w) else 0.0
    print("==== 相机采集延迟标定 ====")
    print(
        f"bag={args.bag} 覆盖 {span_s:.1f}s  imu={len(imu_ns)}帧 "
        f"方法=帧间运动能量×IMU角速度互相关(网格{args.grid_ms:g}ms)"
    )

    results = {}
    for n in names:
        ns = np.asarray(cam_ns[n])
        e = np.asarray(cam_e[n])
        if len(ns) < 50:
            print(f"{n}: 帧过少({len(ns)}), 跳过")
            continue
        # 窗口内时钟步进防护（票面要求: 标定窗口不要跨越时钟步进），按相机判定
        d = forward_pair_delta(ns, imu_ns)
        head, tail = d[: len(d) // 5].mean(), d[-len(d) // 5 :].mean()
        guard = abs(tail - head)
        cam_step_ok = guard <= STEP_GUARD_MS
        lag, rho = calibrate(ns, e, imu_ns, imu_w, args.grid_ms, args.max_lag_ms)
        if lag is None:
            print(f"{n}: 信号无效(静止/过短), 跳过")
            continue
        trusted = rho >= MIN_RHO and cam_step_ok and imu_excited > 1e-4
        off_ns = int(round(-lag * 1e6))
        results[n] = dict(
            lag_ms=round(lag, 1),
            rho=round(rho, 3),
            offset_ns=off_ns,
            guard_ms=round(float(guard), 1),
            trusted=bool(trusted),
        )
        tag = "OK" if trusted else "不可信"
        print(
            f"{n}: L={lag:+.1f}ms (ρ={rho:.2f}, 步进guard={guard:.1f}ms) [{tag}]  "
            f"对齐曝光设 CAMERA_STAMP_OFFSET_NS={off_ns}"
        )
    if any(not r.get("guard_ms", 0) <= STEP_GUARD_MS for r in results.values()):
        print(
            "WARN: 检测到窗口内疑似时钟步进(首尾δ差>50ms), 对应相机的 L 不可用, "
            "请换无步进窗口(授时步进前后各留余量)重测"
        )
    if imu_excited <= 1e-4:
        print("WARN: IMU 几乎无激励(静止数据), 互相关无峰值可辨")
    print(f"判定阈值: ρ≥{MIN_RHO}, 步进guard≤{STEP_GUARD_MS:g}ms(按相机)")
    if args.json:
        import json

        print("JSON " + json.dumps(results, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
