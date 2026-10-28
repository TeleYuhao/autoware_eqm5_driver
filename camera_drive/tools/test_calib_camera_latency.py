#!/usr/bin/env python3
"""相机延迟标定工具的合成数据测试（授时票 03）。

构造已知真值的 mcap: IMU 100Hz 按解析运动信号旋转; 两路 10Hz 相机图像内容
按"真实曝光时刻 = 时间戳 − L"渲染条纹相位（L₁=+35ms、L₂=−20ms）。
跑 calib_camera_latency.py 子进程, 断言估计延迟 |误差| ≤ 10ms(=默认网格)。

用法: python3 test_calib_camera_latency.py   （先 source /opt/ros/humble/setup.bash;
      缺 rosbag2_py/opencv 时打印 SKIP并以 0 退出, 便于无 ROS 环境跑测试集）
"""

import pathlib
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
    from sensor_msgs.msg import CompressedImage, Imu
except ImportError as e:
    print(f"SKIP: 缺少依赖({e}), 需要 ROS 2 Humble + opencv")
    sys.exit(0)

HERE = pathlib.Path(__file__).resolve().parent
TOOL = HERE / "calib_camera_latency.py"

T0_NS = 1_760_000_000_000_000_000  # 任意过去时刻, 同一(合成)时基
DUR_S = 60.0
IMU_HZ = 100.0
CAM_HZ = 10.0
W, H = 320, 180
TRUTH = {"camera_01": 0.035, "camera_02": -0.020}  # L: + = 戳晚于曝光


def motion(t):
    """运动信号 m 与其导数（IMU 角速度按 m' 注入）。"""
    m = 3.0 * np.sin(2 * np.pi * 0.3 * t) + 2.0 * np.sin(2 * np.pi * 0.7 * t + 1.3)
    dm = 3.0 * 2 * np.pi * 0.3 * np.cos(
        2 * np.pi * 0.3 * t
    ) + 2.0 * 2 * np.pi * 0.7 * np.cos(2 * np.pi * 0.7 * t + 1.3)
    return m, dm


def frame_jpeg(phase_px: float) -> bytes:
    x = np.arange(W, dtype=np.float32)
    img = 128.0 + 100.0 * np.sin(2 * np.pi * 0.08 * x + phase_px)
    gray = np.repeat(img[None, :], H, axis=0).astype(np.uint8)
    ok, buf = cv2.imencode(".jpg", gray, [cv2.IMWRITE_JPEG_QUALITY, 85])
    assert ok
    return buf.tobytes()


def stamp(msg, ns):
    msg.header.stamp.sec = ns // 1_000_000_000
    msg.header.stamp.nanosec = ns % 1_000_000_000


def build_bag(bag_dir):
    writer = SequentialWriter()
    writer.open(
        StorageOptions(uri=str(bag_dir), storage_id="mcap"), ConverterOptions("", "")
    )
    imu_topic = "/sensing/imu/imu_data"
    writer.create_topic(
        TopicMetadata(
            name=imu_topic, type="sensor_msgs/msg/Imu", serialization_format="cdr"
        )
    )
    cam_topics = {}
    for name in TRUTH:
        topic = f"/sensing/camera/{name}/image/compressed"
        cam_topics[name] = topic
        writer.create_topic(
            TopicMetadata(
                name=topic,
                type="sensor_msgs/msg/CompressedImage",
                serialization_format="cdr",
            )
        )

    # 事件按时间排序交错写入
    events = []
    n_imu = int(DUR_S * IMU_HZ)
    for j in range(n_imu):
        events.append((j / IMU_HZ, "imu", j))
    for name, _ in TRUTH.items():
        for k in range(int(DUR_S * CAM_HZ)):
            events.append((k / CAM_HZ, "cam", (name, k)))
    events.sort(key=lambda e: e[0])

    for t, kind, payload in events:
        ns = T0_NS + int(t * 1e9)
        if kind == "imu":
            _, dm = motion(t)
            m = Imu()
            stamp(m, ns)
            m.angular_velocity.x = float(dm)
            writer.write(imu_topic, serialize_message(m), ns)
        else:
            name, k = payload
            # 图像内容按"真实曝光时刻 t − L"渲染 → 帧间能量包络 ∝ |m'(t−L)|
            m_val, _ = motion(t - TRUTH[name])
            msg = CompressedImage()
            stamp(msg, ns)
            msg.format = "jpeg"
            # 相位缩放 1.2px: 保持帧间相位差在 |sin| 单调区(|Δφ|<π)不折叠
            msg.data = frame_jpeg(float(m_val) * 1.2)
            writer.write(cam_topics[name], serialize_message(msg), ns)


def main():
    # rosbag2 写入器要求 uri 目录不存在 → 在临时目录下再建子目录
    tmp = pathlib.Path(tempfile.mkdtemp(prefix="calib_cam_test_"))
    bag = tmp / "synth_bag"
    try:
        build_bag(bag)
        out = subprocess.run(
            [sys.executable, str(TOOL), str(bag), "--json"],
            capture_output=True,
            text=True,
            check=False,
        )
        print(out.stdout)
        if out.returncode != 0:
            print(f"FAIL: 工具退出码 {out.returncode}: {out.stderr}")
            return 1
        json_line = [l for l in out.stdout.splitlines() if l.startswith("JSON ")]
        if not json_line:
            print("FAIL: 输出缺 JSON 行")
            return 1
        import json

        res = json.loads(json_line[0][len("JSON ") :])

        fails = []
        for name, truth_ms in (("camera_01", 35.0), ("camera_02", -20.0)):
            r = res.get(name)
            if r is None:
                fails.append(f"{name}: 无结果")
                continue
            err = r["lag_ms"] - truth_ms
            if abs(err) > 10.0 or not r["trusted"]:
                fails.append(
                    f"{name}: L={r['lag_ms']}ms (真值{truth_ms}, "
                    f"误差{err:+.1f}ms, ρ={r['rho']}, trusted={r['trusted']})"
                )
            else:
                print(
                    f"PASS: {name} L={r['lag_ms']:+.1f}ms (真值 {truth_ms:+.0f}ms, "
                    f"ρ={r['rho']})"
                )
        if fails:
            for f in fails:
                print(f"FAIL: {f}")
            return 1
        print("结果: 合成标定测试全部通过")
        return 0
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
