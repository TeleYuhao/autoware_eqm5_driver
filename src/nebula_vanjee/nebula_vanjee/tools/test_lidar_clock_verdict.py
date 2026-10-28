#!/usr/bin/env python3
"""雷达时钟源判定工具的合成 pcap 测试（授时票 02）。

构造经典 pcap：两台"雷达"（UDP 2001/3001）各 120s@100Hz 的合成 MSOP 包——
  front(2001): 设备钟与主机钟一致（已同步场景），clock_source=1
  rear(3001):  设备钟自由跑 +50ppm、初始偏 −2.5s（自由晶振场景），clock_source=0
跑 lidar_clock_verdict.py 子进程，断言两台判定与斜率。

用法: python3 test_lidar_clock_verdict.py    （纯 python3, 无 ROS 依赖）
"""

import json
import pathlib
import shutil
import struct
import subprocess
import sys
import tempfile
import time

HERE = pathlib.Path(__file__).resolve().parent
TOOL = HERE / "lidar_clock_verdict.py"

T0 = 1_760_000_000.0  # 主机基准(秒)
DUR_S = 120.0
HZ = 100.0
FREE_PPM = 50.0  # rear 自由钟漂移率
FREE_OFFSET_S = -2.5  # rear 设备钟初始偏移


def msop_packet(clock_source, dev_ns):
    """最小合法 MSOP 头（66B 布局与 vanjee_packet.hpp 一致），后补零。"""
    p = bytearray(120)
    p[0], p[1] = 0xFF, 0xCC
    struct.pack_into(">H", p, 6, 0x0100)  # protocol_version
    struct.pack_into("<H", p, 12, 7)  # pkt_id（占位）
    p[39] = clock_source
    struct.pack_into("<II", p, 40, dev_ns // 1_000_000_000, dev_ns % 1_000_000_000)
    return bytes(p)


def udp_frame(dport, payload):
    udp = struct.pack(">HHHH", 4500, dport, 8 + len(payload), 0)
    ip = struct.pack(
        ">BBHHHBBH4s4s",
        0x45,
        0,
        20 + 8 + len(payload),
        1,
        0,
        64,
        17,
        0,
        bytes([192, 168, 10, 20]),
        bytes([192, 168, 10, 88]),
    )
    eth = b"\x01\x02\x03\x04\x05\x06" + b"\xaa\xbb\xcc\xdd\xee\xff" + b"\x08\x00"
    return eth + ip + udp + payload


def write_pcap(path, events):
    """events: [(host_s, frame)] 按时间序写经典 LE pcap（EN10MB）。"""
    with open(path, "wb") as f:
        f.write(struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 1))
        for host_s, frame in events:
            sec = int(host_s)
            usec = int(round((host_s - sec) * 1e6))
            f.write(struct.pack("<IIII", sec, usec, len(frame), len(frame)))
            f.write(frame)


def build_pcap(path):
    n = int(DUR_S * HZ)
    events = []
    for i in range(n):
        t = i / HZ
        host_s = T0 + t
        front_dev_ns = int(host_s * 1e9)  # 同步: 与主机一致
        rear_dev_ns = int(
            (host_s + FREE_OFFSET_S + t * FREE_PPM * 1e-6) * 1e9
        )  # +50ppm
        events.append((host_s, udp_frame(2001, msop_packet(1, front_dev_ns))))
        events.append((host_s, udp_frame(3001, msop_packet(0, rear_dev_ns))))
    events.sort(key=lambda e: e[0])
    write_pcap(path, events)


def main() -> int:
    tmp = pathlib.Path(tempfile.mkdtemp(prefix="lidar_verdict_test_"))
    pcap = tmp / "synth.pcap"
    try:
        build_pcap(pcap)
        out = subprocess.run(
            [sys.executable, str(TOOL), str(pcap), "--json"],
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
        res = json.loads(json_line[0][len("JSON ") :])

        fails = []
        front, rear = res.get("front(760, .20)"), res.get("rear(760, .30)")
        if front is None or rear is None:
            fails.append(f"缺判定结果: {sorted(res)}")
        else:
            if not front["synced"]:
                fails.append(f"front 应判已同步, 实际 slope={front['slope_ppm']}ppm")
            elif abs(front["slope_ppm"]) > 2.0:
                fails.append(f"front 斜率应≈0, 实际 {front['slope_ppm']}ppm")
            if rear["synced"]:
                fails.append(f"rear 应判自由钟, 实际 slope={rear['slope_ppm']}ppm")
            elif abs(rear["slope_ppm"] - FREE_PPM) > 5.0:
                fails.append(f"rear 斜率应≈{FREE_PPM}ppm, 实际 {rear['slope_ppm']}ppm")
            if front["clock_source_hist"] != {"1": int(DUR_S * HZ)}:  # JSON 键为字符串
                fails.append(
                    f"front clock_source 分布异常: {front['clock_source_hist']}"
                )
            if (
                abs(
                    rear["delta_end_ms"]
                    - rear["delta_start_ms"]
                    - FREE_PPM * 1e-3 * DUR_S
                )
                > 1.0
            ):
                fails.append("rear δ 起止差与理论漂移不符")
        for f in fails:
            print(f"FAIL: {f}")
        if fails:
            return 1
        print("结果: 合成判定测试全部通过")
        return 0
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
