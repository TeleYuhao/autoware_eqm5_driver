#!/usr/bin/env python3
"""probe_lidar_clock.py — 票 11 无 sudo 雷达时钟探测（WLR-760A / 750E 协议直读）

监听 4 台雷达的数据端口（2001/3001/4001/5001，目的主机 192.168.10.88），
按官方手册协议（WLR-760A_V3.1 / WLR-750E V0.0.3）解析每个 UDP 包：
  帧头 FF CC | ...数据头... | 时钟源(1B)@39 秒(u32 LE)@40 纳秒(u32 LE)@44
  时间戳语义 = 本周期第一个点测距产生时刻（Unix epoch，PTP 同步后为 GPS 时基）
  750E 状态包（~85B，每秒自发）：字节 72 = 时间同步状态（手册枚举 0/1=NTP，PTP 值待实测）

输出：stdout 人类可读行 + jsonl 逐包落盘（缺省 /tmp/lidar_probe.jsonl）。
判读：clock_source 1=内部自由钟（未同步）3=PTP 4=gPTP；时间戳与主机钟差值即包钟偏差。
用法：python3 -I probe_lidar_clock.py [监听秒数，默认 0=常驻] [jsonl输出路径，默认 /tmp/lidar_probe.jsonl]
"""
import socket
import selectors
import struct
import json
import time
import sys
from datetime import datetime, timezone

PORTS = {2001: "760-front", 3001: "760-rear", 4001: "750-left", 5001: "750-right"}
DURATION = float(sys.argv[1]) if len(sys.argv) > 1 else 0.0  # 0 = 常驻
# 输出路径可选（第 2 参，2026-12-02 补：run_probe.sh 传自定义路径时旧版硬编码
# /tmp/lidar_probe.jsonl 导致判定脚本报 FileNotFoundError，见
# autoware_eqm5/.scratch/lidar-time-sync/runs/20261202-lidar-offset-remeasure/analysis.md）。
# 缺省不变保持向后兼容；仍为追加写，旧文件由 run_probe.sh 负责挪走
OUT_PATH = sys.argv[2] if len(sys.argv) > 2 else "/tmp/lidar_probe.jsonl"

CLK = {1: "内部自由钟", 2: "NTP", 3: "PTP", 4: "gPTP", 5: "GPS"}

# 每端口独立 socket（UDP socket 只能 bind 一次），selectors 单线程监听
sel = selectors.DefaultSelector()
for p, name in PORTS.items():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        s.bind(("0.0.0.0", p))
        s.setblocking(False)
        sel.register(s, selectors.EVENT_READ, (p, name))
        print(f"[listen] :{p} -> {name}", flush=True)
    except OSError as e:
        print(f"[skip] :{p} bind 失败（{e}）——驱动在跑时端口被占，改用 ros2 packets 话题", flush=True)

jsonl = open(OUT_PATH, "a", buffering=1)
start = time.monotonic()
seen = {}


def parse(payload, port):
    """按协议解析；返回 (kind, dict) 或 None。"""
    if len(payload) < 48 or payload[0] != 0xFF or payload[1] != 0xCC:
        return None
    name = PORTS[port]
    host_ns = time.time_ns()
    # 状态包：750E ~85B，SN 码在 26-42，字节 72 时间同步状态
    if len(payload) <= 120:
        sync_status = payload[72] if len(payload) > 72 else None
        sn = payload[26:42].decode("ascii", "replace").strip("\x00")
        return "status", {"lidar": name, "kind": "status", "sn": sn,
                          "time_sync_status": sync_status, "host_ns": host_ns}
    # 点云包：时钟源@39 秒@40 纳秒@44（小端）
    clock_source = payload[39]
    seconds, nanoseconds = struct.unpack_from("<II", payload, 40)
    ts_ns = seconds * 10**9 + nanoseconds
    rows = struct.unpack_from("<H", payload, 34)[0]  # 数据块内行通道数
    model = "760A" if rows == 192 else ("750E" if rows == 150 else f"行{rows}")
    dt = datetime.fromtimestamp(seconds + nanoseconds / 1e9, tz=timezone.utc)
    delta_ms = (host_ns - ts_ns) / 1e6
    return "cloud", {"lidar": name, "kind": "cloud", "model": model,
                     "clock_source": clock_source,
                     "clock_source_mean": CLK.get(clock_source, "?"),
                     "ts_ns": ts_ns, "ts_utc": dt.isoformat(),
                     "delta_vs_host_ms": round(delta_ms, 3), "host_ns": host_ns}


deadline = start + DURATION if DURATION else None
running = True
while running:
    for key, _ in sel.select(1.0):
        sock_obj = key.fileobj
        port, name = key.data
        data, addr = sock_obj.recvfrom(4096)
        parsed = parse(data, port)
        if not parsed:
            continue
        kind, rec = parsed
        state_key = (rec["lidar"], kind, rec.get("clock_source"), rec.get("time_sync_status"))
        now = time.monotonic()
        # 节流：同一状态每秒最多打一行；状态变化立即打
        if seen.get(state_key, 0) + 1.0 > now and state_key in seen:
            jsonl.write(json.dumps(rec) + "\n")
            continue
        seen[state_key] = now
        jsonl.write(json.dumps(rec) + "\n")
        if kind == "cloud":
            print(f"[{rec['lidar']} {rec['model']}] 时钟源={rec['clock_source']}"
                  f"({rec['clock_source_mean']}) 包时间戳={rec['ts_utc']}"
                  f" 与主机钟差={rec['delta_vs_host_ms']}ms", flush=True)
        else:
            print(f"[{rec['lidar']} 状态包] SN={rec['sn']}"
                  f" 时间同步状态={rec['time_sync_status']}", flush=True)
    if deadline and time.monotonic() > deadline:
        running = False
print(f"[done] 探测结束，逐包数据在 {OUT_PATH}", flush=True)
