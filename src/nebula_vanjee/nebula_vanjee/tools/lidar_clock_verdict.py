#!/usr/bin/env python3
"""雷达时钟源判定工具（授时票 02，决策项 D1）。

对实车抓包（推荐）或在线 UDP 流，输出每台 Vanjee 雷达的：
  - 包内 clock_source 字节（偏移 39，语义厂商未在代码中标注，仅如实汇报分布）
  - δ 曲线摘要：设备时间戳 − 主机收包时间 随时间的漂移（起点/中点/终点 + 斜率）
  - 判定：斜率 |ppm| ≤ SYNC_PPM_MAX → 设备钟已被同步（可切 use_sensor_time）；
          明显斜线（自由晶振 20~50ppm 量级）→ 未同步，保持主机时间。

用法（车机上先抓包，离线分析——不占用驱动端口）:
    sudo tcpdump -i eno1 -w /tmp/lidar.pcap 'udp and dst portrange 2001-5001'
    # 采 3~10 分钟（覆盖越长斜率越可辨），随后:
    python3 lidar_clock_verdict.py /tmp/lidar.pcap
    python3 lidar_clock_verdict.py --udp 2001,3001,4001,5001   # 在线（先停雷达驱动）

判定后的动作（票面）:
    结论=已同步 → 对应 config/*.param.yaml 把 use_sensor_time 改 true 并录包复测；
    结论=未同步 → 切换为 no-op，本报告入档即可。
按端口识别雷达: 2001=front(.20) 3001=rear(.30) 4001=left(.40) 5001=right(.50)。
"""

import argparse
import json
import socket
import struct
import sys

PORT_NAMES = {
    2001: "front(760, .20)",
    3001: "rear(760, .30)",
    4001: "left(750, .40)",
    5001: "right(750, .50)",
}
SYNC_PPM_MAX = 10.0  # |漂移斜率| 上限；自由晶振 20~50ppm 会被稳稳排除
MIN_PACKETS = 200  # 少于此数不做判定（样本不足以分辨斜率）
MIN_SPAN_S = 60.0  # 覆盖短于此不做斜率判定（60s×10ppm=0.6ms，勉强可辨）


def parse_vanjee_ts(payload):
    """MSOP 包 → (clock_source, device_ns)。非 MSOP 返回 None。

    只认 FF CC 开头的 MSOP（DIFOP=FFAA、legacy 750A=FFDD 均被首字节过滤）。
    """
    if len(payload) < 48:
        return None
    if payload[0] != 0xFF or payload[1] != 0xCC:
        return None
    clock_source = payload[39]
    seconds, nanoseconds = struct.unpack_from("<II", payload, 40)
    return clock_source, seconds * 1_000_000_000 + nanoseconds


def iter_pcap_udp(path):
    """经典 pcap 逐包产出 (host_ns, udp_payload)。链路层按 EN10MB(1)/raw(101)/
    Linux SLL(113) 处理，取 IP/UDP 头；其余链路类型报错提示换 tcpdump -w。"""
    with open(path, "rb") as f:
        gh = f.read(24)
        if len(gh) < 24:
            raise ValueError("pcap 文件过小")
        magic = gh[:4]
        # 魔数 → (字节序, 小数段除数): 微秒 pcap 除 1e3, 纳秒 pcap 除 1
        if magic == b"\xd4\xc3\xb2\xa1":
            endian, frac_div = "<", 1000  # LE 微秒
        elif magic == b"\xa1\xb2\xc3\xd4":
            endian, frac_div = ">", 1000  # BE 微秒
        elif magic == b"\x4d\x3c\xb2\xa1":
            endian, frac_div = "<", 1  # LE 纳秒
        elif magic == b"\xa1\xb2\x3c\x4d":
            endian, frac_div = ">", 1  # BE 纳秒
        else:
            raise ValueError(
                f"不是经典 pcap(魔数 {magic.hex()})——pcapng 请先 "
                f"`editcap -F pcap in.pcapng out.pcap` 或用 --udp 在线模式"
            )
        linktype = struct.unpack_from(endian + "I", gh, 20)[0] & 0xFFFF
        while True:
            ph = f.read(16)
            if len(ph) < 16:
                break
            ts_sec, ts_frac, caplen, _wirelen = struct.unpack(endian + "IIII", ph)
            data = f.read(caplen)
            if len(data) < caplen:
                break
            host_ns = ts_sec * 1_000_000_000 + ts_frac * frac_div
            payload = extract_udp_payload(data, linktype)
            if payload is not None:
                yield host_ns, payload


def extract_udp_payload(frame, linktype):
    """以太网(1)/raw IP(101)/Linux SLL(113) → UDP payload（含目的端口判断在外）。"""
    if linktype == 1:
        off = 14
        etype = struct.unpack_from(">H", frame, 12)[0]
        while etype in (0x8100, 0x88A8) and len(frame) >= off + 4:  # VLAN
            etype = struct.unpack_from(">H", frame, off + 2)[0]
            off += 4
    elif linktype == 101:
        off = 0
        etype = 0x0800
    elif linktype == 113:
        off = 16
        etype = struct.unpack_from(">H", frame, 14)[0]
    else:
        raise ValueError(
            f"不支持链路类型 {linktype}, 请用 `tcpdump -w` (EN10MB) 重新抓"
        )
    if etype != 0x0800 or len(frame) < off + 20:
        return None
    ihl = (frame[off] & 0x0F) * 4
    proto = frame[off + 9]
    if proto != 17 or len(frame) < off + ihl + 8:
        return None
    udp = off + ihl
    dport = struct.unpack_from(">H", frame, udp + 2)[0]
    payload_off = udp + 8
    if dport not in PORT_NAMES or len(frame) <= payload_off:
        return None
    return dport, frame[payload_off:]


def slope_ppm(host_ns, delta_ns):
    """δ = a·t + b 的最小二乘斜率, 换算 ppm（相对主机钟走时）。"""
    t0 = host_ns[0]
    t = [h - t0 for h in host_ns]
    n = len(t)
    st, sd = sum(t), sum(delta_ns)
    stt = sum(x * x for x in t)
    std_ = sum(x * d for x, d in zip(t, delta_ns))
    denom = n * stt - st * st
    if denom == 0:
        return 0.0
    a = (n * std_ - st * sd) / denom  # ns per ns
    return a * 1e6


def analyze(host_ns, dports, payloads, ports_filter):
    series = {}  # port -> ([host_ns], [delta_ns], {clock_source: n})
    for h, (p, payload) in zip(host_ns, zip(dports, payloads)):
        parsed = parse_vanjee_ts(payload)
        if parsed is None:
            continue
        if ports_filter and p not in ports_filter:
            continue
        cs, dev_ns = parsed
        s = series.setdefault(p, ([], [], {}))
        s[0].append(h)
        s[1].append(dev_ns - h)
        s[2][cs] = s[2].get(cs, 0) + 1
    return series


def report(series, as_json=False):
    results = {}
    lines = []
    lines.append("==== 雷达时钟源判定（D1）====")
    for port in sorted(series):
        hs, ds, cs_hist = series[port]
        name = PORT_NAMES.get(port, str(port))
        row = dict(packets=len(hs), clock_source_hist=cs_hist)
        if len(hs) < MIN_PACKETS or (hs[-1] - hs[0]) / 1e9 < MIN_SPAN_S:
            row.update(
                verdict="样本不足",
                detail=f"{len(hs)}包/{(hs[-1]-hs[0])/1e9:.0f}s "
                f"(需≥{MIN_PACKETS}包且≥{MIN_SPAN_S:.0f}s)",
            )
            results[name] = row
            lines.append(f"{name}: 样本不足 — {row['detail']}, 无法判定")
            continue
        ppm = slope_ppm(hs, ds)
        span_s = (hs[-1] - hs[0]) / 1e9
        n = len(hs)
        picks = (ds[0], ds[n // 2], ds[-1])
        synced = abs(ppm) <= SYNC_PPM_MAX
        row.update(
            span_s=round(span_s, 1),
            clock_source_hist=cs_hist,
            delta_start_ms=round(picks[0] / 1e6, 2),
            delta_mid_ms=round(picks[1] / 1e6, 2),
            delta_end_ms=round(picks[2] / 1e6, 2),
            slope_ppm=round(ppm, 3),
            synced=bool(synced),
        )
        verdict = (
            "已同步(可切 use_sensor_time=true)"
            if synced
            else "自由钟(未同步, 保持 use_sensor_time=false)"
        )
        row["verdict"] = verdict
        results[name] = row
        lines.append(
            f"{name}: {len(hs)}包/{span_s:.0f}s clock_source={cs_hist} "
            f"δ: {picks[0]/1e6:+.1f}→{picks[1]/1e6:+.1f}→{picks[2]/1e6:+.1f}ms "
            f"斜率 {ppm:+.2f}ppm → {verdict}"
        )
    lines.append(
        f"判定门限: |斜率|≤{SYNC_PPM_MAX:g}ppm 且样本 ≥{MIN_PACKETS}包/"
        f"{MIN_SPAN_S:.0f}s; clock_source 字节语义厂商未标注, 仅记录分布"
    )
    if as_json:
        lines.append("JSON " + json.dumps(results, ensure_ascii=False))
    return "\n".join(lines), results


def run_udp(ports, duration_s):
    socks = []
    for p in ports:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(("0.0.0.0", p))
        s.settimeout(0.5)
        socks.append((p, s))
    print(
        f"在线监听 UDP {sorted(ports)} 共 {duration_s}s (确认雷达驱动已停, 否则收不到包)"
    )
    import time

    host_ns, dports, payloads = [], [], []
    t_end = time.monotonic() + duration_s
    while time.monotonic() < t_end:
        for p, s in socks:
            try:
                data, _ = s.recvfrom(2048)
            except socket.timeout:
                continue
            host_ns.append(time.time_ns())
            dports.append(p)
            payloads.append(data)
    return host_ns, dports, payloads


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("pcap", nargs="?", help="tcpdump -w 抓包文件(经典 pcap)")
    ap.add_argument(
        "--udp", default=None, help="在线模式: 逗号分隔端口, 如 2001,3001,4001,5001"
    )
    ap.add_argument("--duration-s", type=float, default=180.0, help="在线模式时长(秒)")
    ap.add_argument("--json", action="store_true", help="附加单行 JSON")
    args = ap.parse_args()
    if not args.pcap and not args.udp:
        ap.print_help()
        return 2

    if args.udp:
        ports = {int(x) for x in args.udp.split(",") if x.strip()}
        host_ns, dports, payloads = run_udp(ports, args.duration_s)
    else:
        host_ns, dports, payloads = [], [], []
        try:
            for h, (p, payload) in iter_pcap_udp(args.pcap):
                host_ns.append(h)
                dports.append(p)
                payloads.append(payload)
        except (ValueError, OSError) as e:
            print(f"FAIL: 读取抓包失败({e})")
            return 1
        if not host_ns:
            print("FAIL: 抓包里没有目标 UDP 端口(2001/3001/4001/5001)的数据")
            return 1

    series = analyze(host_ns, dports, payloads, None)
    text, _ = report(series, as_json=args.json)
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
