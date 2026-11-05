#!/usr/bin/env python3
"""INS570D 抓包数值级离线分析（异常值定位，与 capture_verify.py 的帧级统计互补）。

背景：capture_verify.py 只看帧级 XOR/帧率/带宽，照不到"异常值"症状本身——
2026-11-04 实车毒帧（XOR 通过但内容爆表）就是靠数值级回放定位的，本工具是
那次诊断脚本的固化版。用法：

    python3 tools/analyze_values.py <capture.bin> [--baud 115200] [--top N]

做的事：
  1. 按驱动同款算法扫描整帧（88B 优先 -> 63B 兜底 -> 双失败跳 1 字节重同步）
  2. 解码缩放逐项对齐 src/ins570d_protocol.cpp decode_()
  3. 字段分布统计（min/p50/p99/max）——爆表值一眼可见
  4. GPS 时间/状态/轮询检查（tow 跳变、week 取值、status 翻转、星数骤降）
  5. 连续帧跳变检测（位置/航向/速度/高度/加速度），阈值与驱动毒帧门
     （ins570d_protocol.h 的 L1/L2 常量）同口径——**改驱动门限时同步改这里**
  6. L1 门口径复核：统计会被驱动毒帧门拒收的帧数（应与节点链路统计
     implausible 一致）
  7. 63B 混入帧明细（通常是尾部受损的 88B 帧残头）+ yaw 轨迹采样

退出码：0 = 有帧且无 L1 门口径异常；1 = 无帧/参数错误；2 = 发现 L1 口径异常帧。
（键盘中断/文件损坏同样非 0。）
"""

import argparse
import math
import sys
from collections import Counter

SYNC = b"\xbd\xdb\x0b"
L63, L88 = 63, 88
GRAVITY = 9.7883105  # 与 ins570d_protocol.h kDefaultGravity 一致

# ---- 与驱动毒帧门常量对齐（ins570d_protocol.h；改门限时同步改这里）----
WEEK_MIN, WEEK_MAX = 2400, 4000
LAT_MAX_DEG, LON_MAX_DEG, ALT_MAX_M = 90.0, 180.0, 10000.0
POS_JUMP_MAX_M, ALT_JUMP_MAX_M = 100.0, 10.0
VEL_JUMP_MAX_MPS, YAW_JUMP_MAX_DEG = 20.0, 30.0
STREAM_GAP_S = 30.0


def xor_at(data, off, length):
    """整帧 XOR 校验：data[off..off+length-2] 的异或 == data[off+length-1]。"""
    x = 0
    for i in range(off, off + length - 1):
        x ^= data[i]
    return x == data[off + length - 1]


def scan(data):
    """与 Parser::feed 同款扫描。返回 (帧列表[(off,len)], 双失败次数)。"""
    frames = []
    n = len(data)
    i = 0
    fail_both = 0
    while True:
        off = data.find(SYNC, i)
        if off < 0:
            break
        avail = n - off
        if avail >= L88:
            if xor_at(data, off, L88):
                frames.append((off, L88))
                i = off + L88
                continue
            if xor_at(data, off, L63):
                frames.append((off, L63))
                i = off + L63
                continue
            fail_both += 1
            i = off + 1
        elif avail >= L63:
            # 文件尾部：88 凑不满按 63 兜底（与驱动 flush() 一致）
            if xor_at(data, off, L63):
                frames.append((off, L63))
                i = off + L63
            else:
                break
        else:
            break
    return frames, fail_both


def i16(d, o):
    v = d[o] | (d[o + 1] << 8)
    return v - 65536 if v >= 32768 else v


def i32(d, o):
    v = d[o] | (d[o + 1] << 8) | (d[o + 2] << 16) | (d[o + 3] << 24)
    return v - (1 << 32) if v >= (1 << 31) else v


def i64(d, o):
    v = 0
    for k in range(7, -1, -1):
        v = (v << 8) | d[o + k]
    return v - (1 << 64) if v >= (1 << 63) else v


def u32(d, o):
    return d[o] | (d[o + 1] << 8) | (d[o + 2] << 16) | (d[o + 3] << 24)


def decode(data, off, length):
    """解码单帧，缩放逐项对齐 ins570d_protocol.cpp decode_()。"""
    d = data[off:off + length]
    f = {
        "off": off, "len": length,
        "roll": i16(d, 3) * 360.0 / 32768.0,
        "pitch": i16(d, 5) * 360.0 / 32768.0,
        "yaw": i16(d, 7) * 360.0 / 32768.0,
        "gz": i16(d, 13) * 300.0 / 32768.0,
        "lat": i32(d, 21) * 1e-7,
        "lon": i32(d, 25) * 1e-7,
        "alt": i32(d, 29) * 1e-3,
        "vn": i16(d, 33) * 100.0 / 32768.0,
        "ve": i16(d, 35) * 100.0 / 32768.0,
        "vd": i16(d, 37) * 100.0 / 32768.0,
        "status": d[39],
        "poll_type": d[56],
        "p1": i16(d, 46), "p2": i16(d, 48), "p3": i16(d, 50),
        "tow_ms": u32(d, 52),
        "week": u32(d, 58),
        "hex": d.hex(),
    }
    if length == L88:
        f["hp_lat"] = i64(d, 63) * 1e-8
        f["hp_lon"] = i64(d, 71) * 1e-8
    return f


def dist_m(a, b):
    """两帧标准位置差（等距柱状近似，诊断用途足够）。"""
    d_n = (b["lat"] - a["lat"]) * 111320.0
    d_e = (b["lon"] - a["lon"]) * 111320.0 * math.cos(math.radians(a["lat"]))
    return math.hypot(d_n, d_e)


def pct(vals, p):
    s = sorted(vals)
    return s[min(len(s) - 1, max(0, int(p * (len(s) - 1))))]


def field_stats(name, vals, unit):
    if not vals:
        return
    print(f"  {name:10s} min={min(vals):14.4f} p50={pct(vals, 0.5):14.4f} "
          f"p99={pct(vals, 0.99):14.4f} max={max(vals):14.4f} {unit}")


def l1_reject_reason(f):
    """驱动 L1 值域门同口径判定（不含 L2 连续性，那需要流上下文）。"""
    if not (WEEK_MIN <= f["week"] <= WEEK_MAX):
        return f"week={f['week']}"
    if abs(f["lat"]) > LAT_MAX_DEG or abs(f["lon"]) > LON_MAX_DEG:
        return f"stdpos=({f['lat']:.3f},{f['lon']:.3f})"
    if abs(f["alt"]) > ALT_MAX_M:
        return f"alt={f['alt']:.1f}"
    if f["len"] == L88 and (abs(f["hp_lat"]) > LAT_MAX_DEG or abs(f["hp_lon"]) > LON_MAX_DEG):
        return f"hp=({f['hp_lat']:.3f},{f['hp_lon']:.3f})"
    return None


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("capture", help="capture_verify.py 落盘的 .bin 文件")
    ap.add_argument("--baud", type=int, default=115200,
                    help="波特率（仅用于估算时长；帧率判读以 tow 步进为准）")
    ap.add_argument("--top", type=int, default=15, help="每类异常最多列 N 条")
    args = ap.parse_args()

    with open(args.capture, "rb") as fh:
        data = fh.read()
    frames_off, fail_both = scan(data)
    fr = [decode(data, o, l) for o, l in frames_off]
    n = len(data)
    print(f"文件: {args.capture}")
    print(f"字节 {n}  估时 {n / (args.baud / 10.0):.1f}s@{args.baud}（自参考，仅粗估）  "
          f"帧 {len(fr)} (88B={sum(1 for f in fr if f['len'] == L88)}, "
          f"63B={sum(1 for f in fr if f['len'] == L63)})  双失败重同步 {fail_both} 次")
    if not fr:
        print("无有效帧：波特率错（符号率不匹配）或链路无数据。")
        return 1

    # tow 推算真实帧率（设备自身时钟，比字节数÷波特率可信）
    if len(fr) > 1:
        tow_span_ms = (fr[-1]["tow_ms"] - fr[0]["tow_ms"]) * 0.25
        if tow_span_ms > 0:
            print(f"tow 口径帧率: {len(fr) / (tow_span_ms / 1000.0):.2f} Hz "
                  f"(tow 跨度 {tow_span_ms / 1000.0:.1f}s)")

    print("\n== 字段分布 ==")
    field_stats("roll", [f["roll"] for f in fr], "deg")
    field_stats("pitch", [f["pitch"] for f in fr], "deg")
    field_stats("yaw", [f["yaw"] for f in fr], "deg")
    field_stats("gz", [f["gz"] for f in fr], "deg/s")
    field_stats("lat", [f["lat"] for f in fr], "deg")
    field_stats("lon", [f["lon"] for f in fr], "deg")
    field_stats("alt", [f["alt"] for f in fr], "m")
    field_stats("vel_n", [f["vn"] for f in fr], "m/s")
    field_stats("vel_e", [f["ve"] for f in fr], "m/s")
    field_stats("vel_d", [f["vd"] for f in fr], "m/s")
    if any(f["len"] == L88 for f in fr):
        field_stats("hp_lat", [f["hp_lat"] for f in fr if f["len"] == L88], "deg")
        field_stats("hp_lon", [f["hp_lon"] for f in fr if f["len"] == L88], "deg")

    print("\n== GPS 时间/状态 ==")
    weeks = sorted(set(f["week"] for f in fr))
    print(f"  gps_week 取值: {weeks[:5]}{'...' if len(weeks) > 5 else ''}"
          f"{'  ⚠ 域外!' if any(not (WEEK_MIN <= w <= WEEK_MAX) for w in weeks) else ''}")
    back = fwd_big = 0
    tow_jumps = []
    for k in range(1, len(fr)):
        dt = (fr[k]["tow_ms"] - fr[k - 1]["tow_ms"]) & 0xFFFFFFFF
        if dt > 0x80000000:
            dt -= 1 << 32
        if dt < 0:
            back += 1
            tow_jumps.append((k, dt))
        elif dt * 0.25 > STREAM_GAP_S * 1000:
            fwd_big += 1
            tow_jumps.append((k, dt))
    print(f"  tow 负跳: {back}  正大跳(>{STREAM_GAP_S:.0f}s): {fwd_big}")
    for k, dt in tow_jumps[:args.top]:
        print(f"    tow跳变 @{k} (off={fr[k]['off']}): {dt * 0.25:+.1f}ms "
              f"week={fr[k]['week']} status=0x{fr[k]['status']:02X} len={fr[k]['len']}")
    st = [f["status"] for f in fr]
    flips = [(k, st[k - 1], st[k]) for k in range(1, len(fr)) if st[k] != st[k - 1]]
    print(f"  ins_status 取值: {sorted(set(hex(v) for v in st))[:8]}  翻转 {len(flips)} 次")
    for k, a, b in flips[:args.top]:
        print(f"    翻转 @{k}: 0x{a:02X}->0x{b:02X} yaw={fr[k]['yaw']:.2f}")
    t32 = [f for f in fr if f["poll_type"] == 32]
    if t32:
        drops = sum(1 for k in range(1, len(fr))
                    if fr[k]["poll_type"] == 32 and fr[k - 1]["poll_type"] == 32
                    and fr[k]["p2"] < fr[k - 1]["p2"] - 3)
        print(f"  type32 星数范围 {min(f['p2'] for f in t32)}~{max(f['p2'] for f in t32)}"
              f"  diff_pos 取值 {sorted(set(f['p1'] for f in t32))}  骤降(>3) {drops} 次")

    print("\n== 连续帧跳变（L2 同口径）==")
    events = {"pos": [], "yaw": [], "vel": [], "alt": []}
    for k in range(1, len(fr)):
        a, b = fr[k - 1], fr[k]
        dt_raw = (b["tow_ms"] - a["tow_ms"]) & 0xFFFFFFFF
        if dt_raw > 0x80000000:
            dt_raw -= 1 << 32
        dt = dt_raw * 0.00025
        if dt <= 0 or dt > STREAM_GAP_S:
            continue  # 时间异常帧上面已报 / 流断开豁免与驱动一致
        if a["len"] != b["len"] or a["len"] != L88:
            pass  # 63B 混入帧仍做值检查，但 hp 只在双 88B 时比
        if dist_m(a, b) > POS_JUMP_MAX_M:
            events["pos"].append((k, dist_m(a, b)))
        dyaw = (b["yaw"] - a["yaw"] + 540.0) % 360.0 - 180.0
        if abs(dyaw) > YAW_JUMP_MAX_DEG:
            events["yaw"].append((k, dyaw))
        if max(abs(b["vn"] - a["vn"]), abs(b["ve"] - a["ve"]),
               abs(b["vd"] - a["vd"])) > VEL_JUMP_MAX_MPS:
            events["vel"].append((k, b["vd"] - a["vd"]))
        if abs(b["alt"] - a["alt"]) > ALT_JUMP_MAX_M:
            events["alt"].append((k, b["alt"] - a["alt"]))
    for name, ev in events.items():
        unit = "deg" if name == "yaw" else ("m/s" if name == "vel" else "m")
        print(f"  {name} 跳变(>{[POS_JUMP_MAX_M, YAW_JUMP_MAX_DEG, VEL_JUMP_MAX_MPS, ALT_JUMP_MAX_M][['pos','yaw','vel','alt'].index(name)]}{unit}): {len(ev)} 次")
        for k, v in ev[:args.top]:
            print(f"    @{k} (off={fr[k]['off']}) Δ={v:+.2f}{unit} week={fr[k]['week']} "
                  f"status=0x{fr[k]['status']:02X} len={fr[k]['len']}")

    print("\n== 驱动 L1 门口径复核（应与节点链路统计 implausible 一致）==")
    bad = [(k, r) for k, f in enumerate(fr) if (r := l1_reject_reason(f))]
    for k, r in bad[:args.top]:
        print(f"  ⚠ @{k} (off={fr[k]['off']}) {r} —— 前帧对照: yaw={fr[k-1]['yaw']:.2f} "
              f"alt={fr[k-1]['alt']:.1f} week={fr[k-1]['week']}")
    print(f"L1 口径异常帧: {len(bad)} / {len(fr)}"
          f"（退出码 {'0' if not bad else '2'}；hex 需逐帧比对时用 capture_verify.py --verbose）")

    m63 = [k for k, f in enumerate(fr) if f["len"] == L63]
    if m63:
        print(f"\n== 63B 混入帧 {len(m63)} 个（多为尾部受损的 88B 残头，数值连续即无害）==")
        for k in m63[:args.top]:
            a, b = fr[k - 1], fr[k]
            print(f"  @{k} off={b['off']}: yaw {a['yaw']:.2f}->{b['yaw']:.2f} "
                  f"lat {a['lat']:.7f}->{b['lat']:.7f} status 0x{a['status']:02X}->0x{b['status']:02X}")

    print("\n== yaw 轨迹采样（每 ~15s，总体形态判读）==")
    tow_rate = None
    if len(fr) > 1 and (fr[-1]["tow_ms"] - fr[0]["tow_ms"]) > 0:
        tow_rate = len(fr) / (((fr[-1]["tow_ms"] - fr[0]["tow_ms"]) * 0.25) / 1000.0)
    step = max(1, int(15.0 * (tow_rate or 100.0)))
    for k in range(0, len(fr), step):
        f = fr[k]
        print(f"  @{k:6d} tow={f['tow_ms'] * 0.25:10.1f}ms yaw={f['yaw']:8.3f} "
              f"lat={f['lat']:.7f} lon={f['lon']:.7f} vn={f['vn']:6.2f} ve={f['ve']:6.2f} "
              f"st=0x{f['status']:02X}")
    return 2 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
