#!/usr/bin/env python3
"""INS570D BDDB0B 串口抓包校验。

两种用法：
  实时抓取（需要 pyserial）：
      python3 tools/capture_verify.py --port /dev/ttysWK1 --baud 115200 --seconds 300
  离线分析已有 bin：
      python3 tools/capture_verify.py --offline capture.bin --baud 115200

做的事：
  1. 原始字节原样落盘 <out>.bin（默认 ins570d_capture_时间戳.bin），并写
     sidecar <out>.meta.json（端口/波特率/实测时长/字节数）——离线分析免反推
  2. 搜索帧头 BD DB 0B，按与驱动一致的算法（先 88 后 63、双失败跳 1 字节
     重同步、文件尾部按 63 兜底）扫描整帧
  3. 分别统计 63/88 的 XOR 通过率、帧率、带宽占用百分比
  4. --verbose 逐帧打印 offset/长度/整帧 hex
  5. 数值级异常值分析（字段分布/跳变/毒帧门口径）用 tools/analyze_values.py

明天上车：两个波特率各抓 5 分钟，看哪个波特率的 XOR 通过率 ~100%、
帧率 ~150Hz、带宽占用 <100% 且无大量双失败（误码）。

退出码：0 = 找到至少一帧；1 = 一帧都没找到/参数错误。
"""

import argparse
import json
import os
import sys
import time

SYNC = b"\xbd\xdb\x0b"
L63, L88 = 63, 88


def xor_at(data, off, length):
    """整帧 XOR 校验：data[off..off+length-2] 的异或 == data[off+length-1]。"""
    x = 0
    for i in range(off, off + length - 1):
        x ^= data[i]
    return x == data[off + length - 1]


def scan(data, verbose=False):
    """按驱动同款算法扫描。返回统计 dict 与帧列表 [(offset, length), ...]。"""
    n = len(data)
    frames = []
    cand63 = cand88 = 0  # 63/88 校验实际被执行的候选数
    ok63 = ok88 = 0  # 通过数
    fail_both = 0  # 双失败（误码或假帧头）
    i = 0
    while True:
        off = data.find(SYNC, i)
        if off < 0:
            break
        avail = n - off
        x88 = x63 = False
        if avail >= L88:
            cand88 += 1
            cand63 += 1
            x88 = xor_at(data, off, L88)
            x63 = xor_at(data, off, L63)
        elif avail >= L63:
            # 文件尾部：88 字节凑不满，按 63 兜底（与驱动 flush() 一致）
            cand63 += 1
            x63 = xor_at(data, off, L63)
        else:
            break  # 连 63 都凑不满，结束

        if x88:
            ok88 += 1
            frames.append((off, L88))
            i = off + L88
            if verbose:
                print(
                    f"[frame #{len(frames)}] off={off} len=88 hex={data[off:off+L88].hex()}"
                )
        elif x63:
            ok63 += 1
            frames.append((off, L63))
            i = off + L63
            if verbose:
                print(
                    f"[frame #{len(frames)}] off={off} len=63 hex={data[off:off+L63].hex()}"
                )
        else:
            if avail >= L88:
                fail_both += 1
            i = off + 1  # 跳 1 字节重同步（与驱动一致）
    return {
        "frames": frames,
        "cand63": cand63,
        "ok63": ok63,
        "cand88": cand88,
        "ok88": ok88,
        "fail_both": fail_both,
    }


def peek_first_frame(data, frames):
    """解码第一帧的关键字段， sanity check 数值量级。"""
    if not frames:
        return ""
    off, length = frames[0]

    def i16(o):
        raw = data[off + o] | (data[off + o + 1] << 8)
        return raw - 65536 if raw >= 32768 else raw

    def i32(o):
        raw = (
            data[off + o]
            | (data[off + o + 1] << 8)
            | (data[off + o + 2] << 16)
            | (data[off + o + 3] << 24)
        )
        return raw - (1 << 32) if raw >= (1 << 31) else raw

    roll = i16(3) * 360.0 / 32768.0
    pitch = i16(5) * 360.0 / 32768.0
    yaw = i16(7) * 360.0 / 32768.0
    lat = i32(21) * 1e-7
    lon = i32(25) * 1e-7
    alt = i32(29) * 1e-3
    return (
        f"首帧预览: roll={roll:.3f}° pitch={pitch:.3f}° yaw={yaw:.3f}° "
        f"lat={lat:.7f} lon={lon:.7f} alt={alt:.3f}m status=0x{data[off+39]:02X} "
        f"poll_type={data[off+56]}"
    )


def analyze(data, baud, duration=None, verbose=False):
    st = scan(data, verbose=verbose)
    n = len(data)
    byte_rate = baud / 10.0  # 8N1 => 10 bit/byte
    if duration is None:
        duration = n / byte_rate if byte_rate > 0 else 0.0
        dur_src = "按字节速率估算"
    else:
        dur_src = "实测墙钟"
    frames = st["frames"]
    n63, n88 = st["ok63"], st["ok88"]
    nfr = len(frames)

    print("=" * 64)
    print(f"总字节: {n} ({n/1024.0:.1f} KiB)  时长: {duration:.2f}s ({dur_src})")
    if n == 0:
        print("空文件：串口没有任何数据。检查波特率/接线/设备名。")
        return 1

    p63 = 100.0 * st["ok63"] / st["cand63"] if st["cand63"] else 0.0
    p88 = 100.0 * st["ok88"] / st["cand88"] if st["cand88"] else 0.0
    print(f"帧头候选: 63 档 {st['cand63']} 次 / 88 档 {st['cand88']} 次")
    print(f"  63B 帧: {n63:6d} 个  XOR 通过率 {p63:6.2f}%")
    print(f"  88B 帧: {n88:6d} 个  XOR 通过率 {p88:6.2f}%")
    print(f"  两档均失败（误码/假帧头）: {st['fail_both']} 次")
    if duration > 0:
        print(
            f"帧率: 63B {n63/duration:7.2f} Hz | 88B {n88/duration:7.2f} Hz | "
            f"合计 {nfr/duration:7.2f} Hz"
        )
    util = 100.0 * n / (byte_rate * duration) if duration > 0 and byte_rate > 0 else 0.0
    print(f"带宽占用: {util:.2f}%（{baud} 波特，8N1，10 bit/byte）")
    frame_bytes = n63 * L63 + n88 * L88
    print(
        f"帧字节占比: {100.0*frame_bytes/n:.2f}%（帧内 {frame_bytes}B / 总 {n}B，"
        f"其余为重同步丢弃字节）"
    )
    print(peek_first_frame(data, frames))
    print("=" * 64)

    if nfr == 0:
        print("未找到任何有效帧：帧头/XOR 全不匹配。可能波特率错误（符号率不匹配）。")
        return 1
    return 0


def live_capture(port, baud, seconds, out_path):
    try:
        import serial  # 仅实时模式需要 pyserial
    except ImportError:
        print(
            "实时抓取需要 pyserial：pip install pyserial（或用系统源安装 python3-serial）"
        )
        return None
    ser = serial.Serial(
        port=port, baudrate=baud, bytesize=8, parity="N", stopbits=1, timeout=0.1
    )
    print(f"capturing {port} @ {baud} for {seconds}s -> {out_path}")
    buf = bytearray()
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        chunk = ser.read(4096)
        if chunk:
            buf.extend(chunk)
    duration = time.monotonic() - t0
    ser.close()
    with open(out_path, "wb") as f:
        f.write(bytes(buf))
    print(f"captured {len(buf)} bytes in {duration:.2f}s")
    return bytes(buf), duration


def write_sidecar_meta(out_path, info):
    """抓包元数据落盘 <out>.meta.json：离线分析免反推波特率/时长/抓包时刻。"""
    meta_path = os.path.splitext(out_path)[0] + ".meta.json"
    with open(meta_path, "w", encoding="utf-8") as f:
        json.dump(info, f, ensure_ascii=False, indent=2)
    print(f"元数据已落盘: {meta_path}")


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--port", default="/dev/ttysWK1", help="串口设备（实时模式）")
    ap.add_argument(
        "--baud",
        type=int,
        default=115200,
        help="波特率（默认 115200；明天 115200/230400 各抓一次）",
    )
    ap.add_argument("--seconds", type=float, default=10.0, help="抓取秒数（默认 10）")
    ap.add_argument(
        "--out", default=None, help="落盘 bin 路径（默认 ins570d_capture_<时间戳>.bin）"
    )
    ap.add_argument("--offline", default=None, help="离线分析已有 bin 文件")
    ap.add_argument(
        "--verbose", action="store_true", help="逐帧打印 offset/长度/整帧 hex"
    )
    args = ap.parse_args()

    if args.offline:
        with open(args.offline, "rb") as f:
            data = f.read()
        return analyze(data, args.baud, duration=None, verbose=args.verbose)

    out = args.out or time.strftime("ins570d_capture_%Y%m%d_%H%M%S.bin")
    started_unix = int(time.time())
    res = live_capture(args.port, args.baud, args.seconds, out)
    if res is None:
        return 1
    data, duration = res
    write_sidecar_meta(
        out,
        {
            "port": args.port,
            "baud": args.baud,
            "requested_seconds": args.seconds,
            "wall_duration_s": round(duration, 3),
            "started_unix": started_unix,
            "bytes": len(data),
        },
    )
    rc = analyze(data, args.baud, duration=duration, verbose=args.verbose)
    if rc == 0:
        print(f"原始字节已落盘: {os.path.abspath(out)}")
    return rc


if __name__ == "__main__":
    sys.exit(main())
