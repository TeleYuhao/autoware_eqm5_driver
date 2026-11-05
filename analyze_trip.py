#!/usr/bin/env python3
"""真车 tegrastats 终审分析器: 闭合票 10/02 的对照数据一键产出
用法: python3 analyze_trip.py <tegra_*.log> [对照基线 log(可选)]
输出: 负载窗口 CPU 12核/GPU/RAM/SWAP/温度统计 + 饱和度判定 + 三向对照表
"""
import re
import sys


def sec(hms: str) -> float:
    h, m, s = hms.split(":")
    return int(h) * 3600 + int(m) * 60 + int(s)


def parse(path: str):
    rows = []
    pat = re.compile(
        r"^(\d\d-\d\d-\d+) (\d\d:\d\d:\d\d).*?RAM (\d+)/(\d+)MB.*?SWAP (\d+)/(\d+)MB"
        r".*?CPU \[(.*?)\] GR3D_FREQ (\d+)%"
    )
    for line in open(path, errors="replace"):
        m = pat.match(line.strip())
        if not m:
            continue
        date, t, ram, ramtot, swap, swaptot, cpuarr, gr3d = m.groups()
        cores = [int(x.split("%")[0]) for x in cpuarr.split(",")]
        temp = re.search(r"tj@(\d+\.?\d*)C", line)
        rows.append(
            {
                "t": sec(t),
                "cores": cores,
                "cpu_avg": sum(cores) / len(cores),
                "cpu_max": max(cores),
                "gr3d": int(gr3d),
                "ram": int(ram),
                "swap": int(swap),
                "tj": float(temp.group(1)) if temp else None,
            }
        )
    return rows


def loaded_window(rows, frac=(0.25, 0.75)):
    """取中段窗口(避开启动/收尾): 按行数比例截取"""
    if not rows:
        return []
    a = int(len(rows) * frac[0])
    b = max(a + 1, int(len(rows) * frac[1]))
    return rows[a:b]


def summarize(rows, label):
    if not rows:
        print(f"{label}: 无数据")
        return None
    n = len(rows)
    cpu = sorted(r["cpu_avg"] for r in rows)
    gr3d = sorted(r["gr3d"] for r in rows)
    ram = max(r["ram"] for r in rows)
    swap = max(r["swap"] for r in rows)
    tj = max((r["tj"] for r in rows if r["tj"]), default=0)
    span_s = rows[-1]["t"] - rows[0]["t"]
    out = {
        "label": label,
        "n": n,
        "span_min": round(span_s / 60, 1),
        "cpu_avg": round(sum(cpu) / n, 1),
        "cpu_p95": round(cpu[int(n * 0.95) - 1], 1),
        "cpu_max": round(max(cpu), 1),
        "gr3d_avg": round(sum(gr3d) / n, 1),
        "gr3d_max": max(gr3d),
        "ram_peak_mb": ram,
        "swap_peak_mb": swap,
        "tj_max": tj,
    }
    print(
        f"{label}: 窗口{out['span_min']}min(n={n}) "
        f"CPU avg={out['cpu_avg']}% p95={out['cpu_p95']}% max={out['cpu_max']}% | "
        f"GPU avg={out['gr3d_avg']}% max={out['gr3d_max']}% | "
        f"RAM峰值={ram}MB SWAP峰值={swap}MB tj_max={tj}C"
    )
    return out


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    trip = parse(sys.argv[1])
    w = loaded_window(trip)
    s_trip = summarize(w, "真车负载窗口")
    base = None
    if len(sys.argv) > 2:
        base = summarize(loaded_window(parse(sys.argv[2])), "回放态对照(L1)")
    if s_trip:
        v = s_trip["cpu_avg"]
        verdict = (
            "✅ 有余量: CPU <60%, 可承载增量优化"
            if v < 60
            else ("⚠️ 紧张: 60-85%, 单项优化可逐项落地" if v < 85 else "❌ 饱和: >85%, 与回放态同病, 减总负载优先")
        )
        print(f"\n饱和度判定: {verdict} (CPU avg={v}%)")
        print("闭合项: 票10(DDS变体真车运行确认) 票02(voxel真车点数对照) 票06(INS授时复测)")
    if base and s_trip:
        print(
            f"\n三向对照: 真车{ s_trip['cpu_avg']}% | "
            f"回放态全栈95%(0.096x) | L1干净基线8% "
            f"—— 真车-回放差={round(s_trip['cpu_avg'] - 95, 1)}点(含bag player负载)"
        )


if __name__ == "__main__":
    main()
