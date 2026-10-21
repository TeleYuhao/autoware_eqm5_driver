#!/usr/bin/env python3
"""INS570D 两档抓包结果汇总 + 根因判定（解析 run_diag.sh 落盘的 capture.log）。

用法：python3 summarize.py <run_diag 结果目录>   # tools/ins570d_diag/results/<时间戳>

判定逻辑（优先级从上到下，全部落在 改设备配置 / 改启动参数 / 换串口 三选一）：
  ③ 波特率不匹配：一档/两档完全无帧
  ⑤ 设备混发 NMEA：raw 流含大量 "$G"
  ④ 串口桥接丢字节：正确波特率下 XOR 通过率 <98% 或双失败多，且 dmesg 有 overrun
  ① 设备输出频率=100Hz：正确波特率下帧率稳定在 95~105、XOR ~100%
  ② 88B@115200 线路饱和：115200 帧率 110~132 且 88B 占主导，230400 达 ~150
最后打印最终配置建议 + 可直接粘进 REPORT.md 的 markdown 块。
"""

import re
import sys
from pathlib import Path

LOG_PATTERNS = {
    "duration": r"时长:\s*([\d.]+)s",
    "n63": r"63B 帧:\s*(\d+) 个\s+XOR 通过率\s*([\d.]+)%",
    "n88": r"88B 帧:\s*(\d+) 个\s+XOR 通过率\s*([\d.]+)%",
    "fail_both": r"两档均失败[^:]*:\s*(\d+) 次",
    "fps": r"合计\s*([\d.]+)\s*Hz",
    "util": r"带宽占用:\s*([\d.]+)%",
}


def parse_baud_dir(d: Path):
    log = d / "capture.log"
    if not log.exists():
        return None
    text = log.read_text(errors="ignore")
    r = {}
    m = re.search(LOG_PATTERNS["duration"], text)
    r["duration"] = float(m.group(1)) if m else 0.0
    m = re.search(LOG_PATTERNS["n63"], text)
    r["n63"], r["xor63"] = (int(m.group(1)), float(m.group(2))) if m else (0, 0.0)
    m = re.search(LOG_PATTERNS["n88"], text)
    r["n88"], r["xor88"] = (int(m.group(1)), float(m.group(2))) if m else (0, 0.0)
    m = re.search(LOG_PATTERNS["fail_both"], text)
    r["fail_both"] = int(m.group(1)) if m else 0
    m = re.search(LOG_PATTERNS["fps"], text)
    r["fps"] = float(m.group(1)) if m else 0.0
    m = re.search(LOG_PATTERNS["util"], text)
    r["util"] = float(m.group(1)) if m else 0.0
    nmea_f = d / "capture.bin.nmea_count"
    r["nmea"] = int(nmea_f.read_text()) if nmea_f.exists() else -1
    r["frames"] = r["n63"] + r["n88"]
    ok, cand = r["n63"] + r["n88"], r["n63"] + r["n88"] + r["fail_both"]
    r["xor_total_pct"] = 100.0 * ok / cand if cand else 0.0
    return r


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    root = Path(sys.argv[1])
    rows = {}
    for baud in ("115200", "230400"):
        d = root / baud
        if d.is_dir():
            r = parse_baud_dir(d)
            if r:
                rows[baud] = r

    if not rows:
        print(f"目录里没有可解析的 capture.log: {root}")
        return 1

    # ---- 对照表 ----
    def fmt(v):
        return f"{v:.1f}" if isinstance(v, float) else v

    print("=" * 78)
    print(f"{'':14}{'115200':>16}{'230400':>16}")
    for key, label in [
        ("frames", "有效帧总数"),
        ("n63", "  63B 帧"),
        ("n88", "  88B 帧"),
        ("fps", "帧率 Hz"),
        ("xor_total_pct", "XOR 通过率 %"),
        ("fail_both", "双失败次数"),
        ("util", "带宽占用 %"),
        ("nmea", "$G(NMEA) 计数"),
    ]:
        v1 = fmt(rows.get("115200", {}).get(key, "-"))
        v2 = fmt(rows.get("230400", {}).get(key, "-"))
        print(f"{label:14}{v1!s:>16}{v2!s:>16}")
    print("=" * 78)

    # ---- 判定 ----
    verdict, action = "", ""
    have = {b for b, r in rows.items() if r["frames"] > 0}

    if not have:
        verdict = "③ 波特率两端不匹配（或接线/设备未输出）：两档均一帧未找到"
        action = "改启动参数前先扩大扫描：BAUDS='9600 57600 460800 921600' 重跑；仍无帧则查接线/设备供电"
    elif len(have) == 1:
        good = have.pop()
        verdict = f"③ 波特率两端不匹配：仅 {good} 有有效帧"
        action = (
            f"改启动参数：ros2 launch eqm5_ins570d ins570d.launch.py baudrate:={good}"
        )
    else:
        best = max(have, key=lambda b: rows[b]["fps"])
        r = rows[best]
        if r["nmea"] > 100:
            verdict = "⑤ 设备混发 NMEA：raw 流中大量 $G 语句，破坏帧同步并占带宽"
            action = "改设备配置：用导远上位机关闭 NMEA 输出后复测"
        elif r["xor_total_pct"] < 98.0 or r["fail_both"] > max(10, r["frames"] * 0.02):
            dm = root / "dmesg_after.txt"
            dm_txt = dm.read_text(errors="ignore") if dm.exists() else ""
            overrun = "overrun" in dm_txt.lower()
            verdict = (
                f"④ 串口桥接丢字节：正确波特率 {best} 下 XOR {r['xor_total_pct']:.1f}%、"
                f"双失败 {r['fail_both']}（dmesg overrun={'有' if overrun else '未见'}）"
            )
            action = "换串口：改接 ttyTHS 硬串口（或降低波特率）后复测"
        elif 95.0 <= r["fps"] <= 105.0:
            verdict = (
                f"① 设备输出频率被配置为 100Hz：{best} 下帧率 {r['fps']:.1f} 稳定、"
                f"XOR {r['xor_total_pct']:.1f}%，链路无损"
            )
            action = (
                "功能可用、文档需改（README ~150Hz 改为实测值）；如必须 150Hz，"
                "改设备配置（导远上位机/协议指令改输出频率）"
            )
        elif (
            best == "230400"
            and rows["115200"]["fps"] <= 132
            and rows["115200"]["n88"] > rows["115200"]["n63"]
        ):
            verdict = (
                f"② 88B@115200 线路饱和：115200 帧率 {rows['115200']['fps']:.1f}"
                f"（88B 主导，理论上限 ~130），230400 达 {r['fps']:.1f}"
            )
            action = f"改启动参数：ros2 launch eqm5_ins570d ins570d.launch.py baudrate:=230400"
        else:
            verdict = f"边界情况：{best} 帧率 {r['fps']:.1f}，按波特率择优"
            action = (
                f"改启动参数：ros2 launch eqm5_ins570d ins570d.launch.py baudrate:={best}"
                "；若帧率仍 <95Hz 且 XOR 正常，按①处理（设备限频）"
            )

    print(f"根因结论：{verdict}")
    print(f"最终动作：{action}")
    print()
    print("----- 以下 markdown 可直接粘贴到 REPORT.md 对应小节 -----")
    print("```markdown")
    print("| 指标 | 115200 | 230400 |")
    print("|---|---|---|")
    for key, label in [
        ("frames", "有效帧"),
        ("n63", "63B"),
        ("n88", "88B"),
        ("fps", "帧率Hz"),
        ("xor_total_pct", "XOR%"),
        ("util", "带宽%"),
    ]:
        v1 = rows.get("115200", {}).get(key, "-")
        v2 = rows.get("230400", {}).get(key, "-")
        print(f"| {label} | {v1} | {v2} |")
    print(f"\n**根因**：{verdict}")
    print(f"\n**最终配置**：{action}")
    print("```")
    print("复测（最终配置下执行，填入 REPORT.md）：")
    print("  ros2 topic hz /sensing/imu/imu_data     # 记录均值与 min/max 抖动")
    return 0


if __name__ == "__main__":
    sys.exit(main())
