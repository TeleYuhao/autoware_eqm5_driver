#!/usr/bin/env bash
# =============================================================================
# 授时完成门（票 01）：一键启动脚本在"INS 先启、其余传感器后启"之间调用本门，
# 等待 INS 步进授时完成再放行，让跟随主机钟的传感器不跨越时钟步进。
#
# 三条放行路径（+ 一条跳过）：
#   stepped   日志出现步进记录 host clock stepped ...（时钟刚被拨到 GPS）
#   converged 连续两帧链路统计满足：fps>1 且 gps_stamp_fallback 不再增长
#             且 |gps_host_offset| ≤ 阈值（主机钟已与 GPS 对齐/接近对齐）。
#             要求"连续两帧 + fallback 不增"是为了挡住 GPS 未定位时
#             gps_host_offset 恒为初始 0.0ms 的假收敛。
#   timeout   超时告警放行（车间离线 / INS 未定位 / 授时关闭时不阻塞出车）
#   skip      --skip 跳过开关（TIMESYNC_GATE=skip 时由启动脚本传入），不等待
#
# 用法: timesync_gate.sh <ins.log> [timeout_s=60] [threshold_ms=200] [--skip]
# 退出码: 0 = 放行（所有路径均放行）；1 = 用法错误
# 机器可判行（测试与日志断言用）: [TIMESYNC_GATE] PASS reason=stepped|converged|timeout|skip
#
# 监看的日志行（ins570d_node 每 5s 一行的链路统计与步进 WARN）:
#   [INFO] ... link: 148.7 fps (...) gps_stamp_fallback=0 gps_host_offset=+8.3ms sync_steps=1
#   [WARN] ... host clock stepped by +2.345 s to GPS time (sync_steps=1)
#
# -----------------------------------------------------------------------------
# v2 chrony 判据（票 08，2026-11-05）：环境变量 TIMESYNC_GATE_SOURCE=chrony 时启用，
# 默认 ins 保持 v1 行为不变。chrony 模式不看 ins.log（第一参数仅占位），改看
# chronyc -n sources：GPSD 或 PPS 源带 *（state=synced）→ reason=chrony_locked 放行。
# 判据要求源名匹配 GPSD|PPS（与 chrony.conf 的 refid 对应）——公网 NTP 源即使带 *
# 也不会放行，防止 chrony 单源未部署/室内无 GNSS 时被公网 NTP 误判成授时完成。
# chrony 模式下 machine 可判行: [TIMESYNC_GATE] PASS reason=chrony_locked|timeout|skip
# =============================================================================
set -u

SOURCE="${TIMESYNC_GATE_SOURCE:-ins}"

if [ $# -lt 1 ]; then
    echo "用法: $0 <ins.log> [timeout_s=60] [threshold_ms=200] [--skip]   （TIMESYNC_GATE_SOURCE=chrony 启用 v2 判据）" >&2
    exit 1
fi
LOG="$1"
TIMEOUT_S="${2:-60}"
THRESHOLD_MS="${3:-200}"
SKIP="${4:-}"

pass() { echo "[TIMESYNC_GATE] PASS reason=$1"; }

if [ "$SKIP" = "--skip" ]; then
    pass skip
    exit 0
fi

if [ "$SOURCE" = "chrony" ]; then
    # 票 08 v2 判据：GPSD/PPS 任一 refclock 源 synced（state=*）且 leap 正常 → 授时链闭合
    # 行形态：refclock 为 `#* GPSD`（mode=#），NTP server 为 `^* 名字`——判据取
    # "首字符任意 + 第二字符 * + 源名限 GPSD|PPS"，公网 NTP（`^* cloudflare` 等）
    # 即使 synced 也不放行（refid 与 chrony.conf 对应，票 07）
    SECONDS=0
    while [ "$SECONDS" -lt "$TIMEOUT_S" ]; do
        if chronyc -n sources 2>/dev/null | grep -Eq '^.\* +(GPSD|PPS)' \
           && chronyc tracking 2>/dev/null | grep -q 'Leap status.*Normal'; then
            pass chrony_locked
            exit 0
        fi
        sleep 1
    done
    echo "[TIMESYNC_GATE] WARN 授时门超时(${TIMEOUT_S}s)chrony 未锁定 GPSD/PPS 源（室内无GNSS/gpsd未跑/chrony单源未部署?），告警放行" >&2
    pass timeout
    exit 0
fi

# 从一行链路统计里抽字段: <fps> <fallback> <offset_ms>
field() { # $1=行 $2=正则
    printf '%s\n' "$1" | sed -n "s/$2/\\1/p" | tail -n 1
}

SECONDS=0
while [ "$SECONDS" -lt "$TIMEOUT_S" ]; do
    # 路径 1: 出现过步进记录 → 时钟已被拨到 GPS，直接放行
    if grep -aq 'host clock stepped' "$LOG" 2>/dev/null; then
        pass stepped
        exit 0
    fi

    # 路径 2: 连续两帧链路统计 → 收敛判定
    two="$(grep -a 'gps_host_offset=' "$LOG" 2>/dev/null | tail -n 2)"
    if [ "$(printf '%s\n' "$two" | grep -c .)" -ge 2 ]; then
        l1="$(printf '%s\n' "$two" | sed -n '1p')"
        l2="$(printf '%s\n' "$two" | sed -n '2p')"
        fps2="$(field "$l2" '.*link: \([0-9.]*\) fps.*')"
        fb1="$(field "$l1" '.*gps_stamp_fallback=\([0-9]*\).*')"
        fb2="$(field "$l2" '.*gps_stamp_fallback=\([0-9]*\).*')"
        off2="$(field "$l2" '.*gps_host_offset=\([+-][0-9.]*\)ms.*')"
        if [ -n "$fps2" ] && [ -n "$fb1" ] && [ -n "$fb2" ] && [ -n "$off2" ] &&
           awk -v f="$fps2" -v a="$fb1" -v b="$fb2" -v o="$off2" -v t="$THRESHOLD_MS" \
               'BEGIN { exit !(f > 1 && a == b && (o < 0 ? -o : o) <= t) }'; then
            pass converged
            exit 0
        fi
    fi

    sleep 1
done

# 路径 3: 超时告警放行 —— 授时门只保障质量，不阻塞出车
echo "[TIMESYNC_GATE] WARN 授时门超时(${TIMEOUT_S}s)未确认收敛（INS 未定位/授时关闭/日志缺失?），告警放行" >&2
pass timeout
exit 0
