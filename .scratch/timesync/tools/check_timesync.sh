#!/bin/bash
# check_timesync.sh — 授时链一键体检（票 07 验收工具，上车直接跑）
# 用法：sudo bash .scratch/timesync/tools/check_timesync.sh
#
# 判读：
#   [PASS]  GPSD/PPS 源带 * 且状态 A        → 授时链闭合，v2 生效
#   [WAIT]  链路通但无锁定（室内无 GNSS）   → 属预期，等天线/INS 接入
#   [FAIL]  gpsd 不跑 / 无 GPRMC / pps 不动 → 按分节提示排查
set -uo pipefail

PASS=0; WAIT=0; FAIL=0
ok()   { PASS=$((PASS+1)); echo "  [PASS] $1"; }
wait_(){ WAIT=$((WAIT+1)); echo "  [WAIT] $1"; }
bad()  { FAIL=$((FAIL+1)); echo "  [FAIL] $1"; }

echo "====== 授时链体检 $(date '+%F %T') ======"

echo "== 1. gpsd 服务 =="
if systemctl is-active --quiet gpsd.service; then
    ok "gpsd.service active"
else
    bad "gpsd.service 未运行（sudo systemctl restart gpsd）"
fi

echo "== 2. gpsd 数据流（TPV，8 条窗口）=="
# 注：gpspipe 前 3 条 JSON 是 VERSION/DEVICES/WATCH 握手，TPV 按 1Hz 到来，
# 窗口必须 ≥8 条才稳定覆盖（-n 4 曾误报 FAIL，票 07 Comments 2026-11-06 修复）
TPV=$(timeout 12 gpspipe -w -n 8 2>/dev/null | grep -c '"class":"TPV"' || true)
if [ "${TPV:-0}" -ge 2 ]; then
    ok "gpspipe 出 TPV ${TPV} 条（1Hz 数据流正常）"
else
    bad "gpspipe 无 TPV——查 /etc/default/gpsd 的 DEVICES 与波特率残留（参考票 07 Comments 坑①②）"
fi

echo "== 3. GPRMC 原始帧抽查（状态位/日期域）=="
# 注：gpsd 以排他模式打开 ttyTHS4，cat 直读会 EBUSY（曾误报 FAIL）；
# 改从 gpspipe -R（raw passthrough）拿原始帧，无需直读串口
FRAME=$(timeout 8 gpspipe -R -n 12 2>/dev/null | grep -m1 '^\$GPRMC' || true)
if [ -n "$FRAME" ]; then
    echo "  帧样本: $FRAME"
    STATUS=$(echo "$FRAME" | awk -F, '{print $3}')
    DATEF=$(echo "$FRAME" | awk -F, '{print $10}')
    if [ "$STATUS" = "A" ]; then
        ok "GPRMC 状态位 A（GNSS 已定位）"
    else
        wait_ "GPRMC 状态位 ${STATUS:-空}（室内无定位属预期；状态 A 需天线信号）"
    fi
    YY=$(echo "$DATEF" | cut -c5-6)
    if [ -n "$YY" ] && [ "$YY" -ge 24 ] 2>/dev/null; then
        ok "GPRMC 日期域合理（20$YY）"
    else
        wait_ "GPRMC 日期停在 20${YY:-XX}——室内 2020 坑，此帧时间不可用作授时（需状态 A + 合理日期才放行）"
    fi
else
    bad "ttyTHS4 读不到 GPRMC——查 gpsd 是否独占异常/波特率（sudo fuser /dev/ttyTHS4；参考票 07）"
fi

echo "== 4. CPLD PPS（nvpps）秒沿 =="
PPS_SYS=$(for d in /sys/class/pps/pps*; do
    [ "$(cat "$d/name" 2>/dev/null)" = "pps.-1" ] && echo "$d" && break
done)
if [ -n "$PPS_SYS" ]; then
    S1=$(cat "$PPS_SYS/assert"); sleep 2.2; S2=$(cat "$PPS_SYS/assert")
    N1=${S1##*#}; N2=${S2##*#}
    if [ $((N2-N1)) -ge 2 ]; then
        ok "PPS 秒沿走动（$N1 → $N2，2.2s 内 +$((N2-N1))）"
    else
        bad "PPS assert 计数不走（$N1 → $N2）——CPLD PPS 输出断，查 CPLD 模式"
    fi
else
    bad "未找到 nvpps PPS 设备（sysfs name=pps.-1）——查 lsmod | grep nvpps"
fi

echo "== 5. chrony 源锁定 =="
if systemctl is-active --quiet chrony; then
    SRC=$(chronyc -n sources 2>/dev/null | grep -E "GPSD|PPS" || true)
    # refclock 行首 mode 为 `#`（`#* ` 锁定 / `#? ` 未锁），NTP server 为 `^`——
    # 判定取"第二字符 * + 源名 GPSD|PPS"，与 timesync_gate.sh v2 判据同口径
    if echo "$SRC" | grep -qE "^.\* +(GPSD|PPS)"; then
        ok "chrony 源带 * 锁定：$(echo "$SRC" | grep '^\^' | head -2)"
    elif [ -n "$SRC" ]; then
        wait_ "GPSD/PPS 源已配置但未锁定（室内预期；有 GNSS 后自动锁）: $(echo "$SRC" | tr '\n' ' ')"
    else
        bad "chronyc sources 无 GPSD/PPS 源——setup_chrony_gpsd.sh 未跑或失败"
    fi
    TRACK=$(chronyc tracking 2>/dev/null | grep -E "System time|Leap status" | tr '\n' ' ')
    echo "  tracking: $TRACK"
else
    bad "chrony 服务未运行"
fi

echo "====== 结论 ======"
if [ $FAIL -gt 0 ]; then
    echo "  [FAIL] $FAIL 项异常（见上），按分节提示排查；人工判读表见票 07。"
elif [ $PASS -ge 5 ]; then
    echo "  [PASS] 授时链闭合（$PASS PASS / $WAIT WAIT）——v2 生效。"
else
    echo "  [WAIT] 链路正常但无 GNSS 锁定（$PASS PASS / $WAIT WAIT）——室内预期，上车有信号后重跑应转 PASS。"
fi
echo "（参数速查：gpsd=/etc/default/gpsd  chrony=/etc/chrony/chrony.conf  本脚本=票 07 验收①口径）"
