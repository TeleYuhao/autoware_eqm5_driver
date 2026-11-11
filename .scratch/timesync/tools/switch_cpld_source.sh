#!/bin/bash
# switch_cpld_source.sh — 票 09：CPLD 时源切换为外部惯导（INS570D）+ 联动重启 gpsd/chrony
# 用法：sudo bash .scratch/timesync/tools/switch_cpld_source.sh
#
# ⚠️ 前提（两条都满足才跑）：
#   1. INS570D PPS(TTL) 已接 J2、GPRMC(RS232) 已接 D1（物理接线，安全员在位）
#   2. 建议先拿到 TZTEK 对 cpld-test 参数语义的确认（问卷 A2）——本脚本用的是
#      公开博客实证序列，参数语义（-t 3 -l 232 -b 9600）未经官方文档确认，实验性
#
# 序列依据：公开博客（TZTEK 平台惯导授时标准步骤）：
#   tztek-jetson-tool-cpld-test -d /dev/ttyTHS1 -t 3 -l 232 -b 9600 → 重启 gpsd → 重启 chrony
# ⚠️ 2026-11-11 GAECX1 说明书精读冲突：外部 RS232 GPRMC 切换后默认 115200bps，
#    切 9600 需额外协议码下发（p56/p57）；INS570D 实测 115200——下方 -b 9600 与
#    说明书冲突，执行前必须先定波特率参数（票 09 2026-11-11 机核节）
# 回滚：重跑本脚本（幂等）；彻底回退时源用内置 GPS（问 TZTEK 对应参数，问卷 A2 一并索取）
set -euo pipefail

if [ "$EUID" -ne 0 ]; then echo "请用 sudo 运行"; exit 1; fi

echo "== 0/3 安全前置：确认接线（人工确认后按 y）=="
echo "   INS570D PPS(TTL)→J2、GPRMC(RS232)→D1 是否已接好且安全员在位？[y/N]"
read -r ANS
[ "$ANS" = "y" ] || { echo "已取消。"; exit 1; }

echo "== 1/3 cpld-test 切换外部惯导授时源（ttyTHS1 配置口@115200）=="
command -v tztek-jetson-tool-cpld-test >/dev/null || { echo "!! 未找到 cpld-test 工具"; exit 1; }
tztek-jetson-tool-cpld-test -d /dev/ttyTHS1 -t 3 -l 232 -b 9600
echo "   下发完成（参数语义待问卷 A2 确认）"

echo "== 2/3 重启 gpsd / chrony（公开博客标准序列）=="
systemctl restart gpsd.service
systemctl restart chrony
sleep 3

echo "== 3/3 验证 =="
echo "-- GPRMC 帧（期望：状态 A、日期为当天——INS570D 是车标 GNSS，室内也有卫星钟）--"
# 注：gpsd 排他占用 ttyTHS4，直读会 EBUSY——从 gpspipe raw 通道取帧（票 07 坑③）
timeout 3 gpspipe -R -n 10 2>/dev/null | grep -m1 '^\$GPRMC' || echo "!! 无 GPRMC"
echo "-- pps 设备秒沿 --"
for d in /sys/class/pps/pps*; do
    [ "$(cat "$d/name" 2>/dev/null)" = "pps.-1" ] && { S1=$(cat "$d/assert"); sleep 2.2; S2=$(cat "$d/assert"); echo "   assert: ${S1##*#} → ${S2##*#}"; }
done
echo "-- chrony 源 --"
chronyc -n sources | grep -E "GPSD|PPS" || echo "!! 无 GPSD/PPS 源"
echo "== 完成。完整体检：sudo bash .scratch/timesync/tools/check_timesync.sh =="
