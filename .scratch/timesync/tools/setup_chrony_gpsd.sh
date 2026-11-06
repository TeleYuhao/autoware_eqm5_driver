#!/bin/bash
# setup_chrony_gpsd.sh — 票 07 第二步：chrony 单源切换（GPSD SHM + CPLD PPS，删公网 NTP）
# 用法：sudo bash .scratch/timesync/tools/setup_chrony_gpsd.sh
#
# 前提：setup_gpsd.sh 已跑过且 gpspipe 有 TPV 输出（gpsd 在跑）。
# 安全性：室内无 GNSS 时 GPSD/PPS 源锁不上，chrony 没有可用源 → 不动主机钟（保持现状），
#         仅 timedatectl 显示 synchronized:no，属预期。有真时间源（INS 接入或天线）后自动生效。
# 回滚：cp /etc/chrony/chrony.conf.bak.<时间戳> /etc/chrony/chrony.conf && systemctl restart chrony
#
# 依据：2026-11-05 实测定案 —— gpsd SHM0=NMEA 时间，/dev/ppsN(nvpps+GPIO c2f0000#4)=CPLD PPS
set -euo pipefail

if [ "$EUID" -ne 0 ]; then echo "请用 sudo 运行"; exit 1; fi

echo "== 0/4 前提检查：gpsd 在跑 =="
systemctl is-active --quiet gpsd.service || { echo "!! gpsd.service 未运行——先跑 setup_gpsd.sh"; exit 1; }
command -v chronyc >/dev/null || { echo "!! 未安装 chrony（apt install chrony）"; exit 1; }

echo "== 1/4 动态定位 CPLD PPS 设备（nvpps，sysfs name = pps.-1）=="
PPS_DEV=""
for d in /sys/class/pps/pps*; do
    name=$(cat "$d/name" 2>/dev/null || true)
    if [ "$name" = "pps.-1" ]; then
        PPS_DEV="/dev/$(basename "$d")"
        break
    fi
done
[ -n "$PPS_DEV" ] || { echo "!! 未找到 nvpps PPS 设备（name=pps.-1）——检查 lsmod | grep nvpps"; exit 1; }
echo "   CPLD PPS = $PPS_DEV"

echo "== 2/4 备份并重写 /etc/chrony/chrony.conf =="
BAK="/etc/chrony/chrony.conf.bak.$(date +%Y%m%d%H%M%S)"
cp /etc/chrony/chrony.conf "$BAK"
echo "   原配置已备份到 $BAK（回滚：cp $BAK /etc/chrony/chrony.conf && systemctl restart chrony）"

cat > /etc/chrony/chrony.conf <<EOF
# v2 单源授时（票 07，2026-11-05）：gpsd SHM0（NMEA 时间，选秒边）+ CPLD PPS（${PPS_DEV}，锁沿）
# 公网 NTP 已按 D2 反转决策删除；回滚见本机备份文件。
driftfile /var/lib/chrony/chrony.drift
rtcsync
# 前 3 次更新偏差 >100ms 允许步进（对应 v1 软件步进的快速校钟语义）
makestep 0.1 3
logdir /var/log/chrony
maxupdateskew 100.0

refclock SHM 0 offset 0.5 delay 0.2 refid GPSD
refclock PPS ${PPS_DEV} lock GPSD refid PPS
EOF
echo "   新配置写入完成"

echo "== 3/4 重启 chrony =="
systemctl restart chrony
sleep 3
systemctl --no-pager --lines=3 status chrony | head -6 || true

echo "== 4/4 即时体检（室内预期：GPSD/PPS 源存在但无 * 锁定，System time 不变）=="
chronyc -n sources || true
echo "---"
chronyc tracking | grep -E "System time|Last offset|Leap status" || true
echo "== 部署完成。体检脚本：sudo bash .scratch/timesync/tools/check_timesync.sh =="
