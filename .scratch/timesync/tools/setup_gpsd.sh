#!/bin/bash
# setup_gpsd.sh — 票 07 第一步：装 gpsd 并指向实测串口（只读验证，不动 chrony/主机钟）
# 用法：sudo bash .scratch/timesync/tools/setup_gpsd.sh
# 依据：2026-11-05 车机实测定案 —— GPRMC=/dev/ttyTHS4@9600，PPS=/dev/pps1（nvpps+GPIO）
set -euo pipefail
export DEBIAN_FRONTEND=noninteractive

if [ "$EUID" -ne 0 ]; then echo "请用 sudo 运行"; exit 1; fi

echo "== 1/4 安装 gpsd + gpsd-clients（apt 官方源）=="
apt-get update -qq
apt-get install -y gpsd gpsd-clients

echo "== 2/4 写 /etc/default/gpsd（原文件先备份）=="
if [ -f /etc/default/gpsd ]; then
    cp /etc/default/gpsd "/etc/default/gpsd.bak.$(date +%Y%m%d%H%M%S)"
    echo "   已备份原配置"
fi
cat > /etc/default/gpsd <<'EOF'
# 票 07：GPRMC 来源 = /dev/ttyTHS4@9600（2026-11-05 实测定案）
# PPS 由内核 /dev/pps1（nvpps+GPIO c2f0000#4）提供，gpsd 自动发现
DEVICES="/dev/ttyTHS4"
GPSD_OPTIONS="-n"
GPSD_SOCKET="/var/run/gpsd.sock"
USBAUTO="false"
EOF

echo "== 3/4 启动 gpsd =="
systemctl enable gpsd.socket gpsd.service >/dev/null 2>&1
systemctl restart gpsd.socket gpsd.service
sleep 3
systemctl --no-pager --lines=3 status gpsd.service || true

echo "== 4/4 验证：gpspipe 抓 5 条 JSON（室内预期 status=1/2 无定位，日期或为 2020-01-01，属正常）=="
timeout 15 gpspipe -w -n 5 2>/dev/null | grep -E '"class":"(TPV|PPS)"' || echo "!! 未取到 TPV/PPS 输出——检查 systemctl status gpsd 与 ttyTHS4 占用"

echo "== 完成。chrony/主机钟未动；验证通过后再做 chrony 单源切换（票 07 下一步）=="
