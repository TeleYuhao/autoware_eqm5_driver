#!/bin/bash
# setup_ptp.sh — 票 11 台架包：装 linuxptp 并写 PTP grandmaster 配置（域控 eno1 作 GM）
# 用法：sudo bash .scratch/timesync/tools/setup_ptp.sh
#
# 链路设计（2026-11-06）：
#   GPS → chrony（已部署，票 07）→ 主机钟 CLOCK_REALTIME
#     → phc2sys（CLOCK_REALTIME → eno1 PHC）
#     → ptp4l（eno1 作 PTP grandmaster，L2 gPTP）→ 雷达从时钟
#
# 主/备 profile：先 gPTP（IEEE 802.1AS，L2/P2P，车载主流）——雷达侧 profile 待问卷 B2；
# gPTP 锁不上时换备用配置（普通 PTP，UDP/E2E）再试，切换方式见文件尾注释。
# 本脚本只装包+写配置，不自动起服务（台架实验手动控制，用 run_ptp_grandmaster.sh）。
set -euo pipefail
export DEBIAN_FRONTEND=noninteractive

if [ "$EUID" -ne 0 ]; then echo "请用 sudo 运行"; exit 1; fi

echo "== 1/3 前提检查 =="
IFACE="${PTP_IFACE:-eno1}"
command -v ethtool >/dev/null || apt-get install -y ethtool
ethtool -T "$IFACE" | grep -q "hardware-transmit" || { echo "!! $IFACE 无硬件时间戳能力"; exit 1; }
PHC=$(ethtool -T "$IFACE" | grep -oE "PTP Hardware Clock: [0-9]+" | awk '{print $4}')
[ -n "$PHC" ] && [ "$PHC" != "none" ] || { echo "!! $IFACE 无 PHC"; exit 1; }
echo "   $IFACE PHC = /dev/ptp$PHC"

echo "== 2/3 安装 linuxptp =="
apt-get update -qq
apt-get install -y linuxptp

echo "== 3/3 写配置（原文件备份）=="
CONF_DIR="/etc/linuxptp"
mkdir -p "$CONF_DIR"
for f in gPTP.cfg ptp-default.cfg; do
    [ -f "$CONF_DIR/$f" ] && cp "$CONF_DIR/$f" "$CONF_DIR/$f.bak.$(date +%Y%m%d%H%M%S)"
done

# 主配置：gPTP（IEEE 802.1AS，L2/P2P，硬件时间戳）
cat > "$CONF_DIR/gPTP.cfg" <<'EOF'
# 票 11 台架：域控 eno1 作 grandmaster，雷达作从时钟（profile 细节待问卷 B2，
# 先按 802.1AS gPTP 主流形态；锁不上换 ptp-default.cfg 再试）
[global]
network_transport	L2
delay_mechanism	P2P
time_stamping	hardware
domainNumber	0
logSyncInterval	-3
logAnnounceInterval	0
logMinDelayReqInterval	-3
tx_timestamp_timeout	10
neighborPropDelayThresh	10000
logging_level	6
use_syslog	0
verbose	1
[eno1]
EOF

# 备用配置：普通 PTP（UDP 传输 / E2E 延迟测量）
cat > "$CONF_DIR/ptp-default.cfg" <<'EOF'
# 备用：普通 PTP（UDP/E2E）——gPTP 锁不上雷达时切换
[global]
time_stamping	hardware
domainNumber	0
logging_level	6
use_syslog	0
verbose	1
[eno1]
EOF
echo "   已写 $CONF_DIR/gPTP.cfg（主）与 $CONF_DIR/ptp-default.cfg（备）"

echo "== 完成。台架运行（复制执行）=="
cat <<'RUN'
# 起 grandmaster（前台观察，Ctrl+C 停）：
sudo ptp4l -f /etc/linuxptp/gPTP.cfg -i eno1 -H -m
# 另开终端把主机钟(GPS 已授时)喂给 eno1 PHC：
sudo phc2sys -s CLOCK_REALTIME -c eno1 -w -E linreg -m -S 0.1
# 体检：
bash .scratch/timesync/tools/check_ptp.sh

# gPTP 锁不上时的备选（换 UDP/E2E 配置）：
sudo ptp4l -f /etc/linuxptp/ptp-default.cfg -i eno1 -H -m
RUN
