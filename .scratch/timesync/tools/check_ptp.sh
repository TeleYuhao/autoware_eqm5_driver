#!/bin/bash
# check_ptp.sh — 票 11 PTP 台架体检（雷达侧验证指引）
# 用法：sudo bash .scratch/timesync/tools/check_ptp.sh [iface]
# 判读：
#   [PASS] 端口 state=GRAND_MASTER + Leap Normal + 雷达包时钟源字段 3/4 → PTP 链路闭合
#   [WAIT] GM 在跑但雷达未接/未锁 → 先看 L2 报文是否发出（tcpdump）
#   [FAIL] linuxptp 未装 / ptp4l 未跑 / 无 PHC
set -uo pipefail
IFACE="${1:-eno1}"
PASS=0; WAIT=0; FAIL=0
ok()   { PASS=$((PASS+1)); echo "  [PASS] $1"; }
wait_(){ WAIT=$((WAIT+1)); echo "  [WAIT] $1"; }
bad()  { FAIL=$((FAIL+1)); echo "  [FAIL] $1"; }

echo "====== PTP 台架体检 $(date '+%F %T')（$IFACE）======"

echo "== 1. linuxptp =="
if command -v ptp4l >/dev/null && command -v pmc >/dev/null; then
    ok "linuxptp 已安装（ptp4l/pmc）"
else
    bad "linuxptp 未装（sudo bash .scratch/timesync/tools/setup_ptp.sh）"
fi

echo "== 2. eno1 PHC =="
PHC=$(ethtool -T "$IFACE" 2>/dev/null | grep -oE "PTP Hardware Clock: [0-9]+" | awk '{print $4}')
if [ -n "$PHC" ] && [ "$PHC" != "none" ]; then
    ok "$IFACE PHC = /dev/ptp$PHC"
else
    bad "$IFACE 无 PHC（检查网卡/驱动）"
fi

echo "== 3. ptp4l / phc2sys 进程 =="
pgrep -a ptp4l >/dev/null && ok "ptp4l 运行中: $(pgrep -a ptp4l | head -1)" || bad "ptp4l 未运行（run 命令见 setup_ptp.sh 尾部）"
pgrep -a phc2sys >/dev/null && ok "phc2sys 运行中（主机钟→PHC 喂时）" || wait_ "phc2sys 未运行——GM 的 PHC 无人喂时，雷达锁上也是错的时（不影响连通性验证）"

echo "== 4. ptp4l 端口状态（pmc 查询，走 uds 本地管理通道）=="
PORT=$(timeout 5 pmc -u -b 0 'GET PORT_DATA_SET' 2>/dev/null | grep -E "portState|port_state" | head -1)
if echo "$PORT" | grep -q "GRAND_MASTER"; then
    ok "端口状态 GRAND_MASTER（本机为时钟源）"
elif [ -n "$PORT" ]; then
    wait_ "端口状态非 GM：$PORT（等雷达接入后可能变为 SLAVE/MASTER）"
else
    bad "pmc 查询无响应——ptp4l 未跑或 uds 未开（ptp4l 需加 -m 与默认 uds）"
fi

echo "== 5. L2 gPTP 报文出口（雷达应能收到）=="
if timeout 3 tcpdump -i "$IFACE" -c 1 ether proto 0x88f7 2>/dev/null | tail -1; then
    ok "L2 PTP 报文（ethertype 0x88f7）在 $IFACE 出现"
else
    wait_ "3 秒内未见 gPTP 报文——ptp4l 未跑、或配置为 UDP 传输（备用配置 tcpdump udp port 319/320）"
fi

echo "== 6. 雷达侧验证（需雷达上电接入后）=="
echo "  a) 包内时钟源字段：抓驱动 packets 话题或 tcpdump 载荷——760A 期望 3(PTP)/4(gPTP)，750E 期望 3(出厂默认即 PTP)"
echo "  b) 750E 状态包字节 72（每秒自发）——PTP 锁定后枚举值待实测（问卷 B4）"
echo "  c) 时间戳质量：包时间戳 vs 主机钟 δ（timesync_check.py 口径）+ 锁定时长 + 失锁漂移（手册注释 4 的定义测法）"

echo "====== 结论 ======"
if [ $FAIL -gt 0 ]; then
    echo "  [FAIL] $FAIL 项异常（见上）"
elif [ $PASS -ge 4 ]; then
    echo "  [PASS] GM 侧就绪（$PASS PASS / $WAIT WAIT）——雷达接入后按第 6 节验证从时钟侧"
else
    echo "  [WAIT] GM 侧未完全就绪（$PASS PASS / $WAIT WAIT / $FAIL FAIL）"
fi
echo "（profile 细节待问卷 B2；gPTP 锁不上换 ptp-default.cfg——见 setup_ptp.sh 尾部）"
