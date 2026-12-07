#!/usr/bin/env bash
# INS570D 频率诊断一键抓包（车上 Jetson 执行）。
# 复用 src/eqm5_ins570d/tools/capture_verify.py 做两档波特率抓包与帧统计，
# 本脚本只做编排：落盘日志/bin、NMEA 计数、dmesg overrun 快照。
#
# 用法：
#   bash tools/diag/ins570d_diag/run_diag.sh                      # 默认 /dev/ttysWK1，各抓 300s
#   PORT=/dev/ttysWK1 SECONDS=300 bash tools/diag/ins570d_diag/run_diag.sh
# 跑完后：
#   python3 tools/diag/ins570d_diag/summarize.py <results/本次目录>
set -u

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$DIR/../../.." && pwd)"
CAP="$REPO_ROOT/src/eqm5_ins570d/tools/capture_verify.py"
[ -f "$CAP" ] || { echo "未找到 $CAP"; exit 1; }

PORT="${PORT:-/dev/ttysWK1}"
DUR="${SECONDS:-300}"           # 每档抓包秒数，验收要求 >=300
BAUDS="${BAUDS:-115200 230400}"

STAMP="$(date +%Y%m%d_%H%M%S)"
OUT="$DIR/results/$STAMP"
mkdir -p "$OUT"

# dmesg 可能需要 root；失败不阻塞（标记 NO-PERM）
dmesg_snap() { dmesg | grep -iE "overrun|ttysWK|ttyWK" > "$1" 2>/dev/null || echo "NO-PERM(用 sudo 重跑可采集)" > "$1"; }
dmesg_snap "$OUT/dmesg_before.txt"

for B in $BAUDS; do
    D="$OUT/$B"; mkdir -p "$D"
    echo "===== 抓包 $B baud，${DUR}s -> $D ====="
    python3 "$CAP" --port "$PORT" --baud "$B" --seconds "$DUR" \
        --out "$D/capture.bin" 2>&1 | tee "$D/capture.log"
    # NMEA 混发检测：raw 流里 $G 开头语句计数（BDDB0B 二进制流不应有 ASCII）
    python3 - "$D/capture.bin" <<'EOF'
import sys
data = open(sys.argv[1], 'rb').read()
open(sys.argv[1] + ".nmea_count", 'w').write(str(data.count(b"$G")))
EOF
done

dmesg_snap "$OUT/dmesg_after.txt"

echo
echo "===== 完成。下一步： ====="
echo "python3 $DIR/summarize.py $OUT"
