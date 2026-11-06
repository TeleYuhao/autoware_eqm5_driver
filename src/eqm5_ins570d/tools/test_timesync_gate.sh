#!/usr/bin/env bash
# =============================================================================
# 授时门离线单测（票 01）：注入假日志，验证三条放行路径 + 跳过 + 防假收敛。
# 用法: bash test_timesync_gate.sh    （仅依赖 bash/awk/sed，无 ROS）
# 退出码 0 = 全部通过
# =============================================================================
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GATE="$HERE/timesync_gate.sh"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

pass_n=0
fail_n=0
# 断言: $1=期望 reason, $2=超时秒, 其后为追加参数; 日志文件 $TMP/log 预先写好
expect() {
    local want="$1" tmo="$2"; shift 2
    local out rc t0 t1
    t0=$SECONDS
    out="$(bash "$GATE" "$TMP/log" "$tmo" 200 "$@" 2>"$TMP/err")"
    rc=$?
    t1=$((SECONDS - t0))
    if [ "$rc" -eq 0 ] && printf '%s' "$out" | grep -q "reason=$want"; then
        echo "PASS: reason=$want (${t1}s) ${out}"
        pass_n=$((pass_n + 1))
    else
        echo "FAIL: 期望 reason=$want 实际 rc=$rc out='$out' err='$(cat "$TMP/err")'"
        fail_n=$((fail_n + 1))
    fi
}

# INS 节点真实日志格式样例（ins570d_node.cpp 链路统计 / 步进 WARN）
stats() { # $1=fps $2=fallback $3=offset_ms $4=sync_steps
    printf '[INFO] [1760000000.000] [ins570d_node]: link: %s fps (63B=0 88B=600 total=600) xor_fail=0 buffered=0 gps_stamp_fallback=%s gps_host_offset=%sms sync_steps=%s\n' "$1" "$2" "$3" "$4"
}
STEP_LINE='[WARN] [1760000001.000] [ins570d_node]: host clock stepped by +2.345 s to GPS time (sync_steps=1)'

# --- 用例 1: 步进完成 → 立即放行 stepped（不等满超时） ---
{ stats 120 0 +12345.6 0; echo "$STEP_LINE"; stats 120 0 +8.3 1; } >"$TMP/log"
expect stepped 10

# --- 用例 2: 收敛（连续两帧 fps>1 / fallback 不增 / |δ|≤200ms）→ converged ---
{ stats 120 0 +12345.6 0; stats 120 0 +8.3 0; stats 121 0 +8.1 0; } >"$TMP/log"
expect converged 10

# --- 用例 3: 防假收敛——只有一帧统计（offset 还是初始 +0.0ms）不得放行 ---
stats 120 0 +0.0 0 >"$TMP/log"
expect timeout 2

# --- 用例 4: 防假收敛——GPS 未定位（fallback 在涨），offset 小也不放行 ---
{ stats 150 0 +0.0 0; stats 148 750 +0.0 0; } >"$TMP/log"
expect timeout 2

# --- 用例 5: fallback 稳定但 δ 超阈值（授时未开/未生效）→ 不放行 → 超时 ---
{ stats 120 0 +1500.0 0; stats 121 0 +1500.5 0; } >"$TMP/log"
expect timeout 2

# --- 用例 6: 无 INS 日志（文件不存在）→ 超时告警放行 ---
rm -f "$TMP/log"
expect timeout 2

# --- 用例 7: 跳过开关 → 秒放行，日志不存在也无妨 ---
expect skip 10 --skip

# --- 用例 8: 告警文案可见（超时路径必须在 stderr 给出人读告警） ---
: >"$TMP/log"
err="$(bash "$GATE" "$TMP/log" 1 200 2>&1 >/dev/null)"
if printf '%s' "$err" | grep -q '告警放行'; then
    echo "PASS: 超时告警文案存在"; pass_n=$((pass_n + 1))
else
    echo "FAIL: 超时路径缺少告警文案, err='$err'"; fail_n=$((fail_n + 1))
fi

# =============================================================================
# chrony 判据模式用例（票 08，2026-11-05）：TIMESYNC_GATE_SOURCE=chrony，
# PATH 注入假 chronyc，输出由 FAKE_SOURCES 桩文件控制。
# 判据：GPSD/PPS 源带 * → chrony_locked；否则超时。公网源名不得放行。
# =============================================================================
mkdir -p "$TMP/bin"
cat > "$TMP/bin/chronyc" <<'EOF'
#!/usr/bin/env bash
# 假 chronyc：`-n sources` 输出 $FAKE_SOURCES 桩文件；`tracking` 固定输出
# Leap Normal（leap 检查独立于 sources 判据）；其余参数输出空
if [ "${2:-}" = "sources" ]; then
    cat "${FAKE_SOURCES:-/dev/null}"
elif [ "${1:-}" = "tracking" ]; then
    printf 'Leap status     : Normal\n'
fi
EOF
chmod +x "$TMP/bin/chronyc"

# chrony 模式断言: $1=期望 reason, $2=超时秒, $3=桩文件, 其后追加 gate 参数
expectc() {
    local want="$1" tmo="$2" stub="$3"; shift 3
    local out rc
    out="$(PATH="$TMP/bin:$PATH" FAKE_SOURCES="$TMP/$stub" TIMESYNC_GATE_SOURCE=chrony \
          bash "$GATE" "$TMP/log" "$tmo" 200 "$@" 2>"$TMP/err")"
    rc=$?
    if [ "$rc" -eq 0 ] && printf '%s' "$out" | grep -q "reason=$want"; then
        echo "PASS: chrony reason=$want stub=$stub ${out}"
        pass_n=$((pass_n + 1))
    else
        echo "FAIL: chrony 期望 reason=$want 实际 rc=$rc out='$out' err='$(cat "$TMP/err")'"
        fail_n=$((fail_n + 1))
    fi
}

# 行形态按真实 chrony 输出：refclock 行首 `#`（如 `#* GPSD` 锁定 / `#? GPSD` 未锁），
# NTP server 行首 `^`（如 `^* cloudflare`）。2026-11-06 code-review 修正：原桩误用
# NTP 形态 `^* GPSD`，而 GPSD/PPS 是 refclock，实车为 `#*`——正则已改 `^.\*`。
printf '#* GPSD      0   4   377    10    -37ns[   -37ns] +/-  129ms\n' >"$TMP/src_locked_gpsd"
printf '#* PPS       0   4   377    10    -37ns[   -37ns] +/-    1us\n' >"$TMP/src_locked_pps"
printf -- '#? GPSD      0   4     0     -     +0ns[   +0ns] +/-    0ns\n' >"$TMP/src_unlocked"

# --- 用例 9: GPSD refclock 源 synced（#*）→ 立即放行 chrony_locked ---
expectc chrony_locked 10 src_locked_gpsd

# --- 用例 10: PPS refclock 源 synced（#*）→ 立即放行 chrony_locked ---
expectc chrony_locked 10 src_locked_pps

# --- 用例 11: refclock 源未锁（#? GPSD）→ 不放行 → 超时 ---
expectc timeout 2 src_unlocked

# --- 用例 12: 公网 NTP 源 synced（^* cloudflare）也不得放行（判据限源名 GPSD|PPS） ---
printf -- '^* cloudflare.ntp   3   6   377    53    -2ms[   -2ms] +/-  100ms\n' >"$TMP/src_ntp_locked"
expectc timeout 2 src_ntp_locked

# --- 用例 13: 空 sources / chronyc 不可用（桩输出空）→ 超时告警放行 ---
expectc timeout 2 /dev/null

# --- 用例 14: chrony 模式下 --skip 也秒放行 ---
expectc skip 10 src_unlocked --skip

# --- 用例 15: chrony 模式超时路径告警文案（stderr 人读） ---
err="$(PATH="$TMP/bin:$PATH" FAKE_SOURCES="$TMP/src_unlocked" TIMESYNC_GATE_SOURCE=chrony \
      bash "$GATE" "$TMP/log" 1 200 2>&1 >/dev/null)"
if printf '%s' "$err" | grep -q '告警放行'; then
    echo "PASS: chrony 超时告警文案存在"; pass_n=$((pass_n + 1))
else
    echo "FAIL: chrony 超时路径缺少告警文案, err='$err'"; fail_n=$((fail_n + 1))
fi

echo "----------------------------------------"
echo "结果: $pass_n 通过, $fail_n 失败"
exit $((fail_n > 0))
