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
: >"$TMP/log"; stats 120 0 +0.0 0 >"$TMP/log"
expect timeout 2

# --- 用例 4: 防假收敛——GPS 未定位（fallback 在涨），offset 小也不放行 ---
{ stats 150 0 +0.0 0; stats 0.0 750 +0.0 0; } >"$TMP/log"
# fps=0 的帧其实不会带新 offset；再补两帧 fallback 持续增长的正常 fps 帧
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

echo "----------------------------------------"
echo "结果: $pass_n 通过, $fail_n 失败"
exit $((fail_n > 0))
