#!/usr/bin/env bash
# =============================================================================
# 启动授时编排沙箱集成测试（票 01）
#
# 在沙箱目录里运行真实的一键启动脚本(拷贝), 用桩替换 ros2 / gnome-terminal /
# sudo / ip / tztek_camera.sh, 不需要真实硬件、ROS 驱动或 X 桌面, 验证:
#   1. 全启: INS 最先启动 → 授时门放行(reason=converged/skip/timeout) → 其余组件
#   2. 全启默认不下发 sync_host_clock (INS_SYNC_HOST_CLOCK 默认 0;票 07/ADR-0004 第 4 条)
#   3. 单独启动 ins: 不做授时编排(无门、不下发 sync_host_clock) —— 行为不变
# 覆盖 start_all_sensors_terminals.sh(日常用)。start_all_sensors.sh 已随 ADR-0001 退役,
# SSH 场景编排由 eqm5_all.launch.py 承接, 其门后接线由 src/eqm5_camera/selftest/
# test_integration.sh C 节静态断言（INS+门2进程/OnProcessExit/门后4 include）。
#
# 用法: bash test_startup_order.sh     依赖本机 /opt/ros/humble (仅 source, 不起节点)
# 退出码 0 = 全部通过
# =============================================================================
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
ROS_SETUP=/opt/ros/humble/setup.bash
if [ ! -f "$ROS_SETUP" ]; then
    echo "SKIP: 本机无 $ROS_SETUP (开发机/车机外跳过)"
    exit 0
fi

SB="$(mktemp -d)"
STUBLOG="$SB/stub.log"
pass_n=0; fail_n=0

cleanup_all() {
    kill_stubs
    rm -rf "$SB"
}
trap cleanup_all EXIT
kill_stubs() { # 杀掉桩记录的所有 PID(桩以 exec sleep 收尾, PID 稳定)。
    # 两遍清扫: 标签包装 bash 要先 source ROS(~1s)才轮到 ros2 桩写 PID 行,
    # 第二遍兜掉迟到的写入者, 防止其补写污染下一用例的 stub 日志。
    local i
    for i in 1 2; do
        grep -o 'PID:[0-9]*' "$STUBLOG" 2>/dev/null | cut -d: -f2 | sort -u \
            | xargs -r kill -9 2>/dev/null
        [ "$i" = 2 ] || sleep 0.5
    done
    rm -f "$SB"/*/sensor_logs/*.pid
    return 0
}

# ------------------------------------------------------------ 沙箱与桩
make_stub() { # $1=路径 其后为桩体(读 stdin)
    local f="$1"; shift
    { echo '#!/usr/bin/env bash'; cat; } >"$f"
    chmod +x "$f"
}

make_stubs() { # $1=沙箱根
    local bin="$1/bin"
    mkdir -p "$bin"
    # ros2 桩用导出函数而非 PATH 文件: 标签 bash -c 里会先 source ROS setup.bash,
    # 其 env hook 把 /opt/ros/humble/bin 前插 PATH, 文件桩会被真 ros2 遮蔽
    # (2026-11-09 实证, 曾致本组用例假绿); bash 导出函数优先于 PATH, source 后依然命中。
    ros2() {
        echo "PID:$$: ros2 $*" >> "${SANDBOX_STUB_LOG:?}"
        if [ "${1:-}" = launch ] && [ "${2:-}" = eqm5_ins570d ] && [ "${INS_STUB_MODE:-}" = converged ]; then
            sleep 1
            echo '[INFO] [1760000000.000] [ins570d_node]: link: 120.0 fps (63B=0 88B=600 total=600) xor_fail=0 buffered=0 gps_stamp_fallback=0 gps_host_offset=+8.0ms sync_steps=0'
            echo '[INFO] [1760000005.000] [ins570d_node]: link: 121.0 fps (63B=0 88B=605 total=605) xor_fail=0 buffered=0 gps_stamp_fallback=0 gps_host_offset=+8.1ms sync_steps=0'
        fi
        sleep 30
    }
    export -f ros2
    make_stub "$bin/ros2" <<'EOF'
# 文件桩兜底(非 bash -c 的直接调用); bash -c 场景由导出函数桩接住
echo "PID:$$: ros2 $*" >> "${SANDBOX_STUB_LOG:?}"
exec sleep 30
EOF
    make_stub "$bin/sudo" <<'EOF'
echo "PID:$$: sudo $*" >> "${SANDBOX_STUB_LOG:?}"
exit 0
EOF
    make_stub "$bin/ip" <<'EOF'
case "$*" in
    "link show can0") exit 0 ;;
    "-br link show can0") echo "can0            UP             n/a"; exit 0 ;;
esac
exit 0
EOF
    make_stub "$bin/gnome-terminal" <<'EOF'
# 沙箱 gnome-terminal 桩: 记录并后台执行标签里的 bash -c 命令。
# 包装 bash 自身 PID 也要记录——它要先 source ROS 才执行 ros2 桩,
# 不记的话清扫杀不到"还在 source 中"的标签, 迟到的桩会污染后续用例。
echo "TERMINAL: $*" >> "${SANDBOX_STUB_LOG:?}"
while [ $# -gt 0 ]; do
    if [ "$1" = bash ] && [ "${2:-}" = -c ]; then shift 2; break; fi
    shift
done
if [ $# -ge 1 ]; then
    nohup bash -c "$1" >/dev/null 2>&1 &
    echo "PID:$!: TERMINAL_TAB_WRAPPER" >> "${SANDBOX_STUB_LOG:?}"
fi
exit 0
EOF
}

setup_sandbox() { # $1=沙箱根 $2=相对路径的启动脚本(如 tools/ops/start_all_sensors_terminals.sh)
    local d="$1"
    mkdir -p "$d/install" "$d/camera_drive" "$d/sensor_logs" "$d/src" "$d/$(dirname "$2")"
    cp "$ROOT/$2" "$d/$2"
    ln -sfn "$ROOT/src/eqm5_ins570d" "$d/src/eqm5_ins570d"   # 授时门用真货
    echo '# 沙箱桩: 什么都不做' >"$d/install/setup.bash"
    make_stub "$d/camera_drive/tztek_camera.sh" <<'EOF'
echo "PID:$$: TZTEK_CAMERA $*" >> "${SANDBOX_STUB_LOG:?}"
exec sleep 30
EOF
    make_stubs "$d"
}

run_in() { # $1=沙箱根 $2=脚本名 其后=脚本参数(环境经 TIMESYNC_*/INS_STUB_MODE 透传)
    local d="$1" script="$2"; shift 2
    ( cd "$d" && env PATH="$d/bin:$PATH" DISPLAY="${DISPLAY:-:99}" \
        SANDBOX_STUB_LOG="$STUBLOG" \
        INS_STUB_MODE="${INS_STUB_MODE:-quiet}" \
        TIMESYNC_GATE="${TIMESYNC_GATE:-wait}" \
        TIMESYNC_GATE_TIMEOUT_S="${TIMESYNC_GATE_TIMEOUT_S:-60}" \
        bash "$d/$script" "$@" >"$d/out.log" 2>&1 )
}

# ------------------------------------------------------------ 断言
ok()   { echo "PASS: $1"; pass_n=$((pass_n + 1)); }
bad()  { echo "FAIL: $1"; fail_n=$((fail_n + 1)); }

line_no() { grep -n "$1" "$2" 2>/dev/null | head -1 | cut -d: -f1; }

# 断言 out.log 里三个标记按顺序出现: INS启动 < 门放行 < 其余组件首个启动
assert_order() { # $1=out.log $2=INS标记 $3=reason $4=其余组件标记
    local a b c
    a="$(line_no "$2" "$1")"; b="$(line_no "$3" "$1")"; c="$(line_no "$4" "$1")"
    if [ -n "$a" ] && [ -n "$b" ] && [ -n "$c" ] && [ "$a" -lt "$b" ] && [ "$b" -lt "$c" ]; then
        ok "$1: INS($a) < 门($b) < 其余($c) 顺序正确 [$3]"
    else
        bad "$1: 顺序/标记不对 INS=$a 门='$3'@${b:-无} 其余=$c"
        sed -n '1,40p' "$1" | sed 's/^/    | /'
    fi
}

assert_all_started() { # $1=stub日志（锚定 PID 行, 防 TERMINAL: 行命令文本的子串假绿）
    local n=0 missing=""
    grep -q '^PID:[0-9]*: ros2 launch eqm5_ins570d' "$1" && n=$((n+1)) || missing="$missing INS"
    grep -q '^PID:[0-9]*: TZTEK_CAMERA' "$1" && n=$((n+1)) || missing="$missing 相机"
    grep -q '^PID:[0-9]*: ros2 launch nebula_vanjee' "$1" && n=$((n+1)) || missing="$missing lidar"
    grep -q '^PID:[0-9]*: ros2 launch pe_ars408_ros' "$1" && n=$((n+1)) || missing="$missing radar"
    grep -q '^PID:[0-9]*: ros2 launch can_board_driver' "$1" && n=$((n+1)) || missing="$missing CAN"
    [ "$n" -eq 5 ] && ok "$1: 5 组件全部启动" || bad "$1: 仅 $n/5 组件启动, 缺:$missing"
}

wait_all_started() { # $1=stub日志——标签错峰 1s 打开且各自要先 source ROS(~1s)才触发桩,
    # 断言前必须轮询等最后一个(CAN)的 PID 行就绪, 否则 Race 假失败
    local i
    for i in $(seq 1 50); do
        grep -q '^PID:[0-9]*: ros2 launch can_board_driver' "$1" 2>/dev/null && return 0
        sleep 0.3
    done
    return 1
}

first_launch_is_ins() { # $1=stub日志
    local first
    first="$(grep '^PID:[0-9]*: ros2 launch' "$1" | head -1)"
    case "$first" in *eqm5_ins570d*) ok "$1: 首个 launch 是 INS" ;; *) bad "$1: 首个 launch 不是 INS: $first" ;; esac
}

# ------------------------------------------------------------ 用例
echo "== 用例组 A: tools/ops/start_all_sensors_terminals.sh (日常使用; SSH 编排见 ADR-0001 launch) =="
T="$SB/t"; setup_sandbox "$T" tools/ops/start_all_sensors_terminals.sh

# A1 收敛放行: INS 桩输出收敛统计 → 门 converged → 其余标签才开
: >"$STUBLOG"
INS_STUB_MODE=converged run_in "$T" tools/ops/start_all_sensors_terminals.sh
assert_order "$T/out.log" '打开窗口: EQM5-1组合导航INS' 'reason=converged' '打开标签页: EQM5-2相机'
wait_all_started "$STUBLOG" || true
assert_all_started "$STUBLOG"; first_launch_is_ins "$STUBLOG"
# 票 07 步 1 A5: 断言翻转——全启默认不下发步进, 命令串不得出现 sync_host_clock:=true
grep -q '^PID:[0-9]*: ros2 launch.*sync_host_clock:=true' "$STUBLOG" \
    && bad "A1: 全启仍下发 sync_host_clock:=true(默认应不下发,票 07)" \
    || ok "A1: 全启默认不下发 sync_host_clock"
kill_stubs

# A2 跳过开关: TIMESYNC_GATE=skip → 不等待, 直接放行
: >"$STUBLOG"
t0=$SECONDS
TIMESYNC_GATE=skip run_in "$T" tools/ops/start_all_sensors_terminals.sh
elapsed=$((SECONDS - t0))
assert_order "$T/out.log" '打开窗口: EQM5-1组合导航INS' 'reason=skip' '打开标签页: EQM5-2相机'
wait_all_started "$STUBLOG" || true
assert_all_started "$STUBLOG"
[ "$elapsed" -lt 25 ] && ok "A2: skip 不等待 (${elapsed}s)" || bad "A2: skip 耗时异常 ${elapsed}s"
kill_stubs

# A3 超时告警放行: INS 桩不输出 → 超时(2s)告警但不阻塞, 其余照常启动
: >"$STUBLOG"
INS_STUB_MODE=quiet TIMESYNC_GATE_TIMEOUT_S=2 run_in "$T" tools/ops/start_all_sensors_terminals.sh
assert_order "$T/out.log" '打开窗口: EQM5-1组合导航INS' 'reason=timeout' '打开标签页: EQM5-2相机'
grep -q '告警放行' "$T/out.log" && ok "A3: 超时告警文案存在" || bad "A3: 缺超时告警"
wait_all_started "$STUBLOG" || true
assert_all_started "$STUBLOG"
kill_stubs

# A4 单独启动 ins: 行为不变(无门、不下发 sync_host_clock)
: >"$STUBLOG"
INS_STUB_MODE=quiet run_in "$T" tools/ops/start_all_sensors_terminals.sh ins
if grep -q '授时门' "$T/out.log"; then bad "A4: 单独启动不应走授时门"; else ok "A4: 单独启动 ins 不走授时门"; fi
if grep -q 'sync_host_clock' "$STUBLOG"; then bad "A4: 单独启动不应下发 sync_host_clock"; else ok "A4: 单独启动 ins 不下发 sync_host_clock"; fi
kill_stubs

echo "----------------------------------------"
echo "结果: $pass_n 通过, $fail_n 失败"
exit $((fail_n > 0))
