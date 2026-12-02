#!/usr/bin/env bash
# =============================================================================
# EQM5 传感器单窗口启动脚本 —— 1 个终端窗口, 每个驱动一个标签页, 实时输出
#
# 用法:
#   ./tools/ops/start_all_sensors_terminals.sh               # 1 个窗口, 5 个标签页(INS先启授时→相机/激光/毫米波/底盘)
#   ./tools/ops/start_all_sensors_terminals.sh camera lidar  # 只开指定组件的标签页(不做授时编排)
#   ./tools/ops/start_all_sensors_terminals.sh stop          # 全部停止(平时: 关闭窗口或各标签 Ctrl+C)
#
# 组件: camera lidar radar ins can
#
# 授时编排(无参数全启时): INS 标签最先打开, 其余标签在"授时完成门"放行后才开,
# 让跟随主机钟的雷达/相机/毫米波不跨越 INS 的时钟步进(票 01)。可用环境变量:
#   INS_SYNC_HOST_CLOCK=0       全启时是否下发 sync_host_clock: 默认 0=不下发(授时归 v2 硬链 chrony,
#                               ADR-0004 第 4 条,票 07/驱动仓票 10); 1=应急手动步进(保门, 先停其余传感器防跨步进)
#   TIMESYNC_GATE=wait          授时门: wait=等待(默认) skip=跳过等待
#   TIMESYNC_GATE_TIMEOUT_S=60  授时门超时(秒), 超时告警放行不阻塞出车
#   TIMESYNC_GATE_THRESHOLD_MS=200  授时门收敛阈值(ms), 与 sync_step_threshold_ms 对齐
#
# 说明:
#   - 全部驱动在同一个 gnome-terminal 窗口的不同标签页里, 点击标签或 Alt+1..5 切换
#   - 每个标签实时滚动该驱动的输出, 崩溃后显示退出码, 回车关闭该标签
#   - 相机标签内可直接交互输入 sudo 密码
#   - 关闭整个窗口 = 停止全部驱动
#   - 依赖 gnome-terminal(xfce4/mate 终端自动退化为多窗口); SSH 场景用 ros2 launch eqm5_sensors_bringup eqm5_all.launch.py (ADR-0001)
#
# 可用环境变量(均可不设):
#   CAMERA_MASK=223        相机掩码, 223 = 全部7路(端口{0,1,2,3,4,6,7}, 5号槽空)
#   CAMERA_FPS_CAP=10      ROS2发布帧率上限
#   INS_PORT=/dev/ttysWK1  INS570D 串口
#   INS_BAUD=115200        INS570D 波特率
#   CAN_MODE=0             底盘模式: 0自动驾驶 1纵向标定 2横向标定
# =============================================================================
set -u

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
LOG_DIR="$WS_DIR/sensor_logs"
mkdir -p "$LOG_DIR"

CAMERA_MASK="${CAMERA_MASK:-223}"
CAMERA_FPS_CAP="${CAMERA_FPS_CAP:-10}"
INS_PORT="${INS_PORT:-/dev/ttysWK1}"
INS_BAUD="${INS_BAUD:-115200}"
CAN_MODE="${CAN_MODE:-0}"
INS_SYNC_HOST_CLOCK="${INS_SYNC_HOST_CLOCK:-0}"
TIMESYNC_GATE="${TIMESYNC_GATE:-wait}"
TIMESYNC_GATE_TIMEOUT_S="${TIMESYNC_GATE_TIMEOUT_S:-60}"
TIMESYNC_GATE_THRESHOLD_MS="${TIMESYNC_GATE_THRESHOLD_MS:-200}"
TIMESYNC_GATE_SCRIPT="$WS_DIR/src/eqm5_ins570d/tools/timesync_gate.sh"

log() { echo "[$(date '+%F %T')] $*"; }
die() { log "ERROR: $*"; exit 1; }

# ------------------------------------------------------------ 桌面环境探测
pick_terminal() {
    for t in gnome-terminal xfce4-terminal mate-terminal konsole; do
        command -v "$t" >/dev/null 2>&1 && { echo "$t"; return 0; }
    done
    return 1
}
TERM_APP="$(pick_terminal)" || die "未找到终端程序(gnome-terminal/xfce4-terminal/mate-terminal/konsole)"
TAB_SUPPORT=1
[ "$TERM_APP" = "gnome-terminal" ] || [ "$TERM_APP" = "xfce4-terminal" ] || TAB_SUPPORT=0

if [ -z "${DISPLAY:-}" ]; then
    xsocket="$(ls /tmp/.X11-unix/X* 2>/dev/null | head -1)"
    [ -n "$xsocket" ] && export DISPLAY=":${xsocket##*/X}"
fi
[ -n "${DISPLAY:-}" ] || die "未检测到 X 桌面(无 DISPLAY), 请在车机桌面运行本脚本, 或改用 ros2 launch eqm5_sensors_bringup eqm5_all.launch.py (ADR-0001)"
export DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-unix:path=/run/user/$(id -u)/bus}"

# 各组件 ROS 环境(相机不依赖 ROS, 无需 source)
ROS_PRE="source /opt/ros/humble/setup.bash 2>/dev/null; source ${WS_DIR}/install/setup.bash 2>/dev/null; "

# ------------------------------------------------------------ 在窗口/标签页里运行
FIRST_SPAWN=1
spawn() { # $1=标题 $2=命令   第一个组件开新窗口, 其余进同一窗口的标签页
    local flag=""
    if [ "$TAB_SUPPORT" = "1" ] && [ "$FIRST_SPAWN" = "0" ]; then
        if [ "$TERM_APP" = "gnome-terminal" ]; then flag="--tab"; else flag="--tab"; fi
        sleep 1.2   # 等终端服务注册上一个窗口/标签, 避免另开新窗口
    fi
    FIRST_SPAWN=0
    local where="窗口"; [ -n "$flag" ] && where="标签页"
    log "打开$where: $1"
    case "$TERM_APP" in
        gnome-terminal) gnome-terminal $flag --title="$1" -- bash -c "$2" ;;
        xfce4-terminal) xfce4-terminal $flag --title="$1" -x bash -c "$2" ;;
        mate-terminal)  mate-terminal --title="$1" -e bash -c "$2" ;;
        konsole)        konsole --new-tab -p tabtitle="$1" -e bash -c "$2" ;;
    esac
}
keep_open() { # $1=标题 $2=命令 → 标题转义序列 + 退出后保留窗口显示退出码
    local t; t="$(printf '\033]0;%s\007' "$1")"
    spawn "$1" "echo -ne '$t'; $2; rc=\$?; echo; echo '――――――――――――――――――――――――'; echo \"[组件已退出, 退出码=\$rc] 按回车关闭该标签页\"; read"
}

# ------------------------------------------------------------ 重复启动防护
already_running() { # $1=组件
    case "$1" in
        camera) pgrep -f "demo/ros2_demo"          >/dev/null 2>&1 ;;
        lidar)  pgrep -f "vanjee_ros_wrapper"      >/dev/null 2>&1 ;;
        radar)  pgrep -f "ars408_node"             >/dev/null 2>&1 ;;
        ins)    pgrep -f "ins570d_node"            >/dev/null 2>&1 ;;
        can)    pgrep -f "can_board_driver_node"   >/dev/null 2>&1 ;;
    esac
}

# ------------------------------------------------------------ 各组件命令
# 标签编号 = 全启编排的打开顺序: INS(授时) → 相机 → 激光 → 毫米波 → 底盘
start_camera() {
    already_running camera && { log "camera 已在运行, 跳过"; return 0; }
    keep_open "EQM5-2相机" "cd ${WS_DIR}/camera_drive && ./tztek_camera.sh ros2 ${CAMERA_MASK} ${CAMERA_FPS_CAP}"
}
start_lidar() {
    already_running lidar && { log "lidar 已在运行, 跳过"; return 0; }
    keep_open "EQM5-3激光雷达" "${ROS_PRE} ros2 launch nebula_vanjee vanjee_eqm5_all.launch.xml"
}
start_radar() {
    already_running radar && { log "radar 已在运行, 跳过"; return 0; }
    keep_open "EQM5-4毫米波雷达" "${ROS_PRE} ros2 launch pe_ars408_ros ars408.launch.py"
}
# 可选参数 $1: sync_host_clock 取值(true/false)。全启编排默认传 false——
# INS_SYNC_HOST_CLOCK 默认 0 不下发步进(2026-12-02 票 07 步 1, 授时归 chrony)；
# 显式置 1 才传 true, 走应急恢复步进(保门, 先停其余传感器防跨步进)。
# 单独启动 ins 不传，保持节点默认(false)——单独启动用法行为不变。
start_ins() {
    already_running ins && { log "ins 已在运行, 跳过"; return 0; }
    local sync_arg=""
    if [ $# -ge 1 ] && [ -n "$1" ]; then
        sync_arg="sync_host_clock:=$1"
        log "授时: 本次启动下发 sync_host_clock=$1 (应急步进校主机钟; 全启默认不下发, 票 07)"
    fi
    # INS 输出同时上屏与落盘, 供授时门监看; 清掉上一轮旧行, 防陈旧步进记录误放行
    : >"$LOG_DIR/ins.log"
    keep_open "EQM5-1组合导航INS" "${ROS_PRE} set -o pipefail; ros2 launch eqm5_ins570d ins570d.launch.py serial_port:=${INS_PORT} baudrate:=${INS_BAUD} ${sync_arg} 2>&1 | tee -a ${LOG_DIR}/ins.log"
}
start_can() {
    already_running can && { log "can 已在运行, 跳过"; return 0; }
    keep_open "EQM5-5底盘CAN" "${ROS_PRE} ros2 launch can_board_driver can_board_driver.launch.py control_mode:=${CAN_MODE}"
}

# ------------------------------------------------- 授时完成门(全启编排用)
# 等 INS 步进授时完成(步进记录或 δ 收敛)再放行其余标签; 超时告警放行不阻塞出车。
# 三条路径与假收敛防护见 timesync_gate.sh 头注释; 离线测试 test_timesync_gate.sh。
wait_timesync_gate() {
    [ -f "$TIMESYNC_GATE_SCRIPT" ] || { log "WARN: 未找到 $TIMESYNC_GATE_SCRIPT, 跳过授时门"; return 0; }
    local skip_flag=""
    [ "$TIMESYNC_GATE" = "skip" ] && skip_flag="--skip"
    log "授时门: 等待 INS 授时完成 (超时 ${TIMESYNC_GATE_TIMEOUT_S}s 告警放行; TIMESYNC_GATE=skip 可跳过; INS 标签可实时观察)"
    # shellcheck disable=SC2086  # 空串时不应展开成参数
    if ! bash "$TIMESYNC_GATE_SCRIPT" "$LOG_DIR/ins.log" \
            "$TIMESYNC_GATE_TIMEOUT_S" "$TIMESYNC_GATE_THRESHOLD_MS" $skip_flag; then
        log "WARN: 授时门脚本异常退出, 放行继续"
    fi
    return 0
}

stop_all() {
    log "停止全部传感器进程..."
    pkill -f "demo/ros2_demo"           2>/dev/null; pkill -f "tztek_camera.sh ros2"      2>/dev/null
    pkill -f "ros2 launch nebula_vanjee" 2>/dev/null; pkill -f "vanjee_ros_wrapper"   2>/dev/null
    pkill -f "ros2 launch pe_ars408_ros" 2>/dev/null; pkill -f "pe_ars408_node"       2>/dev/null
    pkill -f "socket_can_receiver_node_exe"       2>/dev/null
    pkill -f "ros2 launch eqm5_ins570d"  2>/dev/null; pkill -f "ins570d_node"         2>/dev/null
    pkill -f "ros2 launch can_board_driver" 2>/dev/null; pkill -f "can_board_driver_node" 2>/dev/null
    sleep 1
    log "已停止"
}

# ------------------------------------------------------------ 参数解析
ACTION="start"
COMPONENTS=""
for arg in "$@"; do
    case "$arg" in
        stop)                  ACTION="stop" ;;
        all)                   COMPONENTS="camera lidar radar ins can" ;;
        camera|lidar|radar|ins|can) COMPONENTS="$COMPONENTS $arg" ;;
        -h|--help)
            # 打印头注释横幅(首行到第二条 ==== 分隔线), 行号自适应头注释长度
            awk '/^# =+$/{c++; if(c==2) exit} c>=1' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
            exit 0
            ;;
        *) die "未知参数: $arg (组件: camera lidar radar ins can; 动作: start/stop)" ;;
    esac
done
[ -z "$COMPONENTS" ] && COMPONENTS="camera lidar radar ins can"

case "$ACTION" in
    stop) stop_all ;;
    start)
        log "终端程序: $TERM_APP (DISPLAY=${DISPLAY}, 单窗口$([ "$TAB_SUPPORT" = "1" ] && echo 多标签 || echo 多窗口))"
        log "提示: 相机标签可能需要输入一次 sudo 密码; 关闭整个窗口即全部停止"
        if [ "$COMPONENTS" = "camera lidar radar ins can" ]; then
            # 授时编排(票 01): INS 标签最先 → 授时门放行 → 其余标签。
            # 票 07 起默认 INS_SYNC_HOST_CLOCK=0(不下发步进,授时归 chrony,驱动仓票 10)。
            # INS_SYNC_HOST_CLOCK=0 TIMESYNC_GATE=skip = 跳过门直接放行(数据链可用性模式,本就不步进);
            # 应急恢复步进: INS_SYNC_HOST_CLOCK=1(保门,先停已在跑的传感器/栈再重启编排)
            ins_sync="false"
            [ "$INS_SYNC_HOST_CLOCK" = "1" ] && ins_sync="true"
            start_ins "$ins_sync"
            wait_timesync_gate
            for c in camera lidar radar can; do
                "start_$c"
            done
        else
            # 指定组件启动(含单独 ins): 行为与历史版本一致, 不做授时编排
            for c in $COMPONENTS; do
                "start_$c"
            done
        fi
        log "全部标签已打开(点击标签或 Alt+1..5 切换)。数据验证:"
        log "  ros2 topic hz /sensing/imu/imu_data          # ~100 Hz"
        log "  ros2 topic list | grep -c image/compressed   # 7 路相机"
        log "  ros2 topic hz /sensing/radar/front/objects             # ~13.5 Hz"
        log "  ros2 topic hz /actuator                      # ~10 Hz"
        ;;
esac
