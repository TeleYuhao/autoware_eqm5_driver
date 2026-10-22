#!/usr/bin/env bash
# =============================================================================
# EQM5 传感器单窗口启动脚本 —— 1 个终端窗口, 每个驱动一个标签页, 实时输出
#
# 用法:
#   ./start_all_sensors_terminals.sh               # 1 个窗口, 5 个标签页(相机/雷达/毫米波/INS/底盘)
#   ./start_all_sensors_terminals.sh camera lidar  # 只开指定组件的标签页
#   ./start_all_sensors_terminals.sh stop          # 全部停止(平时: 关闭窗口或各标签 Ctrl+C)
#
# 组件: camera lidar radar ins can
#
# 说明:
#   - 全部驱动在同一个 gnome-terminal 窗口的不同标签页里, 点击标签或 Alt+1..5 切换
#   - 每个标签实时滚动该驱动的输出, 崩溃后显示退出码, 回车关闭该标签
#   - 相机标签内可直接交互输入 sudo 密码
#   - 关闭整个窗口 = 停止全部驱动
#   - 依赖 gnome-terminal(xfce4/mate 终端自动退化为多窗口); SSH 场景用 start_all_sensors.sh
#
# 可用环境变量(均可不设):
#   CAMERA_MASK=223        相机掩码, 223 = 全部7路(端口{0,1,2,3,4,6,7}, 5号槽空)
#   CAMERA_FPS_CAP=10      ROS2发布帧率上限
#   INS_PORT=/dev/ttysWK1  INS570D 串口
#   INS_BAUD=115200        INS570D 波特率
#   CAN_MODE=0             底盘模式: 0自动驾驶 1纵向标定 2横向标定
# =============================================================================
set -u

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

CAMERA_MASK="${CAMERA_MASK:-223}"
CAMERA_FPS_CAP="${CAMERA_FPS_CAP:-10}"
INS_PORT="${INS_PORT:-/dev/ttysWK1}"
INS_BAUD="${INS_BAUD:-115200}"
CAN_MODE="${CAN_MODE:-0}"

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
[ -n "${DISPLAY:-}" ] || die "未检测到 X 桌面(无 DISPLAY), 请在车机桌面运行本脚本, 或改用 start_all_sensors.sh"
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
start_camera() {
    already_running camera && { log "camera 已在运行, 跳过"; return 0; }
    keep_open "EQM5-1相机" "cd ${WS_DIR}/camera_drive && ./tztek_camera.sh ros2 ${CAMERA_MASK} ${CAMERA_FPS_CAP}"
}
start_lidar() {
    already_running lidar && { log "lidar 已在运行, 跳过"; return 0; }
    keep_open "EQM5-2激光雷达" "${ROS_PRE} ros2 launch nebula_vanjee vanjee_eqm5_all.launch.xml"
}
start_radar() {
    already_running radar && { log "radar 已在运行, 跳过"; return 0; }
    keep_open "EQM5-3毫米波雷达" "${ROS_PRE} ros2 launch eqm5_ars408 ars408.launch.py"
}
start_ins() {
    already_running ins && { log "ins 已在运行, 跳过"; return 0; }
    keep_open "EQM5-4组合导航INS" "${ROS_PRE} ros2 launch eqm5_ins570d ins570d.launch.py serial_port:=${INS_PORT} baudrate:=${INS_BAUD}"
}
start_can() {
    already_running can && { log "can 已在运行, 跳过"; return 0; }
    keep_open "EQM5-5底盘CAN" "${ROS_PRE} ros2 launch can_board_driver can_board_driver.launch.py control_mode:=${CAN_MODE}"
}

stop_all() {
    log "停止全部传感器进程..."
    pkill -f "demo/ros2_demo"           2>/dev/null; pkill -f "tztek_camera.sh ros2"      2>/dev/null
    pkill -f "ros2 launch nebula_vanjee" 2>/dev/null; pkill -f "vanjee_ros_wrapper"   2>/dev/null
    pkill -f "ros2 launch eqm5_ars408"   2>/dev/null; pkill -f "ars408_node"          2>/dev/null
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
            sed -n '2,27p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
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
        for c in $COMPONENTS; do
            "start_$c"
        done
        log "全部标签已打开(点击标签或 Alt+1..5 切换)。数据验证:"
        log "  ros2 topic hz /sensing/imu/imu_data          # ~100 Hz"
        log "  ros2 topic list | grep -c image/compressed   # 7 路相机"
        log "  ros2 topic hz /sensing/radar/front/sensorradar         # ~13.5 Hz"
        log "  ros2 topic hz /actuator                      # ~10 Hz"
        ;;
esac
