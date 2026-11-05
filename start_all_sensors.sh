#!/usr/bin/env bash
# =============================================================================
# EQM5 车端传感器一键启动脚本
#
# 用法:
#   ./start_all_sensors.sh                 # 启动全部: 相机 + 4雷达 + INS + 底盘CAN
#   ./start_all_sensors.sh camera lidar    # 只启动指定组件
#   ./start_all_sensors.sh status          # 查看运行状态
#   ./start_all_sensors.sh stop            # 停止全部
#   ./start_all_sensors.sh stop camera     # 停止指定组件
#
# 组件: camera(7路GMSL相机) lidar(4×Vanjee雷达) radar(前/后毫米波) ins(INS570D) can(线控底盘)
#
# 资源留档: 任一 start 动作自动后台起 tegrastats 1Hz 写 sensor_logs/tegra_<时间>.log
# (CPU/GPU/内存/功耗逐秒留档, 供事后分析算力瓶颈; 全停时一起停止, 保留最近 10 份)
#
# 授时编排(无参数全启时): INS 最先启动 → 授时完成门放行 → 其余组件启动,
# 让跟随主机钟的雷达/相机/毫米波不跨越 INS 的时钟步进。可用环境变量覆盖:
#   INS_SYNC_HOST_CLOCK=1       全启时是否下发 sync_host_clock(0=不下发,回滚旧行为)
#   TIMESYNC_GATE=wait          授时门: wait=等待(默认) skip=跳过等待
#   TIMESYNC_GATE_TIMEOUT_S=60  授时门超时(秒), 超时告警放行不阻塞出车
#   TIMESYNC_GATE_THRESHOLD_MS=200  授时门收敛阈值(ms), 与 sync_step_threshold_ms 对齐
#
# 可用环境变量覆盖默认配置(均可不设):
#   CAMERA_MASK=223        相机掩码, 223 = 全部7路(端口{0,1,2,3,4,6,7}, 5号槽空)
#   CAMERA_FPS_CAP=        ROS2发布帧率上限, 空 = 不限流(采集帧率不变)
#   INS_PORT=/dev/ttysWK1  INS570D 串口
#   INS_BAUD=115200        INS570D 波特率(另一档 230400, 以抓包实测为准)
#   CAN_MODE=0             底盘模式: 0自动驾驶 1纵向标定(不控横向) 2横向标定(不控纵向)
#   LIDAR_ARGS=""          雷达 launch 附加参数, 如 "launch_hw:=false"
#
# 各组件日志: sensor_logs/<组件名>.log
# =============================================================================
set -u

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG_DIR="$WS_DIR/sensor_logs"
mkdir -p "$LOG_DIR"

CAMERA_MASK="${CAMERA_MASK:-223}"
CAMERA_FPS_CAP="${CAMERA_FPS_CAP:-10}"
INS_PORT="${INS_PORT:-/dev/ttysWK1}"
INS_BAUD="${INS_BAUD:-115200}"
CAN_MODE="${CAN_MODE:-0}"
LIDAR_ARGS="${LIDAR_ARGS:-}"
INS_SYNC_HOST_CLOCK="${INS_SYNC_HOST_CLOCK:-1}"
TIMESYNC_GATE="${TIMESYNC_GATE:-wait}"
TIMESYNC_GATE_TIMEOUT_S="${TIMESYNC_GATE_TIMEOUT_S:-60}"
TIMESYNC_GATE_THRESHOLD_MS="${TIMESYNC_GATE_THRESHOLD_MS:-200}"
TIMESYNC_GATE_SCRIPT="$WS_DIR/src/eqm5_ins570d/tools/timesync_gate.sh"

ALL_COMPONENTS="camera lidar radar ins can"   # tegra 是自动跟随的伪组件, 不入此列
ROS_HUMBLE_SETUP="/opt/ros/humble/setup.bash"
WS_SETUP="$WS_DIR/install/setup.bash"

log() { echo "[$(date '+%F %T')] $*"; }
die() { log "ERROR: $*"; exit 1; }

pidfile() { echo "$LOG_DIR/$1.pid"; }

is_running() {
    local pf pid
    pf="$(pidfile "$1")"
    [ -f "$pf" ] || return 1
    pid="$(cat "$pf" 2>/dev/null)"
    [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null
}

source_ros() {
    [ -f "$ROS_HUMBLE_SETUP" ] || die "未找到 $ROS_HUMBLE_SETUP, 请先安装 ROS 2 Humble"
    [ -f "$WS_SETUP" ] || die "未找到 $WS_SETUP, 请先在工作空间根目录执行 colcon build"
    # ROS 的 setup.bash 在 set -u 下会因 AMENT_TRACE_SETUP_FILES 等未定义变量报错, 临时关闭
    set +u
    # shellcheck disable=SC1090
    source "$ROS_HUMBLE_SETUP"
    # shellcheck disable=SC1090
    source "$WS_SETUP"
    set -u
}

# ---------------------------------------------------------------- 启动: 相机
start_camera() {
    if is_running camera; then
        log "camera 已在运行 (PID $(cat "$(pidfile camera)")), 跳过"
        return 0
    fi
    [ -x "$WS_DIR/camera_drive/tztek_camera.sh" ] || die "未找到 $WS_DIR/camera_drive/tztek_camera.sh"
    # tztek_camera.sh 内部有 sudo 操作(解码库拷贝/设备节点授权), 先缓存凭据避免后台卡在密码提示
    if ! sudo -n true 2>/dev/null; then
        log "camera 启动需要 sudo 权限, 如有提示请输入密码"
        sudo -v || die "sudo 验证失败, 无法启动相机"
    fi
    # setsid: 组件独立进程组, 停止时可整组杀掉(tztek 脚本与其子进程 ros2_demo)
    log "启动相机: 掩码=$CAMERA_MASK 帧率上限=${CAMERA_FPS_CAP:-不限} (日志 sensor_logs/camera.log)"
    (
        cd "$WS_DIR/camera_drive" || exit 1
        if [ -n "$CAMERA_FPS_CAP" ]; then
            exec setsid ./tztek_camera.sh ros2 "$CAMERA_MASK" "$CAMERA_FPS_CAP"
        else
            exec setsid ./tztek_camera.sh ros2 "$CAMERA_MASK"
        fi
    ) >"$LOG_DIR/camera.log" 2>&1 &
    echo $! > "$(pidfile camera)"
}

# ---------------------------------------------------------------- 启动: 雷达
start_lidar() {
    if is_running lidar; then
        log "lidar 已在运行 (PID $(cat "$(pidfile lidar)")), 跳过"
        return 0
    fi
    log "启动激光雷达 ×4 (760前/后 + 750左/右) (日志 sensor_logs/lidar.log)"
    setsid nohup ros2 launch nebula_vanjee vanjee_eqm5_all.launch.xml $LIDAR_ARGS \
        >"$LOG_DIR/lidar.log" 2>&1 &
    echo $! > "$(pidfile lidar)"
}

# ---------------------------------------------------------------- 启动: INS
# 可选参数 $1: sync_host_clock 取值(true/false)。全启授时编排传入以开启步进；
# 单独启动 ins 不传，保持节点默认(false)——单独启动用法行为不变。
start_ins() {
    if is_running ins; then
        log "ins 已在运行 (PID $(cat "$(pidfile ins)")), 跳过"
        return 0
    fi
    [ -e "$INS_PORT" ] || log "WARN: 串口 $INS_PORT 不存在, INS 将进入重连等待"
    local sync_arg=""
    if [ $# -ge 1 ] && [ -n "$1" ]; then
        sync_arg="sync_host_clock:=$1"
        log "授时: 本次启动下发 sync_host_clock=$1 (步进校主机钟)"
    fi
    log "启动 INS570D: $INS_PORT @$INS_BAUD (日志 sensor_logs/ins.log)"
    setsid nohup ros2 launch eqm5_ins570d ins570d.launch.py \
        serial_port:="$INS_PORT" baudrate:="$INS_BAUD" $sync_arg \
        >"$LOG_DIR/ins.log" 2>&1 &
    echo $! > "$(pidfile ins)"
}

# ------------------------------------------------- 授时完成门(全启编排用)
# 等 INS 步进授时完成(步进记录或 δ 收敛)再放行其余组件; 超时告警放行不阻塞出车。
# 三条路径与假收敛防护见 timesync_gate.sh 头注释; 离线测试 test_timesync_gate.sh。
wait_timesync_gate() {
    [ -f "$TIMESYNC_GATE_SCRIPT" ] || { log "WARN: 未找到 $TIMESYNC_GATE_SCRIPT, 跳过授时门"; return 0; }
    local skip_flag=""
    # shellcheck disable=SC2086  # 空串时不应展开成参数
    if [ "$TIMESYNC_GATE" = "skip" ]; then skip_flag="--skip"; fi
    log "授时门: 等待 INS 授时完成 (超时 ${TIMESYNC_GATE_TIMEOUT_S}s 告警放行; TIMESYNC_GATE=skip 可跳过)"
    # shellcheck disable=SC2086
    if ! bash "$TIMESYNC_GATE_SCRIPT" "$LOG_DIR/ins.log" \
            "$TIMESYNC_GATE_TIMEOUT_S" "$TIMESYNC_GATE_THRESHOLD_MS" $skip_flag; then
        log "WARN: 授时门脚本异常退出, 放行继续"
    fi
    return 0
}

# ---------------------------------------------------------------- 启动: 底盘 CAN
start_can() {
    if is_running can; then
        log "can 已在运行 (PID $(cat "$(pidfile can)")), 跳过"
        return 0
    fi
    if ! ip link show can0 >/dev/null 2>&1; then
        die "SocketCAN 接口 can0 不存在, 请先配置(参考 README 常见问题)"
    fi
    if ! ip -br link show can0 2>/dev/null | grep -qw UP; then
        log "WARN: can0 未 UP, 尝试拉起(500kbit/s)..."
        sudo ip link set can0 up type can bitrate 500000 || die "can0 拉起失败"
    fi
    log "启动底盘 CAN 驱动: can0 模式=$CAN_MODE (日志 sensor_logs/can.log)"
    log "安全提醒: 实车调试请确保安全员在位, 制动踏板/静止切档为永久接管"
    setsid nohup ros2 launch can_board_driver can_board_driver.launch.py \
        control_mode:="$CAN_MODE" \
        >"$LOG_DIR/can.log" 2>&1 &
    echo $! > "$(pidfile can)"
}

# ---------------------------------------------------------------- 启动: 毫米波雷达
start_radar() {
    if is_running radar; then
        log "radar 已在运行 (PID $(cat "$(pidfile radar)")), 跳过"
        return 0
    fi
    log "启动毫米波雷达 ×2 (前 ARS408 0x600 + 后 0x610, can1, 官方驱动) (日志 sensor_logs/radar.log)"
    setsid nohup ros2 launch pe_ars408_ros ars408.launch.py \
        >"$LOG_DIR/radar.log" 2>&1 &
    echo $! > "$(pidfile radar)"
}

start_component() {
    case "$1" in
        camera) start_camera ;;
        lidar)  start_lidar ;;
        radar)  start_radar ;;
        ins)    start_ins ;;
        can)    start_can ;;
        *)      die "未知组件: $1 (可选: $ALL_COMPONENTS)" ;;
    esac
}

# ---------------------------------------------------------------- 资源留档: tegrastats
# 伪组件 "tegra": 任一 start 动作自动跟随启动, 全停时一起停止。
# 1Hz 逐秒留档 CPU/GPU/内存/功耗/温度——事后分析算力瓶颈(丢帧/掉率)的唯一
# 量化依据(2026-11-05 教训: 11-04 会话无留档, 占用无法回溯)。
TEGRA_LOG_KEEP=10   # 保留最近 N 份留档, 更早的自动删除

start_tegra() {
    if is_running tegra; then
        return 0
    fi
    if ! command -v tegrastats >/dev/null 2>&1; then
        log "WARN: tegrastats 不存在(非 Jetson?), 跳过资源留档"
        return 0
    fi
    local f
    f="$LOG_DIR/tegra_$(date +%Y%m%d_%H%M%S).log"
    log "资源留档: tegrastats 1Hz -> sensor_logs/$(basename "$f")"
    setsid nohup tegrastats --interval 1000 >"$f" 2>&1 &
    echo $! > "$(pidfile tegra)"
    # 滚动清理: 只留最近 TEGRA_LOG_KEEP 份
    ls -1t "$LOG_DIR"/tegra_*.log 2>/dev/null | tail -n +$((TEGRA_LOG_KEEP + 1)) | xargs -r rm -f
}

stop_tegra() {
    local pid i
    if is_running tegra; then
        pid="$(cat "$(pidfile tegra)")"
        kill -TERM -- -"$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null
        for i in $(seq 1 5); do
            kill -0 "$pid" 2>/dev/null || break
            sleep 0.2
        done
        kill -KILL -- -"$pid" 2>/dev/null
        kill -KILL "$pid" 2>/dev/null
        log "资源留档已停止 (sensor_logs/tegra_*.log)"
    fi
    # 兜底 pkill 不做: pidfile 之外的 tegrastats 可能是人为观察用的, 不越权清理
    rm -f "$(pidfile tegra)"
}

# ---------------------------------------------------------------- 停止
stop_component() {
    local name="$1" pid i
    if is_running "$name"; then
        pid="$(cat "$(pidfile "$name")")"
        log "停止 $name (PID $pid) ..."
        # 启动时经 setsid, PID 即进程组长: 负号 PID 可整组杀掉所有子进程
        kill -TERM -- -"$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null
        for i in $(seq 1 10); do
            kill -0 "$pid" 2>/dev/null || break
            sleep 0.5
        done
        kill -KILL -- -"$pid" 2>/dev/null
        kill -KILL "$pid" 2>/dev/null
    fi
    # 兜底清理(覆盖 pid 文件丢失/子进程未被级联杀掉的情况)
    case "$name" in
        camera) pkill -f "demo/ros2_demo" 2>/dev/null
                pkill -f "tztek_camera.sh ros2" 2>/dev/null ;;
        lidar)  pkill -f "ros2 launch nebula_vanjee" 2>/dev/null
                pkill -f "vanjee_ros_wrapper" 2>/dev/null ;;
        radar)  pkill -f "ros2 launch pe_ars408_ros" 2>/dev/null
                pkill -f "pe_ars408_node" 2>/dev/null
                pkill -f "socket_can_receiver_node_exe" 2>/dev/null ;;
        ins)    pkill -f "ros2 launch eqm5_ins570d" 2>/dev/null
                pkill -f "ins570d_node" 2>/dev/null ;;
        can)    pkill -f "ros2 launch can_board_driver" 2>/dev/null
                pkill -f "can_board_driver_node" 2>/dev/null ;;
    esac
    rm -f "$(pidfile "$name")"
    log "$name 已停止"
}

show_status() {
    local name rc
    printf "%-8s %-10s %s\n" "组件" "状态" "PID"
    for name in $ALL_COMPONENTS; do
        if is_running "$name"; then
            printf "%-8s %-10s %s\n" "$name" "运行中" "$(cat "$(pidfile "$name")")"
        else
            printf "%-8s %-10s %s\n" "$name" "未运行" "-"
        fi
    done
    if is_running tegra; then
        printf "%-8s %-10s %s\n" "tegra" "运行中" "$(cat "$(pidfile tegra)")"
    else
        printf "%-8s %-10s %s\n" "tegra" "未运行" "-"
    fi
    if ls "$LOG_DIR"/*.log >/dev/null 2>&1; then
        echo "日志目录: $LOG_DIR"
    fi
    return 0
}

# ---------------------------------------------------------------- 参数解析
ACTION="start"
TEGRA_REQUESTED=0   # 显式传了 tegra: 只操作资源留档本身
TEGRA_FOLLOW=0      # 全启(未指定组件)时 tegra 跟随启停
COMPONENTS=""
for arg in "$@"; do
    case "$arg" in
        start)                 ACTION="start" ;;
        stop)                  ACTION="stop" ;;
        status)                ACTION="status" ;;
        all)                   COMPONENTS="$ALL_COMPONENTS" ;;
        camera|lidar|radar|ins|can)  COMPONENTS="$COMPONENTS $arg" ;;
        tegra)                 TEGRA_REQUESTED=1 ;;
        -h|--help)
            # 打印头注释横幅(首行到第二条 ==== 分隔线), 行号自适应头注释长度
            awk '/^# =+$/{c++; if(c==2) exit} c>=1' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
            exit 0
            ;;
        *) die "未知参数: $arg (组件: $ALL_COMPONENTS tegra; 动作: start/stop/status)" ;;
    esac
done
# tegra 是伪组件: 显式传 tegra 时只管 tegra 本身; 未传且未指定组件 = 全启(含 tegra 跟随)
if [ -z "$COMPONENTS" ] && [ "$TEGRA_REQUESTED" = "0" ]; then
    COMPONENTS="$ALL_COMPONENTS"
    TEGRA_FOLLOW=1
fi

case "$ACTION" in
    status)
        show_status
        ;;
    stop)
        if [ "$TEGRA_REQUESTED" = "1" ] && [ -z "$COMPONENTS" ]; then
            stop_tegra   # 显式 stop tegra: 只停资源留档
        else
            for c in $COMPONENTS; do stop_component "$c"; done
            [ "${TEGRA_FOLLOW:-0}" = "1" ] && stop_tegra   # 全停时资源留档一起收
        fi
        ;;
    start)
        if [ "$TEGRA_REQUESTED" = "1" ] && [ -z "$COMPONENTS" ]; then
            start_tegra   # 显式 start tegra: 只起资源留档
            sleep 1
            show_status
            exit 0
        fi
        # 雷达/INS/底盘需要 ROS 环境, 先统一 source(相机不依赖)
        source_ros
        if [ "$COMPONENTS" = "$ALL_COMPONENTS" ]; then
            # 授时编排(票 01): INS 最先 → 授时门 → 其余组件, 其余传感器不跨越时钟步进。
            # 完全回滚旧启动行为: INS_SYNC_HOST_CLOCK=0 TIMESYNC_GATE=skip
            ins_sync="false"
            [ "$INS_SYNC_HOST_CLOCK" = "1" ] && ins_sync="true"
            start_ins "$ins_sync"
            wait_timesync_gate
            for c in camera lidar radar can; do start_component "$c"; done
        else
            # 指定组件启动(含单独 ins): 行为与历史版本一致, 不做授时编排
            for c in $COMPONENTS; do start_component "$c"; done
        fi
        start_tegra   # 资源占用逐秒留档(perf-headroom 票 01), 全停时自动收
        sleep 1
        log "启动命令已下发, 当前状态:"
        show_status
        log "数据验证: ros2 topic hz /sensing/lidar/front/pointcloud_raw_ex"
        log "          ros2 topic hz /sensing/imu/imu_data"
        log "          ros2 topic list | grep compressed"
        log "          ros2 topic hz /actuator"
        ;;
esac
