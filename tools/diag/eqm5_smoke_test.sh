#!/bin/bash
# eqm5_smoke_test.sh — EQM5 驱动无硬件冒烟测试(容器内运行)
# 验证目标: 驱动节点能否在容器里启动、库能否加载、预期话题是否按名出现(无数据属正常)
# 用法: bash /home/eqm5/driver/tools/diag/eqm5_smoke_test.sh [lidar|radar|ins|can|camera|all]
# 日志: /tmp/eqm5_smoke/<组件>.log
set -u

WS=/home/eqm5/driver
LOG=/tmp/eqm5_smoke
mkdir -p "$LOG"

# ROS 的 setup.bash 在 set -u 下会因 AMENT_TRACE_SETUP_FILES 等未定义变量报错, 临时关闭
set +u
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
set -u

PASS=0; FAIL=0
result(){ # result <描述> <rc>
    if [ "$2" -eq 0 ]; then echo "  ✅ $1"; PASS=$((PASS+1)); else echo "  ❌ $1"; FAIL=$((FAIL+1)); fi
}
pgrep_alive(){ pgrep -f "$1" >/dev/null 2>&1; }
wait_topic(){ # wait_topic <话题子串> <超时秒>
    local t=$1 n timeout=${2:-15}
    while [ "$timeout" -gt 0 ]; do
        n=$(ros2 topic list 2>/dev/null | grep -cE -- "$t")
        [ "$n" -gt 0 ] && return 0
        sleep 1; timeout=$((timeout-1))
    done
    return 1
}
start_comp(){ # start_comp <日志名> <pkill模式> <命令...>
    NAME=$1; PATTERN=$2; shift 2
    setsid nohup "$@" >"$LOG/$NAME.log" 2>&1 &
    echo $! >"$LOG/$NAME.pid"
}
stop_comp(){
    [ -n "${NAME:-}" ] || return 0
    if [ -f "$LOG/$NAME.pid" ]; then
        kill -TERM -- -"$(cat "$LOG/$NAME.pid")" 2>/dev/null
        sleep 2
        kill -KILL -- -"$(cat "$LOG/$NAME.pid" 2>/dev/null)" 2>/dev/null
    fi
    pkill -f "$PATTERN" 2>/dev/null
    rm -f "$LOG/$NAME.pid"
    ros2 daemon stop >/dev/null 2>&1; sleep 1   # 防僵尸 daemon 导致后续检查全盲
}

# ================================================================ INS570D (串口, 最低风险)
test_ins(){
    echo ""
    echo "═══ [1/5] INS570D (串口 /dev/ttysWK1 @115200) ═══"
    start_comp ins "ros2 launch eqm5_ins570d" \
        ros2 launch eqm5_ins570d ins570d.launch.py serial_port:=/dev/ttysWK1 baudrate:=115200
    sleep 10
    pgrep_alive "ins570d"; result "节点进程存活" $?
    ros2 node list 2>/dev/null | grep -qi "ins570d"; result "ros2 node list 可见 ins570d 节点" $?
    wait_topic "/sensing/imu" 15; result "话题 /sensing/imu/* 出现" $?
    wait_topic "/sensing/gnss/fix" 10; result "话题 /sensing/gnss/fix 出现" $?
    echo "  --- 节点实际发布话题:"; ros2 topic list 2>/dev/null | grep -E "imu|gnss" | sed 's/^/      /'
    stop_comp
}

# ================================================================ 底盘 CAN (can0)
test_can(){
    echo ""
    echo "═══ [2/5] 底盘 CAN (can_board_driver @can0, mode=0) ═══"
    echo "  (注: 总线无对端时发送帧 ACK 失败属正常现象, 本测试只验证节点/话题)"
    start_comp can "ros2 launch can_board_driver" \
        ros2 launch can_board_driver can_board_driver.launch.py control_mode:=0
    sleep 10
    pgrep_alive "can_board_driver"; result "节点进程存活" $?
    wait_topic "actuator|controll" 15; result "底盘话题 (/actuator /controllat /controllon) 出现" $?
    echo "  --- 节点实际发布话题:"; ros2 topic list 2>/dev/null | grep -vE "^/parameter|^/rosout" | sed 's/^/      /' | head -12
    echo "  --- 日志尾部:"; tail -3 "$LOG/can.log" | sed 's/^/      /'
    stop_comp
}

# ================================================================ ARS408 毫米波雷达 ×2 (can1)
test_radar(){
    echo ""
    echo "═══ [3/5] ARS408 毫米波雷达 ×2 (can1, 前0x600/后0x610) ═══"
    start_comp radar "ros2 launch pe_ars408_ros" \
        ros2 launch pe_ars408_ros ars408.launch.py
    sleep 10
    pgrep_alive "ars408"; result "节点进程存活(部分驱动无硬件会主动退出, 若此处失败看日志)" $?
    wait_topic "radar" 15; result "radar 话题出现" $?
    echo "  --- 节点实际发布话题:"; ros2 topic list 2>/dev/null | grep radar | sed 's/^/      /'
    echo "  --- 日志尾部:"; tail -3 "$LOG/radar.log" | sed 's/^/      /'
    stop_comp
}

# ================================================================ 4×Vanjee 雷达 (nebula, UDP)
test_lidar(){
    echo ""
    echo "═══ [4/5] 4×Vanjee 雷达 (nebula_vanjee, UDP@eno1) ═══"
    start_comp lidar "ros2 launch nebula_vanjee" \
        ros2 launch nebula_vanjee vanjee_eqm5_all.launch.xml
    sleep 15
    pgrep_alive "vanjee_ros_wrapper"; result "wrapper 节点进程存活" $?
    local n
    n=$(ros2 topic list 2>/dev/null | grep -c "pointcloud_raw_ex")
    [ "$n" -ge 1 ]; result "pointcloud_raw_ex 话题出现 (当前 $n 个, 接硬件后应为 4)" $?
    echo "  --- 雷达话题:"; ros2 topic list 2>/dev/null | grep "sensing/lidar" | sed 's/^/      /'
    echo "  --- 日志尾部:"; tail -3 "$LOG/lidar.log" | sed 's/^/      /'
    stop_comp
}

# ================================================================ TZTEK 相机 (eqm5_camera, 库加载预检)
test_camera(){
    echo ""
    echo "═══ [5/5] TZTEK GMSL 相机 (eqm5_camera, 库加载预检) ═══"
    echo "  (出图必须接硬件; 本环节验证 eqm5_camera vendored SDK 与容器环境兼容性)"
    local sdk_lib="$WS/src/eqm5_camera/sdk/lib"
    local codec="jp6"
    grep -q "jp5" /proc/version 2>/dev/null && codec="jp5"
    export LD_LIBRARY_PATH="${sdk_lib}:${sdk_lib}/sensorlib:${sdk_lib}/codec_so/${codec}:${LD_LIBRARY_PATH:-}"
    local cam_bin
    cam_bin=$(command -v ros2 >/dev/null 2>&1 && find "$WS/install/eqm5_camera" -name tztek_camera_node 2>/dev/null | head -n 1)
    if [ -n "$cam_bin" ] && ldd "$cam_bin" 2>/dev/null | grep -q "not found"; then
        echo "  --- 缺失的动态库:"; ldd "$cam_bin" | grep "not found" | sed 's/^/      /'
        result "tztek_camera_node 全部动态库可解析" 1
    elif [ -n "$cam_bin" ]; then
        result "tztek_camera_node 全部动态库可解析 (ldd 无 not found)" 0
    else
        echo "  (未找到已编译 tztek_camera_node, 仅检查 vendored SDK 共享库)"
    fi
    local load_fail=0 lib
    for lib in "$sdk_lib"/lib*.so "$sdk_lib"/codec_so/"$codec"/lib*.so; do
        [ -e "$lib" ] || continue
        python3 -c "import ctypes; ctypes.CDLL('$lib')" 2>/dev/null || { load_fail=1; echo "      加载失败: $lib"; }
    done
    [ "$load_fail" -eq 0 ]; result "eqm5_camera/sdk/lib/*.so 全部可加载 (ctypes dlopen)" $?
    echo "  (跳过完整启动: 无相机时采集初始化会报错, 接硬件后用 ros2 launch eqm5_camera camera.launch.py 实测)"
}

# ================================================================ main
TARGET=${1:-all}
case "$TARGET" in
    ins)    test_ins ;;
    can)    test_can ;;
    radar)  test_radar ;;
    lidar)  test_lidar ;;
    camera) test_camera ;;
    all)    test_ins; test_can; test_radar; test_lidar; test_camera ;;
    *) echo "未知组件: $TARGET (可选: lidar|radar|ins|can|camera|all)"; exit 1 ;;
esac

echo ""
echo "════════════════════════════════════"
echo "冒烟结果: ✅ $PASS 通过 / ❌ $FAIL 失败   (日志: $LOG/)"
exit $([ "$FAIL" -eq 0 ] && echo 0 || echo 1)
