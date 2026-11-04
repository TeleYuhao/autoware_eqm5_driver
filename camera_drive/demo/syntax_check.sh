#!/bin/bash
# camera_drive 语法自检：全源码 × 5 种宏组合 g++ -fsyntax-only（不产二进制）。
# 背景：Makefile 交叉编译器是 aarch64-linux-gnu-g++，真编仅限车机；本脚本让改动在
# x86 开发机就能兜住语法/头文件层错误（2026-11-04 raw 改造时引入，此前 camera_drive
# 是仓库里唯一没有自检的驱动目录）。覆盖的 5 种组合 = camera_demo/rtsps/jpegenc/ros2
# （含 raw）；SHOWIMG（要 X11/OpenCV 开发环境）与 ros1（要 noetic）遗留形态不覆盖。
# 用法：
#   开发机（默认经 autoware 开发容器跑）：bash syntax_check.sh [容器名（默认 autoware_eqm5）]
#   车机/本机有 /opt/ros/humble 时：bash syntax_check.sh -   # 直跑 g++，不经 docker
# 退出码：全过 0，任一失败 1。
set -euo pipefail

DEMO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

local_check() {
    local inc="/opt/ros/humble/include"
    local d combos=( \
        "" \
        "-DSUPPORT_JPEGENC" \
        "-DSUPPORT_RTSPS" \
        "-DSUPPORT_JPEGENC -DSUPPORT_RTSPS" \
        "-DSUPPORT_JPEGENC -DSUPPORT_ROS2" \
    )
    localincs="-I./inc -I$inc"
    for d in rclcpp rcl rcutils rmw rcl_yaml_param_parser rosidl_runtime_c rosidl_runtime_cpp \
             rosidl_typesupport_interface rcpputils builtin_interfaces tracetools rcl_interfaces \
             libstatistics_collector statistics_msgs sensor_msgs std_msgs rosidl_typesupport_cpp; do
        localincs="$localincs -I$inc/$d"
    done
    cd "$DEMO_DIR"
    local fail=0 c f out
    for c in "${combos[@]}"; do
        for f in source/*.cpp; do
            if ! out="$(g++ -fsyntax-only -std=gnu++17 $c $localincs "$f" 2>&1)"; then
                fail=1
                echo "FAIL [${c:-baseline}] $f"
                echo "$out" | head -20
            fi
        done
        echo "OK [${c:-baseline}] 全源码通过"
    done
    return "$fail"
}

docker_run() {
    local ctr="$1" tmp="/tmp/camdrive_syntax_check"
    docker exec "$ctr" rm -rf "$tmp"
    docker cp "$DEMO_DIR" "$ctr:$tmp"
    # 进容器后走同一段检查逻辑（- = 本机直跑模式）
    docker exec "$ctr" bash "$tmp/syntax_check.sh" -
    docker exec "$ctr" rm -rf "$tmp"
}

MODE="${1:-}"
if [ "$MODE" = "-" ]; then
    local_check
elif [ -n "$MODE" ]; then
    docker_run "$MODE"
elif command -v docker >/dev/null 2>&1 && docker ps --format '{{.Names}}' 2>/dev/null | grep -qx autoware_eqm5; then
    docker_run autoware_eqm5
elif [ -d /opt/ros/humble ]; then
    local_check
else
    echo "找不到 autoware_eqm5 容器，本机也无 /opt/ros/humble，无法自检" >&2
    exit 2
fi
