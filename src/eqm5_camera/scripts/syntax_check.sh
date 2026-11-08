#!/usr/bin/env bash
# =============================================================================
# eqm5_camera 节点源码 x64 语法守卫：用本机 ROS Humble 头对 src/*.cpp 做
# -fsyntax-only（抓签名/成员/ vexing parse 类错误），不链接 SDK，无 aarch64 也能跑。
#
# ⚠️ include 集必须用精确的包目录，不能 -I/opt/ros/humble/include/*：
#    dds/features.h 与 glibc features.h 同名，粗暴 glob 会毒化全部 glibc 特性宏。
#    完整编译仍以车机 colcon build 为准（SDK 链接仅 aarch64）。
# =============================================================================
set -u
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

[ -d /opt/ros/humble ] || { echo "SKIP: 未找到 /opt/ros/humble，跳过语法守卫"; exit 0; }
set +u
source /opt/ros/humble/setup.bash
set -u

PKGS="rclcpp rcutils rmw rcl rcl_yaml_param_parser rosidl_runtime_c rosidl_runtime_cpp \
rosidl_typesupport_interface rosidl_typesupport_cpp rcpputils builtin_interfaces tracetools \
rcl_interfaces libstatistics_collector statistics_msgs sensor_msgs std_msgs ament_index_cpp"
INC=""
for p in $PKGS; do
    [ -d "/opt/ros/humble/include/$p" ] && INC="$INC -I/opt/ros/humble/include/$p"
done

FAIL=0
for f in "$DIR"/src/*.cpp; do
    if ! g++ -fsyntax-only -std=c++17 -Wall -Wextra -DTZTEK_V4L2_DMA $INC \
        -I"$DIR/include" -I"$DIR/include/eqm5_camera" -I"$DIR/src" \
        -I"$DIR/sdk/inc" -I"$DIR/sdk/inc/libyuv" "$f" 2>/tmp/eqm5_camera_synerr.$$; then
        FAIL=$((FAIL + 1))
        echo "=== FAIL: $f"
        head -15 "/tmp/eqm5_camera_synerr.$$"
    fi
done
rm -f "/tmp/eqm5_camera_synerr.$$"
[ "$FAIL" -eq 0 ] && echo "eqm5_camera 语法守卫: src/*.cpp 全部通过"
exit "$FAIL"
