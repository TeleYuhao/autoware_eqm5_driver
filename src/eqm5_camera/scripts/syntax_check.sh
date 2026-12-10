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

PKGS="rclcpp rclcpp_components class_loader composition_interfaces rcutils rmw rcl rcl_yaml_param_parser \
rosidl_runtime_c rosidl_runtime_cpp rosidl_typesupport_interface rosidl_typesupport_cpp rcpputils \
builtin_interfaces tracetools rcl_interfaces libstatistics_collector statistics_msgs sensor_msgs \
std_msgs ament_index_cpp"
INC=""
for p in $PKGS; do
    [ -d "/opt/ros/humble/include/$p" ] && INC="$INC -I/opt/ros/humble/include/$p"
done

STUB_DIR="$(mktemp -d)"
trap 'rm -rf "$STUB_DIR" "/tmp/eqm5_camera_synerr.$$"' EXIT

FAIL=0
for f in "$DIR"/src/*.cpp; do
    if ! g++ -fsyntax-only -std=c++17 -Wall -Wextra -DTZTEK_V4L2_DMA $INC \
        -I"$DIR/include" -I"$DIR/include/eqm5_camera" -I"$DIR/src" \
        -I"$DIR/sdk/inc" -I"$DIR/sdk/inc/libyuv" "$f" 2>"/tmp/eqm5_camera_synerr.$$"; then
        FAIL=$((FAIL + 1))
        echo "=== FAIL: $f"
        head -15 "/tmp/eqm5_camera_synerr.$$"
    fi
done

# agnocast 条件分支语法守卫：用临时最小桩头覆盖 -DEQM5_AGNOCAST_ENABLED=1 编译路径
mkdir -p "$STUB_DIR/agnocast"
cat > "$STUB_DIR/agnocast/agnocast.hpp" <<'EOF'
#pragma once
#include <memory>
#include <string>
#include <utility>
#include "rclcpp/qos.hpp"
namespace agnocast {
struct PublisherOptions {};
template <typename T>
class ipc_shared_ptr {
public:
  ipc_shared_ptr() = default;
  explicit ipc_shared_ptr(std::unique_ptr<T> p) : ptr_(std::move(p)) {}
  explicit operator bool() const noexcept { return static_cast<bool>(ptr_); }
  T & operator*() const noexcept { return *ptr_; }
  T * operator->() const noexcept { return ptr_.get(); }
private:
  std::unique_ptr<T> ptr_;
};
template <typename T>
class Publisher {
public:
  using SharedPtr = std::shared_ptr<Publisher<T>>;
  ipc_shared_ptr<T> borrow_loaned_message() { return ipc_shared_ptr<T>(std::make_unique<T>()); }
  void publish(ipc_shared_ptr<T> &&) {}
};
template <typename T, typename NodeT>
typename Publisher<T>::SharedPtr create_publisher(
  NodeT *, const std::string &, const rclcpp::QoS &, const PublisherOptions & = PublisherOptions{})
{
  return std::make_shared<Publisher<T>>();
}
}  // namespace agnocast
EOF

for f in "$DIR/src/mgr_camear_raw.cpp" "$DIR/src/mgr_camear_jpegenc.cpp"; do
    if ! g++ -fsyntax-only -std=c++17 -Wall -Wextra -DTZTEK_V4L2_DMA -DEQM5_AGNOCAST_ENABLED=1 \
        $INC -I"$STUB_DIR" -I"$DIR/include" -I"$DIR/include/eqm5_camera" -I"$DIR/src" \
        -I"$DIR/sdk/inc" -I"$DIR/sdk/inc/libyuv" "$f" 2>"/tmp/eqm5_camera_synerr.$$"; then
        FAIL=$((FAIL + 1))
        echo "=== FAIL (EQM5_AGNOCAST_ENABLED=1): $f"
        head -15 "/tmp/eqm5_camera_synerr.$$"
    fi
done

# JetPack Multimedia API 条件编译语法守卫：用最小桩头覆盖 -DEQM5_HAS_JETSON_MMAPI=1（含 Agnocast 组合）
cat > "$STUB_DIR/jpeglib.h" <<'EOF'
#pragma once
typedef enum {
  JCS_UNKNOWN,
  JCS_GRAYSCALE,
  JCS_RGB,
  JCS_YCbCr,
  JCS_CMYK,
  JCS_YCCK
} J_COLOR_SPACE;
EOF

cat > "$STUB_DIR/NvJpegEncoder.h" <<'EOF'
#pragma once
#include <cstdint>
#include "jpeglib.h"
class NvBuffer;
class NvJPEGEncoder {
public:
  static NvJPEGEncoder * createJPEGEncoder(const char * comp_name);
  ~NvJPEGEncoder();
  int encodeFromFd(
    int fd, J_COLOR_SPACE color_space, unsigned char ** out_buf,
    unsigned long & out_buf_size, int quality = 75);
  int encodeFromBuffer(
    NvBuffer & buffer, J_COLOR_SPACE color_space, unsigned char ** out_buf,
    unsigned long & out_buf_size, int quality = 75);
  void setCropRect(uint32_t left, uint32_t top, uint32_t width, uint32_t height);
  void setScaledEncodeParams(uint32_t scaled_width, uint32_t scaled_height);
};
EOF

for f in "$DIR/src/mgr_camear.cpp" "$DIR/src/mgr_camear_jpegenc.cpp"; do
    if ! g++ -fsyntax-only -std=c++17 -Wall -Wextra -DTZTEK_V4L2_DMA -DEQM5_HAS_JETSON_MMAPI=1 \
        $INC -I"$STUB_DIR" -I"$DIR/include" -I"$DIR/include/eqm5_camera" -I"$DIR/src" \
        -I"$DIR/sdk/inc" -I"$DIR/sdk/inc/libyuv" "$f" 2>"/tmp/eqm5_camera_synerr.$$"; then
        FAIL=$((FAIL + 1))
        echo "=== FAIL (EQM5_HAS_JETSON_MMAPI=1): $f"
        head -15 "/tmp/eqm5_camera_synerr.$$"
    fi
    if ! g++ -fsyntax-only -std=c++17 -Wall -Wextra -DTZTEK_V4L2_DMA \
        -DEQM5_HAS_JETSON_MMAPI=1 -DEQM5_AGNOCAST_ENABLED=1 \
        $INC -I"$STUB_DIR" -I"$DIR/include" -I"$DIR/include/eqm5_camera" -I"$DIR/src" \
        -I"$DIR/sdk/inc" -I"$DIR/sdk/inc/libyuv" "$f" 2>"/tmp/eqm5_camera_synerr.$$"; then
        FAIL=$((FAIL + 1))
        echo "=== FAIL (EQM5_HAS_JETSON_MMAPI=1 + EQM5_AGNOCAST_ENABLED=1): $f"
        head -15 "/tmp/eqm5_camera_synerr.$$"
    fi
done

[ "$FAIL" -eq 0 ] && echo "eqm5_camera 语法守卫: src/*.cpp (含 EQM5_AGNOCAST_ENABLED=1 与 EQM5_HAS_JETSON_MMAPI=1) 全部通过"
exit "$FAIL"
