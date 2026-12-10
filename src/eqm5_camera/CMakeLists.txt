cmake_minimum_required(VERSION 3.10)
project(eqm5_camera)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)

# ---------------------------------------------------------------------------
# 平台门控：TZTEK SDK 预编译库与 tegra NvBuf API 仅 aarch64 车机可用。
# x64 开发机跳过节点构建（纯逻辑自检走 selftest.sh，不依赖 CMake），
# 保证整仓 colcon build 在开发机畅通。
# ---------------------------------------------------------------------------
if(NOT CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  message(WARNING "eqm5_camera: 非 aarch64 平台 (${CMAKE_SYSTEM_PROCESSOR})，跳过节点构建；"
                  "纯逻辑自检请运行 bash selftest.sh")
  install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
  ament_package()
  return()
endif()

find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)

# ---------------------------------------------------------------------------
# agnocast 双路径发布开关（车测 A/B 用；缺省 OFF = 纯 DDS，行为与历史逐位一致）
#   编译期：colcon build --cmake-args -DEQM5_AGNOCAST=ON（或 env EQM5_AGNOCAST=1）
#   运行期：ENABLE_AGNOCAST=1 逐节点选择（agnocast_runtime_enabled()）
#   ⚠ 改动本开关后必须 rm -rf build/eqm5_camera——票 08 实证：wrapper 导出变化
#     不触发下游重新 configure，不清缓存会用旧配置链接
# ---------------------------------------------------------------------------
set(EQM5_AGNOCAST_DEFAULT OFF)
if(DEFINED ENV{EQM5_AGNOCAST} AND NOT "$ENV{EQM5_AGNOCAST}" STREQUAL "0")
  set(EQM5_AGNOCAST_DEFAULT ON)
endif()
option(EQM5_AGNOCAST "编译 agnocast 发布路径（需车端 autoware_agnocast_wrapper）" ${EQM5_AGNOCAST_DEFAULT})
if(EQM5_AGNOCAST)
  find_package(autoware_agnocast_wrapper REQUIRED)
  find_package(agnocastlib REQUIRED)
endif()

# ---------------------------------------------------------------------------
# TZTEK SDK（vendored，见 sdk/）：构建期与运行期都在车机上，按 /proc/version
# 选编解码库版本（jp5/jp6），与旧 Makefile 口径一致。
# ---------------------------------------------------------------------------
set(SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/sdk")
file(READ /proc/version SDK_PROC_VERSION)
if(SDK_PROC_VERSION MATCHES "jp5")
  set(CODEC_DIR jp5)
elseif(SDK_PROC_VERSION MATCHES "jp6")
  set(CODEC_DIR jp6)
else()
  set(CODEC_DIR "")
  message(WARNING "eqm5_camera: /proc/version 未识别 jp5/jp6，编解码库回退 sdk/lib 顶层")
endif()

if(CODEC_DIR)
  set(JPEGENC_LIB "${SDK_DIR}/lib/codec_so/${CODEC_DIR}/libjpegenc.so")
else()
  set(JPEGENC_LIB "${SDK_DIR}/lib/libjpegenc.so")
endif()

add_library(tztek_camera_component SHARED
  src/tztek_camera_node.cpp
  src/camera_publish.cpp
  src/mgr_camear.cpp
  src/mgr_camear_jpegenc.cpp
  src/mgr_camear_raw.cpp
  src/v4l2cam.cpp
  src/NvBufSurface.cpp
)

target_include_directories(tztek_camera_component PRIVATE
  include
  include/eqm5_camera
  src
  "${SDK_DIR}/inc"
  "${SDK_DIR}/inc/libyuv"
)
target_compile_definitions(tztek_camera_component PRIVATE TZTEK_V4L2_DMA)
target_compile_options(tztek_camera_component PRIVATE -Wall -Wextra)

# JetPack Multimedia API（NvJpegEncoder.h）：存在时启用 VIC + NvJPEGEncoder 全硬件
# DMABUF 零拷贝编码路径；NvJPEGEncoder 符号已由 vendored libjpegenc.so 导出，无需
# 重复编译 NvJpegEncoder.cpp（避免重复符号）。缺失时回退 libyuv + libjpegenc。
find_path(JETSON_MMAPI_INCLUDE_DIR
  NAMES NvJpegEncoder.h
  PATHS /usr/src/jetson_multimedia_api/include
  NO_DEFAULT_PATH
)
if(JETSON_MMAPI_INCLUDE_DIR)
  target_include_directories(tztek_camera_component PRIVATE "${JETSON_MMAPI_INCLUDE_DIR}")
  if(EXISTS "${JETSON_MMAPI_INCLUDE_DIR}/libjpeg-8b")
    target_include_directories(tztek_camera_component PRIVATE "${JETSON_MMAPI_INCLUDE_DIR}/libjpeg-8b")
  endif()
  target_compile_definitions(tztek_camera_component PRIVATE EQM5_HAS_JETSON_MMAPI=1)
  message(STATUS "eqm5_camera: 检测到 ${JETSON_MMAPI_INCLUDE_DIR}/NvJpegEncoder.h，启用 HW DMABUF JPEG 路径")
else()
  message(STATUS "eqm5_camera: 未找到 NvJpegEncoder.h，compressed 链使用 libyuv + libjpegenc 回退路径")
endif()

# Jetson NvBuf 多媒体库：TZTEK 宿主系统在 .../tegra/，clean JetPack 容器镜像
# （autoware-dev:clean-jp62）在 .../nvidia/（ADR-0002 容器化），两处候选都找
find_library(NVBUFSURFACE_LIB nvbufsurface
  PATHS /usr/lib/aarch64-linux-gnu/tegra /usr/lib/aarch64-linux-gnu/nvidia)
find_library(NVBUFSURFTRANSFORM_LIB nvbufsurftransform
  PATHS /usr/lib/aarch64-linux-gnu/tegra /usr/lib/aarch64-linux-gnu/nvidia)
if(NOT NVBUFSURFACE_LIB OR NOT NVBUFSURFTRANSFORM_LIB)
  message(FATAL_ERROR "未找到 Jetson NvBuf 库（tegra/ 与 nvidia/ 目录均无, JetPack 多媒体层缺失?）")
endif()

target_link_libraries(tztek_camera_component
  "${SDK_DIR}/lib/libgeaccam.so"
  "${SDK_DIR}/lib/libyuv.so"
  "${JPEGENC_LIB}"
  -lpthread -ldl -lrt -lm
  "${NVBUFSURFACE_LIB}"
  "${NVBUFSURFTRANSFORM_LIB}"
)
ament_target_dependencies(tztek_camera_component
  rclcpp rclcpp_components sensor_msgs ament_index_cpp)
if(EQM5_AGNOCAST)
  target_include_directories(tztek_camera_component SYSTEM PRIVATE
    ${autoware_agnocast_wrapper_INCLUDE_DIRS}
    ${agnocastlib_INCLUDE_DIRS})
  target_link_libraries(tztek_camera_component
    ${agnocastlib_LIBRARIES} autoware_agnocast_wrapper agnocast)
  target_link_directories(tztek_camera_component PRIVATE
    ${autoware_agnocast_wrapper_DIR}/../../../lib
    ${agnocastlib_DIR}/../../../lib)
  target_compile_definitions(tztek_camera_component PRIVATE
    EQM5_AGNOCAST_ENABLED=1 USE_AGNOCAST_ENABLED)
  message(STATUS "eqm5_camera: agnocast 发布路径已编译（运行期 ENABLE_AGNOCAST=1 启用）")
endif()

# 组件注册：兼容独立容器或后续按需迁入 Agnocast 容器（严禁与下游 pointcloud_container 混装）
if(EQM5_AGNOCAST)
  set(ENV{ENABLE_AGNOCAST} "1")
  autoware_agnocast_wrapper_register_node(tztek_camera_component
    PLUGIN "eqm5_camera::TztekCameraNode"
    EXECUTABLE tztek_camera_component_node)
  unset(ENV{ENABLE_AGNOCAST})
else()
  rclcpp_components_register_node(tztek_camera_component
    PLUGIN "eqm5_camera::TztekCameraNode"
    EXECUTABLE tztek_camera_component_node
  )
endif()

# 保留独立可执行入口（带 SDK stdout 重定向与启动期硬件初始化退出码检查）
add_executable(tztek_camera_node
  src/tztek_camera_node_main.cpp
)
target_include_directories(tztek_camera_node PRIVATE
  include
  include/eqm5_camera
  src
  "${SDK_DIR}/inc"
)
target_compile_definitions(tztek_camera_node PRIVATE TZTEK_V4L2_DMA)
target_compile_options(tztek_camera_node PRIVATE -Wall -Wextra)
target_link_libraries(tztek_camera_node tztek_camera_component)
ament_target_dependencies(tztek_camera_node rclcpp sensor_msgs)

# 运行期库解析：安装树内相对路径（lib/ → share/eqm5_camera/sdk 与 lib/eqm5_camera/ → share/eqm5_camera/sdk），
# dlopen（sensorlib/codec）同时由 launch 注入 LD_LIBRARY_PATH 兜底，二者都不碰 /usr/lib
set(SDK_LIB_INSTALL_RPATH
  "$ORIGIN"
  "$ORIGIN/../share/${PROJECT_NAME}/sdk/lib"
  "$ORIGIN/../share/${PROJECT_NAME}/sdk/lib/sensorlib")
set(SDK_EXEC_INSTALL_RPATH
  "$ORIGIN"
  "$ORIGIN/.."
  "$ORIGIN/../../share/${PROJECT_NAME}/sdk/lib"
  "$ORIGIN/../../share/${PROJECT_NAME}/sdk/lib/sensorlib")
if(CODEC_DIR)
  list(APPEND SDK_LIB_INSTALL_RPATH "$ORIGIN/../share/${PROJECT_NAME}/sdk/lib/codec_so/${CODEC_DIR}")
  list(APPEND SDK_EXEC_INSTALL_RPATH "$ORIGIN/../../share/${PROJECT_NAME}/sdk/lib/codec_so/${CODEC_DIR}")
endif()
set_target_properties(tztek_camera_component PROPERTIES
  INSTALL_RPATH "${SDK_LIB_INSTALL_RPATH}"
  BUILD_RPATH "${SDK_DIR}/lib;${SDK_DIR}/lib/sensorlib"
)
set_target_properties(tztek_camera_node PROPERTIES
  INSTALL_RPATH "${SDK_EXEC_INSTALL_RPATH}"
  BUILD_RPATH "${SDK_DIR}/lib;${SDK_DIR}/lib/sensorlib"
)

install(TARGETS tztek_camera_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS tztek_camera_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY sdk/lib DESTINATION share/${PROJECT_NAME}/sdk)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
# scripts 随包安装(rt_demote_watchdog.sh 由 camera.launch.py 拉起),保留可执行位
install(DIRECTORY scripts/ DESTINATION share/${PROJECT_NAME}/scripts USE_SOURCE_PERMISSIONS)
install(DIRECTORY include/ DESTINATION include)

ament_package()
