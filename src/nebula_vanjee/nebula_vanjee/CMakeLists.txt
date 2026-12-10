cmake_minimum_required(VERSION 3.20)
project(nebula_vanjee)

find_package(autoware_cmake REQUIRED)
autoware_package()

option(VANJEE_BUILD_FULL_WRAPPER
  "Build the full ROS wrapper (requires diagnostic_updater + rosbag2_storage + libpng++)" ON)

# 最小依赖版节点：仅 rclcpp 核心 + sensor_msgs/std_msgs/nebula_msgs，
# 可在任意源码编译的 Humble 环境编译（上车保底，见 DEPLOYMENT.md 阶段 0）。
add_executable(vanjee_ros_wrapper_minimal src/vanjee_ros_wrapper_minimal.cpp)
target_include_directories(
  vanjee_ros_wrapper_minimal
  PRIVATE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(
  vanjee_ros_wrapper_minimal
  PRIVATE vanjee_decoders::vanjee_decoders vanjee_hw_interfaces::vanjee_hw_interfaces
          nebula_core_common::nebula_core_common)
ament_target_dependencies(
  vanjee_ros_wrapper_minimal
  PUBLIC nebula_msgs rclcpp sensor_msgs std_msgs ament_index_cpp)

if(VANJEE_BUILD_FULL_WRAPPER)
  # ---------------------------------------------------------------------------
  # agnocast 双路径发布开关（vanjee_points → pointcloud_raw_ex 感知输入跳；
  # 缺省 OFF = 纯 DDS，行为与历史逐位一致）
  #   编译期：colcon build --cmake-args -DEQM5_AGNOCAST=ON（或 env EQM5_AGNOCAST=1）
  #   运行期：ENABLE_AGNOCAST=1（wrapper use_agnocast() 内部判定）
  #   ⚠ 改动本开关后必须 rm -rf build/nebula_vanjee——票 08 实证：wrapper 导出
  #     变化不触发下游重新 configure，不清缓存会用旧配置链接
  #   仅完整 wrapper 接入（minimal 版保持最小依赖，上车保底形态不引 wrapper）
  # ---------------------------------------------------------------------------
  set(EQM5_AGNOCAST_DEFAULT OFF)
  if(DEFINED ENV{EQM5_AGNOCAST} AND NOT "$ENV{EQM5_AGNOCAST}" STREQUAL "0")
    set(EQM5_AGNOCAST_DEFAULT ON)
  endif()
  option(EQM5_AGNOCAST "编译 vanjee_points agnocast 发布路径（需 autoware_agnocast_wrapper）" ${EQM5_AGNOCAST_DEFAULT})

  # ROS wrapper component（完整版：诊断 + aw_points_ex + component 化）
  add_library(vanjee_ros_wrapper SHARED src/vanjee_ros_wrapper.cpp)

  if(EQM5_AGNOCAST)
    find_package(autoware_agnocast_wrapper REQUIRED)
    find_package(agnocastlib REQUIRED)
    # 接线姿势抄自上游 autoware_cuda_pointcloud_preprocessor（0.53 agnocast 使能构建）
    target_include_directories(vanjee_ros_wrapper SYSTEM PRIVATE
      ${autoware_agnocast_wrapper_INCLUDE_DIRS}
      ${agnocastlib_INCLUDE_DIRS})
    target_link_libraries(vanjee_ros_wrapper PRIVATE
      ${agnocastlib_LIBRARIES} autoware_agnocast_wrapper agnocast)
    # 裸名 -l 链接需要 lib 搜索路径（install 树 lib 与 share 同级）
    target_link_directories(vanjee_ros_wrapper PRIVATE
      ${autoware_agnocast_wrapper_DIR}/../../../lib
      ${agnocastlib_DIR}/../../../lib)
    # USE_AGNOCAST_ENABLED 放行 wrapper 头（其 publisher.hpp 全文在该宏内）；
    # EQM5_AGNOCAST_ENABLED 是本仓自研传输工厂的门（vanjee_agnocast_transport.hpp）
    target_compile_definitions(vanjee_ros_wrapper PRIVATE
      EQM5_AGNOCAST_ENABLED=1 USE_AGNOCAST_ENABLED)
    message(STATUS "nebula_vanjee: vanjee_points agnocast 发布路径已编译（运行期 ENABLE_AGNOCAST=1 启用）")
  endif()

  target_include_directories(
    vanjee_ros_wrapper
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
           $<INSTALL_INTERFACE:include>)

  target_link_libraries(
    vanjee_ros_wrapper
    PUBLIC diagnostic_updater::diagnostic_updater
           vanjee_decoders::vanjee_decoders
           vanjee_hw_interfaces::vanjee_hw_interfaces
           nebula_core_ros::nebula_core_ros)

  ament_target_dependencies(
    vanjee_ros_wrapper
    PUBLIC
    ament_index_cpp
    diagnostic_msgs
    nebula_msgs
    rclcpp
    rclcpp_components
    sensor_msgs
    std_msgs)

  if(EQM5_AGNOCAST)
    # wrapper 的 switchable main：agnocast 上下文初始化（wrapper init）+ 按
    # ENABLE_AGNOCAST env 运行期切换 agnocast/rclcpp executor。宏在编译期读
    # env 决定 agnocast 侧接线，故编译时临时置位（运行期仍由 launch 环境决定）
    set(ENV{ENABLE_AGNOCAST} "1")
    autoware_agnocast_wrapper_register_node(vanjee_ros_wrapper
      PLUGIN "nebula::ros::VanjeeRosWrapper"
      EXECUTABLE vanjee_ros_wrapper_node)
    unset(ENV{ENABLE_AGNOCAST})
  else()
    rclcpp_components_register_node(vanjee_ros_wrapper PLUGIN "nebula::ros::VanjeeRosWrapper"
                                    EXECUTABLE vanjee_ros_wrapper_node)
  endif()
endif()

# Standalone packet inspector (no ROS dependencies)
add_executable(
  vanjee_packet_inspector
  tools/vanjee_packet_inspector.cpp)
target_link_libraries(
  vanjee_packet_inspector
  PRIVATE vanjee_decoders::vanjee_decoders vanjee_common::vanjee_common)

install(
  TARGETS vanjee_ros_wrapper_minimal vanjee_packet_inspector
  RUNTIME DESTINATION lib/${PROJECT_NAME})

if(VANJEE_BUILD_FULL_WRAPPER)
  install(
    TARGETS vanjee_ros_wrapper
    EXPORT export_vanjee_ros_wrapper
    LIBRARY DESTINATION lib)
  install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION include/${PROJECT_NAME})
  ament_export_include_directories("include/${PROJECT_NAME}")
  ament_export_targets(export_vanjee_ros_wrapper)
endif()

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(nebula_msgs rclcpp sensor_msgs std_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_vanjee_packet tests/test_vanjee_packet.cpp)
  target_link_libraries(
    test_vanjee_packet
    vanjee_decoders::vanjee_decoders vanjee_common::vanjee_common)

  ament_add_gtest(test_vanjee_decoder_760 tests/test_vanjee_decoder_760.cpp)
  target_link_libraries(
    test_vanjee_decoder_760
    vanjee_decoders::vanjee_decoders vanjee_common::vanjee_common)

  ament_add_gtest(test_vanjee_decoder_750 tests/test_vanjee_decoder_750.cpp)
  target_link_libraries(
    test_vanjee_decoder_750
    vanjee_decoders::vanjee_decoders vanjee_common::vanjee_common)
  target_compile_definitions(
    test_vanjee_decoder_750
    PRIVATE VANJEE_DECODERS_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../vanjee_decoders"
            NEBULA_VANJEE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")

  ament_add_gtest(test_vanjee_hw_interface tests/test_vanjee_hw_interface.cpp)
  target_link_libraries(
    test_vanjee_hw_interface
    vanjee_hw_interfaces::vanjee_hw_interfaces
    vanjee_decoders::vanjee_decoders
    vanjee_common::vanjee_common)
  target_compile_definitions(
    test_vanjee_hw_interface
    PRIVATE VANJEE_DECODERS_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../vanjee_decoders"
            NEBULA_VANJEE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")

  if(VANJEE_BUILD_FULL_WRAPPER)
    ament_add_gtest(test_vanjee_ros_wrapper tests/test_vanjee_ros_wrapper.cpp)
    target_link_libraries(
      test_vanjee_ros_wrapper
      vanjee_ros_wrapper
      vanjee_hw_interfaces::vanjee_hw_interfaces
      vanjee_decoders::vanjee_decoders
      vanjee_common::vanjee_common)
    ament_target_dependencies(
      test_vanjee_ros_wrapper
      rclcpp
      nebula_msgs
      sensor_msgs)
    target_compile_definitions(
      test_vanjee_ros_wrapper
      PRIVATE VANJEE_DECODERS_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../vanjee_decoders"
              NEBULA_VANJEE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")

    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(test_vanjee_launch tests/test_vanjee_launch.py)
  endif()
endif()

ament_package()
