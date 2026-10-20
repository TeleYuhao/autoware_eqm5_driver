cmake_minimum_required(VERSION 3.20)
project(nebula_vanjee)

find_package(autoware_cmake REQUIRED)
autoware_package()

option(VANJEE_BUILD_FULL_WRAPPER
  "Build the full ROS wrapper (requires diagnostic_updater + rosbag2_storage + libpng++)" ON)

# 最小依赖版节点：仅 rclcpp 核心 + sensor_msgs/std_msgs/nebula_msgs，
# 可在任意源码编译的 Humble 环境编译（上车保底，见 DEPLOYMENT.md 阶段 0）。
add_executable(vanjee_ros_wrapper_minimal src/vanjee_ros_wrapper_minimal.cpp)
target_link_libraries(
  vanjee_ros_wrapper_minimal
  PRIVATE vanjee_decoders::vanjee_decoders vanjee_hw_interfaces::vanjee_hw_interfaces
          nebula_core_common::nebula_core_common)
ament_target_dependencies(
  vanjee_ros_wrapper_minimal
  PUBLIC nebula_msgs rclcpp sensor_msgs std_msgs ament_index_cpp)

if(VANJEE_BUILD_FULL_WRAPPER)
  # ROS wrapper component（完整版：诊断 + aw_points_ex + component 化）
  add_library(vanjee_ros_wrapper SHARED src/vanjee_ros_wrapper.cpp)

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

  rclcpp_components_register_node(vanjee_ros_wrapper PLUGIN "nebula::ros::VanjeeRosWrapper"
                                  EXECUTABLE vanjee_ros_wrapper_node)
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
endif()

ament_package()
