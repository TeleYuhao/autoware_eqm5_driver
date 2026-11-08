cmake_minimum_required(VERSION 3.8)
project(eqm5_ins570d)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# 协议解析核心：无 ROS 依赖，可被 selftest.sh 单独用 g++ 编译验证
add_library(ins570d_protocol STATIC src/ins570d_protocol.cpp)
target_include_directories(ins570d_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_options(ins570d_protocol PRIVATE -Wall -Wextra)

# ROS 壳：termios 串口 IO + 消息填充
add_executable(ins570d_node src/ins570d_node.cpp)
target_include_directories(ins570d_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(ins570d_node ins570d_protocol)
ament_target_dependencies(ins570d_node rclcpp sensor_msgs geometry_msgs std_msgs)
target_compile_options(ins570d_node PRIVATE -Wall -Wextra)

install(TARGETS ins570d_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS ins570d_protocol ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
# 授时门脚本装进 share：eqm5_sensors_bringup / eqm5_camera 的 launch 经包路径引用（ADR-0001）
install(PROGRAMS tools/timesync_gate.sh DESTINATION share/${PROJECT_NAME}/tools)

ament_package()
