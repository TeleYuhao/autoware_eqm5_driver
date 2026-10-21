cmake_minimum_required(VERSION 3.10)
project(eqm5_ars408)

# JP5 车机 GCC9：锁定 C++17 子集
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(radar_msgs_humble REQUIRED)
find_package(autoware_sensing_msgs REQUIRED)
find_package(Threads REQUIRED)

add_executable(ars408_node
  src/main.cpp
  src/decoder/ars408_decoder.cpp
  src/hw_interface/can_interface.cpp
  src/hw_interface/udp_can_interface.cpp
  src/hw_interface/transport.cpp
  src/ros_wrapper/ars408_node.cpp
)
target_include_directories(ars408_node PRIVATE include)
ament_target_dependencies(ars408_node rclcpp radar_msgs_humble autoware_sensing_msgs)
target_link_libraries(ars408_node Threads::Threads)

install(TARGETS ars408_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
