cmake_minimum_required(VERSION 3.5)
project(can_board_driver)

add_definitions(-DROS2_FOUND)
# 1. 设置 C++ 标准和编译选项
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options("-Wall" "-Wextra" "-Wpedantic")
endif()

# 2. 查找 ROS 2 基础包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(common_msgs_humble REQUIRED) # 确保你的工作空间有这个 ROS 2 版本的包

# 3. 添加子目录 (chassis_driver 内部也需要改为 ament_cmake 格式)
add_subdirectory(chassis_driver)

# 4. 定义可执行文件
add_executable(${PROJECT_NAME}_node 
  src/can_board_driver_node.cpp 
  src/can_board_driver.cpp 
  src/socket.cpp 
  src/CanbusDevice.cpp
)


# 5. 设置头文件包含路径
target_include_directories(${PROJECT_NAME}_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
  $<INSTALL_INTERFACE:include>
)

# 6. 处理依赖关系 (替代了旧的 include_directories 和 target_link_libraries 部分功能)
# ament_target_dependencies 会自动处理头文件路径和库链接
ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
  std_msgs
  sensor_msgs
  common_msgs_humble
)

# 链接你自己的子目录库
target_link_libraries(${PROJECT_NAME}_node 
  chassis_parse
)

# 7. 安装指令 (Install)
install(TARGETS ${PROJECT_NAME}_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# 8. 必须有的 ament 尾部宏
ament_package()