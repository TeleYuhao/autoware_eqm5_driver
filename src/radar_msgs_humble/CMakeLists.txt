cmake_minimum_required(VERSION 3.10)
cmake_policy(SET CMP0057 NEW)
project(radar_msgs_humble)
set(CMAKE_BUILD_TYPE "Release")

find_package(rclcpp REQUIRED)
if(rclcpp_FOUND)
  message(=============================================================)
  message("-- ROS2 Found. ROS2 Support is turned On.")
  message(=============================================================)
  add_definitions(-DROS2_FOUND)

  find_package(ament_cmake REQUIRED)
  find_package(rosidl_default_generators REQUIRED)
  find_package(std_msgs REQUIRED)

  rosidl_generate_interfaces(${PROJECT_NAME}
    msg/Sensorradar.msg
    msg/Radarobject.msg
    DEPENDENCIES std_msgs
  )

  install(DIRECTORY msg/
    DESTINATION share/${PROJECT_NAME}/msg
  )

  ament_export_include_directories(include)

  ament_export_dependencies(rosidl_default_runtime)
  ament_export_dependencies(std_msgs)
  ament_package()


else()

  find_package(rclcpp REQUIRED)
  if(roscpp_FOUND)
    add_definitions(-DROS1_FOUND)
    find_package(catkin REQUIRED COMPONENTS
      roscpp
      rospy
      std_msgs
      message_generation
    )

    add_message_files(
      DIRECTORY msg
      FILES
      sensorradar.msg
      radarobject.msg
    )

    generate_messages(DEPENDENCIES std_msgs)

    catkin_package(
      CATKIN_DEPENDS message_runtime std_msgs
    )
  endif(roscpp_FOUND)

  endif(rclcpp_FOUND)

