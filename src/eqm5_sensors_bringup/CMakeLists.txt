cmake_minimum_required(VERSION 3.8)
project(eqm5_sensors_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
