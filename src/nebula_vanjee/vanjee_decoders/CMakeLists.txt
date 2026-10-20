cmake_minimum_required(VERSION 3.20)
project(vanjee_decoders)

find_package(autoware_cmake REQUIRED)
autoware_package()

# Vanjee decoders
add_library(vanjee_decoders SHARED src/vanjee_driver.cpp)

target_include_directories(
  vanjee_decoders
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)

target_link_libraries(
  vanjee_decoders PUBLIC nebula_core_common::nebula_core_common vanjee_common::vanjee_common)

install(TARGETS vanjee_decoders EXPORT export_vanjee_decoders)
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY calibration DESTINATION share/${PROJECT_NAME})

ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_targets(export_vanjee_decoders)

ament_export_dependencies(nebula_core_common vanjee_common)

ament_package()
