cmake_minimum_required(VERSION 3.20)
project(vanjee_common)

find_package(autoware_cmake REQUIRED)
autoware_package()

add_library(vanjee_common INTERFACE)

target_include_directories(
  vanjee_common
  INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
            $<INSTALL_INTERFACE:include>)
target_link_libraries(vanjee_common INTERFACE nebula_core_common::nebula_core_common)

install(TARGETS vanjee_common EXPORT export_vanjee_common)
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION include/${PROJECT_NAME})

ament_export_targets(export_vanjee_common)
ament_export_dependencies(nebula_core_common)

ament_package()
