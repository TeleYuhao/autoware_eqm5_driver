project(chassis_parse)
aux_source_directory(${PROJECT_SOURCE_DIR} chassis_parse_src)
add_library(${PROJECT_NAME} STATIC ${chassis_parse_src})