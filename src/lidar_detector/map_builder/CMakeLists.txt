cmake_minimum_required(VERSION 3.8)
project(map_builder)

set(CMAKE_BUILD_TYPE "RELEASE")

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
find_package(PCL REQUIRED COMPONENTS common filters)

set(MAP_BUILDER_NODE "map_builder")
file(GLOB_RECURSE MAP_BUILDER_NODE_SRCS "src/*.cpp")

ament_auto_add_library(${MAP_BUILDER_NODE} SHARED
  ${MAP_BUILDER_NODE_SRCS}
)

target_link_libraries(${MAP_BUILDER_NODE} ${PCL_LIBRARIES})

rclcpp_components_register_node(${MAP_BUILDER_NODE}
  PLUGIN "tdt_radar::MapBuilder"
  EXECUTABLE ${MAP_BUILDER_NODE}_node
)

target_link_libraries(${MAP_BUILDER_NODE}_node ${PCL_LIBRARIES})

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}/
)

ament_auto_package()
