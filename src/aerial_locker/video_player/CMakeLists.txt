cmake_minimum_required(VERSION 3.8)
project(video_player)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Threads REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_executable(${PROJECT_NAME}_node
  src/video_player_node.cpp
)

target_link_libraries(${PROJECT_NAME}_node ${OpenCV_LIBS} Threads::Threads)

ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
  sensor_msgs
  cv_bridge
  camera_info_manager
  std_msgs
)

ament_auto_package(INSTALL_TO_SHARE config launch)
