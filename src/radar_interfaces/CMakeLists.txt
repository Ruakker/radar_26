cmake_minimum_required(VERSION 3.8)
project(radar_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(radar_interfaces
  "msg/DartStatus.msg"
  "msg/GameStatus.msg"
  "msg/GameRobotHP.msg"
  "msg/RadarClientCmd.msg"
  "msg/RadarCustomCmd.msg"
  "msg/RadarDecision.msg"
  "msg/RadarDecisionCmd.msg"
  "msg/RadarMarkProgress.msg"
  "msg/RobotStatus.msg"
  "msg/SentryInfo.msg"
  "msg/TargetPos.msg"

  "msg/Armor.msg"
  "msg/Armors.msg"
  "msg/GimbalCmd.msg"
  "msg/Measurement.msg"
  "msg/Target.msg"

  DEPENDENCIES
    std_msgs
    geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
