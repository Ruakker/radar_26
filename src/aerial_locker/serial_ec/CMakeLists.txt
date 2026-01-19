cmake_minimum_required(VERSION 3.8)
project(serial_ec)

# 设置C++标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(aerial_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# 查找 Boost 库
find_package(Boost REQUIRED COMPONENTS system)

# 包含目录配置 - 修正这部分
include_directories(
  include
  ${Boost_INCLUDE_DIRS}
)

# 创建库
add_library(drv_CRC src/drv_CRC.c)
# 为C库设置包含目录
target_include_directories(drv_CRC PRIVATE 
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

add_library(drv_cmd_com src/drv_cmd_com.c)
# 为C库设置包含目录
target_include_directories(drv_cmd_com PRIVATE 
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# 链接库依赖
target_link_libraries(drv_cmd_com drv_CRC)

# 创建可执行文件
add_executable(serial_ec_node 
  src/serial_ec_node.cpp 
  src/boost_asio.cpp
)

# 为C++可执行文件设置包含目录
target_include_directories(serial_ec_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${Boost_INCLUDE_DIRS}
)

# 链接依赖
target_link_libraries(serial_ec_node 
  drv_cmd_com 
  drv_CRC
  ${Boost_LIBRARIES}
)

# 使用ament_target_dependencies（现代方式）
ament_target_dependencies(serial_ec_node 
  rclcpp 
  geometry_msgs
  aerial_interfaces
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)



if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(TARGETS
  serial_ec_node
  drv_CRC
  drv_cmd_com
  DESTINATION lib/${PROJECT_NAME}
)

# 安装头文件
install(DIRECTORY include/
  DESTINATION include/
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)
ament_package()