cmake_minimum_required(VERSION 3.8)
project(camera_driver)

## Use C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/camera_driver_node.cpp
  src/camera_driver.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
include/camera_driver
hikSDK/include
${OpenCV_INCLUDE_DIRS}
)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  set(HIK_SDK_LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/hikSDK/lib/64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  set(HIK_SDK_LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/hikSDK/lib/aarch64)
else()
  message(FATAL_ERROR "Unsupport host system architecture: ${CMAKE_HOST_SYSTEM_PROCESSOR}!")
endif()

target_link_directories(${PROJECT_NAME} PRIVATE ${HIK_SDK_LIB_DIR})

# Keep Hik SDK runtime libs private to this package to avoid polluting
# global LD_LIBRARY_PATH for other ROS2 packages.
install(
  DIRECTORY ${HIK_SDK_LIB_DIR}/
  DESTINATION lib/${PROJECT_NAME}/hiksdk
)

set(HIK_RUNTIME_RPATH "$ORIGIN;$ORIGIN/..;$ORIGIN/hiksdk;$ORIGIN/${PROJECT_NAME}/hiksdk")

set_target_properties(${PROJECT_NAME} PROPERTIES
  BUILD_RPATH "${HIK_SDK_LIB_DIR}"
  INSTALL_RPATH "${HIK_RUNTIME_RPATH}"
  INSTALL_RPATH_USE_LINK_PATH FALSE
)

target_link_libraries(${PROJECT_NAME}
  FormatConversion
  MediaProcess
  MvCameraControl
  MVRender
  MvUsb3vTL
  ${OpenCV_LIBS}
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_components
  cv_bridge
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN camera_driver::CameraDriverNode
  EXECUTABLE ${PROJECT_NAME}_node
)

set_target_properties(${PROJECT_NAME}_node PROPERTIES
  BUILD_RPATH "${HIK_SDK_LIB_DIR}"
  INSTALL_RPATH "${HIK_RUNTIME_RPATH}"
  INSTALL_RPATH_USE_LINK_PATH FALSE
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright
    ament_cmake_cpplint
    ament_cmake_uncrustify
  )
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  config
  launch
)
