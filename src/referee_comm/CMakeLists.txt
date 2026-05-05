cmake_minimum_required(VERSION 3.8)
project(referee_comm)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# find dependencies
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/rmec_public_lib/drv_CRC.c
  src/rmec_public_lib/mod_RefSystem.c
)

target_include_directories(${PROJECT_NAME} PUBLIC 
  include/${PROJECT_NAME}/rmec_public_lib
)

ament_auto_add_executable(virtual_referee_comm_node src/virtual_referee_comm_node.cpp)
ament_auto_add_executable(referee_comm_node
  src/referee_comm_node.cpp
  src/serial_port.cpp
  src/referee_callbacks.cpp
)

target_link_libraries(referee_comm_node
  ${PROJECT_NAME}
  zmq
)

install(TARGETS 
  referee_comm_node 
  virtual_referee_comm_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
