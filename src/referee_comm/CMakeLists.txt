cmake_minimum_required(VERSION 3.8)
project(referee_comm C CXX)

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

# RefSystem_V2 功能开关
option(REF_USE_UI "Enable UI drawing module" OFF)
option(REF_USE_ROBOTS_COMMUNICATE "Enable multi-robot communication" ON)
option(REF_USE_CUSTOM "Enable custom message (0x0308)" OFF)
option(REF_SENTRY_DECISION "Enable sentry autonomous decision" OFF)
option(REF_RADAR_DECISION "Enable radar autonomous decision" ON)
option(REF_RADAR_COORDINATE_SEND "Enable radar coordinate sending (requires REF_RADAR_DECISION)" ON)

set(REF_SYSTEM_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/RefSystem_V2)
set(REF_PLATFORM ${REF_SYSTEM_ROOT}/platform)

include_directories(
  ${REF_PLATFORM}
  ${REF_SYSTEM_ROOT}
  ${REF_SYSTEM_ROOT}/RefDrv
  ${REF_SYSTEM_ROOT}/UI
  ${REF_SYSTEM_ROOT}/Communicate
  ${REF_SYSTEM_ROOT}/Custom
  ${REF_SYSTEM_ROOT}/Decision
)

set(REF_SOURCES
  ${REF_PLATFORM}/rtthread_posix.c
  ${REF_SYSTEM_ROOT}/RefDrv/drv_CRC.c
  ${REF_SYSTEM_ROOT}/RefDrv/drv_RefReceive.c
  ${REF_SYSTEM_ROOT}/RefDrv/drv_RefSend.c
  ${REF_SYSTEM_ROOT}/UI/drv_draw_UI.c
  ${REF_SYSTEM_ROOT}/UI/drv_send_UI.c
  ${REF_SYSTEM_ROOT}/Communicate/drv_Communicate.c
  ${REF_SYSTEM_ROOT}/Custom/drv_Custom.c
  ${REF_SYSTEM_ROOT}/Custom/drv_utf.c
  ${REF_SYSTEM_ROOT}/Decision/drv_Decision_cmd.c
  ${REF_SYSTEM_ROOT}/mod_RefSystem.c
)

add_library(refsystem STATIC ${REF_SOURCES})
set_source_files_properties(${REF_SOURCES} PROPERTIES LANGUAGE C)

set(REF_DEFINITIONS __linux__)
if(REF_USE_UI)
  list(APPEND REF_DEFINITIONS REF_USE_UI)
endif()
if(REF_USE_ROBOTS_COMMUNICATE)
  list(APPEND REF_DEFINITIONS REF_USE_ROBOTS_COMMUNICATE)
endif()
if(REF_USE_CUSTOM)
  list(APPEND REF_DEFINITIONS REF_USE_CUSTOM)
endif()
if(REF_SENTRY_DECISION)
  list(APPEND REF_DEFINITIONS REF_SENTRY_DECISION)
endif()
if(REF_RADAR_DECISION)
  list(APPEND REF_DEFINITIONS REF_RADAR_DECISION)
endif()
if(REF_RADAR_COORDINATE_SEND AND REF_RADAR_DECISION)
  list(APPEND REF_DEFINITIONS REF_RADAR_COORDINATE_SEND)
endif()

target_compile_definitions(refsystem PUBLIC ${REF_DEFINITIONS})
target_link_libraries(refsystem pthread rt)

ament_auto_add_executable(virtual_referee_comm_node src/virtual_referee_comm_node.cpp)

ament_auto_add_executable(referee_comm_node
  src/referee_comm_node.cpp
  src/referee_callbacks.cpp
  src/zmq_dji_parser.cpp
  src/referee_logger.cpp
)

target_compile_definitions(referee_comm_node PRIVATE __linux__ ${REF_DEFINITIONS})
target_link_libraries(referee_comm_node
  refsystem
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
