cmake_minimum_required(VERSION 3.10)
project(RefSystem_V2 C)

set(CMAKE_C_STANDARD 99)

# Root of the library
set(REF_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

# Include paths: platform/ first (shadows RT-Thread headers), then library root
include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}       # platform/ — provides rtthread.h, rtdevice.h, board.h
    ${REF_ROOT}                        # project root — for mod_RefSystem.h
    ${REF_ROOT}/RefDrv                 # for HRef_ID.h, drv_CRC.h, drv_RefReceive.h, drv_RefSend.h
    ${REF_ROOT}/UI                     # for drv_send_UI.h, drv_draw_UI.h
    ${REF_ROOT}/Communicate            # for drv_Communicate.h
    ${REF_ROOT}/Custom                 # for drv_Custom.h, drv_utf.h
    ${REF_ROOT}/Decision               # for drv_Decision_cmd.h
)

# Linux platform defines
add_definitions(-D__linux__)

# Source files — all modules
set(REF_SOURCES
    # POSIX adaptation layer
    ${CMAKE_CURRENT_SOURCE_DIR}/rtthread_posix.c

    # Core driver
    ${REF_ROOT}/RefDrv/drv_CRC.c
    ${REF_ROOT}/RefDrv/drv_RefReceive.c
    ${REF_ROOT}/RefDrv/drv_RefSend.c

    # UI
    ${REF_ROOT}/UI/drv_draw_UI.c
    ${REF_ROOT}/UI/drv_send_UI.c

    # Communicate
    ${REF_ROOT}/Communicate/drv_Communicate.c

    # Custom
    ${REF_ROOT}/Custom/drv_Custom.c
    ${REF_ROOT}/Custom/drv_utf.c

    # Decision (uncomment below and define REF_SENTRY_DECISION or REF_RADAR_DECISION
    #           in add_definitions if you need sentry/radar decision module)
    # ${REF_ROOT}/Decision/drv_Decision_cmd.c

    # Top-level init
    ${REF_ROOT}/mod_RefSystem.c
)

# Build as a static library
add_library(refsystem STATIC ${REF_SOURCES})

# Link pthread and rt
target_link_libraries(refsystem pthread rt)

# Example: build a simple test program (optional)
add_executable(refsystem_test ${CMAKE_CURRENT_SOURCE_DIR}/test_main.c)
target_link_libraries(refsystem_test refsystem pthread rt)
