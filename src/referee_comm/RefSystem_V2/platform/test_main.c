/**
 * @file test_main.c
 * @brief Minimal test to verify the POSIX adaptation layer compiles and links.
 *
 * Usage:
 *   mkdir build && cd build
 *   cmake ../platform && make
 *   ./refsystem_test /dev/ttyUSB0
 */
#include "mod_RefSystem.h"
#include <stdio.h>
#include <unistd.h>

static void on_game_robot_status(void *data)
{
    ext_game_robot_status_t *status = (ext_game_robot_status_t *)data;
    printf("[callback] robot_id=%d, HP=%d\n", status->robot_id, status->remain_HP);
}

static void on_power_heat(void *data)
{
    ext_power_heat_data_t *heat = (ext_power_heat_data_t *)data;
    printf("[callback] chassis_power_buffer=%d, 17mm_heat=%d\n",
           heat->chassis_power_buffer, heat->shooter_id1_17mm_cooling_heat);
}

int main(int argc, char *argv[])
{
    const char *dev = "/dev/ttyREFEREE";
    if (argc > 1) dev = argv[1];

    printf("RefSystem POSIX test — serial: %s\n", dev);

    /* 1. Configure serial */
    Ref_System_SetSerial(dev, 115200);

    /* 2. Register callbacks */
    Attach_Ref_rec_callback(Index_game_robot_status, on_game_robot_status);
    Attach_Ref_rec_callback(Index_power_heat_data, on_power_heat);

    /* 3. Init — open serial port and start RX thread */
    printf("Opening %s @ 115200...\n", dev);
    rt_err_t err = RefSystem_Init();
    if (err != RT_EOK) {
        fprintf(stderr, "Ref_Data_Receive_Init failed: %ld\n", err);
        return 1;
    }

    printf("Serial port open. Waiting for data...\n");

    /* 4. Main loop */
    while (1) {
        if (IsRefDataValid(Index_power_heat_data, 10000))
            printf("[status] Referee system ONLINE (power_heat valid)\n");
        else
            printf("[status] Referee system OFFLINE\n");

        if (ref_IdData.self_id != 0)
            printf("[status] self_id = %d\n", ref_IdData.self_id);

        sleep(1);
    }

    return 0;
}
