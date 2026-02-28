/**
 * @file mod_RefSystem.c
 * @brief RoboMaster 裁判系统解析 (Linux C 纯净版)
 */

#include "referee/mod_RefSystem.h"

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <termios.h>
#include <pthread.h>
#include <sys/ioctl.h>

/* =================================================================================
 * 全局变量与配置
 * ================================================================================= */

// 如果头文件中没有定义缓冲区大小，提供默认值
#ifndef RT_SERIAL_RB_BUFSZ
#define RT_SERIAL_RB_BUFSZ 256
#endif

// 串口接收缓冲区
static uint8_t DJI_buffer[RT_SERIAL_RB_BUFSZ * 2];

// 核心数据结构
DJI_Data_t DJI_ReadData;    // 完整数据存放结构体
RefID_t refId;              // 裁判机ID结构体
static package_t package;   // 拼包相关结构体
DJI_info_t DJI_info;        // 裁判系统状态结构体

// Linux 线程与同步控制
static int serial_fd = -1;                      // 串口文件描述符
static pthread_t dji_thread_id;                 // 线程句柄
static pthread_mutex_t dji_mutex = PTHREAD_MUTEX_INITIALIZER; // 数据互斥锁
static volatile int thread_running = 0;         // 线程运行标志

// 外部 CRC 函数声明
extern uint8_t Verify_CRC8_Check_Sum(uint8_t *pchMessage, uint32_t dwLength);
extern uint8_t Verify_CRC16_Check_Sum(uint8_t *pchMessage, uint32_t dwLength);

/* =================================================================================
 * 接口函数实现
 * ================================================================================= */

void Attach_Ref_rec_callback(CmdIDIndex_e CmdIDIndex, RefData_CallBack_ptr refdata_callback)
{
    DJI_info.data_pack_info[CmdIDIndex].RefData_CallBack = refdata_callback;
}

uint8_t IsRefDataValid(CmdIDIndex_e CmdIDIndex, uint32_t out_time)
{
    if (rt_tick_get() - GetRefDataRefreshTick(CmdIDIndex) <= out_time)
        return Ref_OK;
    else
        return Ref_ERROR;
}

uint8_t ISRefValid(void)
{
    return DJI_info.isValid;
}

uint32_t GetRefDataRefreshTick(CmdIDIndex_e CmdIDIndex)
{
    return DJI_info.data_pack_info[CmdIDIndex].rec_time;
}

/**
 * @brief 线程安全地获取数据 (推荐在应用层调用此函数)
 */
void getRefData(void* ptr, size_t data_size, size_t outer_offset, size_t inner_offset, uint8_t bit_start, uint8_t bit_num)
{
    void* tempt_prt;
    uint32_t tempt_data;

    // 加锁读取，防止读到一半被写线程修改
    pthread_mutex_lock(&dji_mutex);

    tempt_prt = (char *)&DJI_ReadData + outer_offset + inner_offset;

    if (bit_num != 0)
    {
        memcpy(&tempt_data, tempt_prt, data_size);
        tempt_data = (tempt_data & (((1 << bit_num) - 1) << bit_start)) >> bit_start;
        tempt_prt = &tempt_data;
    }
    
    memcpy(ptr, tempt_prt, data_size);

    pthread_mutex_unlock(&dji_mutex);
}

/* =================================================================================
 * 内部逻辑函数
 * ================================================================================= */

static void RefDataProcess(DataPack_info_t *data_pack_info, void *data)
{
    uint32_t now_tick = rt_tick_get();
    data_pack_info->rec_time = now_tick;
    if ((now_tick - data_pack_info->last_time) != 0)
        data_pack_info->frame = TICK_PER_SECOND / (float)(now_tick - data_pack_info->last_time);
    data_pack_info->last_time = now_tick;

    if (data_pack_info->RefData_CallBack)
    {
        data_pack_info->RefData_CallBack(data);
    }
}

static void recordRefID(uint16_t ID)
{
    uint8_t flag = 0;
    for (int i = 0; i < refIndex_all; i++) {
        if (refId.RefID[i] == ID) {
            flag = 1;
            refId.refTick[i] = rt_tick_get();
        }
    }
    if (!flag) {
        if (refId.IDNum < refIndex_all)
            refId.RefID[refId.IDNum] = ID;
        refId.IDNum++;
    }
}

static void updateDJIinfo(void)
{
    if (rt_tick_get() - DJI_info.lastT > DJI_OUT_TIME)
        DJI_info.isValid = Ref_ERROR;
    else
        DJI_info.isValid = Ref_OK;
    DJI_info.lastT = rt_tick_get();
}

/* =================================================================================
 * 核心解析逻辑
 * ================================================================================= */

static void RecRefData(const Frame_t *const tempData, uint16_t PakLen, DJI_Data_t *const pRecBuf)
{
    if (Verify_CRC8_Check_Sum((uint8_t *)tempData, LEN_HEADER) &&
        Verify_CRC16_Check_Sum((uint8_t *)tempData, PakLen))
    {
        // === 临界区开始：写入全局数据 ===
        pthread_mutex_lock(&dji_mutex);

        DJI_info.errState = noErr;
        pRecBuf->FrameHeader = tempData->FrameHeader;
        pRecBuf->CmdID = tempData->CmdID;
        recordRefID(tempData->CmdID);

        switch (tempData->CmdID)
        {
        case ID_game_state:
            pRecBuf->ext_game_state = tempData->Data.ext_game_state;
            RefDataProcess(&DJI_info.data_pack_info[Index_game_state], (void *)(&pRecBuf->ext_game_state));
            break;
        case ID_game_result:
            pRecBuf->ext_game_result = tempData->Data.ext_game_result;
            RefDataProcess(&DJI_info.data_pack_info[Index_game_result], (void *)(&pRecBuf->ext_game_result));
            break;
        case ID_game_robot_survivors:
            pRecBuf->ext_game_robot_survivors = tempData->Data.ext_game_robot_survivors;
            RefDataProcess(&DJI_info.data_pack_info[Index_game_robot_survivors], (void *)(&pRecBuf->ext_game_robot_survivors));
            break;
        case ID_event_data:
            pRecBuf->ext_event_data = tempData->Data.ext_event_data;
            RefDataProcess(&DJI_info.data_pack_info[Index_event_data], (void *)(&pRecBuf->ext_event_data));
            break;
        case ID_referee_warning:
            pRecBuf->ext_referee_warning = tempData->Data.ext_referee_warning;
            RefDataProcess(&DJI_info.data_pack_info[Index_referee_warning], (void *)(&pRecBuf->ext_referee_warning));
            break;
        case ID_dart_info:
            pRecBuf->ext_dart_info = tempData->Data.ext_dart_info;
            RefDataProcess(&DJI_info.data_pack_info[Index_dart_info], (void *)(&pRecBuf->ext_dart_info));
            break;
        case ID_game_robot_state:
            pRecBuf->ext_game_robot_status = tempData->Data.ext_game_robot_status;
            RefDataProcess(&DJI_info.data_pack_info[Index_game_robot_state], (void *)(&pRecBuf->ext_game_robot_status));
            break;
        case ID_power_heat_data:
            pRecBuf->ext_power_heat_data = tempData->Data.ext_power_heat_data;
            RefDataProcess(&DJI_info.data_pack_info[Index_power_heat_data], (void *)(&pRecBuf->ext_power_heat_data));
            break;
        case ID_game_robot_pos:
            pRecBuf->ext_game_robot_pos = tempData->Data.ext_game_robot_pos;
            RefDataProcess(&DJI_info.data_pack_info[Index_game_robot_pos], (void *)(&pRecBuf->ext_game_robot_pos));
            break;
        case ID_buff_musk:
            pRecBuf->ext_buff_musk = tempData->Data.ext_buff_musk;
            RefDataProcess(&DJI_info.data_pack_info[Index_buff_musk], (void *)(&pRecBuf->ext_buff_musk));
            break;
        case ID_robot_hurt:
            pRecBuf->ext_robot_hurt = tempData->Data.ext_robot_hurt;
            RefDataProcess(&DJI_info.data_pack_info[Index_robot_hurt], (void *)(&pRecBuf->ext_robot_hurt));
            break;
        case ID_shoot_data:
            pRecBuf->ext_shoot_data = tempData->Data.ext_shoot_data;
            RefDataProcess(&DJI_info.data_pack_info[Index_shoot_data], (void *)(&pRecBuf->ext_shoot_data));
            break;
        case ID_bullet_remaining:
            pRecBuf->ext_bullet_remaining = tempData->Data.ext_bullet_remaining;
            RefDataProcess(&DJI_info.data_pack_info[Index_bullet_remaining], (void *)(&pRecBuf->ext_bullet_remaining));
            break;
        case ID_rfid_status:
            pRecBuf->ext_rfid_status = tempData->Data.ext_rfid_status;
            RefDataProcess(&DJI_info.data_pack_info[Index_rfid_status], (void *)(&pRecBuf->ext_rfid_status));
            break;
        case ID_dart_client_cmd:
            pRecBuf->ext_dart_client_cmd = tempData->Data.ext_dart_client_cmd;
            RefDataProcess(&DJI_info.data_pack_info[Index_dart_client_cmd], (void *)(&pRecBuf->ext_dart_client_cmd));
            break;
        case ID_land_robot_location_info:
            pRecBuf->ext_ground_robot_position = tempData->Data.ext_ground_robot_position;
            RefDataProcess(&DJI_info.data_pack_info[Index_land_robot_location_info], (void *)(&pRecBuf->ext_ground_robot_position));
            break;
        case ID_radar_mark_data_t:
            pRecBuf->ext_radar_mark_data = tempData->Data.ext_radar_mark_data;
            RefDataProcess(&DJI_info.data_pack_info[Index_radar_mark_data_t], (void *)(&pRecBuf->ext_radar_mark_data));
            break;
        case ID_sentry_info:
            pRecBuf->ext_sentry_info = tempData->Data.ext_sentry_info;
            RefDataProcess(&DJI_info.data_pack_info[Index_sentry_info], (void *)(&pRecBuf->ext_sentry_info));
            break;
        case ID_radar_info_t:
            pRecBuf->ext_radar_info = tempData->Data.ext_radar_info;
            RefDataProcess(&DJI_info.data_pack_info[Index_radar_info_t], (void *)(&pRecBuf->ext_radar_info));
            break;
        case ID_student_interactive_data:
            pRecBuf->ext_rec_user_data = tempData->Data.ext_rec_user_data;
            RefDataProcess(&DJI_info.data_pack_info[Index_student_interactive_data], (void *)(&pRecBuf->ext_rec_user_data));
            break;
        case ID_robot_interactive_data:
            pRecBuf->robot_interactive_data = tempData->Data.robot_interactive_data;
            RefDataProcess(&DJI_info.data_pack_info[Index_robot_interactive_data], (void *)(&pRecBuf->robot_interactive_data));
            break;
        case ID_robot_command_map:
            pRecBuf->ext_robot_command_map = tempData->Data.ext_robot_command_map;
            RefDataProcess(&DJI_info.data_pack_info[Index_robot_command_map], (void *)(&pRecBuf->ext_robot_command_map));
            break;
        case ID_robot_command_remote:
            pRecBuf->ext_robot_command_remote = tempData->Data.ext_robot_command_remote;
            RefDataProcess(&DJI_info.data_pack_info[Index_robot_command_remote], (void *)(&pRecBuf->ext_robot_command_remote));
            break;
        case ID_client_mini_map_receive:
            pRecBuf->map_robot_data = tempData->Data.map_robot_data;
            RefDataProcess(&DJI_info.data_pack_info[Index_client_mini_map_receive], (void *)(&pRecBuf->map_robot_data));
            break;
        case ID_custom_client_data_t:
            pRecBuf->custom_client_data = tempData->Data.custom_client_data;
            RefDataProcess(&DJI_info.data_pack_info[Index_custom_client_data_t], (void *)(&pRecBuf->custom_client_data));
            break;
        case ID_map_data_t:
            pRecBuf->map_data = tempData->Data.map_data;
            RefDataProcess(&DJI_info.data_pack_info[Index_map_data_t], (void *)(&pRecBuf->map_data));
            break;
        case ID_custom_data:
            pRecBuf->custom_info = tempData->Data.custom_info;
            RefDataProcess(&DJI_info.data_pack_info[Index_custom_data], (void *)(&pRecBuf->custom_info));
            break;
        case ID_robot_custom_data_t:
            pRecBuf->robot_custom_data = tempData->Data.robot_custom_data;
            RefDataProcess(&DJI_info.data_pack_info[Index_robot_custom_data_t], (void *)(&pRecBuf->robot_custom_data));
            break;
        default:
            break;
        }

        pthread_mutex_unlock(&dji_mutex);
        // === 临界区结束 ===
    }
    else
    {
        if (!package.flag)
            DJI_info.err_counts++;
        else
            DJI_info.err_counts_pac++;
    }
}

#define GetNowPackageLen(dataLen) (sizeof(FrameHeader_t) + LEN_CMDID + dataLen + LEN_TAIL)

void DJI_protocol(uint8_t *SrcData, uint16_t srcSize)
{
    uint8_t *pSrcData = SrcData;
    Frame_t *tempData;
    uint16_t length = 0;
    int16_t realSrcSize = 0;
    uint16_t nowFrameLens = 0;

    updateDJIinfo();

    // --- 拼包逻辑 ---
    if (package.flag)
    {
        DJI_info.errState = needPakage;
        if (package.needLen >= Rec_MAX_SIZE) {
            DJI_info.errState = pakageLenErr;
            return;
        }
        
        if (package.needLen <= srcSize) {
            memcpy(package.data + package.nowLen, SrcData, package.needLen);
            tempData = (Frame_t *)package.data;
            RecRefData(tempData, package.nowLen + package.needLen, &DJI_ReadData);
            package.flag = 0;
            pSrcData += package.needLen;
        } else {
            memcpy(package.data + package.nowLen, SrcData, srcSize);
            package.nowLen += srcSize;
            package.needLen -= srcSize;
            package.flag = 1;
            return;
        }
    }

    // --- 寻找帧头 ---
    while (*pSrcData != HEADER_SOF)
    {
        DJI_info.errState = firstHeadErr;
        pSrcData++;
        if (pSrcData - SrcData > srcSize - 1) {
            DJI_info.errState = headErr;
            return;
        }
    }

    realSrcSize = srcSize - (pSrcData - SrcData);
    if (realSrcSize <= 0) return;

    // --- 循环解析 ---
    while (pSrcData < SrcData + srcSize - 1)
    {
        tempData = (Frame_t *)pSrcData;
        length = tempData->FrameHeader.DataLength;

        if (length > Rec_DATA_MAX_SIZE || length == 0) {
            DJI_info.errState = lenErr;
            return;
        }

        nowFrameLens = GetNowPackageLen(length);
        if ((uint32_t)(nowFrameLens) > Rec_MAX_SIZE) {
            DJI_info.errState = bufSizeErr;
            return;
        }

        if (realSrcSize < nowFrameLens) {
            package.nowLen = realSrcSize;
            package.needLen = nowFrameLens - realSrcSize;
            if (package.needLen <= 0 || package.needLen >= Rec_DATA_MAX_SIZE) {
                package.needLen = 0;
                DJI_info.errState = pakageLenErr;
                return;
            }
            memcpy(package.data, pSrcData, realSrcSize);
            package.flag = 1;
            return;
        } else {
            package.flag = 0;
        }

        RecRefData(tempData, nowFrameLens, &DJI_ReadData);

        pSrcData += nowFrameLens;
        realSrcSize -= nowFrameLens;
        if (realSrcSize <= 0) break;
    }
}

/* =================================================================================
 * Linux 平台相关实现：串口配置、线程
 * ================================================================================= */

static int linux_serial_init(const char *device_path)
{
    int fd = open(device_path, O_RDWR | O_NOCTTY | O_SYNC);
    if (fd < 0) {
        perror("[DJI] Error opening serial port");
        return -1;
    }

    struct termios tty;
    if (tcgetattr(fd, &tty) != 0) {
        perror("[DJI] Error from tcgetattr");
        close(fd);
        return -1;
    }

    cfsetospeed(&tty, B115200);
    cfsetispeed(&tty, B115200);

    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8; // 8数据位
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~(PARENB | PARODD);          // 无校验
    tty.c_cflag &= ~CSTOPB;                     // 1停止位
    tty.c_cflag &= ~CRTSCTS;                    // 无硬件流控

    // 原始模式 (Raw Mode)
    tty.c_lflag = 0;
    tty.c_oflag = 0;
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);

    // 阻塞读取设置: 至少读到1字节才返回
    tty.c_cc[VMIN] = 1; 
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        perror("[DJI] Error from tcsetattr");
        close(fd);
        return -1;
    }
    return fd;
}

static void* DJI_Process_thread(void *parameter)
{
    printf("[DJI] Thread listening on serial port...\n");
    
    while (thread_running)
    {
        // 阻塞读取，不用担心空转占用 CPU
        ssize_t n = read(serial_fd, DJI_buffer, sizeof(DJI_buffer));
        if (n > 0)
        {
            DJI_protocol(DJI_buffer, (uint16_t)n);
        }
        else if (n < 0)
        {
             // 简单的错误过滤
             if(errno != EAGAIN && errno != EINTR) {
                // 严重错误可以尝试重连或者打印日志
                usleep(100000); 
             }
        }
    }
    return NULL;
}

/**
 * @brief 初始化裁判系统解析模块 (Linux版)
 * * @param serial_device 串口设备路径，如 "/dev/ttyUSB0"
 * @return rt_err_t RT_EOK 成功，RT_ERROR 失败
 */
rt_err_t DJI_Init(const char* serial_device)
{
    if (serial_device == NULL) return RT_ERROR;

    // 1. 初始化串口
    serial_fd = linux_serial_init(serial_device);
    if (serial_fd < 0) {
        return RT_ERROR;
    }

    // 2. 启动处理线程
    thread_running = 1;
    int ret = pthread_create(&dji_thread_id, NULL, DJI_Process_thread, NULL);
    if (ret != 0) {
        printf("[DJI] Thread creation failed\n");
        close(serial_fd);
        return RT_ERROR;
    }

    return RT_EOK;
}

/**
 * @brief 停止模块并释放资源
 */
void DJI_Stop(void)
{
    thread_running = 0;
    if (serial_fd >= 0) {
        close(serial_fd);
        serial_fd = -1;
    }
    pthread_join(dji_thread_id, NULL);
    pthread_mutex_destroy(&dji_mutex);
}