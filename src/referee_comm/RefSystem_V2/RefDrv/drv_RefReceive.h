#ifndef __MOD_REFRECEIVE_H__
#define __MOD_REFRECEIVE_H__

#if defined   __arm__
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include <string.h>
#include <stddef.h>
#define TICK_PER_SECOND 1000

#elif defined _WIN32
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <stddef.h>
#include <time.h>
#define rt_tick_t uint32_t
#define rt_device_t void*
#define rt_size_t uint32_t
#define rt_err_t long 
#define TICK_PER_SECOND 1000

#elif defined __linux__
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <stddef.h>
#include <time.h>
/* rt_tick_t, rt_device_t, rt_size_t, rt_err_t are provided by rtthread_posix.h via HRef_ID.h */
#define TICK_PER_SECOND 1000

/* Must be BEFORE HRef_ID.h so that all structs in it are packed */
#if defined __linux__ || defined _WIN32
#pragma pack(push, 1)
#define __packed  // Linux和WIN32环境下不使用__packed关键字，使用#pragma pack(push, 1)实现字节对齐
#endif

#endif

#include "HRef_ID.h"
#include "drv_CRC.h"

#define DJI_OUT_TIME 10000   //认为裁判系统有效最大数据更新时间间隔(ms)
#define Ref_OK 1
#define Ref_ERROR 0

/*位移增量计算*/
#define offset_of(type, member) ( (unsigned int)&(((type *)(0))->member) )
/*简化传参*/
#define structGet_pram(destination,Struct_name) &(destination),sizeof(destination),offset_of(DJI_Data_t,Struct_name),0,0,0
#define memberGet_parm(destination,Struct_name,member)   &(destination),sizeof(destination),offset_of(DJI_Data_t,Struct_name),offset_of(Struct_name##_t,member),0,0
#define bitGet_parm(destination,Struct_name,member,bit_start,bit_num)  &(destination),sizeof(destination),offset_of(DJI_Data_t,Struct_name),offset_of(Struct_name##_t,member),bit_start,bit_num

typedef enum
{
    //常规链路
    Index_game_state,                // 比赛状态数据
    Index_game_result,               // 比赛结果数据
    Index_game_robot_survivors,      // 比赛机器人血量数据
    Index_event_data,                // 场地事件数据
    Index_referee_warning,           // 裁判警告数据
    Index_dart_info,                 // 飞镖发射相关数据
    Index_game_robot_status,         // 机器人状态数据
    Index_power_heat_data,           // 实时功率热量数据
    Index_game_robot_pos,            // 机器人位置数据
    Index_buff_musk,                 // 机器人增益数据
    Index_robot_hurt,                // 伤害状态数据
    Index_shoot_data,                // 实时射击数据
    Index_bullet_remaining,          // 弹丸剩余发射数
    Index_rfid_status,               // 机器人RFID状态
    Index_dart_client_cmd,           // 飞镖机器人客户端数据
    Index_land_robot_location_info,  // 地面机器人位置数据   
    Index_radar_mark_data_t,         // 雷达标记数据
    Index_sentry_info,               // 哨兵自主决策数据
    Index_radar_info_t,              // 雷达自主决策信息同步
    Index_student_interactive_data,  // 机器人间交互数据
    Index_robot_command_map,         // 客户端小地图交互数据，触发发送

    //雷达链路
    Index_opponent_position_t,        // 对方机器人位置数据
    Index_opponent_health_t,          // 对方机器人血量数据
    Index_opponent_ammo_t,            // 对方机器人剩余弹药信息
    Index_opponent_team_status_t,     // 对方队伍宏观状态信息
    Index_opponent_buffs_t,           // 对方各机器人增益效果
    Index_opponent_key_t,             // 对方干扰波密钥
    refIndex_all,
} CmdIDIndex_e;//原ID不连续，因此需要用索引映射以减少空间浪费

/*------------------------------------可用结构体----------------------------------------------------------*/

// 暂存单个裁判系统数据
typedef __packed struct
{
    FrameHeader_t FrameHeader;
    uint16_t CmdID;
    __packed union
    {
        ext_game_state_t ext_game_state;                            // 0x0001
        ext_game_result_t ext_game_result;                          // 0x0002
        ext_game_robot_survivors_t ext_game_robot_survivors;        // 0x0003
        ext_event_data_t ext_event_data;                            // 0x0101
        ext_referee_warning_t ext_referee_warning;                  // 0x0104
        ext_dart_info_t ext_dart_info;                              // 0x0105
        ext_game_robot_status_t ext_game_robot_status;              // 0x0201
        ext_power_heat_data_t ext_power_heat_data;                  // 0x0202
        ext_game_robot_pos_t ext_game_robot_pos;                    // 0x0203
        ext_buff_musk_t ext_buff_musk;                              // 0x0204
        ext_robot_hurt_t ext_robot_hurt;                            // 0x0206
        ext_shoot_data_t ext_shoot_data;                            // 0x0207
        ext_bullet_remaining_t ext_bullet_remaining;                // 0x0208
        ext_rfid_status_t ext_rfid_status;                          // 0x0209
        ext_dart_client_cmd_t ext_dart_client_cmd;                  // 0x020A
        ext_ground_robot_position_t ext_ground_robot_position;      // 0x020B
        ext_radar_mark_data_t ext_radar_mark_data;                  // 0x020C
        ext_sentry_info_t ext_sentry_info;                          // 0x020D
        ext_radar_info_t ext_radar_info;                            // 0x020E
        ext_rec_user_data_t ext_rec_user_data;                      // 0x0301
        ext_robot_command_map_t ext_robot_command_map;              // 0x0303

        opponent_position_t opponent_position;                      // 0x0A01
        opponent_health_t opponent_health;                          // 0x0A02
        opponent_ammo_t opponent_ammo;                              // 0x0A03
        opponent_team_status_t opponent_team_status;                // 0x0A04
        opponent_buffs_t opponent_buffs;                            // 0x0A05
        opponent_key_t opponent_key;                                // 0x0A06
    } Data;
    uint16_t CRC16;
} Frame_t;

// 所有裁判系统数据
typedef __packed struct
{
    FrameHeader_t FrameHeader;
    uint16_t CmdID;
    ext_game_state_t ext_game_state;                            // 0x0001
    ext_game_result_t ext_game_result;                          // 0x0002
    ext_game_robot_survivors_t ext_game_robot_survivors;        // 0x0003
    ext_event_data_t ext_event_data;                            // 0x0101
    ext_referee_warning_t ext_referee_warning;                  // 0x0104
    ext_dart_info_t ext_dart_info;                              // 0x0105
    ext_game_robot_status_t ext_game_robot_status;              // 0x0201
    ext_power_heat_data_t ext_power_heat_data;                  // 0x0202
    ext_game_robot_pos_t ext_game_robot_pos;                    // 0x0203
    ext_buff_musk_t ext_buff_musk;                              // 0x0204
    ext_robot_hurt_t ext_robot_hurt;                            // 0x0206
    ext_shoot_data_t ext_shoot_data;                            // 0x0207
    ext_bullet_remaining_t ext_bullet_remaining;                // 0x0208
    ext_rfid_status_t ext_rfid_status;                          // 0x0209
    ext_dart_client_cmd_t ext_dart_client_cmd;                  // 0x020A
    ext_ground_robot_position_t ext_ground_robot_position;      // 0x020B
    ext_radar_mark_data_t ext_radar_mark_data;                  // 0x020C
    ext_sentry_info_t ext_sentry_info;                          // 0x020D
    ext_radar_info_t ext_radar_info;                            // 0x020E
    ext_rec_user_data_t ext_rec_user_data;                      // 0x0301
    ext_robot_command_map_t ext_robot_command_map;              // 0x0303

    opponent_position_t opponent_position;                      // 0x0A01
    opponent_health_t opponent_health;                          // 0x0A02
    opponent_ammo_t opponent_ammo;                              // 0x0A03
    opponent_team_status_t opponent_team_status;                // 0x0A04
    opponent_buffs_t opponent_buffs;                            // 0x0A05
    opponent_key_t opponent_key;                                // 0x0A06
} DJI_Data_t;

// 所有多机通信数据
typedef __packed struct
{
    com_opponent_position_t com_opponent_position;              // 0x01
} Com_Data_t;

#if defined __linux__ || defined _WIN32
#pragma pack(pop)
#endif

typedef enum
{
    noErr,
    lenErr,
    bufSizeErr,
    pakageLenErr,
    headErr,
    firstHeadErr,
    needPakage,
} DJI_errState_e;

typedef void (*RefData_CallBack_ptr)(void *data);       /* 协议中的ID回调 */
typedef void (*ComData_CallBack_ptr)(void *data,Ref_Robot_e sender);  /* 多机通信子ID回调 */

typedef struct
{
    rt_tick_t rec_time;  //接收时间
    rt_tick_t last_time; //上次接收时间
    float frame;        //接收频率
    RefData_CallBack_ptr RefData_CallBack; // 接收数据回调函数指针
} DataPack_info_t;//数据包处理结构体

typedef struct
{
    DataPack_info_t data_pack_info[refIndex_all]; // 各数据包状态信息
    uint32_t err_counts;
    uint32_t err_counts_pac;

    uint32_t lastT; // 检测裁判系统是否正常运行
    uint8_t isValid;
    DJI_errState_e errState;
} DJI_info_t;

typedef struct
{
    uint16_t nowLen;            /*已经有了多少字节*/
    int16_t needLen;            /*还需多少字节*/
    uint8_t flag;               // 是否需要拼包
    uint8_t data[Rec_MAX_SIZE]; /*一个完整包的最大长度存储*/
} package_t;

typedef struct
{
    uint16_t RefID[refIndex_all];
    uint8_t IDNum;
    uint32_t refTick[refIndex_all];
} RefID_t;

struct DJI_Mxg
{
    rt_device_t dev;
    rt_size_t size;
};

void Attach_Ref_rec_callback(CmdIDIndex_e CmdIDIndex,RefData_CallBack_ptr refdata_callback);
void Attach_Com_rec_callback(Com_ID_e com_id, ComData_CallBack_ptr callback);
uint32_t GetRefDataRefreshTick(CmdIDIndex_e CmdIDIndex);
uint8_t IsRefDataValid(CmdIDIndex_e CmdIDIndex,uint32_t out_time);
void getRefData(void* ptr, size_t data_size, unsigned int outer_offset, unsigned int inner_offset,uint8_t bit_start,uint8_t bit_num);

#if defined __arm__
rt_err_t Ref_Data_Receive_Init(void);
#elif defined __linux__ || defined _WIN32
void DJI_ProtocolParse(uint8_t *SrcData, uint16_t srcSize);
#endif
#endif
