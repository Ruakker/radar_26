#ifndef __MOD_REFSYSTEM_H__
#define __MOD_REFSYSTEM_H__

#if defined   __arm__
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include <string.h>
#include <stddef.h>
#define TICK_PER_SECOND 1000
#include "app_monitor.h"

#elif defined _WIN32
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <stddef.h>
#include <time.h>
#define rt_tick_t uint32_t
#define rt_tick_get clock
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
#define rt_tick_t uint32_t
// #define rt_tick_get clock
#define rt_device_t void*
#define rt_size_t uint32_t
#define rt_err_t long 
#define TICK_PER_SECOND 1000

#endif 

#include "HRef_ID.h"
#include "drv_CRC.h"

/*************************更新记录（以后裁判系统的更新记录写在这里，标明什么时候更新了什么数据，是按照哪个协议的版本更新的）********************************** */
//  2025年7月21日上午国赛出发前更新，参照7月3日发布的1.90串口协议附录，更新0x101场地事件数据，0x206伤害状态数据,0x208剩余发弹量和剩余金币，0x209机器人RFID模块状态
//  2025.10.12，参照1.90版本添补了内容，删改了少许冗余与拼写错误，为放入公共库做准备
//  2025.11.30，依据26赛季新的串口协议更改（具体信息请阅读md文件，之后的更新信息统一在md文件中记录）

/*串口协议格式 */
#define FRAME_SIZE 9          // size of frame and id   5位帧头，2位命令码，2位CRC16
#define Rec_DATA_MAX_SIZE 128 // 一次数据最大长度
#define Rec_MAX_SIZE (FRAME_SIZE + Rec_DATA_MAX_SIZE)   // 接收数据包最大长度

#define HEADER_SOF 0xA5 // 帧头

#define LEN_HEADER 5 // 帧头长度
#define LEN_CMDID 2  // 命名码长度
#define LEN_TAIL 2   // 帧尾CRC16

/*命令码数据段长度与ID*/
#define LEN_game_state 11                   // 0x0001
#define LEN_game_result 1                   // 0x0002
#define LEN_game_robot_survivors 16         // 0x0003
#define LEN_event_data 4                    // 0x0101
#define LEN_referee_warning 3               // 0x0104
#define LEN_dart_info 3                     // 0x0105
#define LEN_game_robot_status 13             // 0x0201
#define LEN_power_heat_data 14              // 0x0202
#define LEN_game_robot_pos 16               // 0x0203
#define LEN_buff_musk 8                     // 0x0204
#define LEN_robot_hurt 1                    // 0x0206
#define LEN_shoot_data 7                    // 0x0207
#define LEN_bullet_remaining 6              // 0x0208
#define LEN_rfid_status 5                   // 0x0209
#define LEN_dart_client_cmd 6               // 0x020A
#define LEN_land_robot_location_info 40     // 0x020B
#define LEN_radar_mark_data_t 2             // 0x020C
#define LEN_sentry_info 6                   // 0x020D
#define LEN_radar_info_t 1                  // 0x020E
#define LEN_student_interactive_data 118    // 0x0301
#define LEN_robot_interactive_data 30       // 0x0302
#define LEN_robot_command_map 15            // 0x0303
// #define LEN_robot_command_remote 12      // 0x0304   26赛季v1.20删除
#define LEN_client_mini_map_receive 48      // 0x0305
#define LEN_custom_client_data_t 8          // 0x0306
#define LEN_map_data_t 103                  // 0x0307
#define LEN_custom_data 34                  // 0x0308
#define LEN_robot_custom_data_t 30          // 0x0309

#define Robot_Interact_DataLen 112         // 0x0301 机器人间交互数据 包括UI 最大为112字节
#define Custom_Control_Interact_DataLen 30 // 0x0302 发送的内容数据段最大为 30 字节

#define DJI_OUT_TIME 1000    //认为裁判系统有效最大数据更新时间间隔(ms)
#define Ref_OK 1
#define Ref_ERROR 0

/*位移增量计算*/
#define offset_of(type, member) ( (unsigned int)&(((type *)(0))->member) )
/*简化传参*/
#define structGet_pram(destination,Struct_name) &(destination),sizeof(destination),offset_of(DJI_Data_t,Struct_name),0,0,0
#define memberGet_parm(destination,Struct_name,member)   &(destination),sizeof(destination),offset_of(DJI_Data_t,Struct_name),offset_of(Struct_name##_t,member),0,0
#define bitGet_parm(destination,Struct_name,member,bit_start,bit_num)  &(destination),sizeof(destination),offset_of(DJI_Data_t,Struct_name),offset_of(Struct_name##_t,member),bit_start,bit_num

/* cmd_id 命令码 ID */
typedef enum
{
    ID_game_state = 0x0001,                 // 比赛状态数据
    ID_game_result = 0x0002,                // 比赛结果数据
    ID_game_robot_survivors = 0x0003,       // 比赛机器人血量数据
    ID_event_data = 0x0101,                 // 场地事件数据
    ID_referee_warning = 0x0104,            // 裁判警告数据
    ID_dart_info = 0x0105,                  // 飞镖发射口倒计时
    ID_game_robot_status = 0x0201,           // 机器人状态数据
    ID_power_heat_data = 0x0202,            // 实时功率热量数据
    ID_game_robot_pos = 0x0203,             // 机器人位置数据
    ID_buff_musk = 0x0204,                  // 机器人增益数据
    ID_robot_hurt = 0x0206,                 // 伤害状态数据
    ID_shoot_data = 0x0207,                 // 实时射击数据
    ID_bullet_remaining = 0x0208,           // 弹丸剩余发射数
    ID_rfid_status = 0x0209,                // 机器人RFID状态
    ID_dart_client_cmd = 0x020A,            // 飞镖机器人客户端数据
    ID_land_robot_location_info=0x020B,     //地面机器人位置数据，固定以1Hz频率发送 
    ID_radar_mark_data_t=0x020C,            // 雷达标记数据
    ID_sentry_info = 0x020D,                // 哨兵自主决策数据
    ID_radar_info_t =0x020E,                //雷达自主决策信息同步，固定以1Hz频率发送 
    ID_student_interactive_data = 0x0301,   // 机器人间交互数据
    ID_robot_interactive_data = 0x0302,     // 自定义控制器交互数据接口
    ID_robot_command_map = 0x0303,          // 客户端小地图交互数据，触发发送
    // ID_robot_command_remote = 0x0304,       // 键盘、鼠标信息，通过图传串口发送
    ID_client_mini_map_receive = 0x0305,   // 客户端小地图接收信息
    ID_custom_client_data_t=0x0306,         //自定义控制器与选手端交互数据，发送方触发发送，频率上限为30Hz
    ID_map_data_t=0x0307,                   //选手端小地图接收哨兵数据，频率上限为1Hz 
    ID_custom_data = 0x0308,                // 选手端小地图接收机器人数据
    ID_robot_custom_data_t=0x0309,          //自定义控制器接收机器人数据，频率上限为10Hz 

} CmdID_e;

typedef enum
{
    Index_game_state,                // 比赛状态数据
    Index_game_result,               // 比赛结果数据
    Index_game_robot_survivors,      // 比赛机器人血量数据
    Index_event_data,                // 场地事件数据
    Index_referee_warning,           // 裁判警告数据
    Index_dart_info,                 // 飞镖发射相关数据
    Index_game_robot_status,          // 机器人状态数据
    Index_power_heat_data,           // 实时功率热量数据
    Index_game_robot_pos,            // 机器人位置数据
    Index_buff_musk,                 // 机器人增益数据
    Index_robot_hurt,                // 伤害状态数据
    Index_shoot_data,                // 实时射击数据
    Index_bullet_remaining,          // 弹丸剩余发射数
    Index_rfid_status,               // 机器人RFID状态
    Index_dart_client_cmd,           // 飞镖机器人客户端数据
    Index_land_robot_location_info,  //地面机器人位置数据   
    Index_radar_mark_data_t,         // 雷达标记数据
    Index_sentry_info,               // 哨兵自主决策数据
    Index_radar_info_t,              //雷达自主决策信息同步
    Index_student_interactive_data,  // 机器人间交互数据
    Index_robot_interactive_data,    // 自定义控制器交互数据接口
    Index_robot_command_map,         // 客户端小地图交互数据，触发发送
    // Index_robot_command_remote,      // 键盘、鼠标信息，通过图传串口发送
    Index_client_mini_map_receive,  // 客户端小地图接收信息
    Index_custom_client_data_t,      //自定义控制器与选手端交互数据，发送方触发发送，频率上限为30Hz
    Index_map_data_t,                //选手端小地图接收哨兵数据，频率上限为1Hz 
    Index_custom_data,               // 选手端小地图接收机器人数据
    Index_robot_custom_data_t,       //自定义控制器接收机器人数据，频率上限为10Hz 
    refIndex_all,

} CmdIDIndex_e;

#if defined __linux__ || defined _WIN32
#pragma pack(push, 1)
#define __packed  // Linux和WIN32环境下不使用__packed关键字，使用#pragma pack(push, 1)实现字节对齐
#endif

/* 帧头 */
typedef __packed struct
{
    uint8_t SOF;         // 数据帧起始字节
    uint16_t DataLength; // 数据帧中data的长度
    uint8_t Seq;         // 包序号
    uint8_t CRC8;        // CRC8校验

} FrameHeader_t;

/* ID: 0x0001  Byte:  11    比赛状态数据 */
typedef __packed struct 
{
    uint8_t game_type : 4;      // 比赛类型
    uint8_t game_progress : 4;  // 当前比赛阶段
}game_data_t;

typedef __packed struct
{
    game_data_t game_data;
    uint16_t stage_remain_time; // 当前阶段剩余时间
    uint64_t SyncTimeStamp;     // 机器人接收到该指令的精确Unix时间，当机载端收到有效的NTP服务器授时后生效
} ext_game_state_t;

/* ID: 0x0002  Byte:  1    比赛结果数据 */
typedef __packed struct
{
    uint8_t winner; // 0 平局 1 红方胜利 2 蓝方胜利
} ext_game_result_t;

/* ID: 0x0003  Byte:32    机器人血量数据 */
typedef __packed struct
{
    uint16_t ally_1_robot_HP; //己方 1 号英雄机器人血量，若该机器人未上场或者被罚下，则血量为 0
    uint16_t ally_2_robot_HP; //己方 2 号工程机器人血量
    uint16_t ally_3_robot_HP; //己方 3 号步兵机器人血量
    uint16_t ally_4_robot_HP; //己方 4 号步兵机器人血量
    uint16_t reserved; 
    uint16_t ally_7_robot_HP; //己方 7 号哨兵机器人血量
    uint16_t ally_outpost_HP; //己方前哨站血量
    uint16_t ally_base_HP;    //己方基地血量
} ext_game_robot_survivors_t;

/* ID: 0x0101  Byte:  4    场地事件数据 */
typedef __packed struct
{
    uint32_t event_type;
} ext_event_data_t;

/* ID: 0X0104  Byte:  3    裁判警告数据  v1.6*/
typedef __packed struct
{
    uint8_t level;              // 己方最后一次受到判罚的等级
    uint8_t offending_robot_id; // 己方最后一次受到判罚的违规机器人 ID。（如红 1 机器人 ID 为 1，蓝1 机器人 ID 为 101）
    uint8_t count;              // 己方最后一次受到判罚的违规机器人对应判罚等级的违规次数。（开局默认为 0。）
} ext_referee_warning_t;

/* ID: 0X0105  Byte:  3    飞镖信息 v1.6*/
typedef __packed struct
{
    uint8_t dart_remaining_time; // 发射口15s 倒计时
    uint16_t dart_info;          // 飞镖击打信息
} ext_dart_info_t;

/* ID: 0X0201  Byte: 13    比赛机器人状态 v1.6*/
typedef __packed struct 
{
    uint8_t mains_power_gimbal_output : 1; // 电源管理模块输出情况
    uint8_t mains_power_chassis_output : 1;
    uint8_t mains_power_shooter_output : 1;
}mains_power_t;

typedef __packed struct
{
    uint8_t robot_id;               // 机器人id 可用于进行数据校验
    uint8_t robot_level;            // 机器人等级
    uint16_t remain_HP;             // 剩余血量
    uint16_t max_HP;                // 血量上限
    uint16_t shooter_cooling_rate;  // 机器人枪口每秒冷却值
    uint16_t shooter_cooling_limit; // 机器人枪口热量上限
    uint16_t chassis_power_limit;   // 机器人底盘功率上限
    mains_power_t mains_power;
} ext_game_robot_status_t;

/* ID: 0X0202  Byte: 14    实时功率热量数据 */
typedef __packed struct
{
    uint16_t chassis_volt_reserve;                  // 底盘输出电压 单位 毫伏    1.7.0版本删除功率相关数据
    uint16_t chassis_current_reserve;               // 底盘输出电流 单位 毫安    1.7.0版本删除功率相关数据
    float chassis_power_reserve;                    // 底盘输出功率 单位 W 瓦    1.7.0版本删除功率相关数据
    uint16_t chassis_power_buffer;          // 底盘功率缓冲 单位 J 焦耳 备注：飞坡根据规则增加至 250J
    uint16_t shooter_id1_17mm_cooling_heat; // 1 号 17mm 枪口热量
    // uint16_t shooter_id2_17mm_cooling_heat; // 2 号 17mm 枪口热量    //26赛季只允许有一个17mm发射机构
    uint16_t shooter_id1_42mm_cooling_heat; // 42mm 枪口热量

} ext_power_heat_data_t;

/* ID: 0x0203  Byte: 12    机器人位置数据 v1.6*/
typedef __packed struct
{
    float x; // 位置 x 坐标，单位 m
    float y;
    float yaw; // 本机器人测速模块的朝向，单位：度。正北为 0 度
} ext_game_robot_pos_t;

/* ID: 0x0204  Byte:  4    机器人增益数据 v1.5*/
typedef __packed struct
{
    uint8_t recovery_buff;      // 机器人回血增益(百分比)
    uint16_t cooling_buff;       // 机器人枪口冷却具体值（直接值，值为 x 表示热量冷却增加 x/s）
    uint8_t defence_buff;       // 机器人防御增益
    uint8_t vulnerability_buff; // 机器人负防御增益
    uint16_t attack_buff;       // 机器人攻击增益
    uint8_t remaining_energy;  // 机器人剩余能量值反馈  bit 0-4：机器人剩余能量值反馈，以16进制标识机器人剩余能量值比例，仅在机器人剩余能量小于50%时反馈，其余默认反馈0x32。
} ext_buff_musk_t;

/* ID: 0x0206  Byte:  1    伤害状态 */
//hurt_type：
// 0：装甲模块被弹丸攻击导致扣血
// 1：装甲模块或超级电容管理模块离线导致扣血
// 5：装甲模块受到撞击导致扣血
typedef __packed struct
{
    uint8_t armor_id : 4;  // 当血量变化类型为装甲伤害，代表装甲 ID
    uint8_t hurt_type : 4; // 血量变化类型 3种
} ext_robot_hurt_status_t;

typedef __packed struct
{
    ext_robot_hurt_status_t ext_robot_hurt_status;
} ext_robot_hurt_t;

/* ID: 0x0207  Byte:  7    实时射击信息 */
typedef __packed struct
{
    uint8_t bullet_type; // 子弹类型: 1：17mm 弹丸 2：42mm 弹丸
    uint8_t shooter_id;  // 发射机构 ID
    uint8_t bullet_freq; // 子弹射频 单位 Hz
    float bullet_speed;  // 子弹射速 单位 m/s

} ext_shoot_data_t;

/* ID: 0x0208  Byte:  6    子弹剩余发射数 1.90 2025.7.21新增堡垒增益点提供的储备17mm弹丸允许发弹量*/
typedef __packed struct
{
    uint16_t bullet_remaining_num_17mm; // 17mm 子弹剩余发射数目
    uint16_t bullet_remaining_num_42mm; // 42mm 子弹剩余发射数目
    uint16_t coin_remaining_num;        // 剩余金币数量
    uint16_t projectile_allowance_fortress; //堡垒增益点提供的储备17mm弹丸允许发弹量
} ext_bullet_remaining_t;

/* ID：0X0209  Byte:  4    机器人RFID状态 */
typedef __packed struct
{
    uint32_t rfid_status;               //检测到的增益RFID卡
    uint8_t rfid_status_2;
} ext_rfid_status_t;

/* ID: 0x020A  Byte:  6   飞镖选手端指令数据  v1.6*/
typedef __packed struct
{
    uint8_t dart_launch_opening_status; // 当前飞镖发射站的状态
    uint8_t reserved;                   // 保留位
    uint16_t target_change_time;        // 切换击打目标时的比赛剩余时间，单位：秒，无/未切换动作，默认为 0
    uint16_t latest_launch_cmd_time;    // 最后一次操作手确定发射指令时的比赛剩余时间，单位：秒，初始值为 0
} ext_dart_client_cmd_t;

/**ID:0x020B  Byte:  40 地面机器人位置数据，固定以1Hz频率发送  v1.7.0  */
typedef __packed struct 
{ 
  float hero_x;  
  float hero_y;  
  float engineer_x;  
  float engineer_y;  
  float standard_3_x;  
  float standard_3_y;  
  float standard_4_x;  
  float standard_4_y;  
  float reserved_1;  
  float reserved_2; 
} ext_ground_robot_position_t; 

/* ID: 0x020C  Byte:  1   雷达标记进度数据，固定以1Hz频率发送  v1.7.0*/
typedef __packed struct 
{ 
  uint16_t mark_progress;  
}ext_radar_mark_data_t; 


/* ID: 0x020D  Byte:  4   哨兵自主决策信息同步，固定以1Hz频率发送   v1.6.1*/
typedef __packed struct
{
    uint32_t sentry_info;
    uint16_t sentry_info_2;
} ext_sentry_info_t;

/* ID: 0x020E  Byte:  1   雷达自主决策信息同步，固定以1Hz频率发送  v1.7.0*/
typedef __packed struct 
{ 
  uint8_t radar_info; 
} ext_radar_info_t; 

/* ID: 0x0301  Byte:  6+x(x<=112);最大127    机器人间交互数据 */
typedef __packed struct
{
    uint16_t data_cmd_id; // 数据段的内容 ID  0x0200~0x02FF为己方机器人通信  0x0100~0x004和0x110为客户端绘制图形
    uint16_t send_ID;     // 发送者的 ID
    uint16_t receiver_ID; // 接收者的 ID
} ext_student_interactive_header_data_t;

typedef __packed struct
{
    uint8_t data[Robot_Interact_DataLen];

} robot_interactive_data_t;

typedef __packed struct
{
    ext_student_interactive_header_data_t dataFrameHeader;
    robot_interactive_data_t userData; // 这里用于0x0200 ~0x02FF为己方机器人通信
} ext_rec_user_data_t;

/* ID: 0x0302  UI 最大数据长度 */
typedef __packed struct
{
    uint8_t data[Robot_Interact_DataLen];

} UI_data_t;

/* ID: 0x0303  Byte:  12    小地图交互信息 v1.6*/
typedef __packed struct
{
    float target_position_x; // 目标 x 位置坐标，单位 m
    float target_position_y;
    uint8_t commd_keyboard;  // 发送指令时，云台手按下的键盘信息 无按键按下则为 0
    uint8_t target_robot_ID; // 要作用的目标机器人 ID   当发送位置信息时，该项为 0
    uint16_t cmd_source;     // 信息来源 ID

} ext_robot_command_map_t;


/* ID: 0x0304  Byte:  14    图传遥控信息 发送频率：30Hz(26v1.20删除)*/  
typedef __packed struct
{
    int16_t mouse_x; // 鼠标 X 轴信息
    int16_t mouse_y;
    int16_t mouse_z;         // 鼠标滚轮信息
    int8_t left_button_down; // 鼠标左键
    int8_t right_button_down;
    uint16_t keyboard_value; // 键盘信息
    uint16_t reserved;       // 键盘信息

} ext_robot_command_remote_t;


/* ID: 0x0305  Byte:  48   雷达向选手端发送机器人坐标信息*/
typedef __packed struct
{
    uint16_t opponent_hero_position_x;
    uint16_t opponent_hero_position_y;
    uint16_t opponent_engineer_position_x;
    uint16_t opponent_engineer_position_y;
    uint16_t opponent_infantry_3_position_x;
    uint16_t opponent_infantry_3_position_y;
    uint16_t opponent_infantry_4_position_x;
    uint16_t opponent_infantry_4_position_y;
    uint16_t opponent_aerial_position_x;
    uint16_t opponent_aerial_position_y;
    uint16_t opponent_sentry_position_x;
    uint16_t opponent_sentry_position_y;
    uint16_t ally_hero_position_x;
    uint16_t ally_hero_position_y;
    uint16_t ally_engineer_position_x;
    uint16_t ally_engineer_position_y;
    uint16_t ally_infantry_3_position_x;
    uint16_t ally_infantry_3_position_y;
    uint16_t ally_infantry_4_position_x;
    uint16_t ally_infantry_4_position_y;
    uint16_t ally_aerial_position_x;
    uint16_t ally_aerial_position_y;
    uint16_t ally_sentry_position_x;
    uint16_t ally_sentry_position_y;
} map_robot_data_t;

/* ID: 0x0306  操作手可使用自定义控制器模拟键鼠操作选手端 */
typedef __packed struct 
{
    uint16_t x_position:12; 
    uint16_t mouse_left:4; 
    uint16_t y_position:12;
    uint16_t mouse_right:4; 
}custom_position_t;

typedef __packed struct 
{ 
    uint16_t key_value; 
    custom_position_t custom_position;
    uint16_t reserved; 
}custom_client_data_t;

/* ID: 0x0307 哨兵机器人或选择半自动控制方式的机器人可通过常规链路向对应的操作手选手端发送路径坐标数据 */
typedef __packed struct 
{ 
    uint8_t intention; 
    uint16_t start_position_x; 
    uint16_t start_position_y; 
    int8_t delta_x[49]; 
    int8_t delta_y[49]; 
    uint16_t sender_id; 
}map_data_t;

/* ID: 0x0308  己方机器人可通过常规链路向己方任意选手端发送自定义的消息*/
typedef __packed struct 
{ 
    uint16_t sender_id; 
    uint16_t receiver_id; 
    uint8_t user_data[30]; 
}custom_info_t;

/* ID: 0x0309 机器人可通过图传链路向对应的操作手选手端连接的自定义控制器发送数据（RMUL 暂不适用） */
typedef __packed struct 
{ 
    uint8_t data[Robot_Interact_DataLen];
}robot_custom_data_t;

typedef __packed struct
{
    FrameHeader_t txFrameHeader; // 帧头
    uint16_t CmdID;              // 机器人间通信为0x301

    ext_student_interactive_header_data_t dataFrameHeader;
    UI_data_t userData; // UI最大数据长度

    uint16_t FrameTail; // CRC16校验

} UI_Frame_t;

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
        robot_interactive_data_t robot_interactive_data;            // 0x0302
        ext_robot_command_map_t ext_robot_command_map;              // 0x0303
        ext_robot_command_remote_t ext_robot_command_remote;        // 0x0304
        map_robot_data_t map_robot_data;                            // 0X0305
        custom_client_data_t custom_client_data;                    // 0x0306
        map_data_t map_data;                                        // 0x0307
        custom_info_t custom_info;                                  // 0x0308
        robot_custom_data_t robot_custom_data;                      // 0x0309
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
    robot_interactive_data_t robot_interactive_data;            // 0x0302
    ext_robot_command_map_t ext_robot_command_map;              // 0x0303
    ext_robot_command_remote_t ext_robot_command_remote;        // 0x0304
    map_robot_data_t map_robot_data;                            // 0X0305
    custom_client_data_t custom_client_data;                    // 0x0306
    map_data_t map_data;                                        // 0x0307
    custom_info_t custom_info;                                  // 0x0308
    robot_custom_data_t robot_custom_data;                      // 0x0309

} DJI_Data_t;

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

typedef void (*RefData_CallBack_ptr)(void *data);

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
    uint16_t processLen;        /*单位字节*/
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
uint8_t IsRefDataValid(CmdIDIndex_e CmdIDIndex,uint32_t out_time);
uint8_t ISRefValid(void);
void getRefData(void* ptr, size_t data_size, unsigned int outer_offset, unsigned int inner_offset,uint8_t bit_start,uint8_t bit_num);
rt_tick_t GetRefDataRefreshTick(CmdIDIndex_e CmdIDIndex);
/**
 * @brief 解析裁判系统数据的逻辑代码
 *
 * @param SrcData 收到的源数据地址
 * @param srcSize 收到的源数据长度
 */
void DJI_protocol(uint8_t *SrcData, uint16_t srcSize);
#if defined __arm__
rt_err_t DJI_Init(void);
#elif defined __linux__ || defined _WIN32
void DJI_ProtocolParse(uint8_t *SrcData, uint16_t srcSize);
#endif
#endif
