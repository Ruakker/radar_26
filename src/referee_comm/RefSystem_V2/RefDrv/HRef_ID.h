#ifndef __HREF_ID_H__
#define __HREF_ID_H__

#include <stdint.h>
#if defined __arm__
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#elif defined __linux__
#include "../platform/rtthread_posix.h"
#endif

#pragma pack(push, 1)

//只考虑所有常规链路（不考虑自定义控制器、图传链路等）

/*串口协议格式 */
#define FRAME_SIZE 9          // size of frame and id   5位帧头，2位命令码，2位CRC16
#define Rec_DATA_MAX_SIZE 128 // 一次数据最大长度
#define Rec_MAX_SIZE (FRAME_SIZE + Rec_DATA_MAX_SIZE)   // 接收数据包最大长度

#define HEADER_SOF 0xA5 // 帧头

#define LEN_HEADER 5 // 帧头长度
#define LEN_CMDID 2  // 命名码长度
#define LEN_TAIL 2   // 帧尾CRC16

/* 自主决策指令(0x301) */
#define LEN_sentry_cmd_info_t 4          // 0x0120
#define LEN_radar_cmd_info_t 8           // 0x0121

#define LEN_radar_map_robot_data_t 48       // 0x0305
#define LEN_sentry_map_data_t 105           // 0x0307
#define LEN_custom_data 34                  // 0x0308

//哨兵自主决策指令信息子命令id:0x120(0x301)
typedef __packed struct
{
    uint32_t confirm_revive : 1;                // 0bit, 是否确认复活，0表示不复活，1表示复活
    uint32_t confirm_exchange_revive : 1;       // 1bit, 确认是否兑换立即复活，0表示不兑换，1表示兑换
    uint32_t exchange_ammo_amount : 11;         // 2-12bit, 将要兑换的发弹量值，从0开始递增
    uint32_t exchange_ammo_request_count : 4;   // 13-16bit, 远程兑换发弹量的请求次数，从0开始递增，每次变化只能是1
    uint32_t exchange_health_request_count : 4; // 17-20bit, 远程兑换血量的请求次数，从0开始递增，每次变化只能是1
    uint32_t sentry_status : 3;                 // 21-23bit, 哨兵当前姿态
    uint32_t energy_mechanism_activate : 1;     // 24bit, 是否激活能量机关，0为默认，1表示激活
    uint32_t reserved : 7;                      // 25-31bit, 保留位，当前未使用
} sentry_cmd_info_t;

//雷达自主决策指令信息子命令id:0x121(0x301)
typedef __packed struct
{
    uint8_t radar_cmd;      //雷达是否开启双倍易伤，开局为零，此值仅允许单增1，视为请求触发双倍易伤
    uint8_t password_cmd;   //密钥指令，为1时修改此值可更新己方加密密钥；为2时，修改此值即可将雷达破解的对方密钥传给服务器验证
    uint8_t password_1;     //以下为密钥值
    uint8_t password_2;
    uint8_t password_3;
    uint8_t password_4;
    uint8_t password_5;
    uint8_t password_6;
} radar_cmd_info_t;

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
} radar_map_robot_data_t;

/* ID: 0x0307 哨兵机器人或选择半自动控制方式的机器人可通过常规链路向对应的操作手选手端发送路径坐标数据 */
typedef __packed struct 
{ 
    uint8_t intention; 
    uint16_t start_position_x; 
    uint16_t start_position_y; 
    int8_t delta_x[49]; 
    int8_t delta_y[49]; 
    uint16_t sender_id; 
} sentry_path_data_t;

/* ID: 0x0308  己方机器人可通过常规链路向己方任意选手端发送自定义的消息*/
typedef __packed struct 
{ 
    uint16_t sender_id; 
    uint16_t receiver_id; 
    uint8_t user_data[30]; 
}custom_info_t;

/* 多机通信 ID0x01~0x99(0x301) */
#define LEN_COM_opponent_position 24 // 0x01
// #define LEN_COM_opponent_position 66 // 0x01

typedef enum
{
    Com_ID_opponent_position = 0x01,
    Com_ID_NUM,
} Com_ID_e;

static const int get_com_length[] = {
    0,                              // index 0 (unused)
    LEN_COM_opponent_position       // index 1 = Com_ID_opponent_position
};
#define GET_COM_LENGTH(id) \
    (((id) > 0x00 && (id) < Com_ID_NUM) ? get_com_length[(id)] : 0)

/* 多机通信-对方机器人数据 */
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
    // uint8_t mark_progress;        // bit0~5, 对方机器人标记进度
    // float position_timeout;

    // uint16_t opponent_hero_health;
    // uint16_t opponent_engineer_health;
    // uint16_t opponent_infantry_3_health;
    // uint16_t opponent_infantry_4_health;
    // uint16_t opponent_sentry_health;
    // float health_timeout;

    // uint8_t invunerable_status;      // bit0~5, 对方机器人无敌状态（aerial 默认无敌）
    // float invunerable_timeout;

    // uint8_t opponent_gold;
    // float gold_timeout;

    // uint16_t opponent_hero_ammo;
    // uint16_t opponent_infantry_3_ammo;
    // uint16_t opponent_infantry_4_ammo;
    // uint16_t opponent_aerial_ammo;
    // uint16_t opponent_sentry_ammo;
    // float ammo_timeout;

    // uint8_t dart_warning;      // 0: 未开闸门， 1: 开闸门
}com_opponent_position_t;

/*命令码数据段长度与ID*/
//常规链路
#define LEN_game_state 11                   // 0x0001
#define LEN_game_result 1                   // 0x0002
#define LEN_game_robot_survivors 20         // 0x0003
#define LEN_event_data 4                    // 0x0101
#define LEN_referee_warning 3               // 0x0104
#define LEN_dart_info 3                     // 0x0105
#define LEN_game_robot_status 17            // 0x0201
#define LEN_power_heat_data 14              // 0x0202
#define LEN_game_robot_pos 16               // 0x0203
#define LEN_buff_musk 8                     // 0x0204
#define LEN_robot_hurt 1                    // 0x0206
#define LEN_shoot_data 7                    // 0x0207
#define LEN_bullet_remaining 8              // 0x0208
#define LEN_rfid_status 5                   // 0x0209
#define LEN_dart_client_cmd 6               // 0x020A
#define LEN_land_robot_location_info 40     // 0x020B
#define LEN_radar_mark_data_t 2             // 0x020C
#define LEN_sentry_info 14                  // 0x020D
#define LEN_radar_info_t 1                  // 0x020E
#define LEN_student_interactive_data 118    // 0x0301
#define LEN_robot_command_map 15            // 0x0303

//雷达链路
#define LEN_opponent_position_t 24          // 0x0A01
#define LEN_opponent_health_t 12            // 0x0A02
#define LEN_opponent_ammo_t 10              // 0x0A03
#define LEN_opponent_team_status_t 8        // 0x0A04
#define LEN_opponent_buffs_t 41             // 0x0A05
#define LEN_opponent_key_t 6                // 0x0A06

#define Robot_Interact_DataLen 112         // 0x0301 机器人间交互数据 包括UI 最大为112字节
#define COMMUNICATE_CMD_ID 0x200           //子命令ID，表示此包中有夺少个小包（201表示有1个小包，202表示有2个小包，以此类推）

/* cmd_id 命令码 ID */
typedef enum
{
    //常规链路
    ID_game_state = 0x0001,                 // 比赛状态数据
    ID_game_result = 0x0002,                // 比赛结果数据
    ID_game_robot_survivors = 0x0003,       // 比赛机器人血量数据
    ID_event_data = 0x0101,                 // 场地事件数据
    ID_referee_warning = 0x0104,            // 裁判警告数据
    ID_dart_info = 0x0105,                  // 飞镖发射口倒计时
    ID_game_robot_status = 0x0201,          // 机器人状态数据
    ID_power_heat_data = 0x0202,            // 实时功率热量数据
    ID_game_robot_pos = 0x0203,             // 机器人位置数据
    ID_buff_musk = 0x0204,                  // 机器人增益数据
    ID_robot_hurt = 0x0206,                 // 伤害状态数据
    ID_shoot_data = 0x0207,                 // 实时射击数据
    ID_bullet_remaining = 0x0208,           // 弹丸剩余发射数
    ID_rfid_status = 0x0209,                // 机器人RFID状态
    ID_dart_client_cmd = 0x020A,            // 飞镖机器人客户端数据
    ID_land_robot_location_info=0x020B,     // 地面机器人位置数据，固定以1Hz频率发送 
    ID_radar_mark_data_t=0x020C,            // 雷达标记数据
    ID_sentry_info = 0x020D,                // 哨兵自主决策数据
    ID_radar_info_t =0x020E,                // 雷达自主决策信息同步，固定以1Hz频率发送 
    ID_student_interactive_data = 0x0301,   // 机器人间交互数据
    ID_robot_command_map = 0x0303,          // 客户端小地图交互数据，触发发送
    ID_client_mini_map_receive = 0x0305,    // 客户端小地图接收雷达信息
    ID_map_data_t=0x0307,                   // 选手端小地图接收哨兵数据，频率上限为1Hz 
    ID_custom_data = 0x0308,                // 选手端对话框接收数据

    //雷达链路
    ID_opponent_position_t = 0x0A01,        // 对方机器人位置数据
    ID_opponent_health_t = 0x0A02,          // 对方机器人血量数据
    ID_opponent_ammo_t = 0x0A03,            // 对方机器人剩余弹药信息
    ID_opponent_team_status_t = 0x0A04,     // 对方队伍宏观状态信息
    ID_opponent_buffs_t = 0x0A05,           // 对方各机器人增益效果
    ID_opponent_key_t = 0x0A06,             // 对方干扰波密钥
} CmdID_e;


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

/* ID: 0x0003  Byte:20    机器人血量数据 */
typedef __packed struct
{
    uint16_t ally_1_robot_HP; //己方 1 号英雄机器人血量，若该机器人未上场或者被罚下，则血量为 0
    uint16_t ally_2_robot_HP; //己方 2 号工程机器人血量
    uint16_t ally_3_robot_HP; //己方 3 号步兵机器人血量
    uint16_t ally_4_robot_HP; //己方 4 号步兵机器人血量
    int16_t damage_difference;//己方全队总伤与对方总伤之差
    uint16_t ally_7_robot_HP; //己方 7 号哨兵机器人血量
    uint16_t ally_outpost_HP; //己方前哨站血量
    uint16_t ally_base_HP;    //己方基地血量
    uint16_t enemy_outpost_HP;//对方前哨站血量
    uint16_t enemy_base_HP;   //对方基地血量
} ext_game_robot_survivors_t;

/* ID: 0x0101  Byte:  4    场地事件数据 */
typedef __packed struct
{
    uint32_t supply_zone_occupied : 1;         // bit0, 己方补给区占领状态，1=已占领
    uint32_t reserved1 : 1;                    // bit1, 保留
    uint32_t supply_zone_occupied_rmul : 1;    // bit2, 己方补给区占领状态（仅RMUL），1=已占领
    uint32_t small_energy_state : 2;           // bit3~4, 己方小能量机关状态: 0=未激活 1=已激活 2=激活中
    uint32_t big_energy_state : 2;             // bit5~6, 己方大能量机关状态: 0=未激活 1=已激活 2=激活中
    uint32_t central_highland_state : 2;       // bit7~8, 中央高地: 1=己方占 2=对方占
    uint32_t trapezoid_highland_state : 2;     // bit9~10, 梯形高地: 1=已占领
    uint32_t opponent_dart_hit_time : 9;       // bit11~19, 对方飞镖击中己方目标时间(0~420)
    uint32_t opponent_dart_hit_target : 3;     // bit20~22, 对方飞镖击中目标: 0=无 1=前哨站 2~5=基地
    uint32_t center_buff_state : 2;            // bit23~24, 中心增益点(RMUL): 0=无 1=己方 2=对方 3=双方
    uint32_t fortress_state : 2;               // bit25~26, 堡垒: 0=无 1=己方 2=对方 3=双方
    uint32_t outpost_state : 2;                // bit27~28, 前哨站: 0=无 1=己方 2=对方
    uint32_t base_state : 1;                   // bit29, 基地: 1=已占领
    uint32_t reserved2 : 2;                    // bit30~31, 保留
} ext_event_data_t;

/* ID: 0X0104  Byte:  3    裁判警告数据*/
typedef __packed struct
{
    uint8_t level;              // 己方最后一次受到判罚的等级
    uint8_t offending_robot_id; // 己方最后一次受到判罚的违规机器人 ID。（如红 1 机器人 ID 为 1，蓝1 机器人 ID 为 101）
    uint8_t count;              // 己方最后一次受到判罚的违规机器人对应判罚等级的违规次数。（开局默认为 0。）
} ext_referee_warning_t;

/* ID: 0X0105  Byte:  3    飞镖信息*/
typedef __packed struct
{
    uint16_t recent_hit_target : 3;  // bit0~2, 最近击中目标: 0=无 1=前哨站 2~5=基地目标
    uint16_t opponent_hit_count : 3; // bit3~5, 对方被击中次数(0~4)
    uint16_t selected_target : 3;    // bit6~8, 已选择目标: 0=无/前哨站 1= 基地固定 2=随机固定 3=随机移动 4=末端移动
    uint16_t reserved : 7;          // bit9~15, 保留
} dart_info_data_t;

typedef __packed struct
{
    uint8_t dart_remaining_time;     // 己方飞镖发射剩余时间
    dart_info_data_t dart_info;      // 飞镖击打信息
} ext_dart_info_t;

/* ID: 0X0201  Byte: 13    比赛机器人状态*/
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
    float bullet_speed_limit;       // 机器人射击初速度上限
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
    uint8_t remaining_ge_125 : 1;    // bit0, 剩余能量≥125%时为1
    uint8_t remaining_ge_100 : 1;    // bit1, 剩余能量≥100%时为1    
    uint8_t remaining_ge_50 : 1;     // bit2, 剩余能量≥50%时为1
    uint8_t remaining_ge_30 : 1;     // bit3, 剩余能量≥30%时为1
    uint8_t remaining_ge_15 : 1;     // bit4, 剩余能量≥15%时为1
    uint8_t remaining_ge_5 : 1;      // bit5, 剩余能量≥5%时为1
    uint8_t remaining_ge_1 : 1;      // bit6, 剩余能量≥1%时为1
    uint8_t reserved : 1;            // bit7, 保留
} remaining_energy_t;

typedef __packed struct
{
    uint8_t recovery_buff;           // 机器人回血增益(百分比)
    uint16_t cooling_buff;           // 机器人枪口冷却具体值（直接值，值为 x 表示热量冷却增加 x/s）
    uint8_t defence_buff;            // 机器人防御增益
    uint8_t vulnerability_buff;      // 机器人负防御增益
    uint16_t attack_buff;            // 机器人攻击增益
    remaining_energy_t remaining_energy;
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
    uint8_t reserved1 : 1;     // bit0, 保留
    uint8_t bullet_17mm : 1;   // bit1, 17mm 弹丸
    uint8_t bullet_42mm : 1;   // bit2, 42mm 弹丸
    uint8_t reserved2 : 5;     // bit3~7, 保留
} bullet_type_t;

typedef __packed struct
{
    bullet_type_t bullet_type;
    uint8_t shooter_id;  // 发射机构 ID
    uint8_t bullet_freq; // 子弹射频 单位 Hz
    float bullet_speed;  // 子弹射速 单位 m/s
} ext_shoot_data_t;

/* ID: 0x0208  Byte:  8    子弹剩余发射数 1.90 2025.7.21新增堡垒增益点提供的储备17mm弹丸允许发弹量*/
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
    uint8_t dart_launch_opening_status; // 当前飞镖发射站的状态 1=关闭 2=正在开/关 0=已开启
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
    uint16_t opponent_hero_mark : 1;        // bit0, 对方英雄易伤标记
    uint16_t opponent_engineer_mark : 1;    // bit1, 对方工程易伤标记
    uint16_t opponent_infantry3_mark : 1;   // bit2, 对方步兵3易伤标记
    uint16_t opponent_infantry4_mark : 1;   // bit3, 对方步兵4易伤标记
    uint16_t opponent_aerial_mark : 1;      // bit4, 对方空中特殊标识
    uint16_t opponent_sentry_mark : 1;      // bit5, 对方哨兵易伤标记
    uint16_t ally_hero_mark : 1;            // bit6, 己方英雄特殊标识
    uint16_t ally_engineer_mark : 1;        // bit7, 己方工程易伤标记
    uint16_t ally_infantry3_mark : 1;       // bit8, 己方步兵3易伤标记
    uint16_t ally_infantry4_mark : 1;       // bit9, 己方步兵4易伤标记
    uint16_t ally_aerial_mark : 1;          // bit10, 己方空中特殊标识
    uint16_t ally_sentry_mark : 1;          // bit11, 己方哨兵易伤标记
    uint16_t opponent_aerial_targeted : 1;  // bit12, 对方空中机器人被己方激光雷达瞄准
    uint16_t opponent_aerial_locked : 1;    // bit13, 对方空中机器人被反制
    uint16_t ally_aerial_targeted : 1;      // bit14, 己方空中机器人被己方激光雷达瞄准
    uint16_t ally_aerial_locked : 1;        // bit15, 己方空中机器人被反制
} ext_radar_mark_data_t;


/* ID: 0x020D  Byte:  4   哨兵自主决策信息同步，固定以1Hz频率发送   v1.6.1*/
typedef __packed struct
{
    uint32_t exchanged_ammo_amount : 11;            // bit0~10, 哨兵成功兑换的允许发弹量，开局为0
    uint32_t remote_exchange_ammo_count : 4;        // bit11~14, 哨兵成功远程兑换允许发弹量的次数，开局为0
    uint32_t remote_exchange_health_count : 4;      // bit15~18, 哨兵成功远程兑换血量的次数，开局为0
    uint32_t free_revive_available : 1;             // bit19, 当前是否可以确认免费复活，1=可以
    uint32_t exchange_revive_available : 1;         // bit20, 当前是否可以兑换立即复活，1=可以
    uint32_t exchange_revive_cost : 10;             // bit21~30, 当前若兑换立即复活需要花费的金币数
    uint32_t reserved : 1;                          // bit31, 保留
} sentry_info_t;

typedef __packed struct
{
    uint16_t disengage_status : 1;       // bit0, 脱战状态
    uint16_t exchange_17mm_amount : 11;  // bit1~11, 17mm 兑换数
    uint16_t sentry_posture : 2;         // bit12~13, 姿态
    uint16_t energy_mechanism_available : 1; // bit14, 能量机关可激活
    uint16_t sentry_strengthen : 1;      // bit15, 是否处于强化姿态
} sentry_info_2_t;

typedef __packed struct
{
    uint8_t sentry_attack_weaken_duration : 8;       // bit 0~7, 哨兵进攻姿态弱化前剩余可持续时长（秒）
    uint8_t sentry_defense_weaken_duration : 8;      // bit 8~15, 哨兵防御姿态弱化前剩余可持续时长（秒）
    uint8_t sentry_move_weaken_duration : 8;         // bit 16~23, 哨兵移动姿态弱化前剩余可持续时长（秒）
    uint8_t reserved_0 : 8;                          // bit 24~31, 保留位
    uint8_t sentry_attack_strengthen_duration : 8;   // bit 32~39, 哨兵强化进攻姿态剩余可持续时长（秒）
    uint8_t sentry_defense_strengthen_duration : 8;  // bit 40~47, 哨兵强化防御姿态剩余可持续时长（秒）
    uint8_t sentry_move_strengthen_duration : 8;     // bit 48~55, 哨兵强化移动姿态剩余可持续时长（秒）
    uint8_t reserved_1 : 8;                          // bit 56~63, 保留位
} sentry_info_3_t;

typedef __packed struct
{
    sentry_info_t sentry_info;
    sentry_info_2_t sentry_info_2;
    sentry_info_3_t sentry_info_3;
} ext_sentry_info_t;

/* ID: 0x020E  Byte:  1   雷达自主决策信息同步，固定以1Hz频率发送  v1.7.0*/
typedef __packed struct
{
    uint8_t double_damage_chance : 2;       // bit0~1, 双倍易伤机会数(0~2)
    uint8_t opponent_double_damage_active : 1; // bit2, 对方双倍易伤生效(1=是)
    uint8_t ally_encrypt_level : 2;         // bit3~4, 己方加密等级(1~3)
    uint8_t key_modifiable : 1;             // bit5, 密钥可修改(1=是)
    uint8_t reserved : 2;                   // bit6~7, 保留
} ext_radar_info_t; 

/* ID: 0x0301  Byte:  6+x(x<=112);最大127    机器人间交互数据 */
typedef __packed struct
{
    uint16_t data_cmd_id; // 数据段的内容 ID  0x0200~0x02FF为己方机器人通信  0x0100~0x104和0x110为客户端绘制图形  0x120哨兵命令 0x121雷达命令
    uint16_t send_ID;     // 发送者的 ID
    uint16_t receiver_ID; // 接收者的 ID
} ext_student_interactive_header_data_t;

typedef __packed struct
{
    ext_student_interactive_header_data_t dataFrameHeader;
    uint8_t userData[Robot_Interact_DataLen]; // 这里用于0x0200 ~0x02FF为己方机器人通信
} ext_rec_user_data_t;

/* ID: 0x100~0x110  UI 最大数据长度 */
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

//雷达链路
/* ID: 0x0A01  信号发射源向雷达发送的敌方机器人坐标信息*/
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
}opponent_position_t;

/* ID: 0x0A02  信号发射源向雷达发送的敌方机器人血量信息*/
typedef __packed struct 
{ 
    uint16_t opponent_hero_health;
    uint16_t opponent_engineer_health;
    uint16_t opponent_infantry_3_health;
    uint16_t opponent_infantry_4_health;
    uint16_t reserve;
    uint16_t opponent_sentry_health;
}opponent_health_t;

/* ID: 0x0A03  信号发射源向雷达发送的敌方机器人剩余弹药信息*/
typedef __packed struct 
{   
    uint16_t opponent_hero_ammo;
    uint16_t opponent_infantry_3_ammo;//含堡垒提供的储备允许发弹量
    uint16_t opponent_infantry_4_ammo;
    uint16_t opponent_aerial_ammo;
    uint16_t opponent_sentry_ammo;
}opponent_ammo_t;

/* ID: 0x0A04  信号发射源向雷达发送的敌方机器人占领状态信息*/
typedef __packed struct
{
    uint16_t opponent_gold;           // 对方剩余金币数
    uint16_t opponent_total_gold;     // 对方累计总金币数

    uint32_t opponent_supply_zone        : 1;  // 补给区占领状态
    uint32_t opponent_central_highland   : 2;  // 中央高地占领状态
    uint32_t opponent_trapezoid_highland : 1;  // 梯形高地占领状态
    uint32_t opponent_fortress_buffpoint : 2;  // 堡垒增益点占领状态
    uint32_t opponent_outpost_buffpoint  : 2;  // 前哨站增益点占领状态
    uint32_t opponent_base_buffpoint     : 1;  // 基地增益点占领状态
    uint32_t opponent_tunnel_front_foe   : 1;  // 靠近对方一侧飞坡前隧道交互模块
    uint32_t opponent_tunnel_rear_foe    : 1;  // 靠近对方一侧飞坡后隧道交互模块
    uint32_t opponent_tunnel_front_self  : 1;  // 靠近己方一侧飞坡前隧道交互模块
    uint32_t opponent_tunnel_rear_self   : 1;  // 靠近己方一侧飞坡后隧道交互模块
    uint32_t opponent_highland_top       : 1;  // 高地地形跨越增益点上部交互模块
    uint32_t opponent_ramp_rear          : 1;  // 飞坡地形跨越增益点后部交互模块
    uint32_t opponent_road_top           : 1;  // 公路地形跨越增益点上部交互模块
} opponent_team_status_t;

/* ID: 0x0A05  信号发射源向雷达发送的敌方机器人增益信息*/
typedef __packed struct
{
    uint8_t  opponent_hero_hp_regen;        // 回血增益 (百分比)
    int16_t  opponent_hero_cooldown;        // 射击热量冷却增益 (直接值, x/s)
    uint8_t  opponent_hero_defense;         // 防御增益 (百分比)
    int8_t   opponent_hero_defense_penalty; // 负防御增益 (百分比)
    uint16_t opponent_hero_attack;          // 攻击增益 (百分比)

    uint8_t  opponent_engineer_hp_regen;
    int16_t  opponent_engineer_cooldown;
    uint8_t  opponent_engineer_defense;
    int8_t   opponent_engineer_defense_penalty;
    uint16_t opponent_engineer_attack;

    uint8_t  opponent_infantry3_hp_regen;
    int16_t  opponent_infantry3_cooldown;
    uint8_t  opponent_infantry3_defense;
    int8_t   opponent_infantry3_defense_penalty;
    uint16_t opponent_infantry3_attack;

    uint8_t  opponent_infantry4_hp_regen;
    int16_t  opponent_infantry4_cooldown;
    uint8_t  opponent_infantry4_defense;
    int8_t   opponent_infantry4_defense_penalty;
    uint16_t opponent_infantry4_attack;

    uint8_t  opponent_sentry_hp_regen;
    int16_t  opponent_sentry_cooldown;
    uint8_t  opponent_sentry_defense;
    int8_t   opponent_sentry_defense_penalty;
    uint16_t opponent_sentry_attack;
    uint8_t  opponent_sentry_posture;       // 哨兵当前姿态: 1=进攻, 2=防御, 3=移动,456为对应的强化姿态
    uint8_t  opponent_hero_state;         // 英雄主要状态：0存活，1战亡，2无敌且不虚弱，3无敌但虚弱
    uint8_t  opponent_engineer_state;
    uint8_t  opponent_infantry3_state;
    uint8_t  opponent_infantry4_state;
    uint8_t  opponent_sentry_state;
} opponent_buffs_t;

/* ID: 0x0A06  信号发射源向雷达发送的敌方密钥*/
typedef __packed struct
{
    uint8_t  opponent_key_1;
    uint8_t  opponent_key_2;
    uint8_t  opponent_key_3;
    uint8_t  opponent_key_4;
    uint8_t  opponent_key_5;
    uint8_t  opponent_key_6;
} opponent_key_t;

typedef enum
{
    /*机器人ID*/
    // 红方机器人
    REF_ROBO_R1_HERO        = 1,
    REF_ROBO_R2_ENGINEER    = 2,
    REF_ROBO_R3_STANDARD    = 3,
    REF_ROBO_R4_STANDARD    = 4,
    REF_ROBO_R5_STANDARD    = 5,
    REF_ROBO_R6_AERIAL      = 6,
    REF_ROBO_R7_SENTRY      = 7,
    REF_ROBO_R8_DART        = 8,
    REF_ROBO_R9_RADAR       = 9,
    REF_ROBO_R10_OUTPOST    = 10,
    REF_ROBO_R11_BASE       = 11,
    // 蓝方机器人
    REF_ROBO_B1_HERO        = 101,
    REF_ROBO_B2_ENGINEER    = 102,
    REF_ROBO_B3_STANDARD    = 103,
    REF_ROBO_B4_STANDARD    = 104,
    REF_ROBO_B5_STANDARD    = 105,
    REF_ROBO_B6_AERIAL      = 106,
    REF_ROBO_B7_SENTRY      = 107,
    REF_ROBO_B8_DART        = 108,
    REF_ROBO_B9_RADAR       = 109,
    REF_ROBO_B10_OUTPOST    = 110,
    REF_ROBO_B11_BASE       = 111,

    /*选手端ID*/
    // 红方客户端
    REF_CLIENT_R1_HERO      = 0x0101,
    REF_CLIENT_R2_ENGINEER  = 0x0102,
    REF_CLIENT_R3_STANDARD  = 0x0103,
    REF_CLIENT_R4_STANDARD  = 0x0104,
    REF_CLIENT_R5_STANDARD  = 0x0105,
    REF_CLIENT_R6_AERIAL    = 0x0106,
    // 蓝方客户端
    REF_CLIENT_B1_HERO      = 0x0165,
    REF_CLIENT_B2_ENGINEER  = 0x0166,
    REF_CLIENT_B3_STANDARD  = 0x0167,
    REF_CLIENT_B4_STANDARD  = 0x0168,
    REF_CLIENT_B5_STANDARD  = 0x0169,
    REF_CLIENT_B6_AERIAL    = 0x016A,

    // 0x8080：裁判系统服务器（用于哨兵和雷达自主决策指令）
    REF_SERVER_ID = 0x8080

} Ref_ROBO_CLIENT_ID_e;

// 红蓝方
typedef enum
{
    RED_TEAM,
    BLUE_TEAM,
    REF_ERROR,
} Ref_team_color_e;

typedef enum
{
    REF_HERO,
    REF_ENGINEER,
    REF_STANDARD3,
    REF_STANDARD4,
    REF_STANDARD5,
    REF_AERIAL,
    REF_SENTRY,
    REF_DART,
    REF_RADAR,
    REF_ROBOT_NUM,
} Ref_Robot_e;

static inline Ref_Robot_e ID_TO_ROBOT(uint16_t id) {
    int idx = id % 100;
    if (idx < 1 || idx > 9) return REF_ROBOT_NUM;
    return (Ref_Robot_e)(idx - 1);
}
    
typedef struct
{
    uint16_t self_id;   // 本机机器人ID
    uint16_t client_id; // 对应客户端ID
    uint16_t team_color;  // 己方颜色
    uint16_t robot_id[REF_ROBOT_NUM];  // 己方机器人ID
} Ref_id_t;

extern Ref_id_t ref_IdData;//本机ID结构体

#pragma pack(pop)

#endif
