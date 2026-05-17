#ifndef _DECISION_CMD_H_
#define _DECISION_CMD_H_

#include "drv_RefSend.h"
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>

//定义自主决策发送频率和时间
#define DECISION_TANS_RATE (20) // 自主决策发送频率(裁判系统的发送频率上限为30HZ)
#define DECISION_SEND_INTERVAL_TIME (float)(1000.f / DECISION_TANS_RATE) // 自主决策发送间隔时间(单位毫秒)

#ifdef REF_SENTRY_PATH_DISPLAY
#define ADDITION_TANS_RATE (1) // 自主决策发送频率(裁判系统的发送频率上限为1HZ)
#define ADDITION_SEND_INTERVAL_TIME (float)(1000.f / ADDITION_TANS_RATE) // 哨兵路径发送间隔时间(单位毫秒)
#endif

#ifdef REF_RADAR_COORDINATE_SEND
#define ADDITION_TANS_RATE (5) // 自主决策发送频率(裁判系统的发送频率上限为5HZ)
#define ADDITION_SEND_INTERVAL_TIME (float)(1000.f / ADDITION_TANS_RATE) // 雷达坐标发送间隔时间(单位毫秒)
#endif

typedef enum
{
    ID_Sentry_Data_Cmd = 0x0120,  // 哨兵自主决策指令ID
    ID_Radar_Data_Cmd  = 0x0121,  // 雷达自主决策指令ID
} Cmd_ID_e;

#ifdef REF_SENTRY_DECISION
typedef sentry_cmd_info_t (*RefData_Decision_ptr)(void);
typedef sentry_path_data_t (*RefData_Addition_ptr)(void);
//设置发送命令更新函数
void Decision_Set_Operation(RefData_Decision_ptr decision_update, RefData_Addition_ptr addition_updata);
#endif
#ifdef REF_RADAR_DECISION
typedef radar_cmd_info_t (*RefData_Decision_ptr)(void);
typedef radar_map_robot_data_t (*RefData_Addition_ptr)(void);
//设置发送命令更新函数
void Decision_Set_Operation(RefData_Decision_ptr decision_update, RefData_Addition_ptr addition_updata);
#endif

// 哨兵、雷达自主决策，通讯线程初始化
rt_err_t Decision_Data_Send_Init(void);

#endif
