#ifndef __DRV_COMMUNICATE_H__
#define __DRV_COMMUNICATE_H__

#include "drv_RefSend.h"
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>

//定义自主决策发送频率和时间
#define COMMUNICATE_TANS_RATE (20) // 自主决策发送频率(裁判系统的发送频率上限为30HZ)
#define COMMUNICATE_SEND_INTERVAL_TIME (float)(1000.f / COMMUNICATE_TANS_RATE) // 自主决策发送间隔时间(单位毫秒)

rt_err_t Ref_Mult_Comunicate(Ref_Robot_e rec_robot, Com_ID_e com_id, uint8_t *send_data_p, uint8_t size);
rt_err_t Communicate_Data_Send_Init(void);

#endif
