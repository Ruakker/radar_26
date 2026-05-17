#ifndef __DRV_CUSTOM_H__
#define __DRV_CUSTOM_H__

#include "drv_RefSend.h"
#include "drv_utf.h"
#include <string.h>

#define CUSTOM_SEND_RATE 3
#define CUSTOM_SEND_INTERVAL_TIME (1000 / CUSTOM_SEND_RATE)
#define CUSTOM_BUF_NUM 20
#define CUSTOM_MSG_MAX_CHARS 15  // 0x0308 最多 30 字节 = 15 个 UTF-16 码元
#define CUSTOM_MSG_LENGTH 34    //裁判系统只认34字节

typedef struct
{
    const uint16_t *data;
    uint8_t size;
} custom_msg_entry_t;

/* 预定义消息枚举 —— 在此添加新索引 */
typedef enum
{
    CUSTOM_MSG_GIMBAL_OFF = 0,
    CUSTOM_MSG_REFEREE_OFF,
    CUSTOM_MSG_CHASSIS_OFF,
    CUSTOM_MSG_COUNT,
} Custom_Info_Index_t;

/* 预定义消息字符串 —— 在此添加对应的消息内容（init 时自动转为 UTF-16） */
static const char *const msg_string[CUSTOM_MSG_COUNT] = {
    [CUSTOM_MSG_GIMBAL_OFF]  = "Gimbal off",
    [CUSTOM_MSG_REFEREE_OFF] = "Referee off",
    [CUSTOM_MSG_CHASSIS_OFF] = "Chassis off",
};

rt_err_t Custom_Message_Send(const char *str);
rt_err_t Custom_Info_Send(Custom_Info_Index_t info);
rt_err_t Custom_Data_Send_Init(void);

#endif
