#ifndef _VISUAL_DATA_H_
#define _VISUAL_DATA_H_

#include <cstdint>



/******************视觉发送，cc接收*************************************** */
#pragma pack(push, 1)
typedef  struct {
    float ctrl_yaw_angle;   // yaw轴控制角度（角度制）
    float ctrl_pitch_angle; // pitch轴控制角度（角度制）
    // uint8_t fire;
} Ctrl_info_t;
#pragma pack(pop)

/******************cc发送，视觉接收*************************************** */
#pragma pack(push, 1)
typedef  struct {
    float feedback_yaw_angle;   // yaw轴反馈角度（角度制）
    float feedback_pitch_angle; // pitch轴反馈角度（角度制）
} Feedback_info_t;
#pragma pack(pop)

/***********设置的CMDid,发送次数，发送周期********************************* */
#define CMD_ID_CTRL_INFO 0x01     // 视觉发送控制指令ID
#define CMD_ID_FEEDBACK_INFO 0x02 // cc反馈角度数据

// 设置 发送次数（有限次就写正整数，无限次发送写-1） 和 每几个周期发送一次
#define CMD_SET_CTRL_INFO -1, 1     // 视觉发送控制指令（1kHz)
#define CMD_SET_FEEDBACK_INFO -1, 1 // cc反馈角度指令（1kHz)

#endif