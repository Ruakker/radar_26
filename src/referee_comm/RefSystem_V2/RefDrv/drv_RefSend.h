#ifndef __DRV_REFSEND_H__
#define __DRV_REFSEND_H__

#include "HRef_ID.h"
#include "drv_CRC.h"
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>

#define REF_SEND_INTERVAL_TIME 34   //裁判系统要求发送频率小于30Hz,1000/30 约34ms可发送一次
#define MAX_Interact_Data_BUFF_SIZE (Robot_Interact_DataLen + 15) //一次发送裁判系统的数据最大长度,本身一次发送最大长度加上帧头帧尾等(5+2+6+Robot_Interact_DataLen+2)

#pragma pack(push, 1)

typedef __packed struct
{
    FrameHeader_t txFrameHeader; // 帧头
    uint16_t CmdID;              // 机器人间通信为0x301
    ext_student_interactive_header_data_t dataFrameHeader;
    uint8_t send_data[Robot_Interact_DataLen]; // 发送数据
    uint16_t FrameTail; // CRC16校验
} Interact_Data_t; // 用于0x301发送的结构体

typedef __packed struct
{
    FrameHeader_t txFrameHeader; // 帧头
    uint16_t CmdID;
    uint8_t send_data[Robot_Interact_DataLen]; // 发送数据
    uint16_t FrameTail; // CRC16校验
} RefSend_Data_t; // 用于其余发送的结构体

#pragma pack(pop)

rt_err_t Ref_Data_Send_Init(void);
rt_err_t Ref_Data_Send(void *send_data_p, uint8_t size, uint16_t cmd_id, uint16_t senderID, uint16_t receiverID);
rt_err_t Ref_Data_Send_No_Limit(void *send_data_p, uint8_t size, uint16_t cmd_id);
uint32_t Ref_Data_Pack(void *data_des, void *send_data_p, uint8_t size, uint16_t cmd_id, uint16_t senderID, uint16_t receiverID);
uint32_t Ref_Data_Pack_2(void *data_des,void *send_data_p, uint8_t size, uint16_t cmd_id);
rt_err_t ref_write(const void *buffer,
                    rt_size_t   size);

#endif
