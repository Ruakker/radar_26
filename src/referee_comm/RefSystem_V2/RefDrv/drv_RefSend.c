/**
 * @file drv_RefSend.c    控制UI、自主决策、多机通信发送频率的底层线程调度器
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-05-09
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "drv_RefSend.h"
#include <string.h>

static struct rt_timer RefSendTimer; // 定时器
static rt_device_t serial; // 发送设备

static rt_sem_t  send_sem;   // 信号量：控制发送频率
static rt_mutex_t send_mutex; // 互斥锁：保护 Ref_SendData 拷贝 + 串口发送

uint32_t RefSendGap = 0;
static uint8_t Ref_SendData[MAX_Interact_Data_BUFF_SIZE];//需要发送的数据缓冲区

/***
* @name     发送0x0301信息 帧头（5-byte）+ cmd_id (2-byte)+ 子帧头(6-byte)+ data (n-byte) +frame_tail（2-byte CRC16）
* @brief	向裁判系统传输信息
* @param	senderID: 发送者ID:
* @param	receiverID: 接受者ID
***/
rt_err_t Ref_Data_Send(void *send_data_p, uint8_t size, uint16_t cmd_id, uint16_t senderID, uint16_t receiverID)
{
    /*命令码 机器人间交互数据，发送方触发发送，上限 30Hz*/
    /*帧头--SOF data_length seq CRC8---纯帧头5个字节*/
    Interact_Data_t data;
    data.txFrameHeader.SOF = HEADER_SOF;
    data.txFrameHeader.DataLength = sizeof(data.dataFrameHeader) + size; // 数据长度
    data.txFrameHeader.Seq = 0x01;
    data.txFrameHeader.CRC8 = Get_CRC8_Check_Sum((uint8_t *)&data.txFrameHeader,
                                                 sizeof(data.txFrameHeader) - sizeof(data.txFrameHeader.CRC8), CRC8_INIT);

    /*数据段的内容ID+发送者ID+接收者内容ID+数据段---所以数据长度加6*/
    data.CmdID = ID_student_interactive_data;
    data.dataFrameHeader.data_cmd_id = cmd_id;
    data.dataFrameHeader.send_ID = senderID;
    data.dataFrameHeader.receiver_ID = receiverID;
    memcpy(data.send_data, send_data_p, size); /*数据*/

    /*帧尾*/
    // 用于帧尾校验的长度(除去帧尾以外的数据长度)
    uint8_t size_ex_tail = sizeof(data.txFrameHeader) + sizeof(data.CmdID) + sizeof(data.dataFrameHeader) + size;
    data.FrameTail = Get_CRC16_Check_Sum((uint8_t *)&data, size_ex_tail, CRC16_INIT);

    /*将数据打包为连续发送缓冲区（分两段cpy，截去send_data中的空字节）*/
    uint8_t send_buf[MAX_Interact_Data_BUFF_SIZE];
    memcpy(send_buf, &data, size_ex_tail);
    memcpy(send_buf + size_ex_tail, (const void *)&data.FrameTail, sizeof(data.FrameTail));

    /*请求发送，若无资源则阻塞等待*/
    return ref_write(send_buf, size_ex_tail + sizeof(data.FrameTail));
}

/**
 * @brief 打包数据为0x301格式
 * @param data_des 目标数据指针(建议127字节，否则可能会溢出访问)
 * @param send_data_p 发送数据指针
 * @param size 发送数据长度
 * @param cmd_id 命令码
 * @param senderID 发送者ID
 * @param receiverID 接受者ID
 * @return uint32_t 打包后的数据长度
 */
uint32_t Ref_Data_Pack(void *data_des, void *send_data_p, uint8_t size, uint16_t cmd_id, uint16_t senderID, uint16_t receiverID)
{
    /*命令码 机器人间交互数据，发送方触发发送，上限 30Hz*/
    /*帧头--SOF data_length seq CRC8---纯帧头5个字节*/
    Interact_Data_t data;
    data.txFrameHeader.SOF = HEADER_SOF;
    data.txFrameHeader.DataLength = sizeof(data.dataFrameHeader) + size; // 数据长度
    data.txFrameHeader.Seq = 0x01;
    data.txFrameHeader.CRC8 = Get_CRC8_Check_Sum((uint8_t *)&data.txFrameHeader,
                                                 sizeof(data.txFrameHeader) - sizeof(data.txFrameHeader.CRC8), CRC8_INIT);

    /*数据段的内容ID+发送者ID+接收者内容ID+数据段---所以数据长度加6*/
    data.CmdID = ID_student_interactive_data;
    data.dataFrameHeader.data_cmd_id = cmd_id;
    data.dataFrameHeader.send_ID = senderID;
    data.dataFrameHeader.receiver_ID = receiverID;
    memcpy(data.send_data, send_data_p, size); /*数据*/

    /*帧尾*/
    // 用于帧尾校验的长度(除去帧尾以外的数据长度)
    uint8_t size_ex_tail = sizeof(data.txFrameHeader) + sizeof(data.CmdID) + sizeof(data.dataFrameHeader) + size;
    data.FrameTail = Get_CRC16_Check_Sum((uint8_t *)&data, size_ex_tail, CRC16_INIT);

    memcpy(data_des, &data, size_ex_tail);
    memcpy((uint8_t *)data_des + size_ex_tail, (const void *)&data.FrameTail, sizeof(data.FrameTail));

    /*请求发送，若无资源则阻塞等待*/
    return (size_ex_tail + sizeof(data.FrameTail));
}

/**
 * @brief 用于发送0x301外的其他包，不限制频率，需要由外部线程控制发送频率
 * 
 * @param send_data_p 
 * @param size 
 * @param cmd_id 
 * @param senderID 
 * @param receiverID 
 * @return rt_err_t 
 */
rt_err_t Ref_Data_Send_No_Limit(void *send_data_p, uint8_t size, uint16_t cmd_id)
{
    /*帧头--SOF data_length seq CRC8---纯帧头5个字节*/
    RefSend_Data_t data;
    data.txFrameHeader.SOF = HEADER_SOF;
    data.txFrameHeader.DataLength = size; // 数据长度
    data.txFrameHeader.Seq = 0x01;
    data.txFrameHeader.CRC8 = Get_CRC8_Check_Sum((uint8_t *)&data.txFrameHeader,
                                                 sizeof(data.txFrameHeader) - sizeof(data.txFrameHeader.CRC8), CRC8_INIT);

    /*数据段的内容ID+发送者ID+接收者内容ID+数据段---所以数据长度加6*/
    data.CmdID = cmd_id;
    memcpy(data.send_data, send_data_p, size); /*数据*/

    /*帧尾*/
    // 用于帧尾校验的长度(除去帧尾以外的数据长度)
    uint8_t size_ex_tail = sizeof(data.txFrameHeader) + sizeof(data.CmdID) + size;
    data.FrameTail = Get_CRC16_Check_Sum((uint8_t *)&data, size_ex_tail, CRC16_INIT);

    /*将数据打包为连续发送缓冲区（分两段cpy，截去send_data中的空字节）*/
    uint8_t send_buf[MAX_Interact_Data_BUFF_SIZE];
    memcpy(send_buf, &data, size_ex_tail);
    memcpy(send_buf + size_ex_tail, (const void *)&data.FrameTail, sizeof(data.FrameTail));

    /*直接发送*/
    return rt_device_write(serial, 0, send_buf, size_ex_tail + sizeof(data.FrameTail));
}

/**
 * @brief 打包数据为其他包格式
 * 
 * @param data_des 
 * @param send_data_p 
 * @param size 
 * @param cmd_id 
 * @return uint32_t 
 */
uint32_t Ref_Data_Pack_2(void *data_des,void *send_data_p, uint8_t size, uint16_t cmd_id)
{
    /*帧头--SOF data_length seq CRC8---纯帧头5个字节*/
    RefSend_Data_t data;
    data.txFrameHeader.SOF = HEADER_SOF;
    data.txFrameHeader.DataLength = size; // 数据长度
    data.txFrameHeader.Seq = 0x01;
    data.txFrameHeader.CRC8 = Get_CRC8_Check_Sum((uint8_t *)&data.txFrameHeader,
                                                 sizeof(data.txFrameHeader) - sizeof(data.txFrameHeader.CRC8), CRC8_INIT);

    /*数据段的内容ID+发送者ID+接收者内容ID+数据段---所以数据长度加6*/
    data.CmdID = cmd_id;
    memcpy(data.send_data, send_data_p, size); /*数据*/

    /*帧尾*/
    // 用于帧尾校验的长度(除去帧尾以外的数据长度)
    uint8_t size_ex_tail = sizeof(data.txFrameHeader) + sizeof(data.CmdID) + size;
    data.FrameTail = Get_CRC16_Check_Sum((uint8_t *)&data, size_ex_tail, CRC16_INIT);

    /*将数据打包为连续发送缓冲区（分两段cpy，截去send_data中的空字节）*/
    memcpy(data_des, &data, size_ex_tail);
    memcpy((uint8_t *)data_des + size_ex_tail, (const void *)&data.FrameTail, sizeof(data.FrameTail));

    /*直接发送*/
    return (size_ex_tail + sizeof(data.FrameTail));
}

/**
 * @brief 底层发送与线程调度（信号量控频 + 互斥锁护数据）
 *
 * @param buffer
 * @param size
 * @return rt_err_t
 */
rt_err_t ref_write(const void *buffer, rt_size_t size)
{
    rt_sem_take(send_sem, RT_WAITING_FOREVER);
    rt_mutex_take(send_mutex, RT_WAITING_FOREVER);
    memcpy(Ref_SendData, buffer, size);
    rt_device_write(serial, 0, Ref_SendData, size);
    // 记录发送时间间隔
    static uint32_t last_send_time = 0;
    RefSendGap = rt_tick_get() - last_send_time;
    last_send_time = rt_tick_get();
    rt_mutex_release(send_mutex);

    return RT_EOK;
}

/**
 * @brief 定时器回调,用于释放串口资源控制发送频率为30Hz
 *
 * @param parameter
 */
static void RefSendTimer_IRQHandler(void *parameter)
{
    rt_sem_release(send_sem);
}

/**
 * @brief 串口发送回调
 * 
 * @param dev 
 * @param buffe 
 * @return rt_err_t 
 */
static rt_err_t Ref_Send_Callback(rt_device_t dev, void *buffer)
{
    if (buffer == &Ref_SendData)//如果发送的数据来源是0x301对应的缓冲区
        rt_timer_start(&RefSendTimer);//开始计时
    return RT_EOK;
}

rt_err_t Ref_Data_Send_Init(void)
{
    static uint8_t init_flag = 0;

    if (init_flag == 0)//防止重复初始化
    {
        init_flag = 1;
        serial = rt_device_find(BSP_REF_USART_NAME);
        if (!serial)
            return RT_ERROR;

        /*创建控制发送频率的信号量和保护临界区的互斥锁*/
        send_sem = rt_sem_create("ref_send_sem", 1, RT_IPC_FLAG_FIFO);
        if (!send_sem)
            return RT_ERROR;
        send_mutex = rt_mutex_create("ref_send_mutex", RT_IPC_FLAG_FIFO);
        if (!send_mutex)
            return RT_ERROR;

        /*发送回调*/
        rt_device_set_tx_complete(serial,Ref_Send_Callback);

        /*创建控制发送频率的定时器*/
        rt_timer_init(&RefSendTimer,
                    "Ref_send_task",
                    RefSendTimer_IRQHandler,
                    RT_NULL,
                    REF_SEND_INTERVAL_TIME,
                    RT_TIMER_FLAG_ONE_SHOT | RT_TIMER_FLAG_SOFT_TIMER);//单次计时器
    
    }
    else
    {

    }
    return RT_EOK;
}
