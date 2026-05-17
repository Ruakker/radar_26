/**
 * @file drv_Custom.c
 * @brief 自定义消息发送模块（0x0308），应用层 push 字符串 → 3Hz 定时发送
 */

#include "drv_Custom.h"

/* 发送调度 */
static struct rt_timer       CustomSendTimer;
static struct rt_semaphore   CustomSend_sem;
static rt_thread_t           Custom_thread;

/* 环形缓冲区 —— 单生产者（应用层 push）单消费者（发送线程）无锁 */
static uint8_t  custom_buffer[CUSTOM_BUF_NUM][30];
static uint8_t  custom_data_len[CUSTOM_BUF_NUM];
static volatile uint8_t write_idx;  // 生产者写入位置
static uint8_t  send_idx;           // 消费者读取位置

/* 预定义消息转换存储 */
static uint16_t       custom_msg_utf16[CUSTOM_MSG_COUNT][CUSTOM_MSG_MAX_CHARS + 1];
static custom_msg_entry_t custom_msg_table[CUSTOM_MSG_COUNT];

/**
 * @brief 入队 UTF-16 数据到环形缓冲区，满时返回 RT_EFULL
 */
static rt_err_t custom_push(uint8_t *data, uint8_t size)
{
    if (size > 30 || !data)
        return RT_ERROR;

    uint8_t next = (write_idx + 1) % CUSTOM_BUF_NUM;
    if (next == send_idx)
        return RT_EFULL;

    memcpy(custom_buffer[write_idx], data, size);
    custom_data_len[write_idx] = size;
    write_idx = next;

    return RT_EOK;
}

/**
 * @brief 发送 UTF-8 字符串，内部自动转为 UTF-16 后入队
 * 
 * @param str 待发送的 UTF-8 字符串
 */
rt_err_t Custom_Message_Send(const char *str)
{
    if (!str) return RT_ERROR;

    uint16_t utf16_buf[CUSTOM_MSG_MAX_CHARS + 1];
    utf8_to_utf16((const uint8_t *)str, utf16_buf, CUSTOM_MSG_MAX_CHARS);
    uint8_t size = (uint8_t)utf16_strnlen(utf16_buf, CUSTOM_MSG_MAX_CHARS);
    if (size == 0) return RT_ERROR;

    return custom_push((uint8_t *)utf16_buf, size);
}

/**
 * @brief 发送预定义消息索引对应的文本
 * 
 * @param info 预定义消息索引
 */
rt_err_t Custom_Info_Send(Custom_Info_Index_t info)
{
    if (info >= CUSTOM_MSG_COUNT)
        return RT_ERROR;

    return custom_push((uint8_t *)custom_msg_table[info].data, custom_msg_table[info].size);
}

/**
 * @brief 启动时将 msg_string[] 中的 UTF-8 字符串批量转为 UTF-16
 */
static void custom_msg_init(void)
{
    for (uint8_t i = 0; i < CUSTOM_MSG_COUNT; i++)
    {
        utf8_to_utf16((const uint8_t *)msg_string[i], custom_msg_utf16[i], CUSTOM_MSG_MAX_CHARS);
        custom_msg_table[i].data = custom_msg_utf16[i];
        custom_msg_table[i].size = (uint8_t)utf16_strnlen(custom_msg_utf16[i], CUSTOM_MSG_MAX_CHARS);
    }
}

/**
 * @brief 3Hz 定时器回调，释放信号量触发发送线程
 */
static void CustomSendTimer_IRQHandler(void *parameter)
{
    rt_sem_release(&CustomSend_sem);
}

/**
 * @brief 发送线程：等待定时器信号量 → 一次性清空环形缓冲区中所有待发数据
 */
static void Custom_Transmit_Thread(void *parameter)
{
    while (1)
    {
        rt_sem_take(&CustomSend_sem, RT_WAITING_FOREVER);

        while (send_idx != write_idx)
        {
            custom_info_t frame;
            frame.sender_id   = ref_IdData.self_id;
            frame.receiver_id = ref_IdData.client_id;
            //0x308数据包格式固定，消息不满30字节也得按30发
            memset(frame.user_data, 0x00, sizeof(frame.user_data));
            memcpy(frame.user_data, custom_buffer[send_idx], custom_data_len[send_idx]);

            Ref_Data_Send_No_Limit(&frame,CUSTOM_MSG_LENGTH, ID_custom_data);
            send_idx = (send_idx + 1) % CUSTOM_BUF_NUM;
        }
    }
}

/**
 * @brief 初始化 Custom 模块：预转换消息表、创建发送线程和 3Hz 定时器
 */
rt_err_t Custom_Data_Send_Init(void)
{
    rt_err_t res = Ref_Data_Send_Init();
    if (res != RT_EOK) return res;

    custom_msg_init();

    rt_sem_init(&CustomSend_sem, "Custom_sem", 0, RT_IPC_FLAG_PRIO);

    Custom_thread = rt_thread_create("Custom_send",
        Custom_Transmit_Thread, RT_NULL,
        REF_THREAD_STACK_DJI, REF_THREAD_PRIO_DJI, REF_THREAD_TICK_DJI);
    if (Custom_thread == RT_NULL)
        return RT_ERROR;

    rt_timer_init(&CustomSendTimer, "Custom_task",
        CustomSendTimer_IRQHandler, RT_NULL,
        CUSTOM_SEND_INTERVAL_TIME,
        RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_SOFT_TIMER);

    rt_thread_startup(Custom_thread);
    return rt_timer_start(&CustomSendTimer);
}
