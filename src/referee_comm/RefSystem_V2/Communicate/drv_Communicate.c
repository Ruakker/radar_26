/**
 * @file drv_Communicate.c  负责多机通信的模块
 * @author ytie
 * @brief 
 * @version 0.1
 * @date 2026-05-09
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "drv_Communicate.h"
#include <string.h>

static struct rt_timer CommunicateSendTimer; // 定时器
static struct rt_semaphore CommunicateSend_sem; // 信号量
static rt_mutex_t communicate_mutex; // 互斥锁
static rt_thread_t Ref_Communicate_thread;      // 线程

static uint8_t robot_message[REF_ROBOT_NUM][Robot_Interact_DataLen];// 机器人通信数据缓冲区
static uint8_t robot_message_size[REF_ROBOT_NUM];// 机器人通信数据缓冲区字节数
static int8_t robot_wait_id[REF_ROBOT_NUM][Com_ID_NUM];// 机器人通信记录已在缓冲区内的ID位置，-1表示未记录
static uint8_t robot_send_id_num[REF_ROBOT_NUM];// 机器人通信已记录的ID数
static int8_t last_send_robot = -1;// 上一个发送的机器人ID

/**
 * @brief 多机通信外部调用函数
 * 
 * @param rec_robot 接收者机器人ID
 * @param com_id 通信ID
 * @param send_data_p 发送数据指针
 * @param size 发送数据大小
 * @return rt_err_t 
 */
rt_err_t Ref_Mult_Comunicate(Ref_Robot_e rec_robot, Com_ID_e com_id, uint8_t *send_data_p, uint8_t size)
{
    rt_err_t res = RT_EOK;
    if (rec_robot >= REF_ROBOT_NUM || com_id >= Com_ID_NUM || !send_data_p || size != GET_COM_LENGTH(com_id))
        return RT_ERROR;

    rt_mutex_take(communicate_mutex, RT_WAITING_FOREVER);
    if (robot_wait_id[rec_robot][com_id] == -1)//没有等待的相同ID
    {
        if (robot_message_size[rec_robot] + size + 1 > Robot_Interact_DataLen)
        {
            rt_mutex_release(communicate_mutex);
            return RT_ERROR;//缓冲区溢出
        }

        //在buffer中写入数据
        robot_message[rec_robot][robot_message_size[rec_robot]] = com_id;
        memcpy(&robot_message[rec_robot][robot_message_size[rec_robot] + 1], send_data_p, size);
        robot_send_id_num[rec_robot]++;//记录当前ID数
        robot_wait_id[rec_robot][com_id] = robot_message_size[rec_robot];//记录当前ID在缓冲区的位置
        robot_message_size[rec_robot] += size + 1;//指针移动
    }
    else//有等待的相同ID
    {
        memcpy(&robot_message[rec_robot][robot_wait_id[rec_robot][com_id] + 1], send_data_p, size);//刷新包内容
    }
    rt_mutex_release(communicate_mutex);
    return res;
}

/**
 * @brief 自主决策发送定时器中断处理函数
 * 
 * @param parameter 
 */
static void CommunicateSendTimer_IRQHandler(void *parameter)
{
    rt_sem_release(&CommunicateSend_sem);
}

/**
 * @brief 清除指定机器人的通信缓冲区
 * 
 * @param robot_id 
 */
static void ClearRobotMessage(Ref_Robot_e robot_id)
{
    memset(robot_message[robot_id], 0, Robot_Interact_DataLen);
    robot_message_size[robot_id] = 0;
    robot_send_id_num[robot_id] = 0;
    memset(robot_wait_id[robot_id], -1, Com_ID_NUM);
}

/**
 * @brief 多机通信发送线程
 *
 * @param parameter
 */
void Communicate_Transmit_Thread(void *parameter)
{
    while (1)
    {
        rt_sem_take(&CommunicateSend_sem, RT_WAITING_FOREVER);
        rt_mutex_take(communicate_mutex, RT_WAITING_FOREVER);
        /*查找有需要发送的机器人*/
        uint8_t send_robot;
        uint8_t start_robot;
        if (last_send_robot == -1)
            send_robot = 0;
        else
        {
            send_robot = last_send_robot + 1;
            if (send_robot >= REF_ROBOT_NUM)
                send_robot = 0;
        }
        start_robot = send_robot;
        while (robot_message_size[send_robot] == 0)
        {
            send_robot++;
            if (send_robot >= REF_ROBOT_NUM)
                send_robot = 0;
            if (send_robot == start_robot)
                break;
        }
        if (robot_message_size[send_robot] > 0)
        {
            Ref_Data_Send((void *)robot_message[send_robot], robot_message_size[send_robot], (uint16_t)(COMMUNICATE_CMD_ID + robot_send_id_num[send_robot]),ref_IdData.self_id ,ref_IdData.robot_id[send_robot]);
            ClearRobotMessage((Ref_Robot_e)send_robot);
            last_send_robot = send_robot;
        }
        rt_mutex_release(communicate_mutex);
    }
}

// 线程初始化
rt_err_t Communicate_Data_Send_Init(void)
{
    rt_err_t res = RT_EOK;
    
    /*初始化通信缓冲区*/
    for (uint8_t i = 0; i < REF_ROBOT_NUM; i++)
        ClearRobotMessage((Ref_Robot_e)i);

    res = Ref_Data_Send_Init();
    if (res != RT_EOK)
        return res;

    Ref_Communicate_thread = rt_thread_create("Communicate_data_send",
                              Communicate_Transmit_Thread,
                              RT_NULL,
                              REF_THREAD_STACK_DJI,
                              REF_THREAD_PRIO_DJI,
                              REF_THREAD_TICK_DJI);

    // 信号量初始化
    rt_sem_init(&CommunicateSend_sem, "Communicate_data", 0, RT_IPC_FLAG_PRIO);

    // 互斥锁初始化
    communicate_mutex = rt_mutex_create("communicate_mtx", RT_IPC_FLAG_PRIO);
    if (!communicate_mutex)
        return RT_ERROR;

    // 创建线程定时器
    rt_timer_init(&CommunicateSendTimer,
                  "Communicate_task",
                  CommunicateSendTimer_IRQHandler,
                  RT_NULL,
                  COMMUNICATE_SEND_INTERVAL_TIME,
                  RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_SOFT_TIMER);

    // 启动线程
    if (Ref_Communicate_thread != RT_NULL)
    {
        res = rt_thread_startup(Ref_Communicate_thread);
        if (res != RT_EOK)
            return res;
    }
    else
        return RT_ERROR;

    // 启动定时器
    res = rt_timer_start(&CommunicateSendTimer);
    if (res != RT_EOK)
        return res;

    return RT_EOK;
}
