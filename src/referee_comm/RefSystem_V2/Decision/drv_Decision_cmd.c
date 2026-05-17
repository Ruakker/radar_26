/**
 * @file drv_Decision_cmd.c  负责哨兵、雷达自主决策的中间层，用户初始化此模块前需要注册决策数据更新函数指针
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-05-09
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "drv_Decision_cmd.h"

static struct rt_timer DecisionSendTimer; // 定时器
static struct rt_semaphore Decision_cmd_sem; // 信号量
static rt_thread_t Ref_Decision_thread;      // 线程

static struct rt_timer AdditionTimer; // 定时器
static struct rt_semaphore Addition_cmd_sem; // 信号量
static rt_thread_t Ref_Addition_thread;      // 线程

#ifdef REF_SENTRY_DECISION
sentry_cmd_info_t Sentry_cmd_info;
sentry_path_data_t Sentry_path_data;
#define Cmd_Info_Data Sentry_cmd_info           //要发送的哨兵决策信息
#define Cmd_Addition_Data Sentry_path_data       //要发送的哨兵路径显示数据
Cmd_ID_e Cmd_ID = ID_Sentry_Data_Cmd;
#endif
#ifdef REF_RADAR_DECISION
radar_cmd_info_t Radar_cmd_info;
radar_map_robot_data_t Radar_map_data;
#define Cmd_Info_Data Radar_cmd_info           //要发送的雷达决策信息
#define Cmd_Addition_Data Radar_map_data       //要发送的雷达坐标数据
Cmd_ID_e Cmd_ID = ID_Radar_Data_Cmd;
#endif

static RefData_Decision_ptr Decision_Update;//决策信息更新函数指针
static RefData_Addition_ptr Addition_Updata;//路径\坐标数据更新函数指针

/**
 * @brief 自主决策发送定时器中断处理函数
 * 
 * @param parameter 
 */
static void DecisionSendTimer_IRQHandler(void *parameter)
{
    rt_sem_release(&Decision_cmd_sem);
}

static void AdditionTimer_IRQHandler(void *parameter)
{
    rt_sem_release(&Addition_cmd_sem);
}

/**
 * @brief 决策发送线程
 * 
 * @param parameter 
 */
void Decision_Transmit_Thread(void *parameter)
{
    while (1)
    {
        rt_sem_take(&Decision_cmd_sem, RT_WAITING_FOREVER);
        Cmd_Info_Data = Decision_Update();//更新决策数据
        // 接受者ID:REF_SERVER_ID:0x8080：裁判系统服务器（用于哨兵和雷达自主决策指令）
        Ref_Data_Send((void *)&Cmd_Info_Data, sizeof(Cmd_Info_Data), Cmd_ID, ref_IdData.self_id, REF_SERVER_ID);
    }
}

void Addition_Transmit_Thread(void *parameter)
{
    while (1)
    {
        rt_sem_take(&Addition_cmd_sem, RT_WAITING_FOREVER);
        Cmd_Addition_Data = Addition_Updata();//更新决策数据
        //!哨兵的路径显示数据接收者存疑，规则上是发送给对应选手端，但烧饼没有选手端（恼）
#ifdef REF_SENTRY_PATH_DISPLAY
        Ref_Data_Send_No_Limit((void *)&Cmd_Addition_Data, sizeof(Cmd_Addition_Data), ID_client_mini_map_receive);
#endif
#ifdef REF_RADAR_COORDINATE_SEND
        Ref_Data_Send_No_Limit((void *)&Cmd_Addition_Data, sizeof(Cmd_Addition_Data), ID_client_mini_map_receive);
#endif
    }
}

// 线程初始化
rt_err_t Decision_Data_Send_Init(void)
{
    rt_err_t res = RT_EOK;

    res = Ref_Data_Send_Init();
    if (res != RT_EOK)
        return res;

    if (Decision_Update == RT_NULL)
        return RT_ERROR;

    // 信号量初始化
    rt_sem_init(&Decision_cmd_sem, "Decision_cmd", 0, RT_IPC_FLAG_PRIO);

    Ref_Decision_thread = rt_thread_create("Decision_cmd_send",
                              Decision_Transmit_Thread,
                              RT_NULL,
                              REF_THREAD_STACK_DJI,
                              REF_THREAD_PRIO_DJI,
                              REF_THREAD_TICK_DJI);

    // 创建线程定时器
    rt_timer_init(&DecisionSendTimer,
                  "Decision_task",
                  DecisionSendTimer_IRQHandler,
                  RT_NULL,
                  DECISION_SEND_INTERVAL_TIME,
                  RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_SOFT_TIMER);

#if defined(REF_SENTRY_PATH_DISPLAY) || defined(REF_RADAR_COORDINATE_SEND)
    if (Addition_Updata == RT_NULL)
        return RT_ERROR;

    // 信号量初始化
    rt_sem_init(&Addition_cmd_sem, "Addition_cmd", 0, RT_IPC_FLAG_PRIO);

    Ref_Addition_thread = rt_thread_create("Addition_cmd_send",
                              Addition_Transmit_Thread,
                              RT_NULL,
                              REF_THREAD_STACK_DJI,
                              REF_THREAD_PRIO_DJI,
                              REF_THREAD_TICK_DJI);

    // 创建线程定时器
    rt_timer_init(&AdditionTimer,
                  "Addition_task",
                  AdditionTimer_IRQHandler,
                  RT_NULL,
                  ADDITION_SEND_INTERVAL_TIME,
                  RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_SOFT_TIMER);

        // 启动线程
    if (Ref_Addition_thread != RT_NULL)
    {
        res = rt_thread_startup(Ref_Addition_thread);
        if (res != RT_EOK)
            return res;
    }
    else
        return RT_ERROR;

    // 启动定时器
    res = rt_timer_start(&AdditionTimer);
    if (res != RT_EOK)
        return res;
#endif
    
    // 启动线程
    if (Ref_Decision_thread != RT_NULL)
    {
        res = rt_thread_startup(Ref_Decision_thread);
        if (res != RT_EOK)
            return res;
    }
    else
        return RT_ERROR;

    // 启动定时器
    res = rt_timer_start(&DecisionSendTimer);
    if (res != RT_EOK)
        return res;

    return RT_EOK;
}

/**
 * @brief 设置决策数据更新函数
 * 
 * 
 * @param init 初始化函数指针
 * @param update 更新函数指针
 */
void Decision_Set_Operation(RefData_Decision_ptr decision_update, RefData_Addition_ptr addition_updata)
{
    Decision_Update = decision_update;
    Addition_Updata = addition_updata;
}
