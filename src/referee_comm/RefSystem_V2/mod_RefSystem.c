/**
 * @file mod_RefSystem.c  完整裁判系统模块的初始化接口
 * @author ytie qq:1870594308
 * @brief 
 * @version 0.1
 * @date 2026-05-13
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "mod_RefSystem.h"

/**
 * @brief 初始化裁判系统线程(在调用初始化前，需要确保已注册所需的函数回调)
 * 
 * @return rt_err_t 
 */
rt_err_t RefSystem_Init(void)
{
    rt_err_t res = RT_EOK;
    
    res = Ref_Data_Receive_Init();
    if (res != RT_EOK)
        return res;

    while (ref_IdData.self_id == 0)//等待接收self_id
    {
        rt_thread_mdelay(100);
    }

#ifdef REF_USE_UI
    res = UI_Init();
    if (res != RT_EOK)
        return res;
#endif

#if defined(REF_SENTRY_DECISION) || defined(REF_RADAR_DECISION)
    res = Decision_Data_Send_Init();
    if (res != RT_EOK)
        return res;
#endif

#ifdef REF_USE_ROBOTS_COMMUNICATE
    res = Communicate_Data_Send_Init();
    if (res != RT_EOK)
        return res;
#endif

#ifdef REF_USE_CUSTOM
    res = Custom_Data_Send_Init();
    if (res != RT_EOK)
        return res;
#endif

    return res;
}