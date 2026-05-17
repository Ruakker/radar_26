#ifndef __MOD_REFSYSTEM_H__
#define __MOD_REFSYSTEM_H__

#include "drv_RefReceive.h"
#ifdef REF_USE_UI
#include "drv_draw_UI.h"
#endif
#if defined(REF_SENTRY_DECISION) || defined(REF_RADAR_DECISION)
#include "drv_Decision_cmd.h"
#endif
#ifdef REF_USE_ROBOTS_COMMUNICATE
#include "drv_Communicate.h"
#endif
#ifdef REF_USE_CUSTOM
#include "drv_Custom.h"
#endif

/* 外部调用的初始化接口 */
rt_err_t RefSystem_Init(void);

#endif
