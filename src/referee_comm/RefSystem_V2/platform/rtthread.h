/**
 * @file rtthread.h
 * @brief Shim header — shadows the real <rtthread.h> on Linux.
 *        Include path: -Iplatform ensures this is found first.
 */
#ifndef __RTTHREAD_H_SHIM__
#define __RTTHREAD_H_SHIM__

#ifdef __linux__
#include "rtthread_posix.h"
#else
/* On ARM, pull in the real RT-Thread headers */
#include_next <rtthread.h>
#endif

#endif
