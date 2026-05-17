/**
 * @file rtdevice.h
 * @brief Shim header — shadows the real <rtdevice.h> on Linux.
 */
#ifndef __RTDEVICE_H_SHIM__
#define __RTDEVICE_H_SHIM__

#ifdef __linux__
/* All device types are provided by rtthread_posix.h */
#include "rtthread_posix.h"
#else
#include_next <rtdevice.h>
#endif

#endif
