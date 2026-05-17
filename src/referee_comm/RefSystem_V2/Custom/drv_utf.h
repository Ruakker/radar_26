#ifndef __DRV_UTF_H__
#define __DRV_UTF_H__

#include <rtthread.h>

rt_size_t utf16_strnlen(const uint16_t *str, rt_size_t maxlen);
uint16_t *utf8_to_utf16(const uint8_t *utf8str, uint16_t *utf16buf, uint16_t max_chars);

#endif
