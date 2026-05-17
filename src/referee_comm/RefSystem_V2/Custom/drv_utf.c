#include "drv_utf.h"

static uint8_t utf8_char_length(uint8_t ch)
{
    if (ch < 0x80)
        return 1;
    if ((ch >> 5) == 0x06)
        return 2;
    if ((ch >> 4) == 0x0E)
        return 3;
    if ((ch >> 3) == 0x1E)
        return 4;
    return 0;
}

rt_size_t utf16_strnlen(const uint16_t *str, rt_size_t maxlen)
{
    const uint16_t *s = str;
    while (*s && s - str < maxlen)
        s++;
    return ((uint8_t *)s - (uint8_t *)str);
}

uint16_t *utf8_to_utf16(const uint8_t *utf8str, uint16_t *utf16buf, uint16_t max_chars)
{
    uint32_t utf16_idx = 0;
    while (*utf8str && utf16_idx < max_chars)
    {
        uint8_t ch = (uint8_t)*utf8str;
        uint8_t len = utf8_char_length(ch);
        uint32_t codepoint = 0;

        if (len == 1)
            codepoint = ch;
        else if (len == 2)
            codepoint = ((utf8str[0] & 0x1F) << 6) | (utf8str[1] & 0x3F);
        else if (len == 3)
            codepoint = ((utf8str[0] & 0x0F) << 12) | ((utf8str[1] & 0x3F) << 6) | (utf8str[2] & 0x3F);
        else if (len == 4)
            codepoint = ((utf8str[0] & 0x07) << 18) | ((utf8str[1] & 0x3F) << 12) | ((utf8str[2] & 0x3F) << 6) | (utf8str[3] & 0x3F);

        if (codepoint <= 0xFFFF)
            utf16buf[utf16_idx++] = (uint16_t)codepoint;
        else
        {
            codepoint -= 0x10000;
            utf16buf[utf16_idx++] = (uint16_t)((codepoint >> 10) + 0xD800);
            if (utf16_idx < max_chars)
                utf16buf[utf16_idx++] = (uint16_t)((codepoint & 0x3FF) + 0xDC00);
        }

        utf8str += len;
    }

    utf16buf[utf16_idx] = 0;
    return utf16buf;
}
