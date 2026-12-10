#ifndef N31_DS5_REPORT_H
#define N31_DS5_REPORT_H
#include <stdbool.h>
#include <stddef.h>
#include "ds5_crc32.h"
#include <stdint.h>

static inline uint8_t ds5_axis(uint8_t v)
{
    return v ? (uint8_t)(v - 128u) : 0x81;
}

/* A HID host may deliver just the report ID and payload, with HIDP removed. */
static inline bool ds5_decode_input_report(const uint8_t *p, size_t n, uint8_t out[5])
{
    if (!n) return false;
    size_t sticks, buttons;
    if (p[0] == 1 && n == 10) {
        sticks = 1;
        buttons = 5;
    } else if (p[0] == 0x31 && n == 78 && !(p[1] & 2)) {
        sticks = 2;
        buttons = 9;
        uint32_t seed=ds5_crc32_byte(0xffffffffu,0xa1);
        uint32_t crc=~ds5_crc32_extend(seed,p,(unsigned)n-4);
        if (crc!=ds5_crc32_trailer(p+n-4)) return false;
    } else {
        return false;
    }
    out[0] = ds5_axis(p[sticks]);
    out[1] = ds5_axis(p[sticks + 1]);
    out[2] = (p[buttons] >> 4) | (uint8_t)(p[buttons + 1] << 4);
    out[3] = (p[buttons + 1] >> 4) | ((p[buttons + 2] & 1u) << 4);
    unsigned hat = p[buttons] & 15u;
    out[4] = hat < 8 ? (uint8_t)hat : 8;
    return true;
}

/* BTstack delivers the entire Classic Bluetooth HIDP input transaction. */
static inline bool ds5_decode(const uint8_t *p, size_t n, uint8_t out[5])
{
    return n && p[0] == 0xa1 && ds5_decode_input_report(p + 1, n - 1, out);
}
#endif
