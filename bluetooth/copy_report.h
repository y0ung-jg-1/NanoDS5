#ifndef N31_COPY_REPORT_H
#define N31_COPY_REPORT_H
#include <stdint.h>
#include <string.h>

static inline void n31_copy_report(uint8_t dst[64], const uint8_t src[64])
{
#ifdef N31_STANDALONE_DS5
    /* The report length and word alignment let GCC use ARM multiple-register
     * transfers. EP0 callers may supply an unaligned destination. */
    if ((((uintptr_t)dst | (uintptr_t)src) & 3u) == 0) {
        __builtin_memcpy(__builtin_assume_aligned(dst,4),
                         __builtin_assume_aligned(src,4),64);
        return;
    }
#endif
    memcpy(dst, src, 64);
}

#endif
