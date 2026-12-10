/* NanoOS's bytewise implementation handles device memory. Use wider, aligned
 * accesses only for nonoverlapping objects inside the CPU kernel RAM window. */
#include <stddef.h>
#include <stdint.h>
#include "memmap.h"

extern void *n31_memcpy_bytes(void *dest, const void *src, size_t size);
typedef uint32_t copy_word __attribute__((may_alias));
typedef uint16_t copy_half __attribute__((may_alias));

void *memcpy(void *restrict dest, const void *restrict src, size_t size)
{
    uint8_t *d=dest;
    const uint8_t *s=src;
    size_t region=MM_LCD-MM_KERNEL;
    uintptr_t source=(uintptr_t)s-MM_KERNEL, target=(uintptr_t)d-MM_KERNEL;
    if (size<12 || size>region || source>region-size || target>region-size)
        return n31_memcpy_bytes(dest,src,size);

    uintptr_t different=source^target;
    if (!(different&1)) {
        if (target&1) { *d++=*s++; --size; }
        if (!(different&3)) {
            if ((uintptr_t)d&2) {
                *(copy_half *)d=*(const copy_half *)s;
                d+=2; s+=2; size-=2;
            }
            while (size>=16) {
                copy_word *out=(copy_word *)d;
                const copy_word *in=(const copy_word *)s;
                out[0]=in[0]; out[1]=in[1]; out[2]=in[2]; out[3]=in[3];
                d+=16; s+=16; size-=16;
            }
            while (size>=4) {
                *(copy_word *)d=*(const copy_word *)s;
                d+=4; s+=4; size-=4;
            }
        }
        while (size>=8) {
            copy_half *out=(copy_half *)d;
            const copy_half *in=(const copy_half *)s;
            out[0]=in[0]; out[1]=in[1]; out[2]=in[2]; out[3]=in[3];
            d+=8; s+=8; size-=8;
        }
        while (size>=2) {
            *(copy_half *)d=*(const copy_half *)s;
            d+=2; s+=2; size-=2;
        }
    } else {
        while (size>=4) {
            d[0]=s[0]; d[1]=s[1]; d[2]=s[2]; d[3]=s[3];
            d+=4; s+=4; size-=4;
        }
    }
    while (size--) *d++=*s++;
    return dest;
}
