/* Adapted from DS5Dongle/src/elastic.cpp.
 * MIT License
 *
 * Copyright (c) 2026 awalol
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
#ifndef N31_MIC_ELASTIC_H
#define N31_MIC_ELASTIC_H
#include <stdint.h>
#include <string.h>

/* 48 kHz mono. Match DS5Dongle's 50 ms microphone target, 10 ms control
 * updates and +/-1000 ppm limit while driving USB directly from IN completion.
 * A power-of-two backing store keeps indices continuous at the 32-bit wrap.
 * The logical overflow threshold remains 6142 samples as on the Pico. */
enum { MIC_TARGET=2400, MIC_CAPACITY=8192, MIC_MASK=MIC_CAPACITY-1 };
struct n31_mic_elastic {
    uint32_t write;
    uint64_t read, step;
    int64_t level_sum, integral;
    unsigned slices;
    int running;
    int16_t samples[MIC_CAPACITY];
};
static inline void n31_elastic_reset(struct n31_mic_elastic *s)
{
    s->write=0; s->read=0; s->step=1ULL<<32;
    s->level_sum=s->integral=0; s->slices=0; s->running=0;
}
static inline uint64_t n31_elastic_level(const struct n31_mic_elastic *s)
{
    return ((uint64_t)s->write<<32)-s->read;
}
static inline void n31_elastic_push(struct n31_mic_elastic *s,const int16_t mono[480])
{
    unsigned at=s->write&MIC_MASK;
    unsigned first=MIC_CAPACITY-at;
    if (first>480) first=480;
    memcpy(s->samples+at,mono,first*sizeof(*mono));
    memcpy(s->samples,mono+first,(480-first)*sizeof(*mono));
    s->write+=480;
    if (n31_elastic_level(s)>(6142ULL<<32)) {
        s->read=(uint64_t)(s->write-MIC_TARGET)<<32;
        s->running=0;
    }
}
static inline void n31_elastic_update(struct n31_mic_elastic *s)
{
    int64_t error=s->level_sum/10-((int64_t)MIC_TARGET<<16);
    const int64_t limit=(1000000LL<<16)*6000/100;
    s->integral+=error;
    if (s->integral>limit) s->integral=limit;
    if (s->integral< -limit) s->integral= -limit;
    int64_t ppb=((100*error)>>16)+((100*s->integral/6000)>>16);
    if (ppb>1000000) ppb=1000000;
    if (ppb< -1000000) ppb= -1000000;
    s->step=(1LL<<32)+ppb*(1LL<<32)/1000000000;
    s->level_sum=0; s->slices=0;
}
static inline unsigned n31_elastic_read(struct n31_mic_elastic *s,int16_t stereo[96])
{
    uint64_t level=n31_elastic_level(s);
    if ((!s->running && level<((uint64_t)MIC_TARGET<<32)) || level<(50ULL<<32)) {
        s->running=0;
        memset(stereo,0,192);
        return 192;
    }
    if (!s->running) { s->running=1; s->level_sum=0; s->slices=0; }
    for (unsigned n=0;n<48;n++) {
        unsigned index=(unsigned)(s->read>>32)&MIC_MASK;
        int a=s->samples[index], b=s->samples[(index+1)&MIC_MASK];
        int fraction=(unsigned)(s->read>>16)&65535;
        int16_t v=(int16_t)(a+(((int64_t)(b-a)*fraction)>>16));
        stereo[2*n]=stereo[2*n+1]=v;
        s->read+=s->step;
    }
    s->level_sum+=(int64_t)(n31_elastic_level(s)>>16);
    if (++s->slices==10) n31_elastic_update(s);
    return 192;
}
#endif
