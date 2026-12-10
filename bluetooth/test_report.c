#include "report.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>

int main(void)
{
    uint8_t basic[] = {0xa1,1,0,255,128,128,0x21,0x18,0x01,0,0};
    uint8_t out[5];
    const uint8_t expected[] = {0x81,127,0x82,0x11,1};
    assert(ds5_decode(basic,sizeof(basic),out) && !memcmp(out,expected,5));
    assert(ds5_decode_input_report(basic+1,sizeof(basic)-1,out) && !memcmp(out,expected,5));
    for (size_t i=0;i<sizeof(basic);i++) assert(!ds5_decode(basic,i,out));
    uint8_t enhanced[79]={0xa1,0x31,0x01,128,128};
    enhanced[10]=8;
    /* Trailer precomputed independently using Python zlib.crc32. */
    const uint8_t crc[4]={0x44,0xff,0x33,0x9b};
    memcpy(enhanced+75,crc,4);
    const uint8_t neutral[5]={0,0,0,0,8};
    assert(ds5_decode(enhanced,sizeof(enhanced),out) && !memcmp(out,neutral,5));
    memset(out, 0x55, sizeof(out));
    assert(!ds5_decode_input_report(enhanced+1,32,out) && out[4] == 0x55);
    assert(ds5_decode_input_report(enhanced+1,sizeof(enhanced)-1,out) && !memcmp(out,neutral,5));
    enhanced[22]^=1;
    assert(!ds5_decode(enhanced,sizeof(enhanced),out));
    enhanced[22]^=1; enhanced[2]|=2;
    const uint8_t mic_crc[]={0x19,0x41,0xda,0xaf};
    memcpy(enhanced+75,mic_crc,4);
    assert(!ds5_decode(enhanced,sizeof(enhanced),out));
    basic[0]=0xa2;
    assert(!ds5_decode(basic,sizeof(basic),out));
    puts("DualSense basic and enhanced input, limits, CRC and neutral report passed");
}
