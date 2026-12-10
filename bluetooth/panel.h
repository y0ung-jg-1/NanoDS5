#ifndef N31_DS5_PANEL_H
#define N31_DS5_PANEL_H
#include "report.h"
#include "copy_report.h"
#include <string.h>

/* Byte 0 is the incoming report ID, bytes 1..63 are the USB common state. */
static inline void ds5_panel_input_payload(const uint8_t *report, uint8_t state[64])
{
    if (report[0]==0x31) {
        /* The Bluetooth tag immediately precedes the 63 common bytes. */
        n31_copy_report(state,report+1);
        state[0]=0x31;
    } else {
        state[0]=report[0];
        memset(state+1,0,63);
        state[33]=state[37]=0x80; /* Basic reports have no contacts. */
        memcpy(state+1,report+1,4);
        memcpy(state+5,report+8,2);
        memcpy(state+8,report+5,2);
        /* Simple Bluetooth input packs a counter above PS and touchpad click.
         * The same bit positions in enhanced USB input include mute and Edge buttons. */
        state[10]=report[7]&3;
    }
}
static inline void ds5_panel_input(const uint8_t *p, uint8_t state[64])
{
    ds5_panel_input_payload(p+1, state);
}

static inline void ds5_output_crc(uint8_t data[77])
{
    uint32_t seed=ds5_crc32_byte(ds5_crc32_byte(0xffffffffu,0xa2),0x31);
    uint32_t crc=~ds5_crc32_extend(seed,data,73);
    ds5_crc32_write_trailer(data+73,crc);
}

/* USB report 2 contains up to 63 bytes of SetStateData. BTstack supplies
 * both HIDP and the 0x31 report ID separately from this 77-byte body. */
static inline void ds5_host_output(uint8_t data[77], unsigned seq, const uint8_t state[63])
{
    data[0]=(uint8_t)(seq<<4);
    data[1]=0x10;
    memset(data+65,0,12);
#ifdef N31_STANDALONE_DS5
    /* The queued USB state and the common-state field of a full HIDP
     * packet are normally word aligned. Some other callers pass byte buffers. */
    if ((((uintptr_t)(data+2) | (uintptr_t)state) & 3u)==0) {
        __builtin_memcpy(__builtin_assume_aligned(data+2,4),
                         __builtin_assume_aligned(state,4),63);
        return;
    }
#endif
    memcpy(data+2,state,63);
}

/* Output layout and seven trigger test presets follow DS5Dongle-OLED-Edition. */
static inline void ds5_panel_triggers(uint8_t *state, unsigned preset, uint8_t sides)
{
    static const uint8_t effects[7][11]={
        {5}, {0x21,255,3,255,255,255,63}, {0x25,40,0,7},
        {0x26,255,3,255,255,255,63,0,0,30}, {0x22,68,0,63},
        {0x23,1,2,13,5}, {0x27,2,1,63,20,0}
    };
    if (preset>=7) preset=0;
    state[0]|=sides&0x0c;
    if (sides&4) memcpy(state+10,effects[preset],11);  /* Right trigger. */
    if (sides&8) memcpy(state+21,effects[preset],11);  /* Left trigger. */
}
/* Complete HIDP output for a Classic HID interrupt channel. Release the
 * Bluetooth startup animation once, then send the color on the next write. */
static inline void ds5_lightbar_report(uint8_t report[79], uint8_t sequence,
                                       bool setup, uint32_t rgb)
{
    uint8_t state[63] = {0};
    if (setup) {
        state[38] = 2;
        state[41] = 2;
    } else {
        state[1] = 4;
        state[44] = (uint8_t)(rgb >> 16);
        state[45] = (uint8_t)(rgb >> 8);
        state[46] = (uint8_t)rgb;
    }
    report[0] = 0xa2;
    report[1] = 0x31;
    ds5_host_output(report + 2, sequence, state);
    ds5_output_crc(report + 2);
}
#endif
