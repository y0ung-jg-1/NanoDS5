#ifndef DS5_AUDIO_OUTPUT_CRC_H
#define DS5_AUDIO_OUTPUT_CRC_H
#include <stdint.h>
#include <string.h>
#include "../bluetooth/ds5_crc32.h"

/* CRC includes the HIDP output transaction byte and the HID report ID. */
static inline void ds5_audio_crc(uint8_t *body,unsigned size,uint8_t id)
{
    uint32_t seed=ds5_crc32_byte(ds5_crc32_byte(0xffffffffu,0xa2),id);
    uint32_t crc=~ds5_crc32_extend(seed,body,size-4);
    ds5_crc32_write_trailer(body+size-4,crc);
}
static inline void ds5_mic_control_report(int active,unsigned sequence,uint8_t report[142])
{
    memset(report, 0, 142);
    report[0] = 0x32;
    report[1] = (uint8_t)(sequence << 4);
    report[2] = 0x91;
    report[3] = 1;
    report[4] = active ? 3 : 2;
    ds5_audio_crc(report + 1, 141, 0x32);
}
#endif
