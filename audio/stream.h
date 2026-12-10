#ifndef N31_AUDIO_STREAM_H
#define N31_AUDIO_STREAM_H
#include <stdint.h>
struct n31_encoded_frame {
    uint32_t epoch, frame;
    uint8_t opus[200];
};
#endif
