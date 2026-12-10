#ifndef N31_MICROPHONE_H
#define N31_MICROPHONE_H
#include <stdbool.h>
#include <stdint.h>
enum { N31_MIC_OPUS_BYTES=71 };
struct n31_mic_frame {
    uint32_t epoch, number;
    uint8_t opus[N31_MIC_OPUS_BYTES];
};
int ds5_uac_get(bool microphone,unsigned selector);
extern bool ds5_uac_waiting;
void ds5_uac_resume(void);
bool ds5_uac_set(uint32_t epoch,bool microphone,unsigned selector,int value);
void ds5_capture_flush_usb(void);
bool ds5_capture_set(bool active);
unsigned ds5_capture_usb(int16_t stereo[98]);
bool ds5_capture_work(struct n31_mic_frame *frame);
bool ds5_capture_current(const struct n31_mic_frame *frame);
void ds5_capture_result(const struct n31_mic_frame *frame,const int16_t mono[480]);
void ds5_capture_failed(const struct n31_mic_frame *frame);
#endif
