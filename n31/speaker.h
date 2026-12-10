#ifndef N31_SPEAKER_H
#define N31_SPEAKER_H
#include "../audio/stream.h"
#include <stdbool.h>
void ds5_codec_step(void);
bool ds5_speaker_transport_fast(void);
bool ds5_codec_current(const struct n31_encoded_frame *work);
const int16_t *ds5_codec_work(struct n31_encoded_frame *work);
bool ds5_codec_result(const struct n31_encoded_frame *frame);
void ds5_codec_failed(unsigned epoch);
#endif
