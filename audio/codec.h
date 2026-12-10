#ifndef N31_DS5_CODEC_H
#define N31_DS5_CODEC_H
#include <stdint.h>
#include <opus.h>
enum { DS5_AUDIO_SAMPLES=480, DS5_SPEAKER_BYTES=200, DS5_MIC_BYTES=71 };
int ds5_speaker_init(OpusEncoder *encoder);
int ds5_speaker_encode(OpusEncoder *encoder,const opus_int16 stereo[960],uint8_t packet[200]);
int ds5_mic_init(OpusDecoder *decoder);
/* A missing frame is represented by a null packet and a length of zero. */
int ds5_mic_decode(OpusDecoder *decoder,const uint8_t *packet,unsigned bytes,opus_int16 mono[480]);
#endif
