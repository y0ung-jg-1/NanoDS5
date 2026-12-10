#include "codec.h"
#ifdef OVERRIDE_celt_fatal
#include <stdlib.h>
/* The host uses Opus's stdio diagnostic. For the Nano use libSystem's abort,
 * since newlib's stderr structure is not part of the iPhone OS runtime ABI. */
void celt_fatal(const char *message,const char *file,int line)
{
    (void)message; (void)file; (void)line;
    abort();
}
#endif

int ds5_speaker_init(OpusEncoder *encoder)
{
    int err=opus_encoder_init(encoder,48000,2,OPUS_APPLICATION_RESTRICTED_CELT);
    if (err==OPUS_OK) err=opus_encoder_ctl(encoder,OPUS_SET_EXPERT_FRAME_DURATION(OPUS_FRAMESIZE_10_MS));
    if (err==OPUS_OK) err=opus_encoder_ctl(encoder,OPUS_SET_BITRATE(160000));
    if (err==OPUS_OK) err=opus_encoder_ctl(encoder,OPUS_SET_VBR(0));
    if (err==OPUS_OK) err=opus_encoder_ctl(encoder,OPUS_SET_COMPLEXITY(0));
    return err;
}
int ds5_speaker_encode(OpusEncoder *encoder,const opus_int16 stereo[960],uint8_t packet[200])
{
    int n=opus_encode(encoder,stereo,DS5_AUDIO_SAMPLES,packet,DS5_SPEAKER_BYTES);
    return n==DS5_SPEAKER_BYTES ? OPUS_OK : n<0 ? n : OPUS_INTERNAL_ERROR;
}
int ds5_mic_init(OpusDecoder *decoder)
{
    return opus_decoder_init(decoder,48000,1);
}
int ds5_mic_decode(OpusDecoder *decoder,const uint8_t *packet,unsigned bytes,opus_int16 mono[480])
{
    if (packet ? bytes!=DS5_MIC_BYTES : bytes!=0) return OPUS_BAD_ARG;
    if (packet && opus_packet_get_nb_samples(packet,(opus_int32)bytes,48000)!=DS5_AUDIO_SAMPLES)
        return OPUS_INVALID_PACKET;
    int n=opus_decode(decoder,packet,(opus_int32)bytes,mono,DS5_AUDIO_SAMPLES,0);
    return n==DS5_AUDIO_SAMPLES ? OPUS_OK : n<0 ? n : OPUS_INVALID_PACKET;
}
