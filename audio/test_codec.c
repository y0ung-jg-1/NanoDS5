#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "codec.h"

int main(void)
{
    OpusEncoder *speaker=malloc(opus_encoder_get_size(2));
    OpusDecoder *mic=malloc(opus_decoder_get_size(1));
    assert(speaker && mic && !ds5_speaker_init(speaker) && !ds5_mic_init(mic));
    int err;
    OpusDecoder *sink=opus_decoder_create(48000,2,&err);
    assert(sink && !err);
    OpusEncoder *source=opus_encoder_create(48000,1,OPUS_APPLICATION_RESTRICTED_CELT,&err);
    assert(source && !err);
    assert(!opus_encoder_ctl(source,OPUS_SET_VBR(0)));
    assert(!opus_encoder_ctl(source,OPUS_SET_BITRATE(DS5_MIC_BYTES*800)));
    opus_int16 stereo[960], decoded[960], mono[480], microphone[480];
    uint8_t packet[200], voice[71];
    long long left=0,right=0,mic_power=0;
    for (unsigned block=0;block<25;block++) {
        for (unsigned i=0;i<480;i++) {
            double t=(block*480+i)/48000.0;
            stereo[i*2]=(opus_int16)(12000*sin(2*3.141592653589793*440*t));
            stereo[i*2+1]=0;
            mono[i]=(opus_int16)(8000*sin(2*3.141592653589793*270*t));
        }
        assert(!ds5_speaker_encode(speaker,stereo,packet));
        assert(opus_packet_get_nb_samples(packet,200,48000)==480);
        assert(opus_decode(sink,packet,200,decoded,480,0)==480);
        assert(opus_encode(source,mono,480,voice,71)==71);
        assert(!ds5_mic_decode(mic,voice,71,microphone));
        for (unsigned i=0;i<480;i++) {
            left+=(long)decoded[i*2]*decoded[i*2];
            right+=(long)decoded[i*2+1]*decoded[i*2+1];
            mic_power+=(long)microphone[i]*microphone[i];
        }
    }
    assert(left>100000000 && left>8*right && mic_power>100000000);
    assert(!ds5_mic_decode(mic,NULL,0,microphone));
    assert(ds5_mic_decode(mic,voice,70,microphone)==OPUS_BAD_ARG);
    assert(ds5_mic_decode(mic,NULL,71,microphone)==OPUS_BAD_ARG);
    printf("25 stereo speaker frames (200 bytes) and mono mic frames (71 bytes), channel separation and loss concealment passed. Encoder %d bytes, decoder %d bytes.\n",opus_encoder_get_size(2),opus_decoder_get_size(1));
    opus_decoder_destroy(sink); opus_encoder_destroy(source);
    free(speaker); free(mic);
}
