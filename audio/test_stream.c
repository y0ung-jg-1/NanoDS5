/* Run the same four-channel PCM through the USB accumulator, userspace codec,
 * Bluetooth packet builder and an independent Opus decoder. */
#include "codec.h"
#include "resample.h"
#include "../bluetooth/haptics.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
static void verify_stream(unsigned frames)
{
    struct ds5_haptics stream={0};
    struct ds5_resampler resampler={0};
    stream.active=stream.capture=1;
    OpusEncoder *enc=malloc(opus_encoder_get_size(2));
    int error;
    OpusDecoder *dec=opus_decoder_create(48000,2,&error);
    assert(enc && dec && !error && !ds5_speaker_init(enc));
    long long left=0,right=0;
    for (unsigned block=0;block<16;block++) {
        for (unsigned pos=0;pos<512;) {
            int16_t buf[48*4];
            unsigned n=512-pos<48?512-pos:48;
            for (unsigned i=0;i<n;i++) {
                buf[4*i]=(int16_t)(12000*sin(2*3.141592653589793*440*(block*512+pos+i)/48000));
                buf[4*i+1]=0; buf[4*i+2]=8192; buf[4*i+3]=-8192;
            }
            ds5_haptics_pcm(&stream,(const uint8_t *)buf,8*n);
            pos+=n;
        }
        struct n31_encoded_frame frame;
        int16_t pcm[960];
        const int16_t *in_pcm=ds5_speaker_take_pcm(&stream,&frame.frame);
        assert(in_pcm!=NULL);
        ds5_speaker_resample(&resampler,in_pcm,pcm,NULL);
        frame.epoch=1;
        assert(!ds5_speaker_encode(enc,pcm,frame.opus));
        assert(ds5_speaker_result(&stream,1,&frame));
        if (stream.count<frames) continue;
        uint8_t body[546];
        unsigned last;
        unsigned counter=block+1-frames;
        int single=frames==1;
        unsigned size=ds5_audio_body(&stream,body,frames,1,block>7,block/frames,counter,48,&last);
        assert(size==(single?397u:546u) && stream.count==frames && last==block+1);
        ds5_audio_crc(body,size,single?0x36:0x39);
        unsigned wave=single?12:11, data=wave+64*frames+2;
        assert(body[data-2]==((block>7?0x96:0x93)|(single?0:0x40)) && body[data-1]==200);
        assert(body[wave-3]==(single?counter:block+1));
        for (unsigned h=0;h<64*frames;h+=2) assert(body[wave+h]==31 && body[wave+h+1]==225);
        ds5_audio_commit(&stream,last);
        assert(!stream.count);
        for (unsigned n=0;n<frames;n++) {
            assert(opus_decode(dec,body+data+200*n,200,pcm,480,0)==480);
            for (unsigned i=0;i<480;i++) {
                left+=(long long)pcm[i*2]*pcm[i*2];
                right+=(long long)pcm[i*2+1]*pcm[i*2+1];
            }
        }
    }
    assert(left>10000000 && left>8*right && stream.pcm_frames==8192);
    opus_decoder_destroy(dec); free(enc);
}

static void check_full_pcm_ring(void)
{
    struct ds5_haptics ring={.capture=1,.active=1};
    uint8_t pcm[512*8];
    for (unsigned frame=1;frame<=14;frame++) {
        for (unsigned i=0;i<512;i++) {
            int16_t channels[4]={(int16_t)(frame*512+i),(int16_t)(-1-(int)i),0,0};
            memcpy(pcm+8*i,channels,8);
        }
        ds5_haptics_pcm(&ring,pcm,511*8);
        if (frame>=7) {
            /* The next sample will evict the oldest frame. All 512 samples
             * must still be available to an encoder starting right now. */
            uint32_t taken_frame=0;
            const int16_t *taken=ds5_speaker_take_pcm(&ring,&taken_frame);
            assert(taken!=NULL && taken_frame==frame-6);
            for (unsigned i=0;i<512;i++) {
                assert(taken[2*i]==(int16_t)((frame-6)*512+i));
                assert(taken[2*i+1]==(int16_t)(-1-(int)i));
            }
        }
        ds5_haptics_pcm(&ring,pcm+511*8,8);
    }
    assert(ring.dropped==8);
}

int main(void)
{
    check_full_pcm_ring();
    verify_stream(1); verify_stream(2);
    struct ds5_haptics ring={0};
    ring.active=1; ring.serial=UINT32_MAX-1;
    uint8_t pcm[512*8]={0}, body[546]; unsigned last;
    for (unsigned i=0;i<2;i++) ds5_haptics_pcm(&ring,pcm,sizeof(pcm));
    assert(ds5_audio_body(&ring,body,2,0,0,0,0,48,&last)==141 && last==0);
    for (unsigned i=0;i<5;i++) ds5_haptics_pcm(&ring,pcm,sizeof(pcm));
    ds5_audio_commit(&ring,last);
    assert(ring.count==5 && ring.dropped==1);
    for (unsigned i=0;i<3;i++) ds5_haptics_pcm(&ring,pcm,sizeof(pcm));
    ds5_audio_commit(&ring,last);
    assert(ring.count==6 && ring.dropped==3);
    puts("Single/double aligned stereo Opus and haptics decoded; ring wrap, overwrite and late commit passed");
}
