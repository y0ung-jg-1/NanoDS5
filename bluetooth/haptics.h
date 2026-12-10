#ifndef N31_HAPTICS_H
#define N31_HAPTICS_H
#include <stdint.h>
#include <string.h>
#include "../audio/stream.h"
#include "../audio/output_crc.h"

/* USB playback has four little-endian 16-bit channels at 48 kHz.
 * One haptics frame contains 32 stereo samples at 3 kHz. */
struct ds5_haptics {
    int16_t decimated[2];
    unsigned samples, used, head, count;
    uint32_t gain_extra_q23; /* fractional gain above 1.0, up to 1<<23 */
    int active;
    unsigned pcm_frames, dropped, submitted;
    uint8_t partial[64], frames[6][64];
    /* Same slot and frame number as the rear-channel waveform. */
    unsigned capture, serial, speaker_state[6], speaker_frame[6];
    /* The producer owns a seventh bank until both stereo and haptics are
     * complete. Six published frames can stay readable while it fills. */
    unsigned pcm_head;
    uint8_t pcm_bank[6];
    int16_t pcm[7][512*2];
    uint8_t opus[6][200];
};
static inline int32_t ds5_pcm16(const uint8_t *data)
{
    return (int16_t)((unsigned)data[0]|((unsigned)data[1]<<8));
}
/* At 48000:3000 the Pico WDL linear interpolator has phase zero at
 * every output sample. Match its 127/32768 scale and float gain rounding
 * with integer arithmetic so the XNU kernel never needs floating point. */
static inline uint8_t ds5_haptic_level(int32_t sample,uint32_t gain_extra)
{
    int32_t value=sample*127;
    if (!gain_extra) return (uint8_t)(value/32768);
    uint64_t product=(uint64_t)(value<0?-value:value)*((1u<<23)+gain_extra);
    if (!product) return 0;
    unsigned bits=64u-(unsigned)__builtin_clzll(product);
    if (bits>24) {
        unsigned shift=bits-24;
        uint64_t half=(uint64_t)1<<(shift-1);
        product=(product+half-1+((product>>shift)&1))>>shift<<shift;
    }
    int32_t level=(int32_t)(product>>38);
    if (value<0) level=-level;
    if (level>127) level=127;
    if (level< -128) level=-128;
    return (uint8_t)level;
}
static inline void ds5_haptics_pcm(struct ds5_haptics *h,const uint8_t *pcm,unsigned bytes)
{
    if (!h->active || bytes%8) return;
    int16_t *front=h->pcm[h->pcm_head]+(h->pcm_frames%512)*2;
    unsigned remaining=bytes/8;
    while (remaining) {
        /* Meter windows and PCM banks end on a 16-sample boundary. Handle
         * those transitions once per haptic sample, even across USB packets. */
        unsigned count=16-h->samples;
        if (count>remaining) count=remaining;
        if (!h->samples) {
            h->decimated[0]=(int16_t)ds5_pcm16(pcm+4);
            h->decimated[1]=(int16_t)ds5_pcm16(pcm+6);
        }
        if (h->capture) {
            for (unsigned i=0;i<count;i++,pcm+=8) {
                *front++=(int16_t)ds5_pcm16(pcm);
                *front++=(int16_t)ds5_pcm16(pcm+2);
            }
        } else {
            pcm+=count*8;
        }
        remaining-=count;
        h->pcm_frames+=count;
        h->samples+=count;
        if (h->samples!=16) continue;
        for (unsigned channel=0;channel<2;channel++)
            h->partial[h->used++]=ds5_haptic_level(h->decimated[channel],h->gain_extra_q23);
        h->samples=0;
        if (h->used==64) {
            if (h->capture) {
                h->pcm_bank[h->head]=(uint8_t)h->pcm_head;
                if (++h->pcm_head==7) h->pcm_head=0;
                front=h->pcm[h->pcm_head];
            }
            h->speaker_state[h->head]=0;
            h->speaker_frame[h->head]=++h->serial;
            memcpy(h->frames[h->head],h->partial,64);
            h->head=(h->head+1)%6;
            if (h->count<6) ++h->count;
            else ++h->dropped;
            h->used=0;
        }
    }
}
/* USB may fill or overwrite slots while BT submits the copied packet.
 * Retire only frames still in this stream and covered by the accepted send. */
static inline void ds5_audio_commit(struct ds5_haptics *h,unsigned last_frame)
{
    if (!h->count) return;
    unsigned first=(h->head+6-h->count)%6;
    unsigned distance=last_frame-h->speaker_frame[first];
    if (distance<h->count) h->count-=distance+1;
}

static inline const int16_t *ds5_speaker_take_pcm(struct ds5_haptics *h,uint32_t *frame)
{
    if (!h->capture) return NULL;
    for (unsigned i=0;i<h->count;i++) {
        unsigned slot=(h->head+6-h->count+i)%6;
        if (h->speaker_state[slot]) continue;
        *frame=h->speaker_frame[slot];
        h->speaker_state[slot]=1;
        return h->pcm[h->pcm_bank[slot]];
    }
    return NULL;
}
static inline int ds5_speaker_result(struct ds5_haptics *h,unsigned epoch,const struct n31_encoded_frame *frame)
{
    if (!h->capture || frame->epoch!=epoch) return 0;
    for (unsigned i=0;i<h->count;i++) {
        unsigned slot=(h->head+6-h->count+i)%6;
        if (h->speaker_frame[slot]!=frame->frame || h->speaker_state[slot]!=1) continue;
        memcpy(h->opus[slot],frame->opus,sizeof(frame->opus));
        h->speaker_state[slot]=2;
        return 1;
    }
    return 0;
}
/* Input slots contain one aligned 64-byte haptics block and, when ready,
 * one 200-byte Opus block. Build the payload without consuming the ring.
 * Caller holds the state lock and supplies room for the largest body. */
static inline unsigned ds5_audio_body(const struct ds5_haptics *h,uint8_t *body,unsigned frames,
                                      int speaker,int headset,unsigned seq,unsigned counter,
                                      unsigned buffer,unsigned *last_frame)
{
    if ((frames!=1 && frames!=2) || h->count<frames) return 0;
    unsigned a=(h->head+6-h->count)%6;
    unsigned b=(a+frames-1)%6;
    if (speaker && (!h->capture || h->speaker_state[a]!=2 || h->speaker_state[b]!=2)) return 0;
    unsigned single=frames==1;
    unsigned size=speaker?(single?397:546):141;
    unsigned flags=speaker?(single?0xfe:0x7e):0x66;
    unsigned lengths=speaker?(single?5:4):2;
    body[0]=(uint8_t)(seq<<4); body[1]=0x91;
    body[2]=(uint8_t)(lengths+2); body[3]=(uint8_t)flags;
    memset(body+4,(int)buffer,lengths);
    unsigned pos=4+lengths;
    body[pos++]=(uint8_t)(counter+(speaker && !single?2:0));
    body[pos++]=single?0x92:0xd2; body[pos++]=64;
    for (unsigned i=0;i<frames;i++,pos+=64) memcpy(body+pos,h->frames[(a+i)%6],64);
    if (speaker) {
        body[pos++]=(uint8_t)((single?0x80:0xc0)|(headset?0x16:0x13));
        body[pos++]=200;
        for (unsigned i=0;i<frames;i++,pos+=200) memcpy(body+pos,h->opus[(a+i)%6],200);
    }
    /* All earlier bytes have been filled. Clear only padding and CRC space. */
    memset(body+pos,0,size-pos);
    *last_frame=h->speaker_frame[b];
    return size;
}
#endif
