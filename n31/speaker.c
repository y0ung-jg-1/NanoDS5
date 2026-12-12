/* The cooperative encoder runs on a separate stack. Only the foreground loop
 * touches USB, HCI and the playback ring, including when a stream is closed
 * halfway through an encode. */
#include "speaker.h"
#include "microphone.h"
#include "timer.h"
#include "../audio/codec.h"
#include "../audio/resample.h"
#include <stddef.h>

extern void n31_stack_switch(uint32_t **save, uint32_t *resume);
extern void reset_stockos(void) __attribute__((noreturn));
static uint32_t stack[16384] __attribute__((aligned(8)));
static uint32_t *foreground, *worker;
static uint8_t encoder_storage[32768] __attribute__((aligned(8)));
static uint8_t encoder_before[sizeof(encoder_storage)] __attribute__((aligned(8)));
static unsigned zero_blocks;
static bool repeat_silence;
/* The USB producer fills a seventh bank. It can reclaim this bank only
 * after the frame leaves the queue, which is checked before every resume. */
static const int16_t *speaker_pcm;
static struct n31_encoded_frame frame;
static struct ds5_resampler resampler;
static int16_t stereo[960];
static unsigned prev_epoch, prev_frame, slice_start;
static bool in_codec, finished, failed;
static bool decoding, last_was_mic;
static uint8_t decoder_storage[24576] __attribute__((aligned(8)));
static struct n31_mic_frame mic_work;
static int16_t mic_output[DS5_AUDIO_SAMPLES];
static uint32_t decoded_epoch, decoded_number;
_Static_assert((int)N31_MIC_OPUS_BYTES==(int)DS5_MIC_BYTES,"microphone packet size");

/* Keep one yield site for the worker and its instruction-gap measurements. */
__attribute__((noinline)) void n31_codec_checkpoint(void)
{
    if (in_codec && USEC-slice_start >= 100u) n31_stack_switch(&worker,foreground);
}
/* Large Opus history copies and the initial encoder clear occur outside the
 * CELT call boundaries. Bound the time between polls during these too. */
extern void *__real_memcpy(void *,const void *,size_t);
extern void *__real_memmove(void *,const void *,size_t);
extern void *__real_memset(void *,int,size_t);
typedef uint32_t alias_word __attribute__((may_alias));
void *__wrap_memcpy(void *dest,const void *src,size_t size)
{
    if (!in_codec || size<256) return __real_memcpy(dest,src,size);
    uint8_t *d=dest;
    const uint8_t *s=src;
    for (;size>=256;d+=256,s+=256,size-=256) {
        n31_codec_checkpoint();
        if (((uintptr_t)d|(uintptr_t)s)&3) __real_memcpy(d,s,256);
        else for (unsigned i=0;i<64;i++) ((alias_word *)d)[i]=((const alias_word *)s)[i];
    }
    __real_memcpy(d,s,size);
    return dest;
}
void *__wrap_memmove(void *dest,const void *src,size_t size)
{
    if (!in_codec || size<256) return __real_memmove(dest,src,size);
    if (dest==src) return dest;
    uint8_t *d=dest;
    const uint8_t *s=src;
    if ((uintptr_t)d>(uintptr_t)s && (uintptr_t)d-(uintptr_t)s<size) {
        while (size>=256) {
            n31_codec_checkpoint();
            size-=256;
            uint8_t *dst=d+size;
            const uint8_t *src=s+size;
            if (((uintptr_t)dst|(uintptr_t)src)&3) __real_memmove(dst,src,256);
            else for (unsigned i=64;i>0;i--) ((alias_word *)dst)[i-1]=((const alias_word *)src)[i-1];
        }
    } else {
        for (;size>=256;d+=256,s+=256,size-=256) {
            n31_codec_checkpoint();
            if (((uintptr_t)d|(uintptr_t)s)&3) __real_memmove(d,s,256);
            else for (unsigned i=0;i<64;i++) ((alias_word *)d)[i]=((const alias_word *)s)[i];
        }
    }
    __real_memmove(d,s,size);
    return dest;
}
void *__wrap_memset(void *dest,int value,size_t size)
{
    if (!in_codec || size<16) return __real_memset(dest,value,size);
    uint8_t *d=dest;
    uint32_t word=(uint8_t)value*0x01010101u;
    for (;size>=256;d+=256,size-=256) {
        n31_codec_checkpoint();
        if ((uintptr_t)d&3) __real_memset(d,value,256);
        else for (unsigned i=0;i<64;i++) ((alias_word *)d)[i]=word;
    }
    /* Small CELT scratch arrays otherwise fall back to a byte at a time. */
    if (!((uintptr_t)d&3)) {
        for (;size>=16;d+=16,size-=16) {
            alias_word *p=(alias_word *)d;
            p[0]=p[1]=p[2]=p[3]=word;
        }
    }
    if (size) __real_memset(d,value,size);
    return dest;
}
/* Opus and newlib invoke their fatal handlers only on a failed internal
 * invariant. Abandon that stream and return to the USB/BT loop. */
void n31_codec_fault(void) __attribute__((noreturn));
void n31_codec_fault(void)
{
    if (!in_codec) reset_stockos();
    finished=failed=true;
    n31_stack_switch(&worker,foreground);
    __builtin_unreachable();
}
void __wrap_abort(void) __attribute__((noreturn,alias("n31_codec_fault")));
void __wrap___chk_fail(void) __attribute__((noreturn,alias("n31_codec_fault")));
void __wrap___stack_chk_fail(void) __attribute__((noreturn,alias("n31_codec_fault")));

/* A zero USB block can still leave a filter tail. Only after the second
 * consecutive block are both the 13-sample history and the resampled PCM
 * guaranteed zero. Never use a level threshold for quiet attacks. */
static bool zero_input(void)
{
    for (unsigned i=0;i<512*2;i++)
        if (speaker_pcm[i]) return false;
    return true;
}

/* Opus documents its complete state as a contiguous, shallow-copyable
 * object. A zero frame that leaves *all* of it unchanged will repeat the
 * same packet indefinitely. Probe occasionally while its filters settle. */
static bool encoder_unchanged(void)
{
    const alias_word *a=(const alias_word *)encoder_storage;
    const alias_word *b=(const alias_word *)encoder_before;
    for (unsigned i=0;i<sizeof(encoder_storage)/sizeof(*a);i++) {
        if (!(i&255)) n31_codec_checkpoint();
        if (a[i]!=b[i]) return false;
    }
    return true;
}

static void encode_frame(void)
{
    OpusEncoder *encoder=(OpusEncoder *)encoder_storage;
    if (prev_epoch!=frame.epoch || frame.frame!=prev_frame+1) {
        resampler.started=0;
        zero_blocks=0;
        repeat_silence=false;
        int size=opus_encoder_get_size(2);
        if (size<=0 || (unsigned)size>sizeof(encoder_storage) || ds5_speaker_init(encoder)!=OPUS_OK)
            n31_codec_fault();
    }
    n31_codec_checkpoint();
    if (!zero_input()) {
        zero_blocks=0;
        repeat_silence=false;
    } else if (zero_blocks<16) ++zero_blocks;
    if (zero_blocks<=2)
        ds5_speaker_resample(&resampler,speaker_pcm,stereo,n31_codec_checkpoint);
    n31_codec_checkpoint();
    /* ds5_codec_work only replaces the tag. Keep frame.opus, while the
     * foreground still sends fresh haptics, routing, counters and CRC. */
    if (!repeat_silence) {
        bool probe=zero_blocks==16;
        if (probe) memcpy(encoder_before,encoder_storage,sizeof(encoder_storage));
        if (ds5_speaker_encode(encoder,stereo,frame.opus)!=OPUS_OK) n31_codec_fault();
        if (probe) {
            repeat_silence=encoder_unchanged();
            /* Retain the empty resampler history until the next probe. */
            if (!repeat_silence) zero_blocks=2;
        }
    }
    finished=true;
    n31_stack_switch(&worker,foreground);
    __builtin_unreachable();
}
static void decode_frame(void)
{
    OpusDecoder *decoder=(OpusDecoder *)decoder_storage;
    if (decoded_epoch!=mic_work.epoch || decoded_number+1!=mic_work.number) {
        int size=opus_decoder_get_size(1);
        if (size<=0 || (unsigned)size>sizeof(decoder_storage) || ds5_mic_init(decoder)!=OPUS_OK)
            n31_codec_fault();
    }
    n31_codec_checkpoint();
    if (ds5_mic_decode(decoder,mic_work.opus,sizeof(mic_work.opus),mic_output)!=OPUS_OK &&
        ds5_mic_decode(decoder,NULL,0,mic_output)!=OPUS_OK) n31_codec_fault();
    finished=true;
    n31_stack_switch(&worker,foreground);
    __builtin_unreachable();
}
static bool take_job(void)
{
    /* Limit either direction to one frame before checking the other queue. */
    if (!last_was_mic && ds5_capture_work(&mic_work)) decoding=true;
    else if ((speaker_pcm=ds5_codec_work(&frame))!=NULL) decoding=false;
    else if (last_was_mic && ds5_capture_work(&mic_work)) decoding=true;
    else return false;
    last_was_mic=decoding;
    return true;
}
void ds5_codec_step(void)
{
    if (worker && !(decoding ? ds5_capture_current(&mic_work) : ds5_codec_current(&frame))) {
        worker=NULL;
        if (decoding) decoded_epoch=0;
        else prev_epoch=0;
    }
    if (!worker) {
        if (!take_job()) return;
        /* Bare-metal startup does not run newlib's stack protector constructor. */
        extern uintptr_t __stack_chk_guard;
        if (!__stack_chk_guard) __stack_chk_guard=(USEC ^ (uintptr_t)stack) | 0x100;

        /* n31_stack_switch restores r3-r11 and pops the Thumb return PC. */
        worker=stack+sizeof(stack)/sizeof(*stack)-10;
        worker[9]=(uintptr_t)(decoding ? decode_frame : encode_frame);
        finished=failed=false;
    }
    slice_start=USEC;
    in_codec=true;
    n31_stack_switch(&foreground,worker);
    in_codec=false;
    if (!finished) return;
    worker=NULL;
    if (decoding) {
        if (failed) {
            ds5_capture_failed(&mic_work);
            decoded_epoch=0;
        } else {
            ds5_capture_result(&mic_work,mic_output);
            decoded_epoch=mic_work.epoch;
            decoded_number=mic_work.number;
        }
        return;
    }
    if (failed) ds5_codec_failed(frame.epoch);
    if (!failed && ds5_codec_result(&frame)) {
        prev_epoch=frame.epoch;
        prev_frame=frame.frame;
    } else prev_epoch=0;
}
