#ifndef N31_AUDIO_RESAMPLE_H
#define N31_AUDIO_RESAMPLE_H
#include <stdint.h>
#include <string.h>

/* Measured with audio/test_pico_speaker.cpp --coefficients against the pinned
 * WDL 12-tap sinc, 15 phases, 51200:48000. Coefficients are signed Q28. */
static const int32_t ds5_sinc[15][12]={
    {109969,-1074288,4638644,-11894085,20274010,244328000,20274010,-11894085,4638644,-1074288,109969,0},
    {85481,-841643,3431837,-7505756,6101307,242679520,36271872,-16472967,5858898,-1307067,135216,-1059},
    {63195,-621027,2289940,-3457876,-6073945,237779280,53853292,-21060390,7030662,-1525054,159171,-1656},
    {44005,-421245,1253112,133776,-16150256,229761216,72711616,-25445886,8083081,-1710585,179158,-2483},
    {28336,-248132,350046,3187929,-24095752,218843280,92482064,-29395830,8938680,-1843784,191904,-3294},
    {16236,-104816,-401606,5656764,-29944484,205319472,112751224,-32660354,9516396,-1903353,193632,-3749},
    {7475,7908,-994335,7523568,-33790536,189549552,133068792,-34981600,9735281,-1867614,180214,-3421},
    {1634,91136,-1429497,8799369,-35780272,171946320,152961168,-36103156,9518771,-1715793,147402,-1810},
    {-1810,147402,-1715793,9518771,-36103156,152961168,171946320,-35780272,8799369,-1429497,91136,1634},
    {-3421,180214,-1867614,9735281,-34981600,133068792,189549552,-33790536,7523568,-994335,7908,7475},
    {-3749,193632,-1903353,9516396,-32660354,112751224,205319472,-29944484,5656764,-401606,-104816,16236},
    {-3294,191904,-1843784,8938680,-29395830,92482064,218843280,-24095752,3187929,350046,-248132,28336},
    {-2483,179158,-1710585,8083081,-25445886,72711616,229761216,-16150256,133776,1253112,-421245,44005},
    {-1656,159171,-1525054,7030662,-21060390,53853292,237779280,-6073945,-3457876,2289940,-621027,63195},
    {-1059,135216,-1307067,5858898,-16472967,36271872,242679520,6101307,-7505756,3431837,-841643,85481},
};
struct ds5_resampler {
    int16_t window[(13+512)*2];
    int started;
};
static inline int16_t ds5_sinc_sample(int64_t sum)
{
    int32_t value=(int32_t)((sum+(1<<27))>>28);
    return (int16_t)(value>32767 ? 32767 : value< -32768 ? -32768 : value);
}
static inline void ds5_speaker_resample(struct ds5_resampler *s,const int16_t input[1024],
                                        int16_t output[960],void (*checkpoint)(void))
{
    /* WDL supplies 473 output frames on its first call, followed by 480
     * thereafter. The Pico hands Opus its entire zero-initialized output
     * buffer on the first call, including the seven untouched stereo frames. */
    unsigned phase=s->started?8:0;
    const int16_t *src=s->window+(s->started?0:16);
    unsigned count=s->started?480:473;
    if (!s->started) memset(s->window,0,13*2*sizeof(int16_t));
    memcpy(s->window+26,input,1024*sizeof(int16_t));
    for (unsigned i=0;i<count;i++) {
        if (checkpoint && !(i&31)) checkpoint();
        int64_t left=0,right=0;
        for (unsigned tap=0;tap<12;tap++) {
            int32_t c=ds5_sinc[phase][tap];
            left+=(int64_t)c*src[2*tap];
            right+=(int64_t)c*src[2*tap+1];
        }
        output[2*i]=ds5_sinc_sample(left);
        output[2*i+1]=ds5_sinc_sample(right);
        src+=2;
        if (++phase==15) { phase=0; src+=2; }
    }
    if (!s->started) memset(output+2*count,0,(480-count)*2*sizeof(int16_t));
    memcpy(s->window,s->window+1024,26*sizeof(int16_t));
    s->started=1;
}
#endif
