/* Play short haptics test pulses on the Nano or meter a selected USB audio device. */
#include <CoreAudio/CoreAudio.h>
#include <CoreFoundation/CoreFoundation.h>
#include <limits.h>
#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static OSStatus property(AudioObjectID id, AudioObjectPropertySelector selector,
                         AudioObjectPropertyScope scope, UInt32 *size, void *data)
{
    AudioObjectPropertyAddress address={selector,scope,kAudioObjectPropertyElementMain};
    return AudioObjectGetPropertyData(id,&address,0,NULL,size,data);
}

static AudioDeviceID find_output(CFStringRef manufacturer, CFStringRef name)
{
    AudioObjectPropertyAddress address={kAudioHardwarePropertyDevices,
        kAudioObjectPropertyScopeGlobal,kAudioObjectPropertyElementMain};
    UInt32 size=0;
    if (AudioObjectGetPropertyDataSize(kAudioObjectSystemObject,&address,0,NULL,&size)) return 0;
    AudioDeviceID *devices=malloc(size), match=0;
    if (devices && !property(kAudioObjectSystemObject,address.mSelector,address.mScope,&size,devices)) {
        for (unsigned i=0;i<size/sizeof(*devices);i++) {
            UInt32 transport=0, n=sizeof(transport);
            if (property(devices[i],kAudioDevicePropertyTransportType,address.mScope,&n,&transport) ||
                transport!=kAudioDeviceTransportTypeUSB) continue;
            CFStringRef maker=NULL;
            n=sizeof(maker);
            if (property(devices[i],kAudioObjectPropertyManufacturer,address.mScope,&n,&maker) || !maker) continue;
            int ours=CFEqual(maker,manufacturer);
            CFRelease(maker);
            if (!ours) continue;
            if (name) {
                CFStringRef product=NULL;
                n=sizeof(product);
                if (property(devices[i],kAudioObjectPropertyName,address.mScope,&n,&product) || !product) continue;
                int matches=CFEqual(product,name);
                CFRelease(product);
                if (!matches) continue;
            }
            AudioStreamBasicDescription fmt={0};
            n=sizeof(fmt);
            if (property(devices[i],kAudioDevicePropertyStreamFormat,kAudioDevicePropertyScopeOutput,&n,&fmt) ||
                fmt.mSampleRate!=48000 || fmt.mChannelsPerFrame!=4 || fmt.mFormatID!=kAudioFormatLinearPCM ||
                !(fmt.mFormatFlags & kAudioFormatFlagIsFloat) || fmt.mBitsPerChannel!=32) continue;
            if (match) { match=0; break; }
            match=devices[i];
        }
    }
    free(devices);
    return match;
}

struct playback { unsigned pos, target; int silent; float wave[480]; atomic_int finished; atomic_uint frames; };
static OSStatus render(AudioObjectID id,const AudioTimeStamp *now,const AudioBufferList *in,
                       const AudioTimeStamp *in_time,AudioBufferList *out,
                       const AudioTimeStamp *out_time,void *user)
{
    (void)id; (void)now; (void)in; (void)in_time; (void)out_time;
    struct playback *p=user;
    if (!out) return noErr;
    unsigned channels=0, frames=0;
    int valid=1;
    for (unsigned b=0;b<out->mNumberBuffers;b++) {
        AudioBuffer *buf=&out->mBuffers[b];
        if (!buf->mData || !buf->mNumberChannels || buf->mNumberChannels>4) { valid=0; continue; }
        memset(buf->mData,0,buf->mDataByteSize);
        unsigned stride=sizeof(float)*buf->mNumberChannels;
        unsigned count=buf->mDataByteSize/stride;
        if ((b && frames!=count) || buf->mDataByteSize%stride) valid=0;
        frames=count; channels+=buf->mNumberChannels;
    }
    if (!valid || channels!=4) { atomic_store(&p->finished,-1); return noErr; }
    if (atomic_load(&p->finished)) return noErr;
    unsigned first=0;
    for (unsigned b=0;!p->silent && b<out->mNumberBuffers;b++) {
        AudioBuffer *buf=&out->mBuffers[b];
        float *samples=buf->mData;
        for (unsigned i=0;i<frames;i++) {
            unsigned t=p->pos+i;
            unsigned c=t<24000?2:3;
            unsigned phase=t%24000;
            if (t>=48000 || phase>=12000 || c<first || c>=first+buf->mNumberChannels) continue;
            float gain=phase<480?phase/480.f:phase>11520?(12000-phase)/480.f:1.f;
            samples[i*buf->mNumberChannels+c-first]=gain*p->wave[phase%480];
        }
        first+=buf->mNumberChannels;
    }
    p->pos+=frames;
    atomic_store(&p->frames,p->pos);
    if (p->pos>=p->target) atomic_store(&p->finished,1);
    return noErr;
}

static OSStatus running_changed(AudioObjectID dev,UInt32 count,const AudioObjectPropertyAddress *addresses,void *ctx)
{
    (void)dev; (void)count; (void)addresses;
    atomic_fetch_add((atomic_uint *)ctx,1);
    return noErr;
}

static int monitor_idle(AudioDeviceID dev)
{
    AudioObjectPropertyAddress address={kAudioDevicePropertyDeviceIsRunningSomewhere,
        kAudioObjectPropertyScopeGlobal,kAudioObjectPropertyElementMain};
    static atomic_uint changes;
    if (AudioObjectAddPropertyListener(dev,&address,running_changed,&changes)) return 1;
    puts("ready");
    fflush(stdout);
    char line[16];
    int error=0;
    while (fgets(line,sizeof(line),stdin)) {
        UInt32 running=0, n=sizeof(running);
        if (property(dev,address.mSelector,address.mScope,&n,&running)) { error=1; break; }
        printf("%u %u\n",(unsigned)running,atomic_load(&changes));
        fflush(stdout);
    }
    AudioObjectRemovePropertyListener(dev,&address,running_changed,&changes);
    return error;
}

int main(int argc,char **argv)
{
    int play=argc==2 && !strcmp(argv[1],"--play");
    int silent=argc==3 && !strcmp(argv[1],"--silence");
    int metered=argc==4 && !strcmp(argv[1],"--meter-silence");
    int idle=argc==4 && !strcmp(argv[1],"--meter-idle");
    long seconds=1;
    if (silent) {
        char *end;
        seconds=strtol(argv[2],&end,10);
        if (*end || seconds<1 || seconds>600) return 2;
    }
    if (argc!=1 && !play && !silent && !metered && !idle) { fprintf(stderr,"Usage: %s [--play | --silence seconds | --meter-{silence,idle} manufacturer product]\n",argv[0]); return 2; }
    CFStringRef maker=NULL, name=NULL;
    if (metered || idle) {
        maker=CFStringCreateWithCString(NULL,argv[2],kCFStringEncodingUTF8);
        name=CFStringCreateWithCString(NULL,argv[3],kCFStringEncodingUTF8);
        if (!maker || !name) return 2;
    }
    AudioDeviceID dev=find_output(maker ? maker : CFSTR("NanoApps"),name);
    if (maker) CFRelease(maker);
    if (name) CFRelease(name);
    if (!dev) { puts("No single matching USB 48 kHz four-channel output found."); return 1; }
    if (idle) return monitor_idle(dev);
    if (!play && !silent && !metered) { puts("NanoApps USB 48 kHz four-channel output found."); return 0; }
    struct playback p={.target=metered ? UINT_MAX : (unsigned)seconds*48000,.silent=silent || metered};
    for (unsigned i=0;i<480;i++) p.wave[i]=0.12f*(float)sin(i*2.0*3.141592653589793/480);
    AudioDeviceIOProcID proc=NULL;
    if (AudioDeviceCreateIOProcID(dev,render,&p,&proc)) return 1;
    OSStatus result=AudioDeviceStart(dev,proc);
    if (!result) {
        if (metered) {
            for (int i=0;i<160 && !atomic_load(&p.frames) && !atomic_load(&p.finished);i++) usleep(25000);
            if (atomic_load(&p.frames)) {
                puts("ready");
                fflush(stdout);
                char line[16];
                while (fgets(line,sizeof(line),stdin) && !atomic_load(&p.finished)) {
                    printf("%u\n",atomic_load(&p.frames));
                    fflush(stdout);
                }
            }
        } else {
            for (long i=0;i<(seconds+4)*40 && !atomic_load(&p.finished);i++) usleep(25000);
        }
        result=AudioDeviceStop(dev,proc);
    }
    AudioDeviceDestroyIOProcID(dev,proc);
    if (metered) return result || !atomic_load(&p.frames) || atomic_load(&p.finished)<0;
    if (result || atomic_load(&p.finished)!=1) { puts("Playback incomplete."); return 1; }
    if (silent) printf("CoreAudio supplied %u silent four-channel PCM frames.\n",p.pos);
    else puts("CoreAudio submitted rear-left then rear-right test pulses.");
    return 0;
}
