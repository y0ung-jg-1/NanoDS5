/* Measure USB OUT -> controller timestamp echo -> HID input on this Mac.
 * DualSense common-state offsets follow USBSetStateData and USBGetStateData.
 * Timestamp-only runs enable no output fields. --triggers exercises L2/R2. */
#include <IOKit/IOKitLib.h>
#include <IOKit/hid/IOHIDManager.h>
#include <IOKit/IOCFPlugIn.h>
#include <IOKit/usb/IOUSBLib.h>
#include <mach/mach_time.h>
#include <inttypes.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "../bluetooth/echo_trace.h"

static mach_timebase_info_data_t scale;
static uint32_t token;
static uint64_t submit, echo;
static int listening;

struct control_pipe {
    IOUSBDeviceInterface500 **usb;
    uint16_t interface_number;
};

/* Address the USB interface that owns the selected gamepad. Composite
 * bridges may also have audio, keyboard and consumer-control interfaces. */
static IOUSBDeviceInterface500 **open_gamepad_ep0(IOHIDDeviceRef dev, int *interface_number)
{
    io_registry_entry_t entry = IOHIDDeviceGetService(dev);
    if (!entry || IOObjectRetain(entry)) return NULL;
    while (!IOObjectConformsTo(entry, "IOUSBHostDevice")) {
        if (IOObjectConformsTo(entry, "IOUSBHostInterface")) {
            CFTypeRef value = IORegistryEntryCreateCFProperty(entry, CFSTR("bInterfaceNumber"),
                                                               kCFAllocatorDefault, 0);
            int number;
            if (value && CFGetTypeID(value) == CFNumberGetTypeID() &&
                CFNumberGetValue(value, kCFNumberIntType, &number) && number >= 0 && number <= 255)
                *interface_number = number;
            if (value) CFRelease(value);
        }
        io_registry_entry_t parent = IO_OBJECT_NULL;
        IOReturn rc = IORegistryEntryGetParentEntry(entry, kIOServicePlane, &parent);
        IOObjectRelease(entry);
        if (rc) return NULL;
        entry = parent;
    }
    if (*interface_number < 0) {
        IOObjectRelease(entry);
        return NULL;
    }
    IOCFPlugInInterface **plugin = NULL;
    SInt32 score = 0;
    IOReturn rc = IOCreatePlugInInterfaceForService(entry, kIOUSBDeviceUserClientTypeID,
                                                     kIOCFPlugInInterfaceID, &plugin, &score);
    IOObjectRelease(entry);
    if (rc || !plugin) return NULL;
    IOUSBDeviceInterface500 **usb = NULL;
    HRESULT hr = (*plugin)->QueryInterface(plugin, CFUUIDGetUUIDBytes(kIOUSBDeviceInterfaceID500),
                                            (LPVOID *)&usb);
    (*plugin)->Release(plugin);
    return hr == S_OK ? usb : NULL;
}

/* Read the host-selected USB audio alternates without claiming either audio
 * interface from CoreAudio. Legacy bridge firmware may lack the F9 flags. */
static int audio_state(IOHIDDeviceRef dev, char **interfaces)
{
    int pad_interface=-1;
    int numbers[2];
    for (unsigned i=0;i<2;i++) {
        char *end;
        long n=strtol(interfaces[i],&end,10);
        if (end==interfaces[i] || *end || n < -1 || n > 255) return 2;
        numbers[i]=(int)n;
    }
    IOUSBDeviceInterface500 **usb=open_gamepad_ep0(dev,&pad_interface);
    for (unsigned i=0;i<2;i++) {
        uint8_t setting=0;
        IOUSBDevRequestTO req={.bmRequestType=0x81,.bRequest=10,.wIndex=(uint16_t)numbers[i],
                               .wLength=1,.pData=&setting,.noDataTimeout=500,.completionTimeout=500};
        int ok=usb && numbers[i]>=0 && !(*usb)->DeviceRequestTO(usb,&req) && req.wLenDone==1;
        printf("%d ",ok ? (int)setting : -1);
    }
    if (usb) (*usb)->Release(usb);
    uint8_t report[64]={0};
    CFIndex len=sizeof(report);
    IOReturn rc=IOHIDDeviceGetReport(dev,kIOHIDReportTypeFeature,0xf9,report,&len);
    printf("%d\n",!rc && len>=3 && report[0]==0xf9 && (report[2]&0x80) ? report[2] : -1);
    return 0;
}

static void input(void *ctx, IOReturn status, void *sender, IOHIDReportType type,
                  uint32_t id, uint8_t *p, CFIndex n, uint64_t timestamp)
{
    (void)ctx;
    (void)sender;
    if (status || type != kIOHIDReportTypeInput || id != 1 || n != 64 || p[0] != 1) return;
    if (listening && timestamp >= submit && !memcmp(p + 44, &token, sizeof(token))) {
        echo = timestamp;
        listening = 0;
        CFRunLoopStop(CFRunLoopGetCurrent());
    }
}

struct marker {
    _Atomic uint64_t submitted, returned;
    uint64_t echoed;
    IOReturn status;
    uint32_t inputs, fresh_inputs;
};
struct paced_capture {
    struct marker *samples;
    uint32_t first_token, count, issued;
    uint32_t input_slot, previous_sensor;
    bool have_sensor, clock_error, allocation_error;
    uint64_t last_input;
    uint64_t *candidate_times;
    size_t time_count, time_capacity;
    int pid;
    IOHIDDeviceRef dev;
    const struct control_pipe *ep0;
    uint64_t period;
    atomic_bool finished;
};

static void paced_input(void *ctx, IOReturn status, void *sender, IOHIDReportType type,
                        uint32_t id, uint8_t *p, CFIndex n, uint64_t timestamp)
{
    (void)sender;
    if (status || type!=kIOHIDReportTypeInput || id!=1 || n!=64 || p[0]!=1) return;
    struct paced_capture *capture=ctx;
    /* Bin HID timestamps between actual submissions. The last bin includes the
     * drain and is excluded from the CSV. A repeated sensor timestamp stays
     * a duplicate across an output boundary. Input reports arrive in order. */
    if (timestamp<capture->last_input) capture->clock_error=true;
    capture->last_input=timestamp;
    uint32_t sensor;
    memcpy(&sensor,p+28,sizeof(sensor));
    bool fresh=capture->have_sensor && sensor!=capture->previous_sensor;
    capture->previous_sensor=sensor;
    capture->have_sensor=true;
    while (capture->input_slot+1<capture->count) {
        uint64_t next=atomic_load(&capture->samples[capture->input_slot+1].submitted);
        if (!next || next>timestamp) break;
        ++capture->input_slot;
    }
    struct marker *bin=&capture->samples[capture->input_slot];
    uint64_t bin_start=atomic_load(&bin->submitted);
    if (bin_start && timestamp>=bin_start) {
        ++bin->inputs;
        if (fresh) {
            ++bin->fresh_inputs;
            /* A submitter can be preempted between reading its clock and
             * publishing the return time. Resolve candidates after it joins. */
            uint64_t end=atomic_load(&bin->returned);
            if ((!end || timestamp<=end) && !capture->allocation_error) {
                if (capture->time_count==capture->time_capacity) {
                    size_t cap=capture->time_capacity ? 2*capture->time_capacity : 64;
                    uint64_t *times=realloc(capture->candidate_times,cap*sizeof(*times));
                    if (!times) { capture->allocation_error=true; return; }
                    capture->candidate_times=times;
                    capture->time_capacity=cap;
                }
                capture->candidate_times[capture->time_count++]=timestamp;
            }
        }
    }
    uint32_t received;
    memcpy(&received,p+44,sizeof(received));
    uint32_t index=received-capture->first_token;
    if (index>=capture->count) return;
    struct marker *sample=&capture->samples[index];
    uint64_t start=atomic_load(&sample->submitted);
    if (!sample->echoed && start && timestamp>=start) sample->echoed=timestamp;
}

static double micros(uint64_t ticks)
{
    return (double)ticks*scale.numer/scale.denom/1000;
}

static IOReturn write_game_report(IOHIDDeviceRef dev, const struct control_pipe *ep0,
                                  int pid, uint8_t out[64])
{
    uint16_t size=pid==0x0df2 ? 64 : 48;
    if (!ep0) return IOHIDDeviceSetReport(dev,kIOHIDReportTypeOutput,2,out,size);
    IOUSBDevRequestTO req={.bmRequestType=0x21,.bRequest=9,.wValue=0x0202,.wIndex=ep0->interface_number,
                           .wLength=size,.pData=out,.noDataTimeout=1200,.completionTimeout=1200};
    IOReturn rc=(*ep0->usb)->DeviceRequestTO(ep0->usb,&req);
    if (!rc && req.wLenDone!=size) return kIOReturnUnderrun;
    return rc;
}

static IOReturn send_marker(IOHIDDeviceRef dev, const struct control_pipe *ep0, int pid, uint32_t marker)
{
    uint8_t out[64]={2};
    memcpy(out+33,&marker,sizeof(marker));
    return write_game_report(dev,ep0,pid,out);
}

static void collect_until(uint64_t deadline)
{
    uint64_t now;
    while ((now=mach_absolute_time())<deadline)
        CFRunLoopRunInMode(kCFRunLoopDefaultMode,micros(deadline-now)/1e6,false);
}

/* The run loop must keep draining HID input even when a USB write blocks.
 * Only the receiver writes echoed. Only the sender writes the USB call times. */
static void *send_paced(void *ctx)
{
    struct paced_capture *capture=ctx;
    uint64_t deadline=mach_absolute_time();
    for (uint32_t i=0;i<capture->count;i++) {
        if (i) mach_wait_until(deadline);
        struct marker *sample=&capture->samples[i];
        sample->submitted=mach_absolute_time();
        sample->status=send_marker(capture->dev,capture->ep0,capture->pid,capture->first_token+i);
        sample->returned=mach_absolute_time();
        capture->issued=i+1;
        if (sample->status) break;
        deadline+=capture->period;
        /* If a write spans a deadline, skip its slot instead of catching up in a burst. */
        if (deadline<=sample->returned)
            deadline+=((sample->returned-deadline)/capture->period+1)*capture->period;
    }
    atomic_store(&capture->finished,true);
    return NULL;
}

static int paced_echoes(IOHIDDeviceRef dev,const struct control_pipe *ep0,int pid,uint32_t count,unsigned period_ms)
{
    struct marker *samples=calloc(count,sizeof(*samples));
    if (!samples) return 3;
    /* Keep these tokens outside the device diagnostic range and away from zero. */
    struct paced_capture capture={
        .samples=samples,.first_token=0x41000000u+arc4random_uniform(0x800000),
        .count=count,.pid=pid,.dev=dev,.ep0=ep0,.period=(uint64_t)period_ms*1000000*scale.denom/scale.numer
    };
    atomic_init(&capture.finished,false);
    for (uint32_t i=0;i<count;i++) {
        atomic_init(&samples[i].submitted,0);
        atomic_init(&samples[i].returned,0);
    }
    uint8_t buf[128];
    IOHIDDeviceRegisterInputReportWithTimeStampCallback(dev,buf,sizeof(buf),paced_input,&capture);
    IOHIDDeviceScheduleWithRunLoop(dev,CFRunLoopGetCurrent(),kCFRunLoopDefaultMode);
    pthread_t sender;
    if (pthread_create(&sender,NULL,send_paced,&capture)) {
        IOHIDDeviceUnscheduleFromRunLoop(dev,CFRunLoopGetCurrent(),kCFRunLoopDefaultMode);
        free(samples);
        return 3;
    }
    while (!atomic_load(&capture.finished)) CFRunLoopRunInMode(kCFRunLoopDefaultMode,0.05,false);
    pthread_join(sender,NULL);
    collect_until(samples[capture.issued-1].returned+(uint64_t)2000000000*scale.denom/scale.numer);
    IOHIDDeviceUnscheduleFromRunLoop(dev,CFRunLoopGetCurrent(),kCFRunLoopDefaultMode);
    if (capture.clock_error || capture.allocation_error) {
        fputs("Incomplete HID timestamp capture.\n",stderr);
        free(capture.candidate_times);
        free(samples);
        return 3;
    }
    size_t pos=0;
    puts("sample,usb_call_us,roundtrip_us,usb_status,submit_offset_us,input_reports,fresh_inputs,"
         "fresh_in_call,first_fresh_in_call_us,last_fresh_in_call_us");
    unsigned missing=0, failed=0;
    for (uint32_t i=0;i<capture.issued;i++) {
        const struct marker *s=&samples[i];
        printf("%u,%.3f,",i+1,micros(s->returned-s->submitted));
        if (!s->status && s->echoed && s->echoed>=s->submitted) printf("%.3f",micros(s->echoed-s->submitted));
        else if (s->status) ++failed;
        else ++missing;
        printf(",0x%x,%.3f",s->status,micros(s->submitted-samples[0].submitted));
        if (i+1<capture.issued) printf(",%u,%u",s->inputs,s->fresh_inputs);
        else printf(",,");
        while (pos<capture.time_count && capture.candidate_times[pos]<s->submitted) ++pos;
        size_t begin=pos;
        while (pos<capture.time_count && capture.candidate_times[pos]<=s->returned) ++pos;
        printf(",%zu",pos-begin);
        if (pos>begin) printf(",%.3f,%.3f",micros(capture.candidate_times[begin]-s->submitted),
                              micros(capture.candidate_times[pos-1]-s->submitted));
        else printf(",,");
        putchar('\n');
    }
    fprintf(stderr,"%u submitted, %u USB errors, %u accepted without an observed echo\n",capture.issued,failed,missing);
    free(capture.candidate_times);
    free(samples);
    return failed || missing ? 4 : 0;
}

static int number(IOHIDDeviceRef dev, CFStringRef key)
{
    CFTypeRef value = IOHIDDeviceGetProperty(dev, key);
    int n = 0;
    if (value && CFGetTypeID(value) == CFNumberGetTypeID())
        CFNumberGetValue(value, kCFNumberIntType, &n);
    return n;
}

static int read_trace(IOHIDDeviceRef dev,struct ds5_echo_trace *trace)
{
    uint8_t raw[1+sizeof(*trace)]={0};
    CFIndex n=sizeof(raw);
    if (IOHIDDeviceGetReport(dev,kIOHIDReportTypeFeature,DS5_TRACE_ID,raw,&n) ||
        n!=(CFIndex)sizeof(raw) || raw[0]!=DS5_TRACE_ID) return 0;
    memcpy(trace,raw+1,sizeof(*trace));
    return trace->magic==DS5_TRACE_MAGIC;
}

/* Raw DualSense input bytes 42/43 are R2/L2 stop and status; byte 48
 * carries the two active effect nibbles. Read the snapshot from EP0 so the
 * timing is host-observed command-to-feedback, including poll granularity. */
static bool trigger_snapshot(IOHIDDeviceRef dev,uint8_t in[64])
{
    CFIndex size=64;
    return !IOHIDDeviceGetReport(dev,kIOHIDReportTypeInput,1,in,&size) && size==64 && in[0]==1;
}

static bool trigger_step(IOHIDDeviceRef dev,const struct control_pipe *ep0,int pid,unsigned cycle,const char *step,
                         uint8_t sides,bool resistance,uint8_t expected,uint32_t marker)
{
    uint8_t out[64]={2,sides}, in[64]={0};
    for (unsigned i=0;i<2;i++) {
        if (!(sides & (4u<<i))) continue;
        uint8_t *effect=out+11+11*i;
        effect[0]=resistance ? 0x21 : 0x05;
        if (resistance) effect[2]=2; /* Only zone 9, strength 1. */
    }
    memcpy(out+33,&marker,4);
    uint64_t start=mach_absolute_time(), first_effect=0, first_echo=0;
    IOReturn rc=write_game_report(dev,ep0,pid,out);
    uint64_t returned=mach_absolute_time();
    unsigned reads=0;
    bool confirmed=false;
    /* A host-side timeout does not say whether the controller acted. */
    while (micros(mach_absolute_time()-returned)<2000000) {
        if (!trigger_snapshot(dev,in)) break;
        uint64_t t=mach_absolute_time();
        ++reads;
        if (in[48]==expected && !first_effect) first_effect=t;
        bool echoed=!memcmp(in+44,&marker,4);
        if (echoed && !first_echo) first_echo=t;
        if (echoed && in[48]==expected) { confirmed=true; break; }
        usleep(3000);
    }
    printf("%u,%s,%02x,",cycle,step,expected);
    if (reads) printf("%02x,%02x,%02x,%u,%u",in[48],in[42],in[43],in[6],in[5]);
    else fputs(",,,,",stdout);
    printf(",%u,%.3f,",reads,micros(returned-start));
    if (first_effect) printf("%.3f",micros(first_effect-start));
    putchar(',');
    if (first_echo) printf("%.3f",micros(first_echo-start));
    printf(",0x%x,%u\n",rc,confirmed);
    fflush(stdout);
    return confirmed && rc==kIOReturnSuccess;
}

static int trigger_feedback(IOHIDDeviceRef dev,const struct control_pipe *ep0,int pid,unsigned cycles)
{
    uint8_t in[64];
    if (!trigger_snapshot(dev,in) || in[48] || in[5] || in[6]) {
        fputs("Start with both triggers released and no active effect.\n",stderr);
        return 3;
    }
    uint32_t marker=0x41000000u+arc4random_uniform(0x800000);
    if (!memcmp(in+44,&marker,4)) ++marker;
    puts("cycle,step,expected_effect_hex,reported_effect_hex,right_status_hex,left_status_hex,"
         "right_axis,left_axis,ep0_reads,usb_call_us,first_effect_us,first_echo_us,usb_status,confirmed");
    if (!trigger_step(dev,ep0,pid,0,"marker-only",0,false,0,marker)) return 4;
    for (unsigned cycle=1;cycle<=cycles;cycle++) {
        if (!trigger_step(dev,ep0,pid,cycle,"R2-on",4,true,1,++marker) ||
            !trigger_step(dev,ep0,pid,cycle,"L2-on",8,true,0x11,++marker) ||
            !trigger_step(dev,ep0,pid,cycle,"R2-off",4,false,0x10,++marker) ||
            !trigger_step(dev,ep0,pid,cycle,"L2-off",8,false,0,++marker)) {
            if (!trigger_step(dev,ep0,pid,cycle,"reset-both",12,false,0,++marker))
                fputs("Could not confirm both triggers reset.\n",stderr);
            return 4;
        }
    }
    return 0;
}

int main(int argc, char **argv)
{
    char *end;
    int control=argc>3 && !strcmp(argv[argc-1],"--ep0");
    if (control) --argc;
    int stages=argc==4 && !strcmp(argv[3],"--stages");
    int triggers=argc==4 && (!strcmp(argv[3],"--triggers") || !strcmp(argv[3],"--triggers-ep0"));
    if (triggers && !strcmp(argv[3],"--triggers-ep0")) control=1;
    int paced=argc==5 && !strcmp(argv[3],"--period-ms");
    int audio=argc==5 && !control && !strcmp(argv[2],"--audio-state");
    if (argc != 3 && !stages && !paced && !triggers && !audio) {
        fputs("Usage: echo_timing_macos USB_registry_id samples [--stages | --period-ms 1..1000 | --triggers] [--ep0]\n"
              "       echo_timing_macos USB_registry_id --audio-state playback_interface capture_interface (-1 if absent)\n",stderr);
        return 2;
    }
    uint64_t registry = strtoull(argv[1], &end, 0);
    if (!registry || *end) return 2;
    long count = strtol(argv[2], &end, 10);
    if (!audio && (count < 1 || count > 1000 || *end)) return 2;
    long period_ms=paced ? strtol(argv[4],&end,10) : 0;
    if (paced && (*end || period_ms<1 || period_ms>1000)) return 2;
    io_service_t svc = IOServiceGetMatchingService(kIOMainPortDefault, IORegistryEntryIDMatching(registry));
    if (!svc) return 3;
    IOHIDDeviceRef dev = IOHIDDeviceCreate(NULL, svc);
    IOObjectRelease(svc);
    if (!dev || !IOHIDDeviceConformsTo(dev, 1, 5)) return 3;
    CFTypeRef transport = IOHIDDeviceGetProperty(dev, CFSTR(kIOHIDTransportKey));
    int pid = number(dev, CFSTR(kIOHIDProductIDKey));
    if (!transport || !CFEqual(transport, CFSTR("USB")) ||
        number(dev, CFSTR(kIOHIDVendorIDKey)) != 0x054c ||
        (pid != 0x0ce6 && pid != 0x0df2) || IOHIDDeviceOpen(dev, 0)) return 3;
    if (audio) {
        int result=audio_state(dev,argv+3);
        IOHIDDeviceClose(dev,0);
        CFRelease(dev);
        return result;
    }
    uint8_t buf[128];
    struct ds5_echo_trace trace;
    CFTypeRef maker=IOHIDDeviceGetProperty(dev,CFSTR(kIOHIDManufacturerKey));
    if (stages && (!maker || !CFEqual(maker,CFSTR("NanoApps")) || !read_trace(dev,&trace))) {
        fputs("Timing feature unavailable on this device.\n",stderr);
        IOHIDDeviceClose(dev,0);
        CFRelease(dev);
        return 3;
    }
    mach_timebase_info(&scale);
    struct control_pipe pipe={0};
    const struct control_pipe *ep0=NULL;
    if (control) {
        int iface=-1;
        pipe.usb=open_gamepad_ep0(dev,&iface);
        if (!pipe.usb) {
            fputs("Gamepad USB control endpoint unavailable.\n",stderr);
            IOHIDDeviceClose(dev,0);
            CFRelease(dev);
            return 3;
        }
        pipe.interface_number=(uint16_t)iface;
        ep0=&pipe;
    }
    if (paced || triggers) {
        int result=triggers ? trigger_feedback(dev,ep0,pid,(unsigned)count) :
                             paced_echoes(dev,ep0,pid,(uint32_t)count,(unsigned)period_ms);
        if (pipe.usb) (*pipe.usb)->Release(pipe.usb);
        IOHIDDeviceClose(dev,0);
        CFRelease(dev);
        return result;
    }
    IOHIDDeviceRegisterInputReportWithTimeStampCallback(dev, buf, sizeof(buf), input, NULL);
    IOHIDDeviceScheduleWithRunLoop(dev, CFRunLoopGetCurrent(), kCFRunLoopDefaultMode);
    printf("sample,usb_call_us,roundtrip_us,usb_status");
    if (stages) printf(",phase,epoch,uart_baud,output_queue_us,bt_submit_to_echo_us,input_to_fifo_us");
    putchar('\n');
    token = arc4random();
    unsigned lost = 0, incomplete = 0;
    for (long i = 0; i < count; ++i) {
        if (++token == 0) ++token;
        if (stages) token=DS5_TRACE_PREFIX | (token & 0x00ffffffu);
        listening = 1;
        echo = 0;
        submit = mach_absolute_time();
        IOReturn rc = send_marker(dev,ep0,pid,token);
        double usb_us = (double)(mach_absolute_time() - submit) * scale.numer / scale.denom / 1000;
        if (rc) {
            fprintf(stderr, "Output failed: 0x%x\n", rc);
            printf("%ld,%.3f,,0x%x%s\n", i + 1, usb_us, rc, stages ? ",,,,,," : "");
            ++lost;
            break;
        }
        CFRunLoopRunInMode(kCFRunLoopDefaultMode, 1, false);
        listening = 0;
        if (echo) {
            double us = (double)(echo - submit) * scale.numer / scale.denom / 1000;
            printf("%ld,%.3f,%.3f", i + 1, usb_us, us);
        } else {
            printf("%ld,%.3f,", i + 1, usb_us);
            ++lost;
        }
        printf(",0");
        if (stages) {
            if (read_trace(dev,&trace) && trace.token==token && trace.phase>=1 && trace.phase<=4) {
                printf(",%u,%u,%u",trace.phase,trace.epoch,trace.uart_baud);
                for (unsigned j=1;j<4;j++) {
                    putchar(',');
                    if (trace.phase>j) printf("%u",trace.us[j]-trace.us[j-1]);
                }
                if (trace.phase!=4) ++incomplete;
            } else {
                printf(",,,,,,");
                ++incomplete;
            }
        }
        putchar('\n');
        /* Vary phase relative to polling and allow the output queue to drain. */
        usleep(20000 + arc4random_uniform(40000));
    }
    IOHIDDeviceUnscheduleFromRunLoop(dev, CFRunLoopGetCurrent(), kCFRunLoopDefaultMode);
    if (pipe.usb) (*pipe.usb)->Release(pipe.usb);
    IOHIDDeviceClose(dev, 0);
    CFRelease(dev);
    fprintf(stderr, "%u missing echoes or USB errors\n", lost);
    if (stages) fprintf(stderr,"%u incomplete device traces\n",incomplete);
    return lost || incomplete ? 4 : 0;
}
