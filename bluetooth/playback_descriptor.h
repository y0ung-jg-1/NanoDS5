#ifndef DS5_PLAYBACK_DESCRIPTOR_H
#define DS5_PLAYBACK_TERMINALS \
    12,0x24,2,1,1,1,0,4,0x33,0,0,0, \
    9,0x24,3,2,1,3,0,1,0
#define DS5_AS_DESCRIPTOR(itf,terminal,channels,ep,attributes,packet_lo,packet_hi,interval) \
    9,4,itf,0,0,1,2,0,0, \
    9,4,itf,1,1,1,2,0,0, \
    7,0x24,1,terminal,1,1,0, \
    11,0x24,2,1,channels,2,16,1,0x80,0xbb,0, \
    9,5,ep,attributes,packet_lo,packet_hi,interval,0,0, \
    7,0x25,1,0,0,0,0
#define DS5_PLAYBACK_DESCRIPTOR(ep,interval) \
    8,11,1,2,1,0,0,0, \
    9,4,1,0,0,1,1,0,0, \
    9,0x24,1,0,1,30,0,1,2, \
    DS5_PLAYBACK_TERMINALS, \
    DS5_AS_DESCRIPTOR(2,1,4,ep,0x09,0x88,1,interval)
#define DS5_DUPLEX_DESCRIPTOR(out_ep,in_ep,interval) \
    8,11,1,3,1,0,0,0, \
    9,4,1,0,0,1,1,0,0, \
    10,0x24,1,0,1,74,0,2,2,3, \
    12,0x24,2,1,1,1,6,4,0x33,0,0,0, \
    12,0x24,6,2,1,1,3,0,0,0,0,0, \
    9,0x24,3,3,1,3,4,2,0, \
    12,0x24,2,4,2,4,3,2,3,0,0,0, \
    10,0x24,6,5,4,1,3,0,0,0, \
    9,0x24,3,6,1,1,1,5,0, \
    DS5_AS_DESCRIPTOR(2,1,4,out_ep,0x09,0x88,1,interval), \
    DS5_AS_DESCRIPTOR(3,6,2,in_ep,0x05,196,0,interval)
#ifdef N31_SPEAKER
#define N31_AUDIO_DESCRIPTOR(interval) DS5_DUPLEX_DESCRIPTOR(2,0x81,interval)
#define N31_USB_INTERFACES 4
#else
#define N31_AUDIO_DESCRIPTOR(interval) DS5_PLAYBACK_DESCRIPTOR(2,interval)
#define N31_USB_INTERFACES 3
#endif
#endif
