bool ds5_nano_request_disconnect(void) { return true; }
#include "ds5_link.h"
#include "../bluetooth/playback_descriptor.h"
#include "hci_acl.h"
#include "acl_tx.h"
#include <zlib.h>
#ifdef N31_SPEAKER
#include "microphone.h"
#endif

static uint8_t outgoing[N31_ACL_DATA];
static unsigned signal_reads;
int8_t ds5_nano_read_rssi(void) { ++signal_reads; return -23; }
void ds5_nano_dock_reset(bool reset_sleep) { (void)reset_sleep; }
void ds5_nano_host_suspend(bool suspended) { (void)suspended; }
const char *ds5_nano_board_serial(void) { return "0123456789ABCDEF2"; }
static void check_status(unsigned flags)
{
    uint8_t data[64];
    unsigned reads=signal_reads;
    assert(control(0xa1,1,0x03f9,data,1)==1 && data[0]==0xf9 && reads==signal_reads);
    assert(control(0xa1,1,0x03f9,data,64)==3 && data[0]==0xf9 && (int8_t)data[1]==-23 && data[2]==flags);
    assert(control_at(0xc1,1,0xf9,N31_USB_INTERFACES,data,1)==1 && (int8_t)data[0]==-23);
    assert(control_at(0xc1,1,0xf9,N31_USB_INTERFACES,data,63)==2 && data[1]==flags);
    assert(signal_reads==reads+3);
}
static unsigned sends,sent_length;
static bool sent_control;
static void send_bt(bool control,const uint8_t *p,unsigned size)
{
    assert(size<=sizeof(outgoing));
    ++sends; sent_control=control; sent_length=size;
    memcpy(outgoing,p,size);
}
static void seal(uint8_t *data,unsigned size)
{
    uint32_t crc=(uint32_t)crc32(0,data,size-4);
    for (unsigned i=0;i<4;i++) data[size-4+i]=(uint8_t)(crc>>(8*i));
}
static void feed_report(unsigned cid,const uint8_t *data,unsigned size)
{
    assert(cid==0x42 || cid==0x41);
    ds5_link_receive(cid==0x41,data,size);
}
static void fragments(unsigned cid,const uint8_t *data,unsigned size,unsigned split)
{
    struct n31_acl rx={0};
    uint8_t p[96]={2,13,0x20,(uint8_t)(4+split),0,(uint8_t)size,0,(uint8_t)cid,0};
    memcpy(p+9,data,split);
    n31_acl_input(&rx,13,p,9+split,feed_report);
    if (size==split) return;
    p[2]=0x10; p[3]=(uint8_t)(size-split);
    memcpy(p+5,data+split,size-split);
    n31_acl_input(&rx,12,p,5+size-split,feed_report); /* unrelated connection */
    n31_acl_input(&rx,13,p,5+size-split,feed_report);
}
static unsigned received;
static uint8_t tx_fixture[N31_ACL_DATA];
static void expect_tx(unsigned cid,const uint8_t *p,unsigned size)
{
    assert(cid==0x40+received && size==sizeof(tx_fixture) && !memcmp(p,tx_fixture,size));
    ++received;
}
static void test_immediate_tx(unsigned mtu,unsigned credits)
{
    struct n31_acl_tx tx={0};
    struct n31_acl rx={0};
    uint8_t producer[N31_ACL_DATA], frame[9+N31_ACL_DATA];
    n31_acl_limits(&tx,mtu,credits);
    /* Start at the final queue slot so following signalling wraps around. */
    tx.head=N31_ACL_SLOTS-1;
    memcpy(producer,tx_fixture,sizeof(producer));
    received=0;
    unsigned n=n31_acl_start(&tx,17,0x40,producer,sizeof(producer),frame);
    memset(producer,0,sizeof(producer));
    assert(n>9 && n<=sizeof(frame) && tx.flight==1);
    assert(tx.count==(sizeof(producer)+4>mtu));
    n31_acl_input(&rx,17,frame,n,expect_tx);
    assert(n31_acl_enqueue(&tx,0x41,tx_fixture,sizeof(tx_fixture)));
    while (tx.count) {
        if (tx.flight==credits) {
            assert(!n31_acl_take(&tx,17,frame));
            n31_acl_completed(&tx,1);
        }
        n=n31_acl_take(&tx,17,frame);
        assert(n>5 && n-5<=mtu && tx.flight<=credits);
        n31_acl_input(&rx,17,frame,n,expect_tx);
    }
    assert(received==2);
}
static void test_tx(void)
{
    const unsigned mtus[]={5,17,27,78,79,82,83,255,1021};
    for (unsigned m=0;m<sizeof(mtus)/sizeof(mtus[0]);m++) {
        for (unsigned credits=1;credits<=8;credits++) {
            struct n31_acl_tx tx={0};
            struct n31_acl rx={0};
            uint8_t h4[9+N31_ACL_DATA];
            n31_acl_limits(&tx,mtus[m],credits); received=0;
            for (unsigned i=0;i<N31_ACL_DATA;i++) tx_fixture[i]=(uint8_t)(i+m);
            for (unsigned i=0;i<N31_ACL_SLOTS;i++)
                assert(n31_acl_enqueue(&tx,0x40+i,tx_fixture,sizeof(tx_fixture)));
            assert(!n31_acl_enqueue(&tx,1,tx_fixture,sizeof(tx_fixture)));
            while (tx.count) {
                if (tx.flight==credits) {
                    assert(!n31_acl_take(&tx,17,h4));
                    n31_acl_completed(&tx,1);
                }
                unsigned n=n31_acl_take(&tx,17,h4);
                assert(n>5 && n-5<=mtus[m] && tx.flight<=credits);
                n31_acl_input(&rx,17,h4,n,expect_tx);
            }
            assert(received==N31_ACL_SLOTS);
            test_immediate_tx(mtus[m],credits);
            n31_acl_tx_reset(&tx);
            assert(!tx.flight && !n31_acl_take(&tx,17,h4));
        }
    }
    struct n31_acl_tx fallback={0};
    n31_acl_limits(&fallback,0,0); assert(fallback.mtu==27 && fallback.limit==1);
}
static void reset_bus(void)
{
#ifdef N31_SPEAKER
    audio_in.active=false;
#endif
    mouse_in.active=audio_out.active=ep0_out.active=ep0_in.active=hid_out.active=hid_in.active=false;
    dcd_event_bus_reset(0,bus_speed,false); tud_task_ext(0,false);
}
static void write_control(const uint8_t *data,unsigned actual,unsigned requested)
{
    tusb_control_request_t req={.bmRequestType=0x21,.bRequest=9,.wValue=0x0202,.wLength=requested};
    dcd_event_setup_received(0,(uint8_t *)&req,false); tud_task_ext(0,false);
    if (!ep0_out.active) return;
    assert(actual<=ep0_out.len); memcpy(ep0_out.data,data,actual); ep0_out.len=(uint16_t)actual;
    complete(0);
    if (ep0_in.active) complete(0x80);
}
static void set_config(const struct ds5_config_wire *settings)
{
    uint8_t write[2+sizeof(*settings)]={0xf6,1};
    memcpy(write+2,settings,sizeof(*settings));
    control(0x21,9,0x03f6,write,sizeof(write));
}
static void control_output_framing_test(void)
{
    unsigned before=sends, prior_stalls=stalls;
    control(0x21,9,0x0202,NULL,0);
    ds5_link_service(905,send_bt);
    assert(sends==before && stalls==prior_stalls);
    for (unsigned n=1;n<=64;n++) {
        for (unsigned prefix=0;prefix<2;prefix++) {
            uint8_t data[64], expected[63]={0};
            for (unsigned j=0;j<n;j++) data[j]=(uint8_t)(16*j+n);
            unsigned skip=prefix && n>1;
            data[0]=prefix ? 2 : 0x0f;
            if (skip) data[1]=0x0f;
            if (n>skip+1) data[skip+1]=0x10;
            unsigned copied=n-skip;
            memcpy(expected,data+skip,copied>63 ? 63 : copied);
#ifdef N31_SPEAKER
            expected[1]|=0x80;
            expected[37]=(expected[37]&0xf8)|2;
#endif
            write_control(data,n,n);
            ds5_link_service(905,send_bt);
            ++before;
            assert(sends==before && stalls==prior_stalls && sent_length==79);
            assert(outgoing[1]==0x31 && !memcmp(outgoing+4,expected,sizeof(expected)));
        }
    }
}
/* Mix control traffic with an interrupt already posted to the USB controller.
 * A configuration write must not displace the following game output. */
static void reserved_output_test(unsigned size)
{
    struct ds5_config_wire original=*ds5_link_config(), next=original;
    next.trigger=original.trigger==1 ? 2 : 1;
    uint8_t game[64]={2};
    for (unsigned i=1;i<=7;i++) {
        game[1]=(uint8_t)i;
        write_control(game,size,size);
    }
    assert(ds5_link_room()==1 && hid_out.active);
#ifndef N31_SPEAKER
    /* An unavailable audio route must still fail immediately when congested. */
    struct ds5_config_wire unsupported=next;
    unsupported.volume_lock=2;
    assert(ds5_link_try_config_update((const uint8_t *)&unsupported,sizeof(unsupported))==DS5_WRITE_REJECTED);
    assert(ds5_link_config()->trigger==original.trigger);
#endif
#ifdef N31_SPEAKER
    int prior_mute=ds5_uac_get(false,1);
    tusb_control_request_t mute={.bmRequestType=0x21,.bRequest=1,.wIndex=0x0201,.wValue=0x0100,.wLength=1};
    unsigned prior_stalls=stalls;
    dcd_event_setup_received(0,(uint8_t *)&mute,false); tud_task_ext(0,false);
    assert(stalls==prior_stalls && ds5_uac_waiting && !ep0_out.active && ds5_uac_get(false,1)==prior_mute);
#endif

    uint8_t config[2+sizeof(next)]={0xf6,1};
    memcpy(config+2,&next,sizeof(next));
    tusb_control_request_t request={.bmRequestType=0x21,.bRequest=9,.wValue=0x03f6,.wLength=sizeof(config)};
    dcd_event_setup_received(0,(uint8_t *)&request,false); tud_task_ext(0,false);
#ifdef N31_SPEAKER
    assert(!ds5_uac_waiting); /* A new SETUP superseded the pending mute. */
#endif
    assert(ep0_out.active);
    memcpy(ep0_out.data,config,sizeof(config)); complete(0);
    assert(!ep0_in.active && ds5_link_config()->trigger==original.trigger);
    game[1]=8;
    memcpy(hid_out.data,game,size); hid_out.len=size; complete(4);
    ds5_link_service(940,send_bt);
    assert(outgoing[1]==0x31 && outgoing[4]==1);
    gamepad_update(NULL);
    assert(ep0_in.active && ds5_link_config()->trigger==next.trigger);
    complete(0x80);
    for (unsigned tag=2;tag<=7;tag++) {
        ds5_link_service(940,send_bt);
        assert(outgoing[1]==0x31 && outgoing[4]==tag);
    }
    ds5_link_service(941,send_bt);
    assert(outgoing[1]==0x31 && outgoing[4]==0 && (outgoing[40]>>4)==next.trigger);
    ds5_link_service(941,send_bt);
    assert(outgoing[1]==0x31 && outgoing[4]==8 && (outgoing[40]>>4)==next.trigger);
    gamepad_update(NULL); assert(hid_out.active);
    set_config(&original); ds5_link_service(942,send_bt);
    /* Interrupt completion races the DATA stage of an admitted SET_REPORT.
     * Configuration reset with a full queue cannot arm another write. */
    for (unsigned i=1;i<=6;i++) {
        game[1]=(uint8_t)i;
        write_control(game,size,size);
    }
    request.wValue=0x0202; request.wLength=(uint16_t)size;
    dcd_event_setup_received(0,(uint8_t *)&request,false); tud_task_ext(0,false);
    assert(ep0_out.active && hid_out.active);
    game[1]=7;
    memcpy(hid_out.data,game,size); hid_out.len=size; complete(4);
    assert(!hid_out.active);
    game[1]=8;
    memcpy(ep0_out.data,game,size); complete(0);
    assert(ep0_in.active); complete(0x80);
#ifdef N31_SPEAKER
    dcd_event_setup_received(0,(uint8_t *)&mute,false); tud_task_ext(0,false);
    assert(ds5_uac_waiting && !ep0_out.active);
#endif
    reset_bus(); control(0,9,1,NULL,0);
#ifdef N31_SPEAKER
    assert(!ds5_uac_waiting && ds5_uac_get(false,1)==prior_mute);
#endif
    assert(!hid_out.active && !ds5_link_room());
    for (unsigned i=1;i<=8;i++) {
        ds5_link_service(943+i,send_bt); assert(outgoing[4]==i);
        gamepad_update(NULL); assert(hid_out.active==(i>=2));
    }
}

#ifdef N31_SPEAKER
static void volume_under_load(unsigned size)
{
    uint8_t game[64]={2};
    for (unsigned tag=1;tag<=7;tag++) {
        game[1]=(uint8_t)tag;
        write_control(game,size,size);
    }
    tusb_control_request_t volume={.bmRequestType=0x21,.bRequest=1,.wIndex=0x0201,.wValue=0x0200,.wLength=2};
    int initial=ds5_uac_get(false,2);
    unsigned prior_stalls=stalls;
    dcd_event_setup_received(0,(uint8_t *)&volume,false); tud_task_ext(0,false);
    gamepad_update(NULL);
    assert(ds5_uac_waiting && !ep0_out.active && hid_out.active);
    ds5_link_service(960,send_bt); assert(outgoing[4]==1);
    gamepad_update(NULL);
    assert(!ds5_uac_waiting && ep0_out.active && hid_out.active);
    /* The interrupt already promised to the host arrives before EP0 DATA. */
    game[1]=8; memcpy(hid_out.data,game,size); hid_out.len=size; complete(4);
    assert(ds5_uac_get(false,2)==initial);
    ep0_out.data[0]=0x80; ep0_out.data[1]=0xee; complete(0); /* -17.5 dB */
    assert(ep0_in.active && stalls==prior_stalls); complete(0x80);
    assert(ds5_uac_get(false,2)==-4480);
    for (unsigned tag=2;tag<=8;tag++) {
        ds5_link_service(961,send_bt); assert(outgoing[1]==0x31 && outgoing[4]==tag);
    }
    ds5_link_service(962,send_bt);
    assert(outgoing[1]==0x32 && outgoing[5]==0x30 && outgoing[9]==82 && outgoing[10]==82);
    uint8_t restore[]={(uint8_t)initial,(uint8_t)((uint16_t)initial>>8)};
    control_at(0x21,1,0x0200,0x0201,restore,2);
    ds5_link_service(963,send_bt); gamepad_update(NULL);
}
#endif

static void game_settings_test(void)
{
    struct ds5_config_wire initial=*ds5_link_config(), c=initial;
    uint8_t state[48]={2,0xf0,0xc3};
    state[8]=0x70; state[37]=0x49; state[38]=0xd6;
    write_control(state,sizeof(state),sizeof(state));
    c.trigger=6; c.mic=2; c.speaker_gain=7; c.volume_lock=1;
    set_config(&c);
    ds5_link_service(16001,send_bt);
    assert(outgoing[40]==0x49 && outgoing[11]==0x78);
    ds5_link_service(16002,send_bt);
    assert(outgoing[40]==0x69 && outgoing[41]==0xd7 && outgoing[11]==0x7a);
    state[8]=0x31; state[37]=0x1e; state[38]=0xb5;
    write_control(state,sizeof(state),sizeof(state));
    /* A full queue rejects config changes without advancing the saved game values. */
    while (ds5_link_room()) assert(ds5_link_queue(ds5_link_epoch(),state+1,47));
    c.trigger=0; c.mic=0; c.speaker_gain=0; c.volume_lock=0;
    assert(!ds5_link_config_update((const uint8_t *)&c,sizeof(c)));
    assert(ds5_link_config()->trigger==6 && ds5_link_config()->volume_lock==1);
    while (ds5_link_room()<8) {
        ds5_link_service(16003,send_bt);
        assert(outgoing[4]==0x80 && outgoing[5]==0xc0 && outgoing[40]==0x6e &&
               outgoing[41]==0xb7 && outgoing[11]==0x3a);
    }
    set_config(&c);
    ds5_link_service(16004,send_bt);
    assert(outgoing[40]==0x1e && outgoing[41]==0xb5 && outgoing[11]==0x39 &&
           outgoing[4]==0x80 && outgoing[5]==0xc0);
    set_config(&initial);
    ds5_link_service(16005,send_bt);
}
#ifdef N31_SPEAKER
#include "speaker.h"
static bool fast_radio;
bool ds5_speaker_transport_fast(void) { return fast_radio; }
static void audio_control_test(void)
{
    uint8_t value[2];
    const unsigned spk=0x0201, mic=0x0501;
    static bool prior_session;
    for (unsigned side=0;side<2;side++) {
        unsigned unit=side?mic:spk;
        int current=prior_session ? (side?17:-18)*256+128 : (side?48*256:0);
        const int expected[]={current,side?0:-100*256,side?48*256:0,side?122:256};
        for (unsigned i=0;i<4;i++) {
            assert(control_at(0xa1,0x81+i,0x0200,unit,value,2)==2);
            assert((int16_t)(value[0]|value[1]<<8)==expected[i]);
        }
        value[0]=128; value[1]=side?17:(uint8_t)-18;
        control_at(0x21,1,0x0200,unit,value,2);
        ds5_link_service(15030,send_bt);
        assert(outgoing[1]==0x32 && outgoing[5]==(side?0x40:0x30) && !outgoing[6]);
        assert(side ? outgoing[11]==17 : (outgoing[9]==82 && outgoing[10]==82));
        assert(control_at(0xa1,0x81,0x0200,unit,value,2)==2 && value[0]==128);
        value[0]=1;
        control_at(0x21,1,0x0100,unit,value,1);
        ds5_link_service(15031,send_bt);
        assert(outgoing[1]==0x32 && outgoing[6]==2 && outgoing[14]==(side?0x70:0x60));
        assert(control_at(0xa1,0x81,0x0100,unit,value,1)==1 && value[0]==1);
        if (side) {
            assert(audio_in.active && audio_in.len==192);
            for (unsigned j=0;j<192;j++) assert(!audio_in.data[j]);
        }
    }
    prior_session=true;
    /* A short SET_CUR must neither acknowledge nor replace the stored volume. */
    tusb_control_request_t req={.bmRequestType=0x21,.bRequest=1,.wIndex=mic,.wValue=0x200,.wLength=2};
    dcd_event_setup_received(0,(uint8_t *)&req,false); tud_task_ext(0,false);
    unsigned old_stalls=stalls;
    assert(ep0_out.active); ep0_out.data[0]=0; ep0_out.len=1; complete(0);
    assert(stalls>old_stalls && ds5_uac_get(true,2)==17*256+128);
    uint8_t mic_packet[79]={0xa1,0x31,2}; seal(mic_packet,sizeof(mic_packet));
    ds5_link_receive(false,mic_packet,sizeof(mic_packet));
    struct n31_mic_frame frame;
    assert(!ds5_capture_work(&frame));
    value[0]=0;
    control_at(0x21,1,0x0100,mic,value,1);
    ds5_link_service(15032,send_bt); assert(outgoing[14]==0x60);
    value[0]=0; control_at(0x21,1,0x0100,spk,value,1);
    ds5_link_service(15033,send_bt); assert(!outgoing[14]);
    ds5_link_receive(false,mic_packet,sizeof(mic_packet));
    assert(ds5_capture_work(&frame));
}
static void feed_stereo(unsigned frames,int16_t value)
{
    int16_t sample[]={value,(int16_t)-value,8192,-8192};
    while (frames) {
        unsigned n=frames>48?48:frames;
        assert(audio_out.active);
        for (unsigned i=0;i<n;i++) memcpy(audio_out.data+i*8,sample,sizeof(sample));
        audio_out.len=(uint16_t)(8*n); complete(2);
        frames-=n;
    }
}
static void route_test(void)
{
    fast_radio=true;
    struct ds5_config_wire initial=*ds5_link_config(), c=initial;
    c.packet=1;
    set_config(&c);
    control_at(1,11,1,2,NULL,0);
    check_status(0x82);
    control_at(1,11,1,3,NULL,0);
    check_status(0x83);
    ds5_link_service(16010,send_bt);
    assert(outgoing[1]==0x32 && outgoing[5]==3);
    uint8_t mic[79]={0xa1,0x31,2}; seal(mic,sizeof(mic));
    ds5_link_receive(false,mic,sizeof(mic));
    struct n31_mic_frame voice;
    assert(ds5_capture_work(&voice));
    c.mic=3; set_config(&c); check_status(0x82);
    assert(!ds5_capture_current(&voice) && audio_in.active);
    ds5_link_service(16011,send_bt); assert(outgoing[1]==0x32 && outgoing[5]==2);
    ds5_link_service(16012,send_bt); assert(outgoing[1]==0x31 && (outgoing[11]&3)==3);
    ds5_link_receive(false,mic,sizeof(mic)); assert(!ds5_capture_work(&voice));
    complete(0x81); assert(audio_in.len==192);
    for (unsigned j=0;j<192;j++) assert(!audio_in.data[j]);
    struct n31_encoded_frame encoded;
    for (unsigned route=0;route<3;route++) for (unsigned plugged=0;plugged<=1;plugged++) {
        c.speaker=(uint8_t)route;
        set_config(&c);
        uint8_t status[79]={0xa1,0x31,0};
        status[56]=(uint8_t)plugged; seal(status,sizeof(status));
        ds5_link_receive(false,status,sizeof(status));
        feed_stereo(512,1000); assert(ds5_codec_work(&encoded));
        memset(encoded.opus,0x4e,sizeof(encoded.opus)); assert(ds5_codec_result(&encoded));
        ds5_link_service(16013,send_bt);
        assert(sent_length==399 && outgoing[1]==0x36 && !(outgoing[5]&1) &&
               outgoing[78]==((route==2 || (!route && plugged))?0x96:0x93));
    }
    feed_stereo(512,777); assert(ds5_codec_work(&encoded));
    c.speaker=3; c.mic=1; set_config(&c); check_status(0x81);
    assert(!ds5_codec_current(&encoded) && !ds5_codec_result(&encoded));
    ds5_link_service(16014,send_bt); assert(outgoing[1]==0x32 && outgoing[5]==3);
    ds5_link_service(16015,send_bt); assert(outgoing[1]==0x31 && (outgoing[11]&3)==1);
    ds5_link_service(16016,send_bt); assert(outgoing[1]==0x32 && outgoing[5]==0x67);
    ds5_link_receive(false,mic,sizeof(mic)); assert(ds5_capture_work(&voice));
    feed_stereo(512+128,777); assert(!ds5_codec_work(&encoded));
    c.speaker=1; c.packet=0; set_config(&c);
    feed_stereo(384,123);
    const int16_t *pcm=ds5_codec_work(&encoded);
    assert(pcm);
    for (unsigned i=0;i<512;i++) assert(pcm[i*2]==(i<128?0:123));
    ds5_link_service(16017,send_bt);
    assert(outgoing[1]==0x32 && outgoing[9]==0x92 && outgoing[11]==31);
    /* Lock system volume while keeping HID output enabled; valid writes ACK
     * even when there is no room for another controller command. */
    c.volume_lock=2; set_config(&c);
    uint8_t game[47]={0x70,3};
    while (ds5_link_room()) assert(ds5_link_queue(ds5_link_epoch(),game,sizeof(game)));
    unsigned prev=sends;
    for (unsigned side=0;side<2;side++) for (unsigned selector=1;selector<=2;selector++) {
        int old=ds5_uac_get(side,selector);
        uint8_t bytes[]={1,(uint8_t)(!side && selector==2 ? 0xff : 0)};
        control_at(0x21,1,selector<<8,side?0x0501:0x0201,bytes,selector);
        assert(ds5_uac_get(side,selector)==old);
    }
    assert(sends==prev);
    while (ds5_link_room()<8) {
        ds5_link_service(16018,send_bt);
        assert(outgoing[1]==0x31 && (outgoing[4]&0x70)==0x70 && (outgoing[5]&3)==3);
    }
    control_at(1,11,0,2,NULL,0); control_at(1,11,0,3,NULL,0);
    ds5_link_service(16019,send_bt); assert(outgoing[1]==0x32 && outgoing[5]==2);
    if (audio_out.active) complete(2);
    if (audio_in.active) complete(0x81);
    set_config(&initial); ds5_link_service(16020,send_bt);
    fast_radio=false;
}
static void speaker_usb_test(void)
{
    fast_radio=true;
    ds5_link_mtu(548);
    control_at(1,11,1,2,NULL,0);
    uint8_t alt=255;
    control_at(1,11,1,3,NULL,0);
    control_at(0x81,10,0,3,&alt,1);
    assert(alt==1 && audio_in.active && audio_in.len==192 && audio_out.active);
    ds5_link_service(15010,send_bt);
    assert(sent_length==143 && outgoing[1]==0x32 && outgoing[5]==3);
    uint8_t mic[79]={0xa1,0x31,2};
    seal(mic,sizeof(mic));
    struct n31_mic_frame voice;
    for (unsigned k=0;k<5;k++) {
        ds5_link_receive(false,mic,sizeof(mic));
        assert(ds5_capture_work(&voice) && voice.number==k+1);
        int16_t mono[480];
        for (unsigned j=0;j<480;j++) mono[j]=(int16_t)(700+k*480+j);
        ds5_capture_result(&voice,mono);
        if (k==3) {
            complete(0x81);
            for (unsigned j=0;j<192;j++) assert(!audio_in.data[j]);
        }
    }
    complete(0x81);
    for (unsigned j=0;j<48;j++) {
        int16_t pair[2];
        memcpy(pair,audio_in.data+4*j,4);
        assert(pair[0]==700+(int)j && pair[1]==pair[0]);
    }
    struct n31_encoded_frame result;
    for (unsigned offset=0;offset<1024;) {
        unsigned frames=1024-offset;
        if (frames>48) frames=48;
        for (unsigned i=0;i<frames;i++) {
            int16_t x=(int16_t)(offset+i);
            int16_t frame[]={x,(int16_t)-x,8192,-8192};
            memcpy(audio_out.data+8*i,frame,sizeof(frame));
        }
        audio_out.len=(uint16_t)(8*frames); complete(2);
        offset+=frames;
        const int16_t *pcm=ds5_codec_work(&result);
        if (!pcm) continue;
        assert(result.frame==1 || result.frame==2);
        for (unsigned j=0;j<512;j++) {
            int x=(int)((result.frame-1)*512+j);
            assert(pcm[2*j]==x && pcm[2*j+1]==-x);
        }
        memset(result.opus,(int)result.frame,sizeof(result.opus));
        assert(ds5_codec_result(&result));
    }
    unsigned prev=sends;
    ds5_link_service(15020,send_bt);
    assert(sends==prev+1 && sent_length==548 && outgoing[1]==0x39);
    assert(outgoing[5]&1); /* playing audio must leave recording enabled */
    for (unsigned i=0;i<400;i++) assert(outgoing[143+i]==1+i/200);
    uint8_t expected[548];
    memcpy(expected,outgoing,sizeof(expected)); seal(expected,sizeof(expected));
    assert(!memcmp(expected,outgoing,sizeof(expected)));
    control_at(1,11,0,2,NULL,0);
    assert(!ds5_codec_current(&result) && !ds5_codec_result(&result));
    complete(0x81); assert(audio_in.active);
    audio_control_test();
    dcd_event_bus_signal(0,DCD_EVENT_SUSPEND,false); tud_task_ext(0,false);
    ds5_link_service(15040,send_bt); assert(outgoing[1]==0x32 && outgoing[5]==2);
    dcd_event_bus_signal(0,DCD_EVENT_RESUME,false); tud_task_ext(0,false);
    ds5_link_service(15041,send_bt); assert(outgoing[1]==0x32 && outgoing[5]==3);
    assert(audio_in.active && audio_in.len==192);
    for (unsigned j=0;j<192;j++) assert(!audio_in.data[j]);
    control_at(1,11,0,3,NULL,0); control_at(0x81,10,0,3,&alt,1); assert(!alt);
    if (audio_in.active) complete(0x81);
    assert(!audio_in.active && !ds5_capture_current(&voice));
    ds5_link_service(15025,send_bt);
    assert(sent_length==143 && outgoing[1]==0x32 && outgoing[5]==2);
    fast_radio=false;
}
#endif

/* Deliver a SET_INTERFACE before an already completed transfer reaches its
 * class callback, as when both hardware interrupts arrive in one DWC2 poll. */
static void restart_with_queued_completion(uint8_t interface,uint8_t ep)
{
    transfer *old=endpoint(ep);
    assert(old->active);
    tusb_control_request_t restart={.bmRequestType=1,.bRequest=11,.wValue=1,.wIndex=interface};
    dcd_event_setup_received(0,(uint8_t *)&restart,false);
    old->active=false;
    dcd_event_xfer_complete(0,ep,old->len,XFER_RESULT_SUCCESS,false);
    tud_task_ext(0,false);
    assert(ep0_in.active && !ep0_in.len && old->active);
    complete(0x80);
}

static void playback_test(void)
{
    uint8_t cfg[256],alt=255;
    unsigned len=control(0x80,6,0x0200,cfg,sizeof(cfg));
#ifdef N31_SPEAKER
    assert(len>200 && cfg[4]==5 && cfg[len-9-14]==0x81);
    assert(cfg[len-9-10]==(bus_speed==TUSB_SPEED_HIGH?4:1));
#else
    assert(len>100 && cfg[4]==4 && cfg[len-9-14]==2);
    assert(cfg[len-9-10]==(bus_speed==TUSB_SPEED_HIGH?4:1));
#endif
    uint8_t qualifier[10],other[256];
    assert(control(0x80,6,0x0600,qualifier,sizeof(qualifier))==10);
    assert(qualifier[4]==0xef && qualifier[5]==2 && qualifier[6]==1);
    assert(control(0x80,6,0x0700,other,sizeof(other))==len);
    assert(other[1]==7 && other[4]==cfg[4] && other[len-9-10]==(bus_speed==TUSB_SPEED_HIGH?1:4));
    control_at(0x81,10,0,2,&alt,1); assert(!alt);
    control_at(1,11,1,2,NULL,0);
    control_at(0x81,10,0,2,&alt,1); assert(alt==1 && audio_out.active);
    memset(audio_out.data,0x55,384);
    audio_out.len=384;
    restart_with_queued_completion(2,2);
#ifdef N31_SPEAKER
    control_at(1,11,1,3,NULL,0);
    restart_with_queued_completion(3,0x81);
    control_at(1,11,0,3,NULL,0);
    assert(!audio_in.active && audio_out.active);
#endif
    unsigned n=0,batch=0;
    while (n<1024) {
        unsigned chunk=47+(batch++%3);
        if (chunk>1024-n) chunk=1024-n;
        assert(audio_out.active && audio_out.len==392);
        for (unsigned i=0;i<chunk;i++) {
            int16_t frame[4]={32767,-32768,((n+i)%16)?0:8192,((n+i)%16)?0:-8192};
            memcpy(audio_out.data+i*8,frame,8);
        }
        audio_out.len=(uint16_t)(chunk*8); complete(2); n+=chunk;
    }
    unsigned prev=sends;
    ds5_link_mtu(142); ds5_link_service(15000,send_bt); assert(sends==prev);
    ds5_link_mtu(143); ds5_link_service(15001,send_bt);
    assert(sends==prev+1 && sent_length==143 && outgoing[0]==0xa2 && outgoing[1]==0x32);
    assert(outgoing[9]==0xd2 && outgoing[10]==64);
    for (unsigned i=11;i<139;i+=2) assert(outgoing[i]==31 && outgoing[i+1]==225);
    uint8_t check[143]; memcpy(check,outgoing,sizeof(check)); seal(check,sizeof(check));
    assert(!memcmp(outgoing,check,sizeof(check)));
    /* Maintain both queues at once. After audio, the next slot goes to
     * game output. Keep the shared wire sequence continuous across types. */
    uint8_t command[47]={0};
    command[1]=4; command[44]=0xb6;
    unsigned sequence=outgoing[2]>>4;
    for (unsigned i=0;i<2;i++)
        assert(ds5_link_queue(ds5_link_epoch(),command,sizeof(command)));
    for (unsigned i=0;i<64;i++) {
        memset(audio_out.data,0,256);
        audio_out.len=256; complete(2);
    }
    const uint8_t ids[]={0x31,0x32,0x31,0x32};
    for (unsigned i=0;i<sizeof(ids);i++) {
        prev=sends;
        ds5_link_service(15002+i,send_bt);
        assert(sends==prev+1 && outgoing[1]==ids[i] && (outgoing[2]>>4)==((++sequence)&15));
        if (outgoing[1]==0x31) assert(outgoing[48]==0xb6);
        else assert(outgoing[8]==i+1);
    }
    prev=sends; ds5_link_service(15007,send_bt); assert(sends==prev);
    /* Leave two complete haptic frames and half a frame from the old stream. */
    for (unsigned i=0;i<40;i++) {
        for (unsigned j=0;j<32;j++) {
            int16_t frame[4]={0,0,8192,-8192};
            memcpy(audio_out.data+8*j,frame,sizeof(frame));
        }
        audio_out.len=256; complete(2);
    }
    dcd_event_bus_signal(0,DCD_EVENT_SUSPEND,false); tud_task_ext(0,false);
    ds5_link_service(15008,send_bt); assert(sends==prev);
    audio_out.len=256; complete(2); assert(!audio_out.active);
    dcd_event_bus_signal(0,DCD_EVENT_RESUME,false); tud_task_ext(0,false);
    control_at(0x81,10,0,2,&alt,1); assert(alt==1 && audio_out.active);
    for (unsigned i=0;i<32;i++) {
        memset(audio_out.data,0,256);
        audio_out.len=256; complete(2);
        ds5_link_service(15009+i,send_bt);
        assert(sends==prev+(i==31));
    }
    assert(sent_length==143 && outgoing[1]==0x32);
    for (unsigned i=11;i<139;i++) assert(outgoing[i]==0);
    control_at(1,11,0,2,NULL,0); control_at(0x81,10,0,2,&alt,1); assert(!alt);
    assert(!audio_out.active);
    ds5_link_mtu(672);
}
static void check_intervals(bool other,unsigned mode)
{
    uint8_t desc[256];
    unsigned n=control(0x80,6,other ? 0x0700 : 0x0200,desc,sizeof(desc));
    bool high=(bus_speed==TUSB_SPEED_HIGH)!=other;
    const unsigned fs[]={4,2,1,1},hs[]={6,5,4,4};
    unsigned endpoints=0;
    assert(desc[1]==(other?7:2));
    for (unsigned i=0;i<n;i+=desc[i]) {
        assert(desc[i]>=2 && i+desc[i]<=n);
        if (desc[i+1]!=5 || (desc[i+3]&3)!=3) continue;
        assert(desc[i+6]==(high?hs[mode]:fs[mode]));
        ++endpoints;
    }
    assert(endpoints==2);
}
static void config_test(void)
{
    uint8_t data[64], defaults[33]={0xf6,1}, update[33], map[29];
    check_status(0x80);
    assert(control(0xa1,1,0x03f8,data,64)==11 && !memcmp(data,"\xf8" "nanoos-dev",11));
    assert(control_at(0xc1,1,0xf8,N31_USB_INTERFACES,data,6)==6 && !memcmp(data,"nanoos",6));
    assert(control(0xa1,1,0x03fa,map,sizeof(map))==29 && map[0]==0xfa);
    for (unsigned i=1;i<sizeof(map);i++) assert(map[i]==i-1);
    uint8_t cfg[256];
    unsigned cfg_len=control(0x80,6,0x0200,cfg,sizeof(cfg)), iface=0;
    for (unsigned i=0;i<cfg_len;i+=cfg[i])
        if (cfg[i+1]==4 && cfg[i+5]==0xff) iface=cfg[i+2];
    assert(iface && iface==cfg[4]-1);
    assert(control(0x80,6,0x03ee,data,18)==18 && data[16]==0x20);
    assert(control_at(0xc0,0x20,0,4,data,sizeof(data))==40 &&
           data[16]==iface && !memcmp(data+18,"WINUSB",6));
    assert(control_at(0xc1,0x20,iface,5,data,10)==10 && data[0]==146);
    tusb_control_request_t wrong_interface={.bmRequestType=0xc1,.bRequest=0x20,.wIndex=5,.wLength=10};
    assert(!tud_vendor_control_xfer_cb(0,CONTROL_STAGE_SETUP,&wrong_interface));
    map[12]=8; /* triangle to square */
    map[9]=27; /* disable physical square */
    control_at(0x41,2,0xfa,iface,map+1,12);
    assert(control(0xa1,1,0x03fa,data,64)==29 && !memcmp(data,map,29));
    map[3]=3;
    control(0x21,9,0x03fa,map+1,28);
    assert(control(0xa1,1,0x03fa,data,64)==29 && !memcmp(data,map,29));
    assert(control(0xa1,1,0x03f7,data,64)==32 && data[0]==0xf7);
    memcpy(defaults+2,data+1,31);
    assert(control_at(0xc1,1,0xf7,iface,data,31)==31 && !memcmp(data,defaults+2,31));
    assert(control_at(0xc1,1,0xfa,iface,data,9)==9 && !memcmp(data,map+1,9));
    memcpy(update,defaults,sizeof(update));
    struct ds5_config_wire c;
    memcpy(&c,update+2,sizeof(c));
    assert(c.version==5 && c.poll==N31_POLL_MODE);
    uint8_t basic[]={0xa1,1,0,127,128,128,0x88,0,0,0,0};
    ds5_link_receive(false,basic,sizeof(basic));
    for (unsigned i=0;i<4;i++) {
        unsigned next=(N31_POLL_MODE+i+1)%4;
        c.poll=(uint8_t)next;
        memcpy(update+2,&c,sizeof(c));
        unsigned prefix=2+offsetof(struct ds5_config_wire,poll)+1;
        if (i&1) control_at(0x41,2,0xf6,iface,update+1,prefix-1);
        else if (i==2) control(0x21,9,0x03f6,update+1,prefix-1);
        else control(0x21,9,0x03f6,update,prefix);
        assert(control(0xa1,1,0x03f7,data,64)==32 && !memcmp(data+1,&c,sizeof(c)));
        check_intervals(false,expected_poll);
        /* During the status stage the host must still see the old device. */
        tusb_control_request_t req={.bmRequestType=0x21,.bRequest=9,.wValue=0x03f6,.wLength=2};
        if (i&1) {
            req.bmRequestType=0x41; req.bRequest=2; req.wValue=0xf6; req.wIndex=iface; req.wLength=1;
        } else if (i==2) req.wLength=1;
        unsigned prev=disconnects;
        dcd_event_setup_received(0,(uint8_t *)&req,false); tud_task_ext(0,false);
        assert(ep0_out.active);
        if (req.wLength==1) ep0_out.data[0]=3;
        else { ep0_out.data[0]=0xf6; ep0_out.data[1]=3; }
        complete(0);
        gamepad_update(NULL); assert(ep0_in.active && prev==disconnects);
        complete(0x80); gamepad_update(NULL); assert(prev+1==disconnects);
        millis+=250; gamepad_update(NULL); reset_bus();
        expected_poll=next;
        check_intervals(false,next); check_intervals(true,next);
        control(0,9,1,NULL,0);
        gamepad_update(NULL); assert(hid_in.active && hid_in.data[1]==0 && hid_in.data[8]==0x18);
        complete(BRIDGE_HID_IN); gamepad_update(NULL); assert(hid_in.active==(next!=3));
        assert(control(0xa1,1,0x0101,data,64)==64 && data[8]==0x18);
    }
    uint8_t bad[33];
    memcpy(bad,defaults,sizeof(bad)); bad[1]=0x7f; /* Unknown config command. */
    unsigned prev=stalls;
    tusb_control_request_t req={.bmRequestType=0x21,.bRequest=9,.wValue=0x03f6,.wLength=sizeof(bad)};
    dcd_event_setup_received(0,(uint8_t *)&req,false); tud_task_ext(0,false);
    memcpy(ep0_out.data,bad,sizeof(bad)); complete(0); assert(stalls>prev && !ep0_in.active);
    assert(control(0xa1,1,0x03f7,data,64)==32 && !memcmp(data+1,defaults+2,31));
    /* Exercise single-frame haptics and inspect buffer size in the BT packet. */
    c.packet=1; c.buffer=76;
    c.gain_le[2]=0; c.gain_le[3]=0x40; /* 2.0 */
    memcpy(update+2,&c,sizeof(c)); control(0x21,9,0x03f6,update,sizeof(update));
    ds5_link_playback(true);
    uint8_t pcm[384]={0};
    int16_t sample[]={0,0,8192,-8192};
    for (unsigned i=0;i<sizeof(pcm);i+=sizeof(sample)) memcpy(pcm+i,sample,sizeof(sample));
    for (unsigned i=0;i<11;i++) ds5_link_pcm(pcm,sizeof(pcm));
    prev=sends; ds5_link_service(16000,send_bt);
    assert(sends==prev+1 && outgoing[1]==0x32 && outgoing[6]==76 && outgoing[9]==0x92);
    assert(outgoing[73]==63 && outgoing[74]==(uint8_t)-63);
    ds5_link_playback(false);
    control(0x21,9,0x03f6,defaults,sizeof(defaults));
    map[3]=2; map[9]=8; map[12]=11;
    control(0x21,9,0x03fa,map,sizeof(map));
}
static void touch_usb_sample(unsigned pad,unsigned id0,unsigned x0,unsigned y0,
                             unsigned id1,unsigned x1,unsigned y1)
{
    uint8_t packet[79]={0xa1,0x31};
    packet[12]=(uint8_t)pad;
    const unsigned fingers[2][3]={{id0,x0,y0},{id1,x1,y1}};
    for (unsigned i=0;i<2;i++) {
        const unsigned *f=fingers[i]; uint8_t *p=packet+35+4*i;
        p[0]=(uint8_t)f[0]; p[1]=(uint8_t)f[1]; p[2]=(uint8_t)((f[1]>>8)|(f[2]<<4)); p[3]=(uint8_t)(f[2]>>4);
    }
    seal(packet,sizeof(packet)); assert(ds5_link_receive(false,packet,sizeof(packet)));
}
static void expect_mouse(unsigned buttons,int x,int y,int wheel,int pan)
{
    uint8_t want[]={3,(uint8_t)buttons,(uint8_t)x,(uint8_t)y,(uint8_t)wheel,(uint8_t)pan};
    assert(mouse_in.active && mouse_in.len==sizeof(want) && !memcmp(mouse_in.data,want,sizeof(want)));
    complete(0x85);
}
static void reconnect_config(void)
{
    uint8_t req[]={0xf6,3};
    control(0x21,9,0x03f6,req,2);
    gamepad_update(NULL); millis+=250; gamepad_update(NULL); reset_bus();
    control(0,9,1,NULL,0);
}
static void mouse_usb_test(void)
{
    const struct ds5_config_wire defaults=*ds5_link_config();
    struct ds5_config_wire c=defaults; c.mouse=1; c.accel=0;
    uint8_t cfg[320],data[96];
    control(0x80,6,0x0200,cfg,sizeof(cfg));
    unsigned iface=cfg[4];
    set_config(&c);
    control(0x80,6,0x0200,cfg,sizeof(cfg)); assert(cfg[4]==iface);
    reconnect_config();
    for (unsigned other=0;other<2;other++) {
        unsigned n=control(0x80,6,other?0x0700:0x0200,cfg,sizeof(cfg));
        const uint8_t *m=cfg+n-25;
        assert(cfg[4]==iface+1 && m[0]==9 && m[1]==4 && m[2]==iface && m[5]==3);
        assert(m[20]==0x85 && m[21]==3 && m[22]==8 && m[24]==(((bus_speed==TUSB_SPEED_HIGH)!=other)?4:1));
        assert(control_at(0x81,6,0x2200,iface,data,sizeof(data))==m[16]);
        assert(data[0]==5 && data[3]==2 && data[6]==0x85 && data[7]==3);
    }
    unsigned old_stalls=stalls;
    tusb_control_request_t bad={.bmRequestType=0x21,.bRequest=9,.wIndex=iface,.wValue=0x03f6,.wLength=2};
    dcd_event_setup_received(0,(uint8_t *)&bad,false); tud_task_ext(0,false);
    assert(stalls>old_stalls && !ep0_out.active);
    touch_usb_sample(0,7,100,100,128,0,0); assert(!mouse_in.active);
    touch_usb_sample(0,7,110,96,128,0,0);
    touch_usb_sample(2,7,113,98,128,0,0);
    touch_usb_sample(0,7,115,99,128,0,0); /* Both click edges precede the next USB task. */
    expect_mouse(0,10,-4,0,0);
    gamepad_update(NULL); expect_mouse(1,5,3,0,0);
    gamepad_update(NULL); expect_mouse(0,0,0,0,0);
    touch_usb_sample(0,7,115,99,9,300,300);
    touch_usb_sample(2,7,155,179,9,340,380); expect_mouse(2,0,0,2,-1);
    assert(control_at(0xa1,1,0x0103,iface,data,6)==6 && data[0]==3 && data[1]==2 && !data[4]);
    assert(control(0xa1,1,0x0101,data,64)==64 && data[33]==7 && (data[10]&2));
    c.mouse=2; set_config(&c);
    assert(control(0xa1,1,0x0101,data,64)==64 && data[33]==135 && data[37]==137 && !(data[10]&2));
    touch_usb_sample(0,128,0,0,128,0,0); expect_mouse(0,0,0,0,0);
    touch_usb_sample(3,11,90,90,128,0,0);
    assert(control(0xa1,1,0x0101,data,64)==64 && data[33]==11 && data[10]==1 && !mouse_in.active);
    touch_usb_sample(0,128,0,0,128,0,0);
    touch_usb_sample(3,128,0,0,128,0,0); /* Re-enable with the same chord. */
    touch_usb_sample(0,128,0,0,128,0,0);
    touch_usb_sample(0,3,50,50,128,0,0);
    millis+=20; touch_usb_sample(0,128,0,0,128,0,0); expect_mouse(1,0,0,0,0);
    millis+=19; gamepad_update(NULL); assert(!mouse_in.active);
    millis++; gamepad_update(NULL); expect_mouse(0,0,0,0,0);
    touch_usb_sample(2,128,0,0,128,0,0); expect_mouse(1,0,0,0,0);
    dcd_event_bus_signal(0,DCD_EVENT_SUSPEND,false); tud_task_ext(0,false);
    touch_usb_sample(0,3,200,100,128,0,0); gamepad_update(NULL); assert(!mouse_in.active);
    dcd_event_bus_signal(0,DCD_EVENT_RESUME,false); tud_task_ext(0,false);
    gamepad_update(NULL); expect_mouse(0,0,0,0,0);
    touch_usb_sample(2,128,0,0,128,0,0); expect_mouse(1,0,0,0,0);
    set_config(&defaults); gamepad_update(NULL); expect_mouse(0,0,0,0,0);
    reconnect_config();
    control(0x80,6,0x0200,cfg,sizeof(cfg)); assert(cfg[4]==iface);
}
static void verify_model(bool edge)
{
    ds5_link_reset();
    unsigned prev=sends;
    ds5_link_service(100,send_bt); assert(sent_control && outgoing[0]==0x43 && outgoing[1]==5);
    ds5_link_service(899,send_bt); assert(sends==prev+1);
    ds5_link_service(900,send_bt); assert(sends==prev+2);
    /* Retry a slow calibration reply without exposing a partial USB pad.
     * Run through the capped interval twice before accepting the reply. */
    uint32_t now=900;
    const unsigned delays[]={1600,3200,6400,6400};
    for (unsigned i=0;i<4;i++) {
        unsigned before=sends;
        ds5_link_service(now+delays[i]-1,send_bt);
        assert(sends==before && !ds5_link_product());
        now+=delays[i];
        ds5_link_service(now,send_bt);
        assert(sends==before+1 && sent_control && outgoing[1]==5);
    }
    ds5_link_service(now+1000,send_bt);
    const uint8_t ids[]={5,9,0x20}, sizes[]={41,20,64};
    uint8_t feature[3][65]={0};
    for (unsigned i=0;i<3;i++) {
        if (i) ds5_link_service(now+1000+i,send_bt);
        assert(sent_control && sent_length==2 && outgoing[0]==0x43 && outgoing[1]==ids[i]);
        uint8_t *p=feature[i];
        p[0]=0xa3; p[1]=ids[i]; p[3]=0x82;
        if (i==2 && edge) p[23]=0x44;
        seal(p,1+sizes[i]);
        if (!i) { uint8_t stale[]={0xa3,0x20}; ds5_link_receive(true,stale,2); }
        fragments(0x41,p,1+sizes[i],6);
    }
    assert(ds5_link_product()==(edge?0x0df2:0x0ce6));
    gamepad_update(NULL); millis+=250; gamepad_update(NULL);
    reset_bus();
    uint8_t data[256];
    control(0x80,6,0x0100,data,18);
    assert(data[8]==0x4c && data[9]==5 && (data[10]|((unsigned)data[11]<<8))==ds5_link_product());
    control(0,9,1,NULL,0); assert(hid_out.active && tud_mounted());
    for (unsigned i=0;i<3;i++) {
        assert(control(0xa1,1,0x0300|ids[i],data,64)==sizes[i]);
        assert(!memcmp(data,feature[i]+1,sizes[i]));
        assert(control(0xa1,1,0x0300|ids[i],data,1)==1 && data[0]==ids[i]);
    }
    uint8_t basic[]={0xa1,1,0,255,12,193,0x83,2,1,17,231};
    fragments(0x42,basic,sizeof(basic),5);
    gamepad_update(NULL);
    assert(control(0xa1,1,0x0101,data,64)==64);
    assert(data[1]==0 && data[4]==193 && data[5]==17 && data[6]==231 && data[8]==0x83 &&
           data[33]==128 && data[37]==128);
    uint8_t ext[79]={0xa1,0x31,0};
    for (unsigned i=3;i<75;i++) ext[i]=(uint8_t)(i*7);
    for (unsigned split=0;split<=sizeof(ext);split++) {
        ext[32]=(uint8_t)split; seal(ext,sizeof(ext));
        fragments(0x42,ext,sizeof(ext),split);
        ds5_link_input(data);
        assert(data[0]==1 && !memcmp(data+1,ext+3,63));
    }
    ext[7]^=1; fragments(0x42,ext,sizeof(ext),30);
    ds5_link_input(data); assert(data[5]!=ext[7]); ext[7]^=1;
    if (hid_in.active) complete(BRIDGE_HID_IN);
    gamepad_update(NULL); assert(hid_in.active && hid_in.len==64 && !memcmp(hid_in.data,data,64));
    complete(BRIDGE_HID_IN); gamepad_update(NULL);
    assert(hid_in.active==(N31_POLL_MODE!=3));
    if (N31_POLL_MODE==3) {
        /* Fresh identical data queues exactly once; repeated USB reads do not. */
        seal(ext,sizeof(ext)); assert(ds5_link_receive(false,ext,sizeof(ext)));
        assert(control(0xa1,1,0x0101,data,64)==64);
        gamepad_update(NULL); assert(hid_in.active && !memcmp(hid_in.data,data,64));
        uint8_t first[64]; memcpy(first,hid_in.data,64);
        for (unsigned j=0;j<4;j++) {
            ext[3]=(uint8_t)(50+j); seal(ext,sizeof(ext));
            assert(ds5_link_receive(false,ext,sizeof(ext)));
            gamepad_update(NULL); assert(!memcmp(hid_in.data,first,64));
        }
        complete(BRIDGE_HID_IN); gamepad_update(NULL); assert(hid_in.active && hid_in.data[1]==53);
        complete(BRIDGE_HID_IN);
        ext[78]^=1; assert(!ds5_link_receive(false,ext,sizeof(ext)));
        assert(control(0xa1,1,0x0101,data,64)==64 && data[1]==53);
        gamepad_update(NULL); assert(!hid_in.active);
    }
#ifdef DS5_TEST_RGB
    /* Exercise the fallback on a link with no game lighting commands yet. */
    ds5_link_receive(false,basic,sizeof(basic));
    prev=sends;
    assert(!ds5_link_lightbar_tick(1000,send_bt));
    assert(!ds5_link_lightbar_tick(12999,send_bt) && sends==prev);
    assert(ds5_link_lightbar_tick(13000,send_bt) && outgoing[42]==2 && outgoing[45]==2);
    assert(!ds5_link_lightbar_tick(13099,send_bt));
    assert(ds5_link_lightbar_tick(13100,send_bt));
    assert(outgoing[48]==0xb6 && !outgoing[49] && !outgoing[50]);
#endif
    uint8_t command[64]={2};
    unsigned size=edge?64:48;
    unsigned old_stalls=stalls;
    command[size-1]=0x6a;
    write_control(command,size-1,size); assert(stalls>old_stalls);
    prev=sends; ds5_link_service(903,send_bt); assert(sends==prev);
    write_control(command,size,size);
    ds5_link_service(904,send_bt); assert(sends==prev+1 && !sent_control && sent_length==79);
    uint8_t expected_state[63];
    memcpy(expected_state,command+1,size-1);
#ifdef N31_SPEAKER
    expected_state[1]|=0x80; expected_state[37]=(expected_state[37]&0xf8)|2;
#endif
    assert(outgoing[0]==0xa2 && outgoing[1]==0x31 && !memcmp(outgoing+4,expected_state,size-1));
    uint8_t expected[79]; memcpy(expected,outgoing,sizeof(expected)); seal(expected,sizeof(expected));
    assert(!memcmp(expected,outgoing,sizeof(expected)));
    /* Host APIs may submit the endpoint-sized buffer for a standard pad.
     * Both interrupt and control writes must preserve its trailing bytes. */
    for (unsigned n=49;n<=sizeof(command);++n) {
        for (unsigned j=48;j<n;++j) command[j]=(uint8_t)(j+n);
        for (unsigned path=0;path<2;path++) {
            prev=sends;
            if (path) write_control(command,n,n);
            else {
                assert(hid_out.active);
                memcpy(hid_out.data,command,n); hid_out.len=n; complete(4);
            }
            ds5_link_service(905,send_bt);
            assert(sends==prev+1 && outgoing[1]==0x31);
            assert(!memcmp(outgoing+51,command+48,n-48));
            for (unsigned j=n;j<64;j++) assert(outgoing[3+j]==0);
        }
    }
    control_output_framing_test();
    reserved_output_test(size);
#ifdef N31_SPEAKER
    volume_under_load(size);
#endif
    for (unsigned i=0;i<7;i++) {
        assert(hid_out.active); command[1]=(uint8_t)(i+1);
        memcpy(hid_out.data,command,size); hid_out.len=(uint16_t)size; complete(4);
    }
    /* The unarmed interrupt endpoint holds no slot. One final control
     * command can fill the queue; USB interrupt resumes only after two drain. */
    assert(!hid_out.active && ds5_link_room()==1);
    command[1]=8;
    write_control(command,size,size);
    assert(!ds5_link_room() && !hid_out.active);
    for (unsigned i=0;i<8;i++) {
        ds5_link_service(950+i,send_bt); assert(outgoing[4]==i+1);
        gamepad_update(NULL); assert(hid_out.active==(i>=1));
    }
    playback_test();
#ifdef N31_SPEAKER
    speaker_usb_test();
#endif
    mouse_usb_test();
    config_test();
    game_settings_test();
#ifdef N31_SPEAKER
    route_test();
#endif
    /* USB reset abandons a held status. Losing the radio link while another
     * write is waiting must fail it rather than submit it to the next peer. */
    while (ds5_link_room()) assert(ds5_link_queue(ds5_link_epoch(),command+1,size-1));
    unsigned before_stalls=stalls;
    write_control(command,size,size);
    assert(stalls==before_stalls && !ep0_in.active);
    reset_bus(); control(0,9,1,NULL,0);
    ds5_link_service(16020,send_bt);
    gamepad_update(NULL);
    assert(stalls==before_stalls && !ep0_in.active && ds5_link_room()==1);
    assert(ds5_link_queue(ds5_link_epoch(),command+1,size-1));
    write_control(command,size,size);
    assert(stalls==before_stalls && !ep0_in.active);
    uint32_t old_epoch=ds5_link_epoch();
    ds5_link_reset(); assert(!ds5_link_product() && !ds5_link_queue(old_epoch,command,1));
    ds5_link_input(data);
    assert(data[1]==128 && data[8]==8 && data[33]==128 && !ds5_link_feature(5,data));
    gamepad_update(NULL);
    assert(stalls==before_stalls+2 && !ep0_in.active);
    millis+=250; gamepad_update(NULL);
    reset_bus();
}
int main(int argc,char **argv)
{
    assert(argc==2);
    bus_speed=!strcmp(argv[1],"HS")?TUSB_SPEED_HIGH:TUSB_SPEED_FULL;
    tusb_rhport_init_t init={.role=TUSB_ROLE_DEVICE,.speed=TUSB_SPEED_HIGH};
    assert(tusb_init(0,&init)); reset_bus();
    uint8_t d[64];
    assert(control(0x80,6,0x0100,d,18)==18 && d[8]==0xfe && d[9]==0xca);
    test_tx(); verify_model(false); verify_model(true);
#ifdef N31_SPEAKER
    printf("%s mode %d: duplex capture, playback, gamepad, master mute/volume and USB resume passed\n",argv[1],N31_POLL_MODE);
#else
    printf("%s mode %d: re-enumeration, 3 features, ACL splits, full input, HID output, queue pressure and interleaved UAC1 haptics passed\n",argv[1],N31_POLL_MODE);
#endif
}
