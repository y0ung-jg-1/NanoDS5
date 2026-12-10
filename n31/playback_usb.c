/* UAC1 streaming class on the N31 DWC2. HID has its own endpoint pair. */
#include "tusb.h"
#include "device/usbd_pvt.h"
#include "ds5_link.h"
#include "../bluetooth/playback_descriptor.h"

enum { AC=1, AS=2, PLAYBACK_EP=2, PACKET_BYTES=392 };
enum { INTERFACE_BYTES=sizeof((uint8_t[]){N31_AUDIO_DESCRIPTOR(1)})-8 };
static tusb_desc_endpoint_t playback_ep;
static uint8_t pcm[2][PACKET_BYTES] __attribute__((aligned(4)));
static uint8_t alt, next_buffer;
static uint32_t stream_epoch;
static bool suspended;
/* The N31 polls DWC2 in the foreground. One completion per endpoint may
 * already be in the TinyUSB queue when a SET_INTERFACE is dispatched. */
static enum { OUT_IDLE, OUT_COMPLETE, OUT_RETIRED } queued_out;
extern bool ds5_usb_native_current(void);

#ifdef N31_SPEAKER
#include "microphone.h"
enum { CAPTURE_AS=3, CAPTURE_EP=0x81 };
static tusb_desc_endpoint_t capture_ep;
static int16_t mic_pcm[98] __attribute__((aligned(4)));
static uint32_t capture_epoch;
static bool recording, queued_in;
static uint8_t unit_data[2];
static uint32_t unit_epoch;
static tusb_control_request_t unit_request;
static uint8_t unit_port;
bool ds5_uac_waiting;
extern uint16_t n31_control_received(void);
static void clear_capture(void)
{
    recording=false;
    capture_epoch=0;
    ds5_capture_set(false);
}
static bool arm_capture(uint8_t port)
{
    if (queued_in) return true; /* Its callback will request the next slice. */
    unsigned size=ds5_capture_usb(mic_pcm);
    if (!size) { memset(mic_pcm,0,192); size=192; }
    return usbd_edpt_xfer(port,CAPTURE_EP,(uint8_t *)mic_pcm,(uint16_t)size);
}
void ds5_capture_flush_usb(void)
{
    if (recording && !suspended && capture_epoch==ds5_link_epoch() &&
        (!usbd_edpt_iso_activate(0,&capture_ep) || !arm_capture(0))) clear_capture();
}
/* EP0 NAKs the OUT data until there is space for the controller command.
 * A superseding SETUP or a bus reset cancels the saved request. */
void ds5_uac_resume(void)
{
    if (tud_suspended()) return;
    if (unit_epoch!=ds5_link_epoch() || !ds5_usb_native_current()) {
        ds5_uac_waiting=false;
        usbd_edpt_stall(unit_port,0);
        usbd_edpt_stall(unit_port,0x80);
        return;
    }
    if (ds5_link_control_room() &&
        tud_control_xfer(unit_port,&unit_request,unit_data,unit_request.wLength))
        ds5_uac_waiting=false;
}
static bool feature_control(uint8_t port,uint8_t stage,const tusb_control_request_t *req)
{
    unsigned entity=req->wIndex>>8, selector=req->wValue>>8;
    bool mic=entity==5;
    if ((!mic && entity!=2) || (req->wIndex&255)!=AC || (req->wValue&255) ||
        (selector!=1 && selector!=2) || !ds5_usb_native_current()) return false;
    unsigned size=selector==1?1:2;
    if (req->bmRequestType==0x21 && req->bRequest==1 && req->wLength==size) {
        if (stage==CONTROL_STAGE_SETUP) {
            unit_epoch=ds5_link_epoch();
            if (ds5_link_config()->volume_lock!=2 && !ds5_link_control_room()) {
                unit_port=port;
                unit_request=*req;
                ds5_uac_waiting=true;
                return true;
            }
            return tud_control_xfer(port,req,unit_data,(uint16_t)size);
        }
        if (stage==CONTROL_STAGE_DATA) {
            int value=selector==1 ? unit_data[0] : (int16_t)(unit_data[0]|(unit_data[1]<<8));
            int prior_mute=ds5_uac_get(true,1);
            if (n31_control_received()!=size || !ds5_uac_set(unit_epoch,mic,selector,value)) return false;
            if (mic && selector==1 && prior_mute!=ds5_uac_get(true,1)) ds5_capture_flush_usb();
            return true;
        }
        return true;
    }
    if (req->bmRequestType!=0xa1) return false;
    if (stage!=CONTROL_STAGE_SETUP) return true;
    int value;
    if (req->bRequest==0x81) value=ds5_uac_get(mic,selector);
    else if (selector==1) return false;
    else if (req->bRequest==0x82) value=mic?0:-100*256;
    else if (req->bRequest==0x83) value=mic?48*256:0;
    else if (req->bRequest==0x84) value=mic?122:256;
    else return false;
    unit_data[0]=(uint8_t)value; unit_data[1]=(uint8_t)((uint16_t)value>>8);
    return tud_control_xfer(port,req,unit_data,(uint16_t)size);
}
#endif
static void clear_playback(void)
{
    alt=0;
    stream_epoch=0;
    ds5_link_playback(false);
}
void ds5_audio_detach(void)
{
    /* A software disconnect does not reset TinyUSB's class drivers. Retire
     * both streams before any queued completion can consume or rearm them. */
    clear_playback();
#ifdef N31_SPEAKER
    clear_capture();
#endif
}
static void reset_playback(uint8_t port)
{
    (void)port;
    queued_out=OUT_IDLE;
    ds5_audio_detach();
    playback_ep.bEndpointAddress=0;
#ifdef N31_SPEAKER
    queued_in=false;
    capture_ep.bEndpointAddress=0;
#endif
    suspended=false;
}
static uint16_t open_playback(uint8_t port,const tusb_desc_interface_t *itf,uint16_t available)
{
    /* TinyUSB consumes the 8-byte interface association descriptor itself. */
    if (itf->bInterfaceClass==TUSB_CLASS_VENDOR_SPECIFIC && itf->bInterfaceNumber==N31_USB_INTERFACES &&
        itf->bNumEndpoints==0 && available>=sizeof(*itf)) return sizeof(*itf);
    const unsigned length=INTERFACE_BYTES;
    if (itf->bInterfaceClass!=TUSB_CLASS_AUDIO || itf->bInterfaceNumber!=AC || available<length) return 0;
    const uint8_t *descriptor=(const uint8_t *)itf;
    for (unsigned pos=0;pos<length;) {
        unsigned size=descriptor[pos];
        if (size<2 || size>length-pos) return 0;
        if (descriptor[pos+1]==TUSB_DESC_ENDPOINT && size>=sizeof(tusb_desc_endpoint_t)) {
            unsigned ep=descriptor[pos+2];
            if (ep==PLAYBACK_EP) memcpy(&playback_ep,descriptor+pos,sizeof(playback_ep));
#ifdef N31_SPEAKER
            if (ep==CAPTURE_EP) memcpy(&capture_ep,descriptor+pos,sizeof(capture_ep));
#endif
        }
        pos+=size;
    }
    if (playback_ep.bEndpointAddress!=PLAYBACK_EP || !usbd_edpt_iso_alloc(port,PLAYBACK_EP,PACKET_BYTES))
        return 0;
#ifdef N31_SPEAKER
    if (capture_ep.bEndpointAddress!=CAPTURE_EP || !usbd_edpt_iso_alloc(port,CAPTURE_EP,sizeof(mic_pcm)))
        return 0;
#endif
    return (uint16_t)length;
}
static bool arm_playback(uint8_t port)
{
    return usbd_edpt_xfer(port,PLAYBACK_EP,pcm[next_buffer],PACKET_BYTES);
}
static bool start_playback(uint8_t port)
{
    if (!usbd_edpt_iso_activate(port,&playback_ep)) return false;
    next_buffer=0;
    ds5_link_playback(true);
    if (queued_out==OUT_IDLE) return arm_playback(port);
    queued_out=OUT_RETIRED;
    return true;
}
void tud_suspend_cb(bool remote_wakeup)
{
    ds5_usb_suspend(remote_wakeup);
    suspended=true;
#ifdef N31_SPEAKER
    if (recording) ds5_capture_set(false);
#endif
    if (alt) ds5_link_playback(false);
}
void tud_resume_cb(void)
{
    ds5_usb_resume();
    if (!suspended) return;
    suspended=false;
#ifdef N31_SPEAKER
    if (recording && capture_epoch==ds5_link_epoch()) {
        if (usbd_edpt_iso_activate(0,&capture_ep)) {
            ds5_capture_set(true);
            if (!arm_capture(0)) clear_capture();
        } else clear_capture();
    }
#endif
    if (alt && stream_epoch==ds5_link_epoch() && !start_playback(0)) clear_playback();
}
/* DWC2 iso_activate cancels the previous request and leaves EPENA clear.
 * On alternate setting zero we stop there, retaining the FIFO reservation. */
static bool control_playback(uint8_t port,uint8_t stage,const tusb_control_request_t *req)
{
#ifdef N31_SPEAKER
    if (req->wIndex>>8) return feature_control(port,stage,req);
#endif
    if (stage!=CONTROL_STAGE_SETUP) return true;
#ifdef N31_SPEAKER
    if (req->wIndex==CAPTURE_AS) {
        if (req->bmRequestType==0x81 && req->bRequest==TUSB_REQ_GET_INTERFACE && !req->wValue) {
            static uint8_t setting;
            setting=recording;
            return tud_control_xfer(port,req,&setting,1);
        }
        if (req->bmRequestType!=1 || req->bRequest!=TUSB_REQ_SET_INTERFACE || req->wLength || req->wValue>1)
            return false;
        if (!req->wValue && recording && !usbd_edpt_iso_activate(port,&capture_ep)) return false;
        clear_capture();
        if (req->wValue) {
            /* A negotiated slow radio keeps the USB clock running with silence. */
            if (!ds5_usb_native_current() || !usbd_edpt_iso_activate(port,&capture_ep)) return false;
            capture_epoch=ds5_link_epoch(); recording=true;
            ds5_capture_set(true);
            if (!arm_capture(port)) { clear_capture(); return false; }
        }
        return tud_control_status(port,req);
    }
#endif
    if (req->wIndex!=AC && req->wIndex!=AS) return false;
    if (req->bmRequestType==0x81 && req->bRequest==TUSB_REQ_GET_INTERFACE && !req->wValue) {
        static uint8_t setting;
        setting=req->wIndex==AS ? alt : 0;
        return tud_control_xfer(port,req,&setting,1);
    }
    if (req->bmRequestType!=1 || req->bRequest!=TUSB_REQ_SET_INTERFACE || req->wLength ||
        req->wValue>(req->wIndex==AS?1:0)) return false;
    if (req->wIndex==AS) {
        if (!req->wValue && alt && !usbd_edpt_iso_activate(port,&playback_ep)) return false;
        clear_playback();
        if (req->wValue) {
            if (!ds5_usb_native_current() || !start_playback(port)) { clear_playback(); return false; }
            stream_epoch=ds5_link_epoch(); alt=1;
        }
    }
    return tud_control_status(port,req);
}
static bool note_completion(uint8_t port,uint8_t ep,xfer_result_t result,uint32_t n)
{
    (void)port; (void)result; (void)n;
    if (ep==PLAYBACK_EP) queued_out=OUT_COMPLETE;
#ifdef N31_SPEAKER
    if (ep==CAPTURE_EP) queued_in=true;
#endif
    return false; /* Keep sample processing in the TinyUSB task. */
}
static bool receive_playback(uint8_t port,uint8_t ep,xfer_result_t result,uint32_t n)
{
#ifdef N31_SPEAKER
    if (ep==CAPTURE_EP) {
        queued_in=false;
        if (suspended || !recording || capture_epoch!=ds5_link_epoch()) return true;
        if (!arm_capture(port)) { clear_capture(); return false; }
        return true;
    }
#endif
    if (ep!=PLAYBACK_EP) return false;
    bool retired=queued_out==OUT_RETIRED;
    queued_out=OUT_IDLE;
    if (suspended || !alt || stream_epoch!=ds5_link_epoch()) return true;
    uint8_t done=next_buffer;
    if (!retired) next_buffer^=1;
    if (!arm_playback(port)) { clear_playback(); return false; }
    if (!retired && result==XFER_RESULT_SUCCESS && n<=PACKET_BYTES && !(n%8))
        ds5_link_pcm(pcm[done],n);
    return true;
}
const usbd_class_driver_t *usbd_app_driver_get_cb(uint8_t *count)
{
    static const usbd_class_driver_t driver={
        .name="NanoOS UAC1", .init=clear_playback, .reset=reset_playback,
        .open=open_playback, .control_xfer_cb=control_playback,
        .xfer_cb=receive_playback, .xfer_isr=note_completion
    };
    *count=1;
    return &driver;
}
