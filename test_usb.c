/* Drive TinyUSB through its device-controller interface. No physical USB I/O. */
#include <assert.h>
#include <stdio.h>
#include "bt.h"
#include "tusb.h"
#include "device/dcd.h"

void gamepad_update(const struct bt_pad *pad);
typedef struct { bool active; uint8_t *data; uint16_t len; } transfer;
static transfer ep0_in, ep0_out, hid_in;
static transfer hid_out,audio_out,mouse_in;
#ifdef N31_SPEAKER
static transfer audio_in;
#endif
static unsigned stalls;
static uint32_t millis;
static unsigned expected_poll=N31_POLL_MODE;
static unsigned disconnects;
void dcd_disconnect(uint8_t port) { ++disconnects; }
static uint8_t address;
static bool opened;
static tusb_speed_t bus_speed;
static transfer *endpoint(uint8_t ep) {
    switch (ep) {
    case 0x80: return &ep0_in;
    case 0: return &ep0_out;
    case BRIDGE_HID_IN: return &hid_in;
    case 0x85: return &mouse_in;
    case 4: return &hid_out;
    case 2: return &audio_out;
#ifdef N31_SPEAKER
    case 0x81: return &audio_in;
#endif
    default: assert(0); return NULL;
    }
}
uint32_t tusb_time_millis_api(void) { return millis; }
bool dcd_init(uint8_t port, const tusb_rhport_init_t *init) { return true; }
void dcd_int_handler(uint8_t port) {}
void dcd_edpt_close(uint8_t port, uint8_t ep) { endpoint(ep)->active = false; }
void dcd_int_enable(uint8_t port) {}
void dcd_int_disable(uint8_t port) {}
void dcd_remote_wakeup(uint8_t port) {}
void dcd_sof_enable(uint8_t port, bool on) {}
void dcd_edpt_stall(uint8_t port, uint8_t ep) { ++stalls; }
void dcd_edpt_clear_stall(uint8_t port, uint8_t ep) {}
void dcd_edpt_close_all(uint8_t port) { opened = false; }
bool dcd_edpt_iso_alloc(uint8_t port,uint8_t ep,uint16_t size)
{
#ifdef N31_SPEAKER
    if (ep==0x81) { assert(size==196); return true; }
#endif
    assert(ep==2 && size==392); return true;
}
bool dcd_edpt_iso_activate(uint8_t port,const tusb_desc_endpoint_t *desc)
{
    assert(desc->bmAttributes.xfer==TUSB_XFER_ISOCHRONOUS);
#ifdef N31_SPEAKER
    if (desc->bEndpointAddress==0x81) {
        assert(desc->wMaxPacketSize==196 && desc->bmAttributes.sync==1);
        assert(desc->bInterval==(bus_speed==TUSB_SPEED_HIGH?4:1));
        audio_in.active=false; return true;
    }
#endif
    assert(desc->bEndpointAddress==2);
    assert(desc->wMaxPacketSize==392 && desc->bInterval==(bus_speed==TUSB_SPEED_HIGH?4:1));
    audio_out.active=false; return true;
}
bool dcd_edpt_open(uint8_t port, const tusb_desc_endpoint_t *desc) {
    if (desc->bEndpointAddress==0x85) {
        assert(desc->bmAttributes.xfer==TUSB_XFER_INTERRUPT && desc->wMaxPacketSize==8);
        assert(desc->bInterval==(bus_speed==TUSB_SPEED_HIGH?4:1));
        return true;
    }
    assert(desc->bEndpointAddress==BRIDGE_HID_IN || desc->bEndpointAddress==4);
    assert(desc->bmAttributes.xfer==TUSB_XFER_INTERRUPT && desc->wMaxPacketSize==64);
    unsigned fs=expected_poll==0?4:expected_poll==1?2:1;
    unsigned hs=expected_poll==0?6:expected_poll==1?5:4;
    assert(desc->bInterval==(bus_speed==TUSB_SPEED_HIGH?hs:fs));
    opened = true;
    return true;
}
bool dcd_edpt_xfer(uint8_t port, uint8_t ep, uint8_t *buf, uint16_t len) {
    transfer *t = endpoint(ep);
    assert(!t->active);
    *t = (transfer){true, buf, len};
    return true;
}
void dcd_set_address(uint8_t port, uint8_t addr) {
    address = addr;
    dcd_edpt_xfer(port, 0x80, NULL, 0);
}
static void complete(uint8_t ep) {
    transfer *t = endpoint(ep);
    assert(t->active);
    t->active = false;
    dcd_event_xfer_complete(0, ep, t->len, XFER_RESULT_SUCCESS, false);
    tud_task_ext(0, false);
}
/* Issue a host request and service every data/status packet, including short reads. */
static size_t control_at(uint8_t type, uint8_t request, uint16_t value, uint16_t index,
                      uint8_t *reply, uint16_t length) {
    tusb_control_request_t setup = {
        .bmRequestType = type, .bRequest = request, .wValue = value, .wIndex = index, .wLength = length
    };
    dcd_event_setup_received(0, (uint8_t *)&setup, false);
    tud_task_ext(0, false);
    size_t received = 0;
    if (type & 0x80) {
        while (ep0_in.active) {
            assert(received + ep0_in.len <= length);
            if (ep0_in.len) memcpy(reply + received, ep0_in.data, ep0_in.len);
            received += ep0_in.len;
            complete(0x80);
        }
        assert(ep0_out.active && ep0_out.len == 0);
        complete(0);
    } else {
        if (length) {
            assert(ep0_out.active && ep0_out.len==length);
            memcpy(ep0_out.data,reply,length);
            complete(0);
        }
        assert(ep0_in.active && !ep0_in.len);
        complete(0x80);
    }
    return received;
}
static size_t control(uint8_t type,uint8_t request,uint16_t value,uint8_t *reply,uint16_t length)
{
    return control_at(type,request,value,0,reply,length);
}
#include "n31/test_wired.inc"
