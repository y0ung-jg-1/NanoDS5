/* TinyUSB DualSense HID personality for NanoOS. USB identity changes only
 * after a fresh feature cache is available for the current Bluetooth link. */
#include "tusb.h"
#include "device/usbd_pvt.h"
#include "bt.h"
#include "ds5_link.h"
#include "../bluetooth/playback_descriptor.h"
#include "../bluetooth/wired_fields.h"
#include "../bluetooth/remap.h"
#include "../bluetooth/input_history.h"
#include "../bluetooth/output_queue.h"
#include "../bluetooth/touch_mouse.h"
#include "../bluetooth/config_wire.h"
#ifdef N31_SPEAKER
#include "microphone.h"
#endif
#include <string.h>
#ifdef N31_INPUT_STATS
#include "timer.h"
#endif

#include "peer_features.h"
#define PEER_FIELD(id, usage, count) 0x85,id,9,usage,0x95,count,0xb1,2,
#define CONFIG_REPORTS \
    0x85,0xf6,9,0x37,0x95,63,0xb1,2,0x85,0xf7,9,0x38,0x95,63,0xb1,2, \
    0x85,0xf8,9,0x39,0x95,63,0xb1,2,0x85,0xf9,9,0x3a,0x95,63,0xb1,2, \
    0x85,0xfa,9,0x3b,0x95,63,0xb1,2,0x85,0xfb,9,0x3c,0x95,63,0xb1,2,
#ifndef N31_BUILD_VERSION
#define N31_BUILD_VERSION "nanoos-dev"
#endif
#ifdef N31_INPUT_STATS
static const char build_version[]=N31_BUILD_VERSION "-stats";
#else
static const char build_version[]=N31_BUILD_VERSION;
#endif
_Static_assert(sizeof(build_version)<=64,"version must fit one HID feature report");
static struct ds5_remap_table mapping;
static uint8_t active_poll=N31_POLL_MODE;
static bool reconnect;
static struct {
    tusb_control_request_t request;
    const uint8_t *buffer;
    uint16_t length, value;
    uint32_t epoch;
    uint8_t port;
} waiting_hid_write;
static const uint8_t waiting_report[]={DS5_WIRED_FIELDS(47) CONFIG_REPORTS 0xc0};
static const uint8_t standard_report[]={DS5_WIRED_FIELDS(47) DS5_PEER_FEATURES(PEER_FIELD,15) CONFIG_REPORTS 0xc0};
static const uint8_t edge_compat_report[]={DS5_WIRED_FIELDS(63) DS5_PEER_FEATURES(PEER_FIELD,52) CONFIG_REPORTS 0xc0};
#define PROFILE_FIELD(id, usage) 0x85,id,9,usage,0xb1,2
/* CONFIG_REPORTS leaves the Report Count at 63, and the Report Size at 8. */
static const uint8_t edge_report[]={DS5_WIRED_FIELDS(63) DS5_PEER_FEATURES(PEER_FIELD,52) CONFIG_REPORTS
    PROFILE_FIELD(0x60,0x41), PROFILE_FIELD(0x61,0x42), PROFILE_FIELD(0x62,0x43),
    PROFILE_FIELD(0x63,0x44), PROFILE_FIELD(0x64,0x45), PROFILE_FIELD(0x65,0x46),
    PROFILE_FIELD(0x68,0x47), PROFILE_FIELD(0x70,0x48), PROFILE_FIELD(0x71,0x49), PROFILE_FIELD(0x72,0x4a),
    PROFILE_FIELD(0x73,0x4b), PROFILE_FIELD(0x74,0x4c), PROFILE_FIELD(0x75,0x4d),
    PROFILE_FIELD(0x76,0x4e), PROFILE_FIELD(0x77,0x4f), PROFILE_FIELD(0x78,0x50),
    PROFILE_FIELD(0x79,0x51), PROFILE_FIELD(0x7a,0x52), PROFILE_FIELD(0x7b,0x53), 0xc0};
static bool edge_profiles_at_attach;
static struct {
    uint8_t port, size;
    bool pending;
    uint32_t start;
    tusb_control_request_t request;
    uint8_t response[64];
} profile_read;
/* Pico relative mouse collection, report ID 3, with wheel and AC Pan. */
#define CONSUMER_COLLECTION 5,0x0c,9,1,0xa1,1,0x85,1,0x15,0,0x26,0xff,2,0x19,0,0x2a,0xff,2,0x75,16,0x95,1,0x81,0,0xc0
static const uint8_t pointer_descriptor[]={CONSUMER_COLLECTION,
    5,1,9,2,0xa1,1,0x85,3,9,1,0xa1,0,
    5,9,0x19,1,0x29,3,0x15,0,0x25,1,0x95,3,0x75,1,0x81,2,
    0x95,1,0x75,5,0x81,1,5,1,9,0x30,9,0x31,9,0x38,
    0x15,0x81,0x25,0x7f,0x75,8,0x95,3,0x81,6,
    5,0x0c,0x0a,0x38,2,0x95,1,0x81,6,0xc0,0xc0
};
enum { CONSUMER_LEN=sizeof((uint8_t[]){CONSUMER_COLLECTION}), MOUSE_LEN=sizeof(pointer_descriptor)-CONSUMER_LEN };
enum { MOUSE_INSTANCE=1, MOUSE_EP=0x85 };
static struct touch_mouse mouse;
static uint32_t mouse_config=MOUSE_DEFAULT, mouse_last_ms;
static uint8_t mouse_idle;
static bool mouse_enumerated, mouse_work;
static uint8_t mouse_ack_buttons, mouse_retry[6];
static bool mouse_retryable;
static uint16_t product;
static uint32_t usb_epoch,detach_ms;
static uint8_t wake_mount_attempt; /* zero once the host configures this personality */
static bool detaching,pending=true;
static bool serial_requested_at_attach, wake_at_attach, keyboard_at_attach;
bool ds5_shortcuts_configured;
static bool shortcut_work;
static void service_shortcuts(uint32_t now);
static struct {
    bool suspended, allowed, requested;
    uint32_t since, epoch, buttons;
} host_wake;
bool ds5_usb_native_current(void);
#include "dock_sleep.inc"
#include "wake_keyboard.inc"
#include "shortcuts.inc"
void ds5_usb_apply_panel_map(const uint8_t *targets)
{
    ds5_remap_write(&mapping,targets,DS5_BUTTONS);
}
void ds5_usb_remap_read(uint8_t targets[28])
{
    ds5_remap_init(&mapping);
    _Static_assert(sizeof(mapping.target)==28,"remap table");
    memcpy(targets,mapping.target,sizeof(mapping.target));
}
/* The ds5-v5.bin layout ds5_usb_apply_boot_settings() reads back. */
void ds5_usb_boot_snapshot(uint8_t out[122])
{
    init_slots();
    _Static_assert(sizeof(struct ds5_config_wire)+28+sizeof(slots)==122,"boot settings wire layout");
    memcpy(out,ds5_link_config(),sizeof(struct ds5_config_wire));
    ds5_usb_remap_read(out+sizeof(struct ds5_config_wire));
    memcpy(out+sizeof(struct ds5_config_wire)+28,slots,sizeof(slots));
}
/* The NPAK directory covers the entire snapshot with one CRC. The existing
 * USB setters own config validation, remap normalization and slot decoding. */
void ds5_usb_apply_boot_settings(const void *data,uint32_t size)
{
    struct boot_settings {
        struct ds5_config_wire config;
        uint8_t remap[sizeof(mapping.target)];
        uint8_t shortcuts[sizeof(slots)];
    };
    _Static_assert(sizeof(struct boot_settings)==122,"boot settings wire layout");
    const struct boot_settings *settings=data;
    if (!settings || size!=sizeof(*settings) || settings->config.version!=5) return;
    if (!ds5_link_config_restore(&settings->config)) return;
    ds5_remap_write(&mapping,settings->remap,sizeof(settings->remap));
    write_slots(settings->shortcuts,sizeof(settings->shortcuts));
    ds5_shortcuts_configured=slot_mask!=0;
}
static const char *usb_serial;
_Alignas(4) static const uint8_t neutral_report[64]={1,128,128,128,128,[8]=8,[33]=128,[37]=128};
_Alignas(4) static uint8_t report[64];
static uint32_t seen_revision;
static struct n31_input_history input_history;
static bool retry_input, flight_valid;
static bool retired_release_sent;
_Alignas(4) static uint8_t retry_report[64];

static void reset_input_history(bool active)
{
    n31_history_reset(&input_history,active,report);
    retry_input=flight_valid=false;
}

#ifdef N31_INPUT_STATS
/* Each submit binds one immutable revision to the single HID IN endpoint.
 * EP0 snapshots may refresh seen_revision while that transfer is in flight. */
struct input_stamp { uint32_t revision, us, ms; };
static struct {
    struct input_stamp current, earlier[N31_INPUT_HISTORY_SLOTS], flight;
    uint32_t attachment, delivered_revision;
    uint32_t submitted, completed, distinct, failed;
    uint32_t latest_us, latest_ms, submit_us, submit_ms;
    uint32_t cadence_epoch, previous_ms, previous_us, previous_ticks;
    uint32_t parse_gaps[11], sensor_gaps[11];
    uint32_t rx_to_parse[11], before_rx[11];
    uint32_t to_submit[11], after_submit[11];
    uint32_t latency[11]; /* <=125 us, powers of two through 64 ms, overflow */
} input_stats;
static unsigned interval_bin(uint32_t elapsed,unsigned limit)
{
    if (elapsed<=limit) return 0;
    if (elapsed>(limit<<9)) return 10;
    /* Align the top bits, then compare at the exact inclusive boundary. */
    unsigned shift=(unsigned)(__builtin_clz(limit)-__builtin_clz(elapsed));
    return shift+(elapsed>(limit<<shift));
}
static unsigned latency_bin(uint32_t elapsed_ms,uint32_t elapsed)
{
    return elapsed_ms>65u ? 10 : interval_bin(elapsed,125);
}
unsigned ds5_latency_bin(uint32_t start_ms,uint32_t start_us)
{
    uint32_t ms=tusb_time_millis_api();
    return latency_bin(ms-start_ms,USEC-start_us);
}
void ds5_usb_stamp_input(const uint8_t state[64],uint32_t epoch)
{
    input_stats.latest_ms=tusb_time_millis_api();
    input_stats.latest_us=USEC;
    if (state[0]!=0x31) return;
    struct ds5_rx_stamp start=ds5_nano_input_start();
    ++input_stats.rx_to_parse[latency_bin(input_stats.latest_ms-start.ms,input_stats.latest_us-start.us)];
    uint32_t ticks=tu_u32(state[31],state[30],state[29],state[28]);
    if (input_stats.cadence_epoch==epoch) {
        ++input_stats.before_rx[latency_bin(start.ms-input_stats.previous_ms,start.us-input_stats.previous_us)];
        uint32_t elapsed=input_stats.latest_us-input_stats.previous_us;
        ++input_stats.parse_gaps[latency_bin(input_stats.latest_ms-input_stats.previous_ms,elapsed)];
        /* Same histogram edges expressed directly in controller ticks (3/us). */
        uint32_t delta=ticks-input_stats.previous_ticks;
        unsigned bin=interval_bin(delta,375);
        ++input_stats.sensor_gaps[bin];
    }
    input_stats.cadence_epoch=epoch;
    input_stats.previous_ticks=ticks;
    input_stats.previous_us=input_stats.latest_us;
    input_stats.previous_ms=input_stats.latest_ms;
}
#endif
static bool mapping_changed=true;
static uint8_t idle_rate;
static uint32_t last_sent_ms;
static tusb_desc_device_t device={
    .bLength=sizeof(device), .bDescriptorType=TUSB_DESC_DEVICE, .bcdUSB=0x0200,
    .bMaxPacketSize0=64, .bcdDevice=0x0100, .iManufacturer=1, .iProduct=2, .bNumConfigurations=1
};
const uint8_t *tud_descriptor_device_cb(void)
{
    device.bcdUSB=product && wake_at_attach ? 0x0210 : 0x0200;
    device.bcdDevice=product?0x0100:0x0101;
    device.bDeviceClass=product?0xef:0;
    device.bDeviceSubClass=product?2:0;
    device.bDeviceProtocol=product?1:0;
    device.idVendor=product?0x054c:0xcafe;
    device.idProduct=product ? product : sleep_at_attach ? 0x4004 : wake_at_attach ? 0x4003 : 0x4002;
    device.iSerialNumber=usb_serial ? 3 : 0;
    return (const uint8_t *)&device;
}
const uint8_t *tud_hid_descriptor_report_cb(uint8_t instance)
{
    if (is_keyboard(instance)) return wake_key_descriptor;
    if (sleep_at_attach && instance==SLEEP_INSTANCE) return sleep_report_descriptor;
    if (instance==MOUSE_INSTANCE) return keyboard_at_attach ? pointer_descriptor : mouse_enumerated ? pointer_descriptor+CONSUMER_LEN : NULL;
    if (instance) return NULL;
    if (!product) return waiting_report;
    if (edge_profiles_at_attach) return edge_report;
    return product==DS5_EDGE_PID ? edge_compat_report : standard_report;
}
#define CONFIG(type,interval,extra,interfaces) \
    9,type,U16_TO_U8S_LE(9+TUD_HID_INOUT_DESC_LEN+extra),interfaces,1,0,0x80,50, \
    TUD_HID_INOUT_DESCRIPTOR(0,0,HID_ITF_PROTOCOL_NONE,sizeof(standard_report),0x04,0x83,64,interval)
/* The companion uses endpoint zero and the same state as HID Feature. */
#define COMPANION_DESCRIPTOR 9,4,N31_USB_INTERFACES,0,0,0xff,0,0,4
enum { PLAYBACK_LEN=sizeof((uint8_t[]){N31_AUDIO_DESCRIPTOR(1)}) };
static const uint8_t base_config[]={CONFIG(2,1,PLAYBACK_LEN+9,N31_USB_INTERFACES+1),N31_AUDIO_DESCRIPTOR(1),COMPANION_DESCRIPTOR};
#define MOUSE_DESCRIPTOR(interval) TUD_HID_DESCRIPTOR(N31_USB_INTERFACES+1,0,HID_ITF_PROTOCOL_NONE, \
                                                        MOUSE_LEN,MOUSE_EP,8,interval)
static const uint8_t mouse_interface[]={MOUSE_DESCRIPTOR(1)};
static const uint8_t keyboard_interface[]={
    TUD_HID_DESCRIPTOR(0,0,HID_ITF_PROTOCOL_KEYBOARD,sizeof(wake_key_descriptor),WAKE_KEY_EP,8,10)
};
static const uint8_t sleep_config[]={
    TUD_CONFIG_DESCRIPTOR(1,2,0,9+2*TUD_HID_DESC_LEN,0,100),
    TUD_HID_DESCRIPTOR(0,0,HID_ITF_PROTOCOL_KEYBOARD,sizeof(wake_key_descriptor),WAKE_KEY_EP,8,10),
    TUD_HID_DESCRIPTOR(1,0,HID_ITF_PROTOCOL_NONE,sizeof(sleep_report_descriptor),SLEEP_EP,8,10)
};
static uint8_t config_bytes[sizeof(base_config)+sizeof(mouse_interface)+sizeof(keyboard_interface)];
static const uint8_t *configuration(uint8_t index,bool high,bool other)
{
    if (index) return NULL;
    if (sleep_at_attach) {
        memcpy(config_bytes,sleep_config,sizeof(sleep_config));
        if (wake_at_attach) config_bytes[7]|=TUSB_DESC_CONFIG_ATT_REMOTE_WAKEUP;
        if (other) config_bytes[1]=TUSB_DESC_OTHER_SPEED_CONFIG;
        return config_bytes;
    }
    unsigned len=product ? sizeof(base_config) : 9+TUD_HID_INOUT_DESC_LEN;
    bool keyboard_only=wake_at_attach && !product;
    if (keyboard_only) len=9;
    memcpy(config_bytes,base_config,len);
    static const uint8_t fs_interval[]={4,2,1,1}, hs_interval[]={6,5,4,4};
    for (unsigned i=9;i<len;i+=config_bytes[i]) {
        if (config_bytes[i+1]!=TUSB_DESC_ENDPOINT) continue;
        if (i<9+TUD_HID_INOUT_DESC_LEN)
            config_bytes[i+6]=high ? hs_interval[active_poll] : fs_interval[active_poll];
        else if (high)
            config_bytes[i+6]=4; /* 1 ms for either USB audio stream. */
    }
    if (edge_profiles_at_attach || !product) {
        unsigned report_len=edge_profiles_at_attach ? sizeof(edge_report) : sizeof(waiting_report);
        /* Configuration, gamepad interface, then HID class descriptor. */
        config_bytes[25]=(uint8_t)report_len;
        config_bytes[26]=(uint8_t)(report_len>>8);
    }
    if (!product) config_bytes[4]=keyboard_only ? 0 : 1;
    if (product && (mouse_enumerated || keyboard_at_attach)) {
        memcpy(config_bytes+len,mouse_interface,sizeof(mouse_interface));
        unsigned descriptor_len=(keyboard_at_attach ? CONSUMER_LEN : 0)+(mouse_enumerated ? MOUSE_LEN : 0);
        config_bytes[len+16]=(uint8_t)descriptor_len;
        config_bytes[len+17]=(uint8_t)(descriptor_len>>8);
        config_bytes[len+24]=mouse_enumerated ? (high ? 4 : 1) : 10;
        len+=sizeof(mouse_interface);
        ++config_bytes[4];
    }
    if (wake_at_attach) config_bytes[7]|=TUSB_DESC_CONFIG_ATT_REMOTE_WAKEUP;
    if (wake_at_attach || keyboard_at_attach) {
        memcpy(config_bytes+len,keyboard_interface,sizeof(keyboard_interface));
        config_bytes[len+2]=config_bytes[4]++;
        len+=sizeof(keyboard_interface);
    }
    config_bytes[1]=other ? TUSB_DESC_OTHER_SPEED_CONFIG : TUSB_DESC_CONFIGURATION;
    config_bytes[2]=(uint8_t)len;
    config_bytes[3]=(uint8_t)(len>>8);

    return config_bytes;
}
const uint8_t *tud_descriptor_configuration_cb(uint8_t index)
{
    return configuration(index,tud_speed_get()==TUSB_SPEED_HIGH,false);
}
const uint8_t *tud_descriptor_other_speed_configuration_cb(uint8_t index)
{
    return configuration(index,tud_speed_get()!=TUSB_SPEED_HIGH,true);
}
const uint8_t *tud_descriptor_device_qualifier_cb(void)
{
    static const uint8_t q[]={10,6,0,2,0,0,0,64,1,0};
    static uint8_t audio[]={10,6,0,2,0xef,2,1,64,1,0};
    audio[2]=wake_at_attach ? 0x10 : 0;
    return product?audio:q;
}
/* Firmware and host tests both use little-endian USB wire layout. */
#define WINUSB_GUID_NAME u"DeviceInterfaceGUIDs"
#define WINUSB_GUID_LIST u"{CD1F1B79-799E-44AC-ADFC-A3F2090D1D4A}\0"
enum { GUID_NAME_BYTES=sizeof(WINUSB_GUID_NAME), GUID_DATA_BYTES=sizeof(WINUSB_GUID_LIST),
       MS_OS_10_CODE=0x20, MS_OS_VENDOR_CODE=1 };

static const uint8_t ms_compat_id[40]={
    40,0,0,0, 0,1, 4,0, 1,0,0,0,0,0,0,0,
    N31_USB_INTERFACES,1,'W','I','N','U','S','B'
};
static const struct TU_ATTR_PACKED {
    uint32_t total;
    uint16_t version, index, count;
    uint32_t section, type;
    uint16_t name_bytes, name[GUID_NAME_BYTES/2];
    uint32_t data_bytes;
    uint16_t data[GUID_DATA_BYTES/2];
} ms_properties={
    sizeof(ms_properties),0x100,5,1,sizeof(ms_properties)-10,7,
    GUID_NAME_BYTES,WINUSB_GUID_NAME,GUID_DATA_BYTES,WINUSB_GUID_LIST
};

/* With wake enabled Windows can select OS 2.0. Put both functions in that set. */
static const struct TU_ATTR_PACKED {
    uint8_t audio[88], companion[8], compatible_id[20];
    uint16_t prop_len, prop_type, data_type, name_bytes, name[GUID_NAME_BYTES/2];
    uint16_t data_bytes, data[GUID_DATA_BYTES/2];
} ms_os_set={
    {
        10,0, 0,0, U32_TO_U8S_LE(0x06030000), U16_TO_U8S_LE(sizeof(ms_os_set)),
        8,0, 1,0, 0,0, U16_TO_U8S_LE(sizeof(ms_os_set)-10),
        8,0, 2,0, 1,0, 70,0,     /* AudioControl interface 1 */
        62,0, 4,0, 4,0, 48,0,
        'S',0,'e',0,'l',0,'e',0,'c',0,'t',0,'i',0,'v',0,'e',0,
        'S',0,'u',0,'s',0,'p',0,'e',0,'n',0,'d',0,
        'E',0,'n',0,'a',0,'b',0,'l',0,'e',0,'d',0,0,0,
        4,0, U32_TO_U8S_LE(1)
    },
    {8,0,2,0,N31_USB_INTERFACES,0,U16_TO_U8S_LE(sizeof(ms_os_set)-88)},
    {20,0,3,0,'W','I','N','U','S','B'},
    10+GUID_NAME_BYTES+GUID_DATA_BYTES,4,7,GUID_NAME_BYTES,WINUSB_GUID_NAME,
    GUID_DATA_BYTES,WINUSB_GUID_LIST
};
_Static_assert(sizeof(ms_properties)==146 && sizeof(ms_os_set)==248,"invalid Windows descriptor length");
const uint8_t *tud_descriptor_bos_cb(void)
{
    static const uint8_t bos[]={
        TUD_BOS_DESCRIPTOR(TUD_BOS_DESC_LEN+TUD_BOS_MICROSOFT_OS_DESC_LEN,1),
        TUD_BOS_MS_OS_20_DESCRIPTOR(sizeof(ms_os_set),MS_OS_VENDOR_CODE)
    };
    return product && wake_at_attach ? bos : NULL;
}
const uint16_t *tud_descriptor_string_cb(uint8_t index,uint16_t lang)
{
    (void)lang;
    static uint16_t desc[40];
    if (index==0xee && !lang && product && !detaching) {
        static const uint16_t signature[]={0x0312,'M','S','F','T','1','0','0',MS_OS_10_CODE};
        return signature;
    }
    if (!index) { desc[0]=0x0304; desc[1]=0x0409; return desc; }
    const char *name;
    if (index==1) name="NanoApps";
    else if (index==2) name=product==DS5_EDGE_PID?"DualSense Edge Wireless Controller":
                            product?"DualSense Wireless Controller":sleep_at_attach?"NanoOS Dock Sleep":wake_at_attach?"NanoOS Wake Keyboard":"NanoOS DS5 Bridge";
    else if (index==3 && usb_serial) name=usb_serial;
    else if (index==4 && product) name="DS5 Bridge Config";
    else return NULL;
    unsigned n=0;
    while (name[n] && n<39) { desc[n+1]=(unsigned char)name[n]; ++n; }
    desc[0]=(uint16_t)(0x0300+2+2*n);
    return desc;
}
static unsigned current_pad_click(void)
{
    uint8_t state[64];
    ds5_link_input(state);
    return (state[10]>>1)&1;
}
static void reset_mouse(bool keep_buttons)
{
    /* A new USB attachment follows the current peer's latest click, even
     * when the previous peer disconnected without releasing its touchpad. */
    unsigned pad=keep_buttons ? mouse.last_pad : current_pad_click();
    mouse_retryable=false;
    mouse_retry[0]=0;
    if (!keep_buttons) mouse_ack_buttons=0;
    else if (!mouse.last_sent) mouse.last_sent=mouse_ack_buttons;
    mouse_clear(&mouse,keep_buttons);
    mouse.last_pad=pad;
    mouse_work=mouse.count!=0;
    mapping_changed=true;
}
void ds5_usb_resume(void)
{
    if (host_wake.suspended) {
        uint32_t now=tusb_time_millis_api();
        wake_key_resume(now);
        /* A host that suspended on the press can poll its release after resume. */
        if (sleep_at_attach && (dock_sleep.phase==SLEEP_HOLD || dock_sleep.phase==SLEEP_RELEASE))
            dock_sleep.start_ms=now;
    }
    if (tud_mounted() && product && !input_history.active) {
        reset_input_history(true);
        pending=mapping_changed=true;
    }
    host_wake.suspended=false;
    ds5_nano_host_suspend(false);
}
void tud_umount_cb(void)
{
    if (!detaching) dock_sleep.phase=SLEEP_OFF;
    clear_gestures();
    wake_key_suspend();
    ds5_usb_resume();
    reset_input_history(false);
    reset_mouse(false);
}
void ds5_usb_suspend(bool host_allows_wake)
{
    reset_input_history(false);
    reset_mouse(true);
    if (detaching || !tud_mounted() || host_wake.suspended) return;
    if (wake_mount_attempt && tusb_time_millis_api()-detach_ms<5000u) return;
    clear_gestures();
    wake_key_suspend();
    if (sleep_at_attach && dock_sleep.phase==SLEEP_SETTLE)
        dock_sleep.phase=SLEEP_OFF; /* Host already began sleeping. */
    host_wake.suspended=true;
    host_wake.allowed=wake_at_attach && host_allows_wake;
    host_wake.requested=false;
    host_wake.since=tusb_time_millis_api();
    host_wake.epoch=ds5_link_epoch();
    host_wake.buttons=8; /* neutral D-pad, face/shoulder/system buttons up */
    ds5_nano_host_suspend(true);
}
void ds5_usb_wake_input(const uint8_t state[64])
{
    if (!host_wake.suspended || !host_wake.allowed || !ds5_link_product()) return;
    uint32_t buttons=state[8]|((uint32_t)state[9]<<8)|((uint32_t)state[10]<<16);
    if (buttons!=host_wake.buttons) host_wake.requested=true;
    host_wake.buttons=buttons;
}
void ds5_usb_mouse_config(const struct ds5_config_wire *c)
{
    static unsigned permissions;
    unsigned next=c->keyboard | ((unsigned)c->wake<<1);
    if (permissions!=next) { clear_gestures(); permissions=next; }
    if ((mouse_config&3)!=c->mouse) {
        if (!c->mouse) reset_mouse(true);
        else if (!(mouse_config&3)) mouse.last_pad=current_pad_click();
        reset_input_history(input_history.active);
        mapping_changed=true;
    }
    mouse_config=c->mouse|((unsigned)c->speed<<2)|((unsigned)c->scroll<<7)|((unsigned)c->accel<<12)|
                 ((unsigned)c->invert<<16)|((unsigned)c->tap_disable<<17);
}
static int submit_mouse(const uint8_t *report)
{
    if (!tud_hid_n_report(MOUSE_INSTANCE,3,report+1,5)) return false;
    mouse_retryable=true;
    return true;
}
static void service_mouse(uint32_t now)
{
    bool idle_due=mouse_idle && now-mouse_last_ms>=4u*mouse_idle;
    if ((!mouse_work && !idle_due) || !tud_hid_n_ready(MOUSE_INSTANCE)) return;
    if (mouse_retry[0]) {
        if (submit_mouse(mouse_retry)) {
            mouse_retry[0]=0;
            mouse_last_ms=now;
        }
        return;
    }
    uint8_t data[6];
    int sent=mouse_send(&mouse,now,data,submit_mouse);
    if (sent<0) return;
    if (!sent) {
        mouse_work=mouse.tap_held;
        if (!idle_due || !submit_mouse(data)) return;
    }
    mouse_last_ms=now;
}
void ds5_usb_touch_input(const uint8_t state[64])
{
    if (!mouse_enumerated || !ds5_usb_native_current() || !tud_mounted() || tud_suspended()) {
        mouse.last_pad=(state[10]>>1)&1;
        return;
    }
    /* Repeated untouched reports cannot start a pointer gesture. Run the
     * normal path for a lift, click release, queued movement or HID idle. */
    if ((state[33]&state[37]&0x80) && !(state[10]&2) &&
        !mouse_work && !mouse_idle && !mouse.max_fingers && !mouse.last_pad &&
        !mouse.tap && !mouse.chord && !mouse.physical) return;
    uint32_t now=tusb_time_millis_api();
    mouse_input(&mouse,state,mouse_config,now);
    mouse_work=true;
    service_mouse(now);
}
bool tud_hid_set_idle_cb(uint8_t instance,uint8_t rate)
{
    if (sleep_at_attach && instance==SLEEP_INSTANCE) { dock_sleep.idle=rate; return true; }
    if (is_keyboard(instance)) {
        wake_key.idle_rate=rate;
        if (slot_mask && rate) shortcut_work=true;
        return true;
    }
    if (instance==MOUSE_INSTANCE && (mouse_enumerated || keyboard_at_attach)) {
        mouse_idle=rate;
        if (keyboard_at_attach && rate) shortcut_work=true;
        return true;
    }
    if (instance) return false;
    idle_rate=rate; return true;
}
extern void ds5_usb_resume_out(void);
/* EP0 always exposes the latest transformed state. Archive an unsent button or
 * contact transition before replacing it, only when USB is attached and awake. */
static void refresh_input(bool contact_may_end)
{
    uint32_t revision=ds5_link_input_revision();
    if (revision==seen_revision && !mapping_changed) return;
    _Alignas(4) uint8_t scratch[64];
    bool preserve=pending && input_history.active && !mapping_changed &&
                  (n31_history_changed(&input_history,report) ||
                   (contact_may_end && input_history.last_contacts!=0x8080));
    uint8_t *next=preserve ? scratch : report;
    mapping_changed=false;
    ds5_link_input(next);
    if (mouse_enumerated && (mouse_config&3) && tud_mounted() && !tud_suspended()) {
        if ((mouse_config&3)==2 && !mouse.disabled) {
            next[33]|=128; next[37]|=128; next[10]&=(uint8_t)~2u;
        } else if (mouse.chord) next[10]&=(uint8_t)~2u;
    }
    if (mapping.changed) ds5_remap_buttons(next,mapping.target,mapping.changed);
    if (preserve) {
        int slot=n31_history_archive(&input_history,report,next);
#ifdef N31_INPUT_STATS
        if (slot>=0) input_stats.earlier[slot]=input_stats.current;
#else
        (void)slot;
#endif
        n31_copy_report(report,next);
    }
    seen_revision=revision;
#ifdef N31_INPUT_STATS
    input_stats.current=(struct input_stamp){revision,input_stats.latest_us,input_stats.latest_ms};
#endif
    pending=true;
}
static void submit_input(uint32_t now)
{
    const uint8_t *next=report;
    if (retry_input) next=retry_report;
    else if (input_history.count) next=input_history.earlier[input_history.order[0]];
    /* All three sources already include report ID 1. Give TinyUSB the entire
     * frame so it can copy from the start of each buffer. */
    if (!tud_hid_report(0,next,64)) return;
    if (!retry_input) {
#ifdef N31_INPUT_STATS
        input_stats.flight=input_history.count ? input_stats.earlier[input_history.order[0]] : input_stats.current;
#endif
        if (!input_history.count) pending=false;
        n31_history_consume(&input_history,report);
    }
    retry_input=false;
    flight_valid=true;
    last_sent_ms=now;
#ifdef N31_INPUT_STATS
    /* Timestamp the accepted attempt, including when it retries an older revision. */
    input_stats.submit_ms=tusb_time_millis_api();
    input_stats.submit_us=USEC;
    ++input_stats.submitted;
#endif
}
void tud_mount_cb(void)
{
    /* A USB bus reset cancels the old endpoint transfer and releases its keys. */
    retired_release_sent=false;
    wake_key.down=wake_key.in_flight=wake_key.count_press=false;
    wake_key.idle_rate=0;
    mount_shortcuts();
    if (!detaching) {
        wake_mount_attempt=0;
        if (sleep_at_attach) dock_sleep_mount();
    }
    ds5_usb_resume();
#ifdef N31_INPUT_STATS
    ++input_stats.attachment;
    input_stats.delivered_revision=ds5_link_input_revision();
#endif
    reset_input_history(product!=0);
    pending=true; idle_rate=mouse_idle=0; reset_mouse(false);
    /* Preserve a button already held at SET_CONFIGURATION, even if the
     * controller releases it before the first foreground USB poll. */
    if (!reconnect && ds5_usb_native_current() && ds5_link_has_input() && tud_hid_ready()) {
        refresh_input(true);
        submit_input(tusb_time_millis_api());
    }
}
void ds5_usb_input_arrived(const uint8_t state[64])
{
    if (!input_history.active || reconnect || !ds5_usb_native_current()) return;
    bool send_now=active_poll==3 && tud_hid_ready();
    bool contact_may_end=true;
    /* The link retains the newest full report. If the endpoint is busy,
     * compare host-visible buttons and contact IDs before copying 64 bytes. */
    if (!send_now && !mapping_changed && (!mouse_enumerated || !(state[10]&2))) {
        uint32_t buttons=n31_buttons(state);
        if (mapping.changed) buttons=ds5_remap_value(buttons,mapping.target,mapping.changed);
        uint16_t contacts=n31_contacts(state);
        if (mouse_enumerated && (mouse_config&3)==2 && !mouse.disabled) contacts=0x8080;
        contact_may_end=contacts!=input_history.last_contacts;
        if (buttons==input_history.last_buttons && !contact_may_end &&
            (!pending || !n31_history_changed(&input_history,report)) &&
            (contacts==0x8080 || n31_same_positions(state,report,contacts))) return;
    }
    refresh_input(contact_may_end);
    if (send_now && (pending || retry_input)) submit_input(tusb_time_millis_api());
}
static uint32_t gamepad_reports;
uint32_t ds5_usb_reports(void) { return gamepad_reports; }
void tud_hid_report_complete_cb(uint8_t instance,const uint8_t *data,uint16_t size)
{
    if (sleep_at_attach && instance==SLEEP_INSTANCE && size==2 && data[0]==SLEEP_REPORT_ID) {
        dock_sleep_transfer(true); return;
    }
    if (size==8 && is_keyboard(instance)) {
        if (shortcuts.key_flight) shortcut_complete(true,data);
        else { memset(shortcuts.key_ack,0,8); wake_key_complete(data); }
        return;
    }
    if (keyboard_at_attach && instance==MOUSE_INSTANCE && size==3 && data[0]==1) {
        shortcut_complete(false,data); return;
    }
    if (mouse_enumerated && instance==MOUSE_INSTANCE && size==6 && data[0]==3) {
        mouse_ack_buttons=data[1];
        mouse_retryable=false;
        if (keyboard_at_attach && shortcut_work) service_shortcuts(tusb_time_millis_api());
        return;
    }
    if (instance || size!=64 || data[0]!=1) return;
    ++gamepad_reports;
#ifdef N31_INPUT_STATS
    ++input_stats.completed;
    if (!retired_release_sent && input_stats.flight.revision!=input_stats.delivered_revision) {
        input_stats.delivered_revision=input_stats.flight.revision;
        ++input_stats.distinct;
        uint32_t ms=tusb_time_millis_api(), us=USEC;
        const struct input_stamp *source=&input_stats.flight;
        ++input_stats.latency[latency_bin(ms-source->ms,us-source->us)];
        ++input_stats.to_submit[latency_bin(input_stats.submit_ms-source->ms,input_stats.submit_us-source->us)];
        ++input_stats.after_submit[latency_bin(ms-input_stats.submit_ms,us-input_stats.submit_us)];
    }
#endif
    flight_valid=false;
    /* A fixed-rate host sets the cadence. Stage a waiting button transition
     * as soon as its previous transfer completes; leave analog-only updates
     * to the foreground so newer stick positions can still replace them. */
    bool ready_input=active_poll==3
        ? (pending || seen_revision!=ds5_link_input_revision())
        : (pending && (input_history.count || n31_history_changed(&input_history,report)));
    if (ready_input && input_history.active && !reconnect && ds5_usb_native_current() && tud_hid_ready()) {
        refresh_input(true);
        submit_input(tusb_time_millis_api());
    }
}
void tud_hid_report_failed_cb(uint8_t instance,hid_report_type_t type,const uint8_t *data,uint16_t size)
{
    (void)size;
    if (sleep_at_attach && instance==SLEEP_INSTANCE && type==HID_REPORT_TYPE_INPUT) {
        dock_sleep_transfer(false); return;
    }
    if (instance==MOUSE_INSTANCE && shortcuts.media_flight && type==HID_REPORT_TYPE_INPUT) {
        shortcuts.media_flight=false; return;
    }
    if (mouse_enumerated && instance==MOUSE_INSTANCE && type==HID_REPORT_TYPE_INPUT && data[0]==3) {
        /* TinyUSB supplies the original IN buffer even on a zero-byte completion. */
        if (mouse_retryable && ds5_usb_native_current()) {
            memcpy(mouse_retry,data,sizeof(mouse_retry));
            mouse_work=true;
        }
        mouse_retryable=false;
        return;
    }
    if (is_keyboard(instance) && type==HID_REPORT_TYPE_INPUT) {
        if (shortcuts.key_flight) { shortcuts.key_flight=false; return; }
        wake_key.in_flight=wake_key.count_press=false;
        return;
    }
    if (!instance && type==HID_REPORT_TYPE_INPUT) {
        retired_release_sent=false;
        /* TinyUSB passes its original 64-byte IN buffer even when zero bytes
         * transferred. Keep this exact report ahead of later input on retry. */
        if (flight_valid && input_history.active && ds5_usb_native_current()) {
            n31_copy_report(retry_report,data);
            retry_input=true;
        } else pending=true;
        flight_valid=false;
#ifdef N31_INPUT_STATS
        ++input_stats.failed;
#endif
    }
}
static uint16_t enumerated_product(unsigned peer,uint8_t mode)
{
    if (!peer || mode==2) return (uint16_t)peer;
    return mode==1 ? DS5_EDGE_PID : DS5_STANDARD_PID;
}
void ds5_usb_serial_ready(void)
{
    /* A late radio reply may arrive after the host has read its descriptors. */
    if (!detaching && serial_requested_at_attach && !usb_serial && ds5_link_config()->serial)
        reconnect=true;
}
static void detach_usb(uint32_t now)
{
    ds5_audio_detach();
    reset_input_history(false);
    clear_gestures();
    wake_key_suspend();
    reconnect=false;
    tud_disconnect();
    detach_ms=now;
    detaching=true;
}
void ds5_usb_cancel_control(void)
{
    waiting_hid_write.buffer=NULL;
#ifdef N31_SPEAKER
    ds5_uac_waiting=false;
#endif
    if (!profile_read.pending) return;
    profile_read.pending=false;
    ds5_profile_request(0);
}
bool ds5_usb_read_profile(uint8_t port, const tusb_control_request_t *req)
{
    uint8_t id=(uint8_t)req->wValue;
    if (!ds5_usb_native_current() || !req->wLength || req->bmRequestType!=0xa1 || (req->wValue>>8)!=3)
        return false;
    if (id!=0x81 && !(edge_profiles_at_attach && id>=0x70 && id<=0x7b)) return false;
    profile_read.port=port;
    profile_read.size=0;
    profile_read.request=*req;
    profile_read.start=tusb_time_millis_api();
    profile_read.pending=true;
    ds5_profile_request((uint8_t)req->wValue);
    return true;
}
static void service_profile_read(uint32_t now)
{
    if (!tud_mounted() || !ds5_usb_native_current() || reconnect) {
        ds5_usb_cancel_control();
        return;
    }
    if (tud_suspended()) return;
    if (!profile_read.size)
        profile_read.size=(uint8_t)ds5_profile_result(profile_read.response,now-profile_read.start>=250u);
    if (profile_read.size && tud_control_xfer(profile_read.port,&profile_read.request,
                                              profile_read.response,profile_read.size))
        profile_read.pending=false;
}
static void release_retired_accessories(void)
{
    static const uint8_t up[8];
    if ((keyboard_at_attach || wake_at_attach) && (shortcuts.key_ack[0] || shortcuts.key_ack[2]) &&
        !shortcuts.key_flight && !wake_key.in_flight && !wake_key.down && tud_hid_n_ready(keyboard_instance()))
        shortcuts.key_flight=tud_hid_n_report(keyboard_instance(),0,up,8);
    if (keyboard_at_attach && (shortcuts.media_ack[0] || shortcuts.media_ack[1]) &&
        !shortcuts.media_flight && tud_hid_n_ready(MOUSE_INSTANCE))
        shortcuts.media_flight=tud_hid_n_report(MOUSE_INSTANCE,1,up,2);
    if (mouse_enumerated && mouse_ack_buttons && tud_hid_n_ready(MOUSE_INSTANCE))
        tud_hid_n_report(MOUSE_INSTANCE,3,up,5);
}

enum ds5_write_result ds5_usb_control_write(uint16_t value,const uint8_t *buf,uint16_t n);
bool ds5_usb_hid_status_pending(void) { return waiting_hid_write.buffer!=NULL; }
static void resume_hid_write(void)
{
    const tusb_control_request_t *req=&waiting_hid_write.request;
    uint8_t port=waiting_hid_write.port;
    if (!reconnect && ds5_usb_native_current() && waiting_hid_write.epoch==ds5_link_epoch()) {
        uint16_t value=waiting_hid_write.value;
        if (tud_suspended()) return;
        if (value==0x0202 || value==0x03f6) {
            if (!ds5_link_control_room()) return;
        } else if (!ds5_profile_write_room()) return;
        enum ds5_write_result result=ds5_usb_control_write(value,waiting_hid_write.buffer,waiting_hid_write.length);
        if (result==DS5_WRITE_BUSY) return;
        waiting_hid_write.buffer=NULL;
        if (result==DS5_WRITE_ACCEPTED && tud_control_status(port,req)) return;
    }
    waiting_hid_write.buffer=NULL;
    usbd_edpt_stall(port,0);
    usbd_edpt_stall(port,0x80);
}

/* Interrupt OUT can finish before the next foreground update. Use an
 * already free control slot immediately, keeping the interrupt's own slot. */
bool ds5_usb_wait_for_prior_game_write(void)
{
    if (!waiting_hid_write.buffer ||
        (waiting_hid_write.value!=0x0202 && waiting_hid_write.value!=0x03f6))
        return false;
    resume_hid_write();
    return waiting_hid_write.buffer!=NULL;
}

void gamepad_update(const struct bt_pad *pad)
{
    (void)pad;
    unsigned peer=ds5_link_product();
    uint32_t epoch=ds5_link_epoch(), now=tusb_time_millis_api();
    if (waiting_hid_write.buffer) resume_hid_write();
#ifdef N31_SPEAKER
    if (ds5_uac_waiting) ds5_uac_resume();
#endif
    if (profile_read.pending) service_profile_read(now);
    if (host_wake.suspended) {
        /* Keep the USB identity alive across a sleeping controller's disconnect.
         * A freshly identified peer can wake the host before USB re-enumerates. */
        if (host_wake.allowed && peer && host_wake.epoch!=epoch) host_wake.requested=true;
        if (host_wake.requested && host_wake.allowed && ds5_link_config()->wake && now-host_wake.since>=6u) {
            wake_key.signalled=tud_remote_wakeup();
            wake_key.signal_ms=now;
            host_wake.allowed=false;
        }
        return;
    }
    if (sleep_at_attach && !detaching) {
        service_dock_sleep(now);
        if (dock_sleep.phase!=SLEEP_OFF) {
            service_wake_key(now);
            return;
        }
        reconnect=true;
    }
    if (!detaching && (reconnect || ((peer==0)!=(product==0)) || (peer && usb_epoch!=epoch))) {
        if (!reconnect && wake_key.settling && now-wake_key.resume_ms<2000u) {
            /* Keep the old gamepad released while its wake keyboard finishes. */
            if (product && !retired_release_sent && tud_hid_ready()) {
                retired_release_sent=tud_hid_report(0,neutral_report,sizeof(neutral_report));
#ifdef N31_INPUT_STATS
                if (retired_release_sent) ++input_stats.submitted;
#endif
            }
            if (product) release_retired_accessories();
            service_wake_key(now);
            return;
        }
        wake_mount_attempt=dock_sleep.phase==SLEEP_OFF && ds5_link_config()->wake ? 1 : 0;
        detach_usb(now);
    } else if ((wake_at_attach || keyboard_at_attach) && !detaching) {
        service_wake_key(now);
        if (wake_mount_attempt && wake_mount_attempt<3 && now-detach_ms>=2000u) {
            ++wake_mount_attempt;
            detach_usb(now);
        }
    }
    refresh_input(true);
    if (detaching) {
        if (now-detach_ms>=250u) {
            const struct ds5_config_wire *settings=ds5_link_config();
            if (dock_sleep.phase==SLEEP_WAIT_MOUNT && now-dock_sleep.start_ms>=5000u)
                dock_sleep.phase=SLEEP_OFF;
            sleep_at_attach=dock_sleep.phase!=SLEEP_OFF;
            product=sleep_at_attach ? 0 : enumerated_product(peer,settings->controller);
            edge_profiles_at_attach=product==DS5_EDGE_PID && peer==DS5_EDGE_PID;
            wake_at_attach=settings->wake;
            keyboard_at_attach=product && settings->keyboard;
            serial_requested_at_attach=product && settings->serial;
            usb_serial=serial_requested_at_attach ? ds5_nano_board_serial() : NULL;
            usb_epoch=epoch; active_poll=settings->poll;
            mouse_enumerated=product && (mouse_config&3); reset_mouse(false);
            pending=true; detaching=false; tud_connect();
        }
        return;
    }
    ds5_usb_resume_out();
    bool periodic=(product && active_poll!=3) || (idle_rate && now-last_sent_ms>=4u*idle_rate);
    if ((pending || retry_input || periodic) && (product || !wake_at_attach) && tud_hid_ready()) submit_input(now);
    if (shortcut_work) service_shortcuts(now);
    if (mouse_enumerated) service_mouse(now);
}
/* DS5Dongle fake_ds5.h report20, used only when an Edge appears as a
 * standard USB controller. Keep the real firmware cache for switching back. */
static unsigned usb_peer_feature(uint8_t id,uint8_t data[64])
{
    if (id==0x20 && product==DS5_STANDARD_PID && ds5_link_product()==DS5_EDGE_PID) {
        static const uint8_t standard_firmware[64]={
            0x20,0x4a,0x75,0x6c,0x20,0x20,0x34,0x20,0x32,0x30,0x32,0x35,
            0x31,0x30,0x3a,0x33,0x38,0x3a,0x34,0x30,0x03,0x00,0x0b,0x00,
            0x11,0x08,0x00,0x00,0x2a,0x00,0x10,0x01,0x00,0x28,0x03,0x00,
            0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x30,0x06,0x00,0x00,
            0x01,0x00,0x03,0x00,0x10,0x10,0x03,0x00,0x06,0x00,0x00,0x00,
            0x00,0x00,0x00,0x00,
        };
        memcpy(data,standard_firmware,sizeof(standard_firmware));
        return sizeof(standard_firmware);
    }
    unsigned size=ds5_peer_size(id,product==DS5_EDGE_PID,edge_profiles_at_attach);
    if (size) {
        unsigned n=ds5_peer_cached(id,data);
        return n<size ? n : size;
    }
    return ds5_link_feature(id,data);
}
uint16_t tud_hid_get_report_cb(uint8_t instance,uint8_t id,hid_report_type_t type,
                               uint8_t *buf,uint16_t capacity)
{
    if (detaching) return 0;
    if (sleep_at_attach && instance==SLEEP_INSTANCE) {
        if (!capacity || id!=SLEEP_REPORT_ID || type!=HID_REPORT_TYPE_INPUT) return 0;
        buf[0]=(dock_sleep.phase==SLEEP_HOLD || dock_sleep.phase==SLEEP_RELEASE) ? 2 : 0;
        return 1;
    }
    if (is_keyboard(instance)) {
        if (id || type!=HID_REPORT_TYPE_INPUT) return 0;
        uint8_t state[8]={0};
        if (wake_key.down) wake_key_report(state,true);
        else if (usb_epoch==ds5_link_epoch()) memcpy(state,shortcuts.key_ack,8);
        uint16_t size=capacity<8 ? capacity : 8;
        memcpy(buf,state,size); return size;
    }
    if (instance==MOUSE_INSTANCE && keyboard_at_attach && type==HID_REPORT_TYPE_INPUT && id==1) {
        unsigned n=capacity<2 ? capacity : 2;
        if (usb_epoch==ds5_link_epoch()) memcpy(buf,shortcuts.media_ack,n);
        else memset(buf,0,n);
        return n;
    }
    if (instance==MOUSE_INSTANCE && mouse_enumerated && type==HID_REPORT_TYPE_INPUT && id==3) {
        uint8_t state[5]={usb_epoch==ds5_link_epoch() ? (uint8_t)mouse.last_sent : 0};
        unsigned size=capacity<sizeof(state) ? capacity : sizeof(state);
        memcpy(buf,state,size); return (uint16_t)size;
    }
    if (instance) return 0;
    /* This describes the bridge itself. The waiting gamepad advertises F8
     * before any controller has supplied its own features. */
    if (type==HID_REPORT_TYPE_FEATURE && id==0xf8) {
        uint16_t size=sizeof(build_version)-1;
        if (size>capacity) size=capacity;
        memcpy(buf,build_version,size);
        return size;
    }
    if (id==1 && type==HID_REPORT_TYPE_INPUT) {
        const uint8_t *snapshot=neutral_report;
        if (!product || usb_epoch==ds5_link_epoch()) {
            refresh_input(true);
            snapshot=report;
        }
        uint16_t size=capacity<sizeof(report)-1 ? capacity : sizeof(report)-1;
        memcpy(buf,snapshot+1,size);
        return size;
    }
    uint8_t data[64];
    unsigned n=0;
    if (ds5_usb_native_current() && type==HID_REPORT_TYPE_FEATURE) {
        if (id==0xf7) {
            n=1+sizeof(struct ds5_config_wire);
            memcpy(data+1,ds5_link_config(),n-1);
        } else if (id==0xf9 && capacity) {
            data[1]=(uint8_t)ds5_nano_read_rssi();
            data[2]=ds5_link_audio_flags();
            n=3;
        } else if (id==0xfa) {
            ds5_remap_init(&mapping);
            n=1+sizeof(mapping.target);
            memcpy(data+1,mapping.target,n-1);
        } else if (id==0xfb) { init_slots(); memcpy(data+1,slots,sizeof(slots)); n=1+sizeof(slots); }
        else n=usb_peer_feature(id,data);
    }
    if (!n) return 0;
    /* TinyUSB reserves the first byte of a numbered GET_REPORT for the ID. */
    n--;
    if (n>capacity) n=capacity;
    memcpy(buf,data+1,n);
    return (uint16_t)n;
}
bool ds5_usb_readable(uint8_t instance,uint8_t type,uint8_t id)
{
    if (detaching) return false;
    if (sleep_at_attach && instance==SLEEP_INSTANCE) return type==HID_REPORT_TYPE_INPUT && id==SLEEP_REPORT_ID;
    if (is_keyboard(instance)) return type==HID_REPORT_TYPE_INPUT && !id;
    if (instance) return instance==MOUSE_INSTANCE && type==HID_REPORT_TYPE_INPUT &&
                         ((mouse_enumerated && id==3) || (keyboard_at_attach && id==1));
    if (type==HID_REPORT_TYPE_INPUT) return id==1;
    if (type==HID_REPORT_TYPE_FEATURE && id==0xf8) return true;
    uint8_t data[64];
    return type==HID_REPORT_TYPE_FEATURE && ds5_usb_native_current() &&
           ((id>=0xf7 && id<=0xfb) || ds5_peer_size(id,product==DS5_EDGE_PID,edge_profiles_at_attach) || ds5_link_feature(id,data));
}
bool ds5_usb_native_current(void)
{
    return !detaching && product && usb_epoch==ds5_link_epoch() && ds5_link_product()!=0;
}
bool ds5_usb_has_room(void)
{
    return ds5_usb_native_current() && ds5_link_room()>=2;
}
bool ds5_usb_submit(const uint8_t *buf,uint16_t n)
{
    /* Pico accepts the whole USB packet even on the 47-byte standard descriptor. */
    return ds5_usb_native_current() && n>=2 && n<=64 && buf[0]==2 &&
           ds5_link_queue(usb_epoch,buf+1,n-1);
}
bool ds5_usb_can_write(uint16_t value)
{
    if (!ds5_usb_native_current()) return false;
    if ((value>>8)==3) {
        uint8_t id=(uint8_t)value;
        if (edge_profiles_at_attach && ds5_profile_writable(id)) return true;
        if (ds5_peer_size(id,false,false)) return true;
    }
    return value==0x0202 || value==0x03fb || value==0x03fa || value==0x03f6;
}
bool ds5_usb_finish_write(uint8_t port,const tusb_control_request_t *req,const uint8_t *buffer,uint16_t length)
{
    uint16_t value=req->bmRequestType==0x41 ? 0x0300|req->wValue : req->wValue;
    enum ds5_write_result result=ds5_usb_control_write(value,buffer,length);
    if (result!=DS5_WRITE_BUSY) return result==DS5_WRITE_ACCEPTED;
    /* Both EP0 drivers retain the data buffer until status or a new SETUP. */
    waiting_hid_write.request=*req;
    waiting_hid_write.buffer=buffer;
    waiting_hid_write.length=length;
    waiting_hid_write.value=value;
    waiting_hid_write.port=port;
    waiting_hid_write.epoch=usb_epoch;
    return true;
}
enum ds5_write_result ds5_usb_control_write(uint16_t value,const uint8_t *buf,uint16_t n)
{
    if (!ds5_usb_native_current()) return DS5_WRITE_REJECTED;
    uint8_t id=(uint8_t)value;
    if (value==0x0202) {
        if (n && !ds5_link_control_room()) return DS5_WRITE_BUSY;
        return ds5_link_queue(usb_epoch,buf,n>DS5_OUT_SIZE ? DS5_OUT_SIZE : n)
            ? DS5_WRITE_ACCEPTED : DS5_WRITE_REJECTED;
    }
    if (edge_profiles_at_attach && (value>>8)==3 && ds5_profile_writable(id)) {
        if (n>=4 && !ds5_profile_write_room()) return DS5_WRITE_BUSY;
        return (n<4 || ds5_profile_write(id,buf,n)) ? DS5_WRITE_ACCEPTED : DS5_WRITE_REJECTED;
    }
    /* Accept DualSense vendor feature writes (e.g. libScePad SET_REPORT 0x08)
     * without forwarding them over Bluetooth. */
    if ((value>>8)==3 && ds5_peer_size(id,false,false)) return DS5_WRITE_ACCEPTED;
    if (!n) return DS5_WRITE_REJECTED;
    if (value==0x03fa) {
        ds5_remap_write(&mapping,buf,n);
        reset_input_history(input_history.active);
        mapping_changed=true;
        return DS5_WRITE_ACCEPTED;
    }
    if (value==0x03fb) {
        write_slots(buf,n); ds5_shortcuts_configured=slot_mask!=0; shortcut_work=true;
        return DS5_WRITE_ACCEPTED;
    }
    if (value!=0x03f6) return DS5_WRITE_REJECTED;
    if (buf[0]==5) {
        if (n>=2 && buf[1]) {
            clear_gestures(); shortcuts.learning=true; shortcuts.learn_start=tusb_time_millis_api();
        }
        return DS5_WRITE_ACCEPTED;
    }
    if (buf[0]==1) return ds5_link_try_config_update(buf+1,n-1);
    return buf[0]==3 ? DS5_WRITE_ACCEPTED : DS5_WRITE_REJECTED;
}
/* Re-enumeration must wait for the host to acknowledge the status stage. */
void ds5_usb_reconnect(void) { reconnect=true; }
extern uint16_t n31_control_received(void);
bool tud_vendor_control_xfer_cb(uint8_t port,uint8_t stage,const tusb_control_request_t *req)
{
    static uint8_t packet[64];
    if (req->bRequest==MS_OS_10_CODE && product && !detaching && req->wLength) {
        if (req->bmRequestType==0xc0 && req->wIndex==4 && !req->wValue)
            return stage!=CONTROL_STAGE_SETUP ||
                   tud_control_xfer(port,req,(void *)ms_compat_id,sizeof(ms_compat_id));
        if (req->bmRequestType==0xc1 && req->wIndex==5 && req->wValue==N31_USB_INTERFACES)
            return stage!=CONTROL_STAGE_SETUP ||
                   tud_control_xfer(port,req,(void *)&ms_properties,sizeof(ms_properties));
        return false;
    }
    if (req->bmRequestType==0xc0 && req->bRequest==MS_OS_VENDOR_CODE &&
        req->wIndex==7 && !req->wValue && req->wLength && product && wake_at_attach && !detaching) {
        return stage!=CONTROL_STAGE_SETUP ||
               tud_control_xfer(port,req,(void *)&ms_os_set,sizeof(ms_os_set));
    }
    if (!tud_mounted() || !ds5_usb_native_current() || req->wIndex!=N31_USB_INTERFACES ||
        !req->wLength) return false;
#ifdef N31_AFH_CONTROL
    if (req->bRequest==0x54 && req->bmRequestType==0xc1 && !req->wValue) {
        if (stage!=CONTROL_STAGE_SETUP) return true;
        static struct ds5_afh_status snapshot;
        _Static_assert(sizeof(snapshot)==12,"AFH1 wire layout");
        snapshot=*ds5_nano_afh_status();
        return tud_control_xfer(port,req,&snapshot,sizeof(snapshot));
    }
    if (req->bRequest==0x54 && req->bmRequestType==0x41 && req->wValue<=4 && req->wLength==4) {
        static uint32_t generation;
        if (stage==CONTROL_STAGE_SETUP) return tud_control_xfer(port,req,&generation,sizeof(generation));
        if (stage==CONTROL_STAGE_DATA) return n31_control_received()==sizeof(generation) &&
                                               ds5_nano_afh_request(req->wValue,generation);
        return true;
    }
#endif
#ifdef N31_INPUT_STATS
    if (req->bmRequestType==0xc1 && req->bRequest==0x53 && req->wValue==2) {
        if (stage!=CONTROL_STAGE_SETUP) return true;
        static struct ds5_trace trace;
        _Static_assert(sizeof(trace)==16+16*DS5_TRACE_ENTRIES,"TRC1 wire layout");
        trace=*ds5_nano_hci_trace();
        return tud_control_xfer(port,req,&trace,sizeof(trace));
    }
    /* wValue 0x100|role selects the role for the next reconnect; 0 only reads it. */
    if (req->bmRequestType==0xc1 && req->bRequest==0x55 && !(req->wValue&~0x101u) &&
        (!req->wValue || req->wValue&0x100u)) {
        if (stage!=CONTROL_STAGE_SETUP) return true;
        static uint8_t role;
        if (req->wValue) ds5_nano_set_accept_role((uint8_t)(req->wValue&1u));
        role=ds5_nano_accept_role();
        return tud_control_xfer(port,req,&role,1);
    }
    if (req->bmRequestType==0xc1 && req->bRequest==0x53 && req->wValue==1) {
        if (stage!=CONTROL_STAGE_SETUP) return true;
        /* Later EP0 packets must describe the same instant as the first. */
        static struct {
            uint32_t fields[12], latency[11];
            struct ds5_mode_snapshot mode;
            struct ds5_output_snapshot output;
            uint32_t stage_magic, to_submit[11], after_submit[11];
            uint32_t cadence_magic, parse_gaps[11], sensor_gaps[11];
            uint32_t rx_magic, rx_to_parse[11], before_rx[11];
        } snapshot;
        _Static_assert(sizeof(snapshot)==508,"diagnostic snapshot wire size");
        uint32_t now=tusb_time_millis_api();
        const uint32_t fields[]={0x32504e49u,usb_epoch,input_stats.attachment,
            ds5_nano_uart_baud(),now,bt.acl,bt.dropped,bt.reports,
            input_stats.submitted,input_stats.completed,input_stats.distinct,input_stats.failed};
        _Static_assert(sizeof(fields)==sizeof(snapshot.fields),"counter layout mismatch");
        memcpy(snapshot.fields,fields,sizeof(fields));
        memcpy(snapshot.latency,input_stats.latency,sizeof(snapshot.latency));
        ds5_nano_mode_snapshot(now,&snapshot.mode);
        ds5_nano_output_snapshot(now,&snapshot.output);
        snapshot.stage_magic=0x31544753u; /* SGT1 */
        memcpy(snapshot.to_submit,input_stats.to_submit,sizeof(snapshot.to_submit));
        memcpy(snapshot.after_submit,input_stats.after_submit,sizeof(snapshot.after_submit));
        snapshot.cadence_magic=0x31444143u; /* CAD1 */
        memcpy(snapshot.parse_gaps,input_stats.parse_gaps,sizeof(snapshot.parse_gaps));
        memcpy(snapshot.sensor_gaps,input_stats.sensor_gaps,sizeof(snapshot.sensor_gaps));
        snapshot.rx_magic=0x31585248u; /* HRX1 */
        memcpy(snapshot.rx_to_parse,input_stats.rx_to_parse,sizeof(snapshot.rx_to_parse));
        memcpy(snapshot.before_rx,input_stats.before_rx,sizeof(snapshot.before_rx));
        return tud_control_xfer(port,req,&snapshot,sizeof(snapshot));
    }
#endif
    if (req->wLength>63) return false;
    if (req->bmRequestType==0xc1 && req->bRequest==1 && req->wValue>=0xf7 && req->wValue<=0xfb) {
        if (stage!=CONTROL_STAGE_SETUP) return true;
        uint16_t size=tud_hid_get_report_cb(0,(uint8_t)req->wValue,HID_REPORT_TYPE_FEATURE,
                                            packet,req->wLength);
        return tud_control_xfer(port,req,packet,size);
    }
    if (req->bmRequestType!=0x41 || req->bRequest!=2 || (req->wValue!=0xf6 && req->wValue!=0xfa && req->wValue!=0xfb))
        return false;
    if (stage==CONTROL_STAGE_SETUP) {
        return tud_control_xfer(port,req,packet,req->wLength);
    }
    if (stage==CONTROL_STAGE_DATA)
        return n31_control_received()==req->wLength &&
               ds5_usb_finish_write(port,req,packet,req->wLength);
    if (stage==CONTROL_STAGE_ACK && req->wValue==0xf6 && packet[0]==3) ds5_usb_reconnect();
    return true;
}
void tud_hid_set_report_cb(uint8_t instance,uint8_t id,hid_report_type_t type,
                           const uint8_t *buf,uint16_t n)
{
    if (!instance && !id && type==HID_REPORT_TYPE_OUTPUT) (void)ds5_usb_submit(buf,n);
}
