#ifndef N31_STANDALONE_DS5_LINK_H
#define N31_STANDALONE_DS5_LINK_H
#include <stdbool.h>
#include <stdint.h>
#include "../bluetooth/config_wire.h"

extern bool ds5_shortcuts_configured;
void ds5_usb_apply_panel_map(const uint8_t *targets);
void ds5_usb_remap_read(uint8_t targets[28]);
void ds5_usb_boot_snapshot(uint8_t out[122]);
void ds5_usb_reconnect(void);
uint32_t ds5_usb_reports(void);   /* gamepad input reports the host has taken */
bool ds5_link_enhanced(void);
void ds5_usb_apply_boot_settings(const void *data,uint32_t size);
bool ds5_nano_request_disconnect(void);
void ds5_usb_shortcut_input(const uint8_t *state);
void ds5_usb_suspend(bool host_allows_wake);
void ds5_usb_resume(void);
void ds5_usb_wake_input(const uint8_t state[64]);
void ds5_nano_host_suspend(bool suspended);
void ds5_usb_touch_input(const uint8_t state[64]);
void ds5_usb_input_arrived(const uint8_t state[64]);
void ds5_usb_mouse_config(const struct ds5_config_wire *settings);
const struct ds5_config_wire *ds5_link_config(void);
bool ds5_link_config_restore(const struct ds5_config_wire *saved);
enum ds5_write_result { DS5_WRITE_REJECTED, DS5_WRITE_ACCEPTED, DS5_WRITE_BUSY };
enum ds5_write_result ds5_link_try_config_update(const uint8_t *data,unsigned size);
bool ds5_link_config_update(const uint8_t *data,unsigned size);

bool ds5_nano_wake_listening(void);
bool ds5_nano_idle_sleeping(void);
void ds5_nano_dock_reset(bool reset_sleep);
void ds5_usb_request_dock_sleep(void);
void ds5_nano_pair_button(void);
/* The configured pad (HCI byte order): the one listened for after boot,
 * paged after a link loss and given the panel's colour. */
void ds5_nano_set_peer(const uint8_t addr[6]);
bool ds5_nano_peer(uint8_t addr[6]);   /* the connected pad's address */
int8_t ds5_nano_read_rssi(void);
bool ds5_nano_rssi_valid(void);
/* 0x00: become central when the pad reconnects; 0x01: remain peripheral. */
uint8_t ds5_nano_accept_role(void);
void ds5_nano_set_accept_role(uint8_t role);
#if defined(N31_INPUT_STATS) || defined(N31_AFH_ASSESSMENT)
#define N31_AFH_CONTROL
/* Diagnostic control of the local controller's AFH channel assessment. */
struct ds5_afh_status {
    uint32_t magic, generation;
    uint8_t request, phase, observed, error;
};
const struct ds5_afh_status *ds5_nano_afh_status(void);
bool ds5_nano_afh_request(unsigned request, uint32_t generation);
#endif
#ifdef N31_INPUT_STATS
struct ds5_rx_stamp { uint32_t ms, us; };
struct ds5_rx_stamp ds5_nano_input_start(void);
struct ds5_output_snapshot {
    uint32_t magic, host_queued, internal_queued, handed_off;
    uint32_t acl_issued, completion_events, credits_returned;
    uint32_t residence_ms[5], queue_latency[11];
    uint16_t queued, acl_queued, in_flight, credit_limit;
    uint32_t uart_acl_remaining;
};
extern struct ds5_output_snapshot ds5_output_counters;
unsigned ds5_link_queue_depth(void);
void ds5_output_pressure_changed(void);
void ds5_nano_output_snapshot(uint32_t now,struct ds5_output_snapshot *out);
enum { DS5_MODE_UNKNOWN = 4 };
struct ds5_mode_snapshot {
    uint32_t magic;
    uint8_t mode, reserved;
    uint16_t interval;
    uint32_t events, rejected, time_ms[DS5_MODE_UNKNOWN + 1];
};
void ds5_nano_mode_snapshot(uint32_t now, struct ds5_mode_snapshot *out);
/* The latest HCI commands, events and L2CAP signalling. The ring survives
 * ACL resets, so a later link can read how the previous one ended. */
enum { DS5_TRACE_ENTRIES = 128 };
struct ds5_trace_entry {
    uint32_t ms;
    uint8_t kind, code;
    uint16_t value;
    uint8_t data[8];
};
struct ds5_trace {
    uint32_t magic, count, now_ms;
    uint8_t accept_role, reserved[3];
    struct ds5_trace_entry entry[DS5_TRACE_ENTRIES];
};
const struct ds5_trace *ds5_nano_hci_trace(void);
uint32_t ds5_nano_uart_baud(void);
void ds5_usb_stamp_input(const uint8_t state[64],uint32_t epoch);
unsigned ds5_latency_bin(uint32_t start_ms,uint32_t start_us);
#endif
const char *ds5_nano_board_serial(void);
void ds5_usb_serial_ready(void);
uint8_t ds5_link_audio_flags(void);
void ds5_audio_detach(void);
void ds5_link_playback(bool active);
void ds5_link_pcm(const uint8_t *pcm,unsigned size);
void ds5_link_mtu(unsigned mtu);
void ds5_link_reset(void);
#ifdef N31_PANEL_PEER
bool ds5_nano_is_panel_peer(void);
void ds5_link_panel_style(uint32_t rgb,unsigned preset);
#endif
void ds5_link_hid_opened(uint32_t rgb);
uint32_t ds5_link_epoch(void);
enum { DS5_STANDARD_PID=0x0ce6, DS5_EDGE_PID=0x0df2 };
unsigned ds5_link_product(void); /* physical Bluetooth peer */
bool ds5_link_receive(bool control,const uint8_t *data,unsigned size);
bool ds5_link_has_input(void);
uint32_t ds5_link_input_revision(void);
void ds5_link_input(uint8_t report[64]);
unsigned ds5_link_feature(unsigned id,uint8_t report[64]);
unsigned ds5_link_room(void);
void ds5_link_interrupt_armed(bool armed);
bool ds5_link_control_room(void);
unsigned ds5_peer_size(uint8_t id, bool edge, bool native_edge);
unsigned ds5_peer_cached(uint8_t id, uint8_t data[64]);
bool ds5_profile_writable(unsigned id);
bool ds5_profile_readable(unsigned id);
void ds5_profile_request(uint8_t id);
unsigned ds5_profile_result(uint8_t data[64], bool timeout);
bool ds5_profile_write_room(void);
bool ds5_profile_write(uint8_t id,const uint8_t *body,unsigned length);
bool ds5_link_queue(uint32_t epoch,const uint8_t *data,unsigned size);
typedef void (*ds5_send_fn)(bool control,const uint8_t *data,unsigned size);
#if defined(DS5_TEST_RGB) || defined(N31_PANEL_PEER)
bool ds5_link_lightbar_tick(uint32_t now_ms,ds5_send_fn send);
#endif
void ds5_link_service(uint32_t now_ms,ds5_send_fn send);
#endif
