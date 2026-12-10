#ifndef N31_UI_H
#define N31_UI_H
/* Touch settings screen of the standalone bridge. ui.c draws and handles
 * touches only; the uib_* backend (ui_kernel.c on the iPod, test_ui.c on
 * the Mac) owns the bridge, the display and the touch panel. */
#include <stdbool.h>
#include <stdint.h>
#include "../bluetooth/config_wire.h"

enum ui_link {
    UI_LINK_ERROR,       /* USB could not start: error says why (ASCII) */
    UI_LINK_NO_HOST,     /* waiting for the computer */
    UI_LINK_SEARCHING,   /* paging or inquiring for a pad */
    UI_LINK_WAKE,        /* listening: a bonded pad reconnects with PS */
    UI_LINK_IDLE,        /* idle: Vol +/- or the pair button searches */
    UI_LINK_READING,     /* HID open, reading calibration and firmware */
    UI_LINK_CONNECTED,
};

/* What the screen edits. The backend persists it as a gui_store. */
struct ui_settings {
    struct ds5_config_wire config;
    uint8_t remap[28];
    uint32_t rgb;
    uint8_t preset;
    uint8_t signal_db;      /* 0: bars (default), 1: dB text */
    uint8_t screen_timeout; /* 0: off, 1: 30s, 2: 1m, 3: 2m, 4: 5m, 5: 10m */
    uint8_t charge_limit;   /* 0: off (default), 1: stop charging at ~80% */
};

/* iPod battery & PMU charger diagnostic snapshot (for the System page). */
struct ui_battery {
    bool valid;
    uint16_t mv;
    uint8_t pct;
    uint8_t reg05;
    uint8_t reg29;
    bool limited;
};

/* Draws the first frame at once (call before USB starts). */
void ui_start(void);
/* One bounded step per bridge loop pass. */
void ui_service(enum ui_link link, const char *error);
/* A change waits up to a second before it is saved; save it now. */
void ui_flush(void);
/* Screen standby state and hardware-button wake/toggle hooks. */
bool ui_screen_on(void);
void ui_wake(void);
void ui_toggle_screen(void);
void ui_note_activity(void);

/* backend */
uint32_t uib_ms(void);
uint32_t uib_us(void);
void uib_load(struct ui_settings *s);
/* 1 accepted, 0 busy (retried), -1 rejected (the screen reloads) */
int uib_apply_config(const struct ds5_config_wire *c);
void uib_reenumerate(void);
/* Colour and trigger preset for the configured pad; show_* also sends them
 * to a connected pad now. */
void uib_style(uint32_t rgb, unsigned preset, bool show_rgb, bool show_preset);
void uib_remap(const uint8_t map[28]);
/* Config and remap come from the bridge, which also holds what a USB host
 * wrote; unapplied_config saves s->config instead (an edit the bridge
 * could not queue yet at exit). */
void uib_save(const struct ui_settings *s, bool unapplied_config);
/* Remember the connected pad for the next launch; true when that is a
 * change (the caller saves). */
bool uib_adopt_pad(void);
void uib_pair(void);
void uib_disconnect(void);
void uib_exit(void) __attribute__((noreturn));
/* Latest USB input report 1; false when no pad is connected. */
bool uib_input(uint8_t report[64], uint32_t *revision, bool *enhanced, bool *edge);
int uib_rssi(void);       /* dB relative to the golden receive range, or -128 */
uint32_t uib_usb_reports(void);   /* gamepad reports the host has taken so far */
/* display: logical 432 x 240 in the panel layout of lcd.h */
uint32_t *uib_back(void);
bool uib_ready(void);
void uib_present(void);
/* touch: true while a finger is down, logical coordinates */
bool uib_touch(int *x, int *y);
/* backlight & iPod battery power management */
void uib_set_backlight(bool on);
void uib_set_charge_limit(bool enable);
void uib_battery(struct ui_battery *b);

#endif
