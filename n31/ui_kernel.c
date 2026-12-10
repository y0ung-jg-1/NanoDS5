/* The settings screen's backend on the iPod (ui.h): the bridge, the LCD,
 * the touch panel, and the hand-over of saved settings (gui_store.h). */
#include <string.h>
#include "ui.h"
#include "ui_kernel.h"
#include "gui_store.h"
#include "power.h"
#include "ds5_link.h"
#include "asset.h"
#include "lcd.h"
#include "timer.h"
#include "touch.h"
#include "../bluetooth/panel.h"

uint32_t tusb_time_millis_api(void);

#ifdef DS5_TEST_RGB
static uint32_t style_rgb = DS5_TEST_RGB;
#else
static uint32_t style_rgb = 0xb60000u;
#endif
static unsigned style_preset;
static uint8_t cfg_signal_db;
static uint8_t cfg_screen_timeout = 3;   /* default: 2 minutes */
static uint8_t cfg_charge_limit;
static uint32_t serial;
static uint8_t pad[6];      /* the remembered pad, gui_store.h */
static uint32_t rssi_ms;
static int rssi_db = -128;

void ui_kernel_boot(void)
{
    uint32_t size = 0;
    const struct gui_store *saved = asset_find(GUI_STORE_ASSET, &size);
    if (saved && size == sizeof(*saved) && gui_store_valid(saved)) {
        ds5_usb_apply_boot_settings(saved->boot, sizeof(saved->boot));
        style_rgb = (uint32_t)saved->rgb[0] << 16 | (uint32_t)saved->rgb[1] << 8 | saved->rgb[2];
        style_preset = saved->preset;
        if (saved->version == GUI_STORE_VERSION) {
            cfg_signal_db = saved->signal_db;
            cfg_screen_timeout = saved->screen_timeout;
            cfg_charge_limit = saved->charge_limit;
        }
        serial = saved->serial;
        static const uint8_t none[6];
        if (memcmp(saved->pad, none, sizeof(none))) {
            memcpy(pad, saved->pad, sizeof(pad));
            ds5_nano_set_peer(pad);
        }
    }
#ifdef N31_PANEL_PEER
    ds5_link_panel_style(style_rgb, style_preset);
#endif
    power_set_charge_limit(cfg_charge_limit != 0);
    touch_fast = 1;
    touch_start();
}

uint32_t uib_ms(void) { return tusb_time_millis_api(); }
uint32_t uib_us(void) { return USEC; }

void uib_load(struct ui_settings *s)
{
    s->config = *ds5_link_config();
    ds5_usb_remap_read(s->remap);
    s->rgb = style_rgb;
    s->preset = (uint8_t)style_preset;
    s->signal_db = cfg_signal_db;
    s->screen_timeout = cfg_screen_timeout;
    s->charge_limit = cfg_charge_limit;
}

int uib_apply_config(const struct ds5_config_wire *c)
{
    switch (ds5_link_try_config_update((const uint8_t *)c, sizeof(*c))) {
    case DS5_WRITE_ACCEPTED: return 1;
    case DS5_WRITE_BUSY: return 0;
    default: return -1;
    }
}

void uib_reenumerate(void) { ds5_usb_reconnect(); }

void uib_style(uint32_t rgb, unsigned preset, bool show_rgb, bool show_preset)
{
    style_rgb = rgb;
    style_preset = preset;
#ifdef N31_PANEL_PEER
    ds5_link_panel_style(rgb, preset);
#endif
    if (!ds5_link_product() || (!show_rgb && !show_preset)) return;
    /* A USB SetStateData body, queued like a game's write. */
    _Alignas(4) uint8_t state[47] = {0};
    if (show_rgb) {
        state[1] = 0x04;
        state[44] = (uint8_t)(rgb >> 16);
        state[45] = (uint8_t)(rgb >> 8);
        state[46] = (uint8_t)rgb;
    }
    if (show_preset) ds5_panel_triggers(state, preset, 0x0c);
    (void)ds5_link_queue(ds5_link_epoch(), state, sizeof(state));
}

void uib_remap(const uint8_t map[28]) { ds5_usb_apply_panel_map(map); }

bool uib_adopt_pad(void)
{
    uint8_t a[6];
    if (!ds5_link_product() || !ds5_nano_peer(a) || !memcmp(a, pad, sizeof(pad))) return false;
    memcpy(pad, a, sizeof(pad));
    ds5_nano_set_peer(pad);
    return true;
}

void uib_save(const struct ui_settings *s, bool unapplied_config)
{
    struct gui_store g;
    memset(&g, 0, sizeof(g));
    g.serial = ++serial;
    ds5_usb_boot_snapshot(g.boot);
    if (unapplied_config) memcpy(g.boot, &s->config, sizeof(s->config));
    g.rgb[0] = (uint8_t)(s->rgb >> 16);
    g.rgb[1] = (uint8_t)(s->rgb >> 8);
    g.rgb[2] = (uint8_t)s->rgb;
    g.preset = s->preset;
    g.signal_db = cfg_signal_db = s->signal_db;
    g.screen_timeout = cfg_screen_timeout = s->screen_timeout;
    g.charge_limit = cfg_charge_limit = s->charge_limit;
    memcpy(g.pad, pad, sizeof(g.pad));
    gui_store_seal(&g);
    /* Cached RAM: reset_stockos() cleans the D-cache before the watchdog. */
    for (unsigned i = 0; i < GUI_STORE_SLOTS; ++i)
        memcpy((void *)gui_store_slot[i], &g, sizeof(g));
}

void uib_pair(void) { bridge_pair(); }
void uib_disconnect(void) { (void)ds5_nano_request_disconnect(); }
void uib_exit(void) { bridge_exit(); }

bool uib_input(uint8_t report[64], uint32_t *revision, bool *enhanced, bool *edge)
{
    *revision = ds5_link_input_revision();
    unsigned product = ds5_link_product();
    if (!product) return false;
    ds5_link_input(report);
    *enhanced = ds5_link_enhanced();
    *edge = product == DS5_EDGE_PID;
    return true;
}

int uib_rssi(void)
{
    /* Each call starts the next Read RSSI; ask at most once a second. */
    uint32_t now = tusb_time_millis_api();
    if (now - rssi_ms >= 1000u) {
        rssi_ms = now;
        int8_t v = ds5_nano_read_rssi();
        rssi_db = ds5_nano_rssi_valid() ? (int)v : -128;
    }
    return rssi_db;
}

uint32_t uib_usb_reports(void) { return ds5_usb_reports(); }

uint32_t *uib_back(void) { return lcd_back(); }
bool uib_ready(void) { return lcd_ready(); }
void uib_present(void) { lcd_present(); }

bool uib_touch(int *x, int *y)
{
    touch_poll();
    *x = touch.x;
    *y = touch.y;
    /* as touch.c: any contact state below TOUCH_UP is a finger on the glass */
    return touch.state && touch.state < TOUCH_UP;
}

void uib_set_backlight(bool on) { power_set_backlight(on); }
void uib_set_charge_limit(bool enable)
{
    cfg_charge_limit = enable ? 1u : 0u;
    power_set_charge_limit(enable);
}
void uib_battery(struct ui_battery *b)
{
    struct ipod_battery p;
    power_battery(&p);
    b->valid = p.valid;
    b->mv = p.mv;
    b->pct = p.pct;
    b->reg05 = p.reg05;
    b->reg29 = p.reg29;
    b->limited = p.limited;
}
