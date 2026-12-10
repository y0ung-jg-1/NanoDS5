/* Host test of the settings screen: renders every page into two simulated
 * LCD buffers, taps controls and checks what reaches the bridge.
 * Writes OUT/<name>.ppm for each page (test_ui.sh turns them into PNGs). */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ui.h"
void ui_test_redraw(uint32_t *out);

enum { W = 432, H = 240 };
static uint32_t fb[2][W * H];
static unsigned back, presents;
static uint32_t now_us;
static struct ds5_config_wire config = {
    .version = 5, .gain_le = {0, 0, 128, 63}, .speaker_volume = 100, .headset_volume = 100,
    .speaker_gain = 2, .inactive_minutes = 30, .poll = 3, .buffer = 48, .controller = 2,
    .gpio = 255, .speed = 10, .scroll = 10, .accel = 3,
};
static uint8_t remap[28];
static uint32_t rgb = 0xb60000, styles, shown_rgb, saves, reenums, pairs, disconnects;
static unsigned preset, shown_preset;
static uint8_t signal_db, screen_timeout = 3, charge_limit;
static bool backlight_on = true, charge_limit_hw;
static unsigned backlight_changes;
static struct ui_battery ipod_batt = {
    .valid = true, .mv = 4062, .pct = 88, .reg05 = 0x48, .reg29 = 0x06, .limited = false,
};
static int busy_once, reject_once;
static bool saved_unapplied;
static struct ui_settings saved;
static uint8_t report[64] = {1, 128, 128, 128, 128};
static bool connected;
static int touch_x, touch_y;
static bool touch_down;
static const char *out_dir;

uint32_t uib_ms(void) { return now_us / 1000; }
uint32_t uib_us(void) { return now_us += 7; }
void uib_load(struct ui_settings *s)
{
    s->config = config;
    memcpy(s->remap, remap, sizeof(remap));
    s->rgb = rgb;
    s->preset = (uint8_t)preset;
    s->signal_db = signal_db;
    s->screen_timeout = screen_timeout;
    s->charge_limit = charge_limit;
}
int uib_apply_config(const struct ds5_config_wire *c)
{
    if (busy_once) { --busy_once; return 0; }
    if (reject_once) { --reject_once; return -1; }
    config = *c;
    return 1;
}
void uib_reenumerate(void) { ++reenums; }
void uib_style(uint32_t c, unsigned p, bool show_rgb, bool show_preset)
{
    rgb = c;
    preset = p;
    ++styles;
    if (show_rgb) shown_rgb = c;
    if (show_preset) shown_preset = p;
}
void uib_remap(const uint8_t map[28]) { memcpy(remap, map, sizeof(remap)); }
void uib_save(const struct ui_settings *s, bool unapplied)
{
    saved = *s;
    saved_unapplied = unapplied;
    ++saves;
}
void uib_pair(void) { ++pairs; }
void uib_disconnect(void) { ++disconnects; }
void uib_exit(void) { printf("exit requested\n"); exit(0); }
bool uib_input(uint8_t r[64], uint32_t *revision, bool *enhanced, bool *edge)
{
    memcpy(r, report, 64);
    *revision = now_us / 1300;   /* ~770 Hz */
    *enhanced = connected;
    *edge = false;
    return connected;
}
int uib_rssi(void) { return -4; }
static unsigned adopted;
bool uib_adopt_pad(void) { return connected && !adopted++; }
static unsigned usb_period_us = 1000;
uint32_t uib_usb_reports(void) { return connected ? now_us / usb_period_us : 0; }
uint32_t *uib_back(void) { return fb[back]; }
bool uib_ready(void) { return true; }
void uib_present(void) { ++presents; back ^= 1; }
bool uib_touch(int *x, int *y) { *x = touch_x; *y = touch_y; return touch_down; }
void uib_set_backlight(bool on)
{
    if (backlight_on != on) { backlight_on = on; ++backlight_changes; }
}
void uib_set_charge_limit(bool enable)
{
    charge_limit_hw = enable;
    ipod_batt.limited = enable;
    ipod_batt.reg29 = enable ? 0x02 : 0x06;
    ipod_batt.reg05 = enable ? 0x40 : 0x48;
}
void uib_battery(struct ui_battery *b) { *b = ipod_batt; }

static void run_ms(unsigned ms, enum ui_link link)
{
    uint32_t end = now_us + ms * 1000;
    while ((int32_t)(now_us - end) < 0) { ui_service(link, "Check USB"); now_us += 50; }
}
/* settle: until both buffers show the same complete frame */
static void settle(enum ui_link link) { run_ms(400, link); }
static void tap(int x, int y, enum ui_link link)
{
    touch_x = x; touch_y = y; touch_down = true;
    run_ms(40, link);
    touch_down = false;
    run_ms(60, link);
}
static void drag(int x0, int y0, int x1, int y1, enum ui_link link)
{
    touch_x = x0; touch_y = y0; touch_down = true;
    run_ms(30, link);
    for (int i = 1; i <= 10; ++i) {
        touch_x = x0 + (x1 - x0) * i / 10;
        touch_y = y0 + (y1 - y0) * i / 10;
        run_ms(20, link);
    }
    touch_down = false;
    run_ms(60, link);
}
static void snap(const char *name)
{
    /* the frame on glass is the buffer presented last */
    const uint32_t *f = fb[back ^ 1];
    static uint32_t fresh[W * H];
    assert(!memcmp(fb[0], fb[1], sizeof(fb[0])));
    ui_test_redraw(fresh);
    for (int i = 0; i < W * H; ++i)
        if (f[i] != fresh[i]) {
            fprintf(stderr, "%s: stale pixel at %d,%d\n", name, i / H, H - 1 - i % H);
            abort();
        }
    char path[512];
    snprintf(path, sizeof(path), "%s/%s.ppm", out_dir, name);
    FILE *o = fopen(path, "wb");
    assert(o);
    fprintf(o, "P6 %d %d 255\n", W, H);
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x) {
            uint32_t p = f[x * H + H - 1 - y];
            fputc(p >> 16 & 255, o); fputc(p >> 8 & 255, o); fputc(p & 255, o);
        }
    fclose(o);
}
static int tab_y(int i) { return i * 40 + 20; }

int main(int argc, char **argv)
{
    out_dir = argc > 1 ? argv[1] : ".";
    for (unsigned i = 0; i < 28; ++i) remap[i] = (uint8_t)i;
    ui_start();
    assert(presents == 1);
    settle(UI_LINK_NO_HOST);
    snap("0-waiting");

    connected = true;
    report[1] = 200; report[2] = 60; report[3] = 128; report[4] = 255;
    report[5] = 90; report[6] = 255; report[9] = 0x40; report[53] = 0x17;   /* L3 pressed, charging 75 % */
    settle(UI_LINK_CONNECTED);
    run_ms(1100, UI_LINK_CONNECTED);
    settle(UI_LINK_CONNECTED);
    /* L3 (input[9] bit 6) highlights the left stick dot with C_TEXT (0xffe6ebf0). */
    {
        const uint32_t *f = fb[back ^ 1];
        int lx = 84 + 59 + ((int)report[1] - 128) * 34 / 128;
        int ly = 60 + 58 + ((int)report[2] - 128) * 34 / 128;
        assert(f[lx * H + (H - 1 - ly)] == 0xffe6ebf0u);
    }
    report[9] = 0;
    settle(UI_LINK_CONNECTED);
    snap("1-status");

    /* The pad drops, the screen goes dark, the pad returns, the screen
     * wakes: the stick dots and stats must not keep the dark-time state. */
    connected = false;
    settle(UI_LINK_IDLE);
    run_ms(2100, UI_LINK_IDLE);
    settle(UI_LINK_IDLE);
    snap("1a-pad-lost");
    ui_toggle_screen();
    connected = true;
    run_ms(1200, UI_LINK_CONNECTED);
    ui_wake();
    settle(UI_LINK_CONNECTED);
    run_ms(1100, UI_LINK_CONNECTED);
    settle(UI_LINK_CONNECTED);
    snap("1b-pad-back-while-dark");

    /* light bar: a swatch, then a slider drag */
    tap(42, tab_y(1), UI_LINK_CONNECTED);
    settle(UI_LINK_CONNECTED);
    tap(84 + 14 + 3 * 66 + 28, 12 + 19, UI_LINK_CONNECTED);    /* yellow */
    settle(UI_LINK_CONNECTED);
    assert(shown_rgb == 0xffd000 && rgb == 0xffd000);
    drag(84 + 52, 106 + 22, 84 + 52 + 116, 106 + 22, UI_LINK_CONNECTED); /* red to about half */
    settle(UI_LINK_CONNECTED);
    assert((rgb >> 16) > 100 && (rgb >> 16) < 150 && (rgb & 0xffff) == 0xd000);
    assert(shown_rgb == rgb);
    snap("2-light");

    tap(42, tab_y(2), UI_LINK_CONNECTED);
    tap(84 + 10 + 1 * 84 + 30, 14 + 20, UI_LINK_CONNECTED);    /* feedback */
    settle(UI_LINK_CONNECTED);
    assert(shown_preset == 1);
    tap(432 - 12 - 20, 128 + 26, UI_LINK_CONNECTED);            /* reduction + */
    settle(UI_LINK_CONNECTED);
    assert(config.trigger == 1);
    /* a press the panel drops for one report is still one tap */
    touch_x = 432 - 12 - 20; touch_y = 128 + 26; touch_down = true;
    run_ms(60, UI_LINK_CONNECTED);
    touch_down = false;
    run_ms(16, UI_LINK_CONNECTED);
    touch_down = true;
    run_ms(60, UI_LINK_CONNECTED);
    touch_down = false;
    run_ms(60, UI_LINK_CONNECTED);
    assert(config.trigger == 2);
    /* held for 0.6 s: two repeats, nothing more on the lift */
    touch_down = true;
    run_ms(600, UI_LINK_CONNECTED);
    touch_down = false;
    run_ms(60, UI_LINK_CONNECTED);
    assert(config.trigger == 4);
    for (int i = 0; i < 3; ++i) tap(432 - 12 - 46 - 96 - 46 + 20, 128 + 26, UI_LINK_CONNECTED);   /* back down */
    settle(UI_LINK_CONNECTED);
    assert(config.trigger == 1);
    snap("3-trigger");

    tap(42, tab_y(3), UI_LINK_CONNECTED);
    settle(UI_LINK_CONNECTED);
    snap("4-audio");
    busy_once = 3;
    tap(432 - 12 - 20, 2 * 52 + 26, UI_LINK_CONNECTED);         /* haptics + while the queue is busy */
    settle(UI_LINK_CONNECTED);
    float gain;
    memcpy(&gain, config.gain_le, sizeof(gain));
    assert(gain > 1.05f && gain < 1.15f);
    drag(300, 200, 300, 60, UI_LINK_CONNECTED);                 /* scroll to the end */
    settle(UI_LINK_CONNECTED);
    snap("5-audio-scrolled");

    tap(42, tab_y(4), UI_LINK_CONNECTED);
    settle(UI_LINK_CONNECTED);
    snap("6-input");
    unsigned before = reenums;
    tap(432 - 12 - 30, 26, UI_LINK_CONNECTED);                  /* polling: real-time is already set; 1000 Hz */
    struct ui_settings dummy; (void)dummy;
    tap(432 - 12 - 54 - 30, 26, UI_LINK_CONNECTED);
    run_ms(2000, UI_LINK_CONNECTED);
    assert(config.poll == 2 && reenums == before + 1);
    usb_period_us = 2000;    /* the host now takes 500 reports a second */
    drag(300, 230, 300, 0, UI_LINK_CONNECTED);
    drag(300, 230, 300, 100, UI_LINK_CONNECTED);
    settle(UI_LINK_CONNECTED);
    snap("7-input-scrolled");
    /* the remap row is the last one */
    tap(250, 240 - 26, UI_LINK_CONNECTED);
    settle(UI_LINK_CONNECTED);
    tap(432 - 12 - 20, 2 * 52 + 26, UI_LINK_CONNECTED);         /* Triangle -> next target */
    settle(UI_LINK_CONNECTED);
    assert(remap[11] == 12);
    snap("8-remap");
    tap(250, 26, UI_LINK_CONNECTED);                            /* back */

    tap(42, tab_y(5), UI_LINK_CONNECTED);
    settle(UI_LINK_CONNECTED);
    snap("9-system");
    /* toggle signal display to dB, set auto screen-off to 30s (step - twice from 2m), enable 80% charge limit */
    tap(432 - 12 - 20, 1 * 52 + 26, UI_LINK_CONNECTED);         /* signal: dB */
    tap(432 - 12 - 46 - 96 - 46 + 20, 2 * 52 + 26, UI_LINK_CONNECTED); /* 2m -> 1m */
    tap(432 - 12 - 46 - 96 - 46 + 20, 2 * 52 + 26, UI_LINK_CONNECTED); /* 1m -> 30s */
    tap(432 - 12 - 26, 3 * 52 + 26, UI_LINK_CONNECTED);         /* charge limit 80% on */
    run_ms(1100, UI_LINK_CONNECTED);
    settle(UI_LINK_CONNECTED);
    assert(charge_limit_hw);
    snap("10-system-options");
    drag(300, 230, 300, 0, UI_LINK_CONNECTED);
    drag(300, 230, 300, 0, UI_LINK_CONNECTED);
    settle(UI_LINK_CONNECTED);
    tap(250, 240 - 26, UI_LINK_CONNECTED);                      /* exit, first tap arms it */
    settle(UI_LINK_CONNECTED);
    snap("11-system-exit");
    run_ms(3200, UI_LINK_CONNECTED);                            /* disarms */
    settle(UI_LINK_CONNECTED);

    tap(42, tab_y(0), UI_LINK_CONNECTED);
    run_ms(1100, UI_LINK_CONNECTED);
    settle(UI_LINK_CONNECTED);
    snap("12-status-db-usb-500");

    /* auto screen-off after 30 s, touch wakes without activating the tab beneath */
    run_ms(31000, UI_LINK_CONNECTED);
    assert(!backlight_on && !ui_screen_on());
    unsigned bl_before = backlight_changes;
    tap(42, tab_y(1), UI_LINK_CONNECTED);                       /* wakes screen, swallowed */
    settle(UI_LINK_CONNECTED);
    assert(backlight_on && ui_screen_on() && backlight_changes == bl_before + 1);
    snap("13-woke-same-page");

    /* power button toggles screen off then on; volume wake turns it back on */
    ui_toggle_screen();
    assert(!backlight_on && !ui_screen_on());
    ui_toggle_screen();
    assert(backlight_on && ui_screen_on());
    ui_toggle_screen();
    assert(!backlight_on && !ui_screen_on());
    /* A newly paired pad is adopted and saved even while the screen is asleep. */
    adopted = 0;
    unsigned saves_before_sleep = saves;
    run_ms(2200, UI_LINK_CONNECTED);
    assert(adopted >= 1 && saves == saves_before_sleep + 1 && !saved_unapplied);
    ui_wake();
    assert(backlight_on && ui_screen_on());

    /* ui_flush persists pending config edits even when uib_apply_config is busy. */
    tap(42, tab_y(2), UI_LINK_CONNECTED);
    settle(UI_LINK_CONNECTED);
    busy_once = 1 << 20;   /* busy for the whole tap: push() retries every pass */
    tap(432 - 12 - 20, 128 + 26, UI_LINK_CONNECTED);            /* trigger reduction 1 -> 2 */
    assert(config.trigger == 1);
    unsigned saves_before_flush = saves;
    ui_flush();
    assert(saves == saves_before_flush + 1 && saved.config.trigger == 2 && saved_unapplied);
    /* A config the bridge rejects at exit is not saved over the bridge's. */
    busy_once = 1 << 20;
    tap(432 - 12 - 20, 128 + 26, UI_LINK_CONNECTED);            /* trigger reduction 2 -> 3 */
    busy_once = 0;
    reject_once = 1;
    ui_flush();
    assert(saves == saves_before_flush + 2 && !saved_unapplied && !reject_once);
    run_ms(1200, UI_LINK_CONNECTED);
    assert(saves && saved.rgb == rgb && saved.preset == 1 && saved.config.poll == 2 && saved.remap[11] == 12);
    assert(saved.signal_db == 1 && saved.screen_timeout == 1 && saved.charge_limit == 1);
    printf("UI: %u presents, %u saves, %u re-enumerations, %u backlight toggles; pages rendered to %s\n",
           presents, saves, reenums, backlight_changes, out_dir);
    return 0;
}
