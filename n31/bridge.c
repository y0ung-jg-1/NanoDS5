/* Standalone NanoOS kernel. Only enter after RetailOS has yielded the board. */
#include "tusb.h"
#include "dwc2_common.h"
#include "bt.h"
#include "input.h"
#include "lcd.h"
#include "mmu.h"
#include "timer.h"
#include "usb.h"
#include "ds5_link.h"
#include "home_poll.h"
#include "ui.h"
#include "ui_kernel.h"
#include "power.h"
#ifdef N31_SPEAKER
#include "speaker.h"
#endif

void gamepad_update(const struct bt_pad *pad);
void ds5_nano_service(uint32_t now_ms);
void reset_stockos(void) __attribute__((noreturn));

dwc2_controller_t _dwc2_controller[1] = {{.reg_base = 0x38400000u}};
bool n31_poll_enabled;
/* This kernel reserves no diagnostic mailbox for the stock NanoOS game loader. */
volatile unsigned rpt_game_running = 1;

uint32_t tusb_time_millis_api(void)
{
    /* Keep milliseconds continuous across the 32-bit microsecond counter wrap. */
    static uint32_t tick_us, ms;
    uint32_t elapsed_ms = (USEC - tick_us) / 1000u;
    tick_us += elapsed_ms * 1000u;
    ms += elapsed_ms;
    return ms;
}

static const char *start_usb(void)
{
    dwc2_regs_t *regs = DWC2_REG(0);
    dwc2_ghwcfg2_t cfg2 = {.value = regs->ghwcfg2};
    dwc2_ghwcfg3_t cfg3 = {.value = regs->ghwcfg3};
    dwc2_ghwcfg4_t cfg4 = {.value = regs->ghwcfg4};
    if (cfg2.num_dev_ep < 3 || ((regs->ghwcfg1 >> 6) & 3u) > 1)
        return "EP3 cannot transmit";
#ifdef N31_SPEAKER
    if (((regs->ghwcfg1>>2)&3)>1 || cfg4.num_dev_in_eps<3) return "EP1 cannot transmit audio";
#endif
    unsigned dir2=(regs->ghwcfg1>>4)&3;
    if (dir2!=0 && dir2!=2) return "EP2 cannot receive audio";
    unsigned dir4=(regs->ghwcfg1>>8)&3;
    if (cfg2.num_dev_ep<4 || (dir4!=0 && dir4!=2)) return "EP4 cannot receive";
    if (!cfg4.dedicated_fifos || !cfg2.enable_dynamic_fifo || cfg3.dfifo_depth < 128)
        return "DWC2 FIFO needs another driver";
    if (!(cfg2.hs_phy_type & 1)) return "UTMI PHY unavailable";
    _dwc2_controller[0].ep_count = cfg2.num_dev_ep + 1;
    _dwc2_controller[0].ep_in_count = cfg4.num_dev_in_eps;
    _dwc2_controller[0].ep_fifo_size = 4u * cfg3.dfifo_depth;
    /* Give the host time to notice the previous device detached. */
    delay_us(250000);
    tusb_rhport_init_t init = {.role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_HIGH};
    return tusb_init(0, &init) ? NULL : "USB initialization failed";
}

static bool error_shown;
static bool pair_request;
void bridge_pair(void) { pair_request=true; }

/* Leave NanoOS: the watchdog reset returns to RetailOS. */
__attribute__((noreturn)) void bridge_exit(void)
{
    ui_flush();
    if (!error_shown) tud_disconnect();
    n31_home_finish();
    power_shutdown();
    reset_stockos();
}

void kernel_main(void)
{
    mmu_init();
    lcd_init();
    input_init();
    ui_kernel_boot();
    ui_start();
    lcd_flush();
    usb_probe();
    /* Probe bits 1..3 record AHB idle, reset complete, AHB idle again.
     * If only the PHY missed its initial 10 ms wait, leave its clocks on
     * and let the foreground observe readiness without restarting the PHY. */
    bool waiting_for_phy = usb.core && usb.waits == 14;
    const char *error = "Check USB core / PHY clocks";
    if (waiting_for_phy) error = "Waiting for USB PHY";
    else if (usb.core && usb.waits == 15) error = start_usb();
    uint32_t phy_check_us = USEC;
    n31_home_enable();
    bool pairing = false, chord_down = false;
    uint32_t chord_start = 0;
    unsigned prev_vol = 0;
    bool wake_vol_swallow = false;
    for (;;) {
        error_shown = error != NULL;
        if (!error) {
            if (n31_poll_enabled) tusb_int_handler(0, false);
            tud_task_ext(0, false);
        } else if (waiting_for_phy && USEC - phy_check_us >= 100000u) {
            phy_check_us = USEC;
            volatile const uint32_t *phy_status = (volatile const uint32_t *)0x3c400028u;
            if ((*phy_status & 0x20u) &&
                (DWC2_REG(0)->grstctl & (GRSTCTL_AHBIDL | GRSTCTL_CSRST)) == GRSTCTL_AHBIDL) {
                waiting_for_phy = false;
                error = start_usb();
            }
        }
        unsigned event = input_poll();
        unsigned held = input_held();
        bool both = (held & (BUTTON_LEFT | BUTTON_RIGHT)) == (BUTTON_LEFT | BUTTON_RIGHT);
        if (both && !chord_down) chord_start = USEC;
        bool long_hold = both && USEC - chord_start >= 2000000u;
        if (long_hold || ((event & BUTTON_HOME) && !(event & BUTTON_CHORD))) bridge_exit();
        if (n31_power_button_edge()) ui_toggle_screen();
        unsigned vol = held & (BUTTON_LEFT | BUTTON_RIGHT);
        if (vol && !prev_vol) {
            if (!ui_screen_on()) { ui_wake(); wake_vol_swallow = true; }
            else ui_note_activity();
        }
        prev_vol = vol;
#ifdef N31_AUTO_PEER
        if (!error && tud_mounted()) pairing=true;
#endif
        if (pair_request && !error && tud_mounted()) {
            pair_request=false;
            pairing=true;
            ds5_nano_pair_button();
        }
        if (chord_down && !both && !wake_vol_swallow && !error && tud_mounted()) {
            pairing=true;
            ds5_nano_pair_button();
        }
        if (!vol) wake_vol_swallow = false;
        chord_down = both;
        struct bt_pad pad = {0};
        bool connected = false;
        if (!error && pairing) {
            /* bt_pad_poll powers the radio over the shared PMU bus on BT_OFF. */
            if (bt.step!=BT_OFF || !n31_home_busy())
                connected = bt_pad_poll(&pad);
        }
        uint32_t now=tusb_time_millis_api();
        if (pairing && !error) ds5_nano_service(now);
        if (!error) gamepad_update(&pad);
#ifdef N31_SPEAKER
        if (!error) ds5_codec_step();
#endif
        enum ui_link link = error ? UI_LINK_ERROR : !tud_mounted() ? UI_LINK_NO_HOST :
                            connected ? UI_LINK_READING : pairing ? UI_LINK_SEARCHING : UI_LINK_IDLE;
        if (!error && ds5_nano_idle_sleeping())
            link = ds5_nano_wake_listening() ? UI_LINK_WAKE : UI_LINK_IDLE;
        if (!error && connected && ds5_link_product()) link = UI_LINK_CONNECTED;
        ui_service(link, error);
        power_service(now, n31_home_busy() || (pairing && bt.step == BT_OFF));
        lcd_service();
    }
}
