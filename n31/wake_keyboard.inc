/* Wake-only boot keyboard. Included by ds5_usb.c after the USB personality state. */
enum { WAKE_KEY_EP=0x86, WAKE_SETTLE_MS=150, WAKE_HOLD_MS=80, WAKE_GAP_MS=200 };
static const uint8_t wake_key_descriptor[]={
    5,1,9,6,0xa1,1,5,7,0x19,0xe0,0x29,0xe7,0x15,0,0x25,1,0x75,1,0x95,8,0x81,2,
    0x95,1,0x75,8,0x81,1,0x95,6,0x75,8,0x15,0,0x25,0x73,5,7,0x19,0,0x29,0x73,0x81,0,0xc0
};
static struct {
    bool down, in_flight, count_press, first, signalled, settling;
    uint8_t remaining, idle_rate;
    uint32_t phase_ms, last_ms, signal_ms, resume_ms;
} wake_key;

static uint8_t keyboard_instance(void) { return product ? 1u+(mouse_enumerated || keyboard_at_attach) : 0; }
static bool is_keyboard(uint8_t instance)
{
    return (wake_at_attach || keyboard_at_attach || sleep_at_attach) && instance==keyboard_instance();
}
static void wake_key_suspend(void)
{
    wake_key.signalled=wake_key.settling=wake_key.count_press=false;
    wake_key.remaining=0;
}
static void wake_key_resume(uint32_t now)
{
    if (wake_key.signalled && now-wake_key.signal_ms<=5000u && ds5_link_config()->wake) {
        wake_key.remaining=2;
        wake_key.first=wake_key.settling=true;
        wake_key.phase_ms=wake_key.resume_ms=now;
    }
    wake_key.signalled=false;
}
static void wake_key_report(uint8_t report[8],bool down)
{
    memset(report,0,8);
    /* The companion Pico build transmits usage 0x68 for its wake key. */
    if (down) report[2]=HID_KEY_F13;
}
static void service_wake_key(uint32_t now)
{
    if (!wake_key.remaining && !wake_key.down && !wake_key.idle_rate && !wake_key.settling) return;
    if (!tud_ready()) return;
    if (!ds5_link_config()->wake) wake_key.remaining=0;
    uint32_t elapsed=now-wake_key.phase_ms;
    if (!wake_key.down && elapsed>=1000u) wake_key.remaining=0;
    if (wake_key.settling && now-wake_key.resume_ms>=2000u) wake_key.settling=false;
    if (ds5_shortcuts_configured && !wake_key.remaining && !wake_key.down && product) return;
    if (wake_key.in_flight) return;
    bool pressed=wake_key.down;
    if (pressed && elapsed>=WAKE_HOLD_MS) pressed=false;
    else if (!pressed && wake_key.remaining &&
             elapsed>=(wake_key.first ? WAKE_SETTLE_MS : WAKE_GAP_MS)) pressed=true;
    else if (!wake_key.idle_rate || now-wake_key.last_ms<4u*wake_key.idle_rate) return;
    uint8_t instance=keyboard_instance();
    if (!tud_hid_n_ready(instance)) return;
    uint8_t report[8];
    wake_key_report(report,pressed);
    if (tud_hid_n_report(instance,0,report,sizeof(report))) {
        wake_key.in_flight=true;
        wake_key.count_press=pressed && !wake_key.down;
    }
}
static void wake_key_complete(const uint8_t *report)
{
    bool down=report[2]!=0;
    wake_key.last_ms=tusb_time_millis_api();
    if (down!=wake_key.down) {
        wake_key.phase_ms=wake_key.last_ms;
        if (wake_key.count_press && wake_key.remaining) {
            --wake_key.remaining;
            wake_key.first=false;
        }
    }
    wake_key.down=down;
    wake_key.in_flight=wake_key.count_press=false;
}
