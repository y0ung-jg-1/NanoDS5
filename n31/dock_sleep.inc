/* Transient System Control function (HID instance 1). The gamepad personality
 * never advertises these usages. Times use the NanoOS monotonic millisecond clock. */
enum { SLEEP_INSTANCE=1, SLEEP_EP=0x85, SLEEP_REPORT_ID=2 };
static const uint8_t sleep_report_descriptor[]={
    5,1,9,0x80,0xa1,1,0x85,SLEEP_REPORT_ID,0x15,0,0x25,1,0x75,1,0x95,3,
    9,0x81,9,0x82,9,0x83,0x81,2,0x75,5,0x95,1,0x81,1,0xc0
};
static struct {
    enum { SLEEP_OFF, SLEEP_WAIT_MOUNT, SLEEP_SETTLE, SLEEP_PRESS,
           SLEEP_HOLD, SLEEP_RELEASE, SLEEP_GRACE } phase;
    uint32_t start_ms, phase_ms, idle_ms;
    uint8_t idle;
} dock_sleep;
static bool sleep_at_attach;
void ds5_usb_request_dock_sleep(void)
{
    if (dock_sleep.phase!=SLEEP_OFF || !ds5_usb_native_current() || !tud_ready()) return;
    reconnect=true;
    dock_sleep.phase=SLEEP_WAIT_MOUNT;
    dock_sleep.start_ms=tusb_time_millis_api();
}
static void dock_sleep_mount(void)
{
    if (dock_sleep.phase==SLEEP_WAIT_MOUNT || dock_sleep.phase==SLEEP_SETTLE)
        dock_sleep.phase=SLEEP_SETTLE;
    else if (dock_sleep.phase!=SLEEP_OFF)
        dock_sleep.phase=SLEEP_GRACE; /* Reset releases keys already submitted. */
    dock_sleep.phase_ms=tusb_time_millis_api();
    dock_sleep.idle=0;
}
static void service_dock_sleep(uint32_t now)
{
    if (dock_sleep.phase==SLEEP_OFF) return;
    if (dock_sleep.phase==SLEEP_GRACE) {
        if (now-dock_sleep.phase_ms>=3000u) dock_sleep.phase=SLEEP_OFF;
        else if (dock_sleep.idle && now-dock_sleep.idle_ms>=4u*dock_sleep.idle &&
                 tud_hid_n_ready(SLEEP_INSTANCE)) {
            uint8_t neutral=0;
            if (tud_hid_n_report(SLEEP_INSTANCE,SLEEP_REPORT_ID,&neutral,1))
                dock_sleep.idle_ms=now;
        }
        return;
    }
    /* On an unavailable endpoint, eventually detach to cancel any outstanding
     * transfer. A bus reset releases a held usage even when the host never polls. */
    if (now-dock_sleep.start_ms>=5000u || !ds5_link_config()->sleep_dock) {
        dock_sleep.phase=SLEEP_OFF;
        return;
    }
    bool press=dock_sleep.phase==SLEEP_SETTLE;
    if ((!press && dock_sleep.phase!=SLEEP_HOLD) ||
        now-dock_sleep.phase_ms<(press ? 150u : 50u) ||
        !tud_hid_n_ready(SLEEP_INSTANCE)) return;
    uint8_t value=press ? 2 : 0;
    if (tud_hid_n_report(SLEEP_INSTANCE,SLEEP_REPORT_ID,&value,1))
        dock_sleep.phase=press ? SLEEP_PRESS : SLEEP_RELEASE;
}
static void dock_sleep_transfer(bool success)
{
    if (dock_sleep.phase==SLEEP_PRESS) {
        dock_sleep.phase=success ? SLEEP_HOLD : SLEEP_SETTLE;
    } else if (dock_sleep.phase==SLEEP_RELEASE) {
        dock_sleep.phase=success ? SLEEP_GRACE : SLEEP_HOLD;
    } else return;
    if (success) dock_sleep.idle_ms=dock_sleep.phase_ms=tusb_time_millis_api();
}
