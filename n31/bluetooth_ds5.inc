/* Integrated into the pinned NanoOS driver after its HID/L2CAP declarations. */
#ifdef N31_PANEL_PEER
bool ds5_nano_is_panel_peer(void)
{
    static const uint8_t none[6];
    return !eq6(cfg_addr,none) && eq6(bt.peer,cfg_addr);
}
#endif
/* Only qualifying input advances the measured idle span. Radio silence or
 * microphone traffic alone cannot cause a disconnect. */
static uint32_t idle_last_active;
static uint8_t idle_due_minutes;
static bool suspend_disconnect;
static uint32_t suspend_ms, suspend_epoch;
void ds5_nano_host_suspend(bool suspended)
{
    suspend_disconnect=suspended && bt.step==BT_HID && bt.handle!=NO_ACL_HANDLE;
    if (suspend_disconnect) {
        suspend_ms=tusb_time_millis_api();
        suspend_epoch=ds5_link_epoch();
    }
}
static enum { DOCK_ABSENT, DOCK_TIMING, DOCK_CONFIRMED } dock_state;
static uint32_t dock_start_us;
static bool dock_sleep_latched;
void ds5_nano_dock_reset(bool reset_sleep)
{
    dock_state=DOCK_ABSENT;
    if (reset_sleep) dock_sleep_latched=false;
}
/* Only called with a validated enhanced input and either dock option enabled.
 * The status bit is separate from USB cable data/power and battery charge. */
static void ds5_dock_input(uint8_t status,bool sleep)
{
    if (!(status&0x40)) {
        ds5_nano_dock_reset(true);
    } else if (dock_state==DOCK_ABSENT) {
        dock_start_us=USEC;
        dock_state=DOCK_TIMING;
    } else if (dock_state==DOCK_TIMING && USEC-dock_start_us>=2000000u) {
        dock_state=DOCK_CONFIRMED;
        if (sleep && !dock_sleep_latched) {
            dock_sleep_latched=true;
            ds5_usb_request_dock_sleep();
        }
    }
}
static void ds5_idle_start(void)
{
    idle_last_active=tusb_time_millis_api();
    idle_due_minutes=0;
}
static void ds5_idle_refused(void)
{
    idle_pending=false;
    ds5_nano_dock_reset(false); /* A rejected command needs fresh dock confirmation. */
    if (idle_channel_closed) fail(0x16);
    else ds5_idle_start();
}
static void ds5_power_input(const uint8_t *p,unsigned n)
{
    if (n!=79) return;
    const struct ds5_config_wire *settings=ds5_link_config();
    if (settings->disconnect_dock || settings->sleep_dock) ds5_dock_input(p[56],settings->sleep_dock);
    unsigned minutes=settings->inactive_minutes;
    if (!(p[2]&1)) return;
    if (!minutes) { idle_due_minutes=0; return; }
    uint32_t now=tusb_time_millis_api();
    bool active=p[7] || p[8] || p[10]!=8 || p[11] || p[12];
    for (unsigned i=3;i<=6;i++) active |= p[i]<120 || p[i]>140;
    if (active) idle_last_active=now;
    idle_due_minutes=now-idle_last_active>minutes*60000u ? (uint8_t)minutes : 0;
}
/* Keep controller-wide page scan state across ACL resets. Each sleep accepts
 * requests from any peer bonded in this kernel session. */
enum {
    WRITE_SCAN_ENABLE = 0x0c1a,
    WRITE_PAGE_SCAN_ACTIVITY = 0x0c1c,
    WRITE_PAGE_SCAN_TYPE = 0x0c47
};
enum page_scan_setup { PAGE_INTERVAL, PAGE_INTERLACE, PAGE_CONFIGURED };
static struct {
    bool scanning, scan_pending, scan_failed;
    bool incoming, manual;
    uint8_t incoming_addr[6];
    enum page_scan_setup setup;
    uint16_t pending_setup;
    uint32_t failed_ms;
} wake;
static bool ds5_wake_command_buffered(void)
{
    if (ds5_uart_frame[0] != 1) return false;
    unsigned op = ds5_uart_frame[1] | ((unsigned)ds5_uart_frame[2] << 8);
    return op == WRITE_SCAN_ENABLE || op == WRITE_PAGE_SCAN_ACTIVITY || op == WRITE_PAGE_SCAN_TYPE;
}
static bool idle_bonded(void)
{
    return bond_index(bt.peer)<bond_count;
}
/* No link key outlives a kernel restart. The configured pad may still wake
 * us by itself (short PS) and pair again, Just Works, while this session
 * holds no key for it. A pad that has our key never re-pairs passively. */
#if defined(N31_UNBONDED_WAKE) && !defined(N31_AUTO_DISCOVER)
enum { UNBONDED_WAKE = 1 };
#else
enum { UNBONDED_WAKE = 0 };
#endif
/* Only once a pad is configured: at build time, or remembered by the
 * settings screen from an earlier pairing. */
static bool unbonded_wake(void)
{
    static const uint8_t none[6];
    return UNBONDED_WAKE && !eq6(cfg_addr,none);
}
static bool wake_unbonded(const uint8_t *addr)
{
    return unbonded_wake() && eq6(addr,cfg_addr) && bond_index(addr)==bond_count;
}
void ds5_nano_set_peer(const uint8_t addr[6]) { memcpy(cfg_addr,addr,6); }
bool ds5_nano_peer(uint8_t addr[6])
{
    if (bt.step!=BT_HID) return false;
    memcpy(addr,bt.peer,6);
    return true;
}
static bool wake_allowed(const uint8_t *addr)
{
    return bond_index(addr)<bond_count || wake_unbonded(addr);
}
/* After radio bring-up: listen for the configured pad instead of paging it. */
static void ds5_boot_listen(void)
{
    memcpy(bt.peer,cfg_addr,6);
    step(BT_READY);
    idle_sleeping=true;
    retry_t0=USEC;
    report();
}
static void ds5_wake_scan_complete(uint8_t status)
{
    if (!wake.scan_pending) return;
    wake.scan_pending=false;
    wake.scan_failed=status!=0;
    if (status) wake.failed_ms=tusb_time_millis_api();
    else wake.scanning=!wake.scanning;
}
/* These settings belong to the local radio through ACL changes. Each option
 * is attempted once per controller reset. A rejected optional setting leaves
 * the controller default in use while ordinary page scan stays enabled. */
static bool ds5_page_setup_reply(unsigned opcode, bool finished)
{
    if (opcode != WRITE_PAGE_SCAN_ACTIVITY && opcode != WRITE_PAGE_SCAN_TYPE)
        return false;
    if (finished && wake.pending_setup == opcode) {
        wake.pending_setup = 0;
        wake.setup = opcode == WRITE_PAGE_SCAN_ACTIVITY ? PAGE_INTERLACE : PAGE_CONFIGURED;
    }
    return true;
}
static void ds5_submit_command(uint16_t opcode,const uint8_t *params,unsigned size)
{
    ds5_uart_frame[0]=1;
    ds5_uart_frame[1]=(uint8_t)opcode;
    ds5_uart_frame[2]=(uint8_t)(opcode>>8);
    ds5_uart_frame[3]=(uint8_t)size;
    if (size) memcpy(ds5_uart_frame+4,params,size);
    ds5_uart_size=4+size;
    TRACE(TRACE_COMMAND, size, opcode, params, size);
    --cmd_credits;
    ds5_uart_pump();
}
#ifdef N31_AFH_CONTROL
enum {
    AFH_IDLE,
    AFH_WRITE_QUEUED,
    AFH_WRITE_SENT,
    AFH_READ_QUEUED,
    AFH_READ_SENT,
    AFH_DONE,
    AFH_ERROR
};
enum { AFH_READ = 0x0c48, AFH_WRITE = 0x0c49, AFH_QUERY = 2, AFH_UNKNOWN = 0xff };
static bool afh_restoring, afh_restore_after_reply;
static struct ds5_afh_status afh = {
    .magic = 0x31484641u, .request = AFH_QUERY, .observed = AFH_UNKNOWN};
#ifdef N31_AFH_ASSESSMENT
static bool afh_boot_pending = true;
#endif
const struct ds5_afh_status *ds5_nano_afh_status(void) { return &afh; }
bool ds5_nano_afh_request(unsigned action, uint32_t generation)
{
    /* Actions 3 and 4 restore a previous observation. A restore can supersede
     * its own timed-out request without losing a command already on the wire. */
    bool restore = action == 3 || action == 4;
    if (action > 4 || generation != afh.generation || bt.step != BT_HID)
        return false;
    if (!restore && afh.phase != AFH_IDLE && afh.phase != AFH_DONE && afh.phase != AFH_ERROR)
        return false;
#ifdef N31_AFH_ASSESSMENT
    afh_boot_pending = false;
#endif
    ++afh.generation;
    afh_restoring = restore;
    afh.request = restore ? action - 3 : action;
    afh_restore_after_reply =
        restore && (afh.phase == AFH_READ_SENT || afh.phase == AFH_WRITE_SENT);
    if (!afh_restore_after_reply)
        afh.phase = action == AFH_QUERY ? AFH_READ_QUEUED : AFH_WRITE_QUEUED;
    afh.observed = AFH_UNKNOWN;
    afh.error = 0;
    return true;
}
static void afh_controller_reset(void)
{
#ifdef N31_AFH_ASSESSMENT
    afh_boot_pending = true;
#endif
    ++afh.generation;
    afh.request = AFH_QUERY;
    afh_restoring = afh_restore_after_reply = false;
    afh.phase = AFH_IDLE;
    afh.observed = AFH_UNKNOWN;
    afh.error = 0;
}
static void afh_link_reset(void)
{
    /* Cancel an unissued experiment on link replacement. Once on the H4 wire
     * its own completion still belongs to this radio, even across an ACL loss. */
    if (afh.phase == AFH_WRITE_QUEUED || afh.phase == AFH_READ_QUEUED) {
        if (afh_restoring)
            return;
        afh.phase = AFH_ERROR;
        afh.error = AFH_UNKNOWN;
    } else if ((afh.phase == AFH_WRITE_SENT || afh.phase == AFH_READ_SENT) && ds5_uart_size &&
               !ds5_uart_pos && ds5_uart_frame[0] == 1 && ds5_uart_frame[2] == 0x0c &&
               (ds5_uart_frame[1] == 0x48 || ds5_uart_frame[1] == 0x49)) {
        ++cmd_credits;
        if (afh_restoring) {
            afh_restore_after_reply = false;
            afh.phase = AFH_WRITE_QUEUED;
            return;
        }
        afh.phase = AFH_ERROR;
        afh.error = AFH_UNKNOWN;
    }
}
static void afh_complete(unsigned op, unsigned status, unsigned mode)
{
    if (op == AFH_READ ? afh.phase != AFH_READ_SENT : afh.phase != AFH_WRITE_SENT)
        return;
    if (afh_restore_after_reply) {
        afh_restore_after_reply = false;
        afh.phase = AFH_WRITE_QUEUED;
        return;
    }
    if (status || (op == AFH_READ && mode > 1)) {
        afh.phase = AFH_ERROR;
        afh.error = status ? status : AFH_UNKNOWN;
    } else if (op == AFH_WRITE) {
        afh.phase = AFH_READ_QUEUED;
    } else {
        afh.observed = mode;
        afh.phase = AFH_DONE;
    }
}
static bool afh_service(void)
{
#ifdef N31_AFH_ASSESSMENT
    /* Apply once per controller reset, after the initial handshakes. */
    if (afh_boot_pending && afh.phase == AFH_IDLE) {
        if (!cmd_credits || (UART(0x18) & 0x200u) ||
            !ds5_nano_afh_request(N31_AFH_ASSESSMENT, afh.generation))
            return false;
    }
#endif
    if (afh.phase != AFH_READ_QUEUED && afh.phase != AFH_WRITE_QUEUED)
        return false;
    if (!cmd_credits || (UART(0x18) & 0x200u))
        return false;
    bool write = afh.phase == AFH_WRITE_QUEUED;
    afh.phase = write ? AFH_WRITE_SENT : AFH_READ_SENT;
    ds5_submit_command(write ? AFH_WRITE : AFH_READ, &afh.request, write ? 1 : 0);
    return true;
}
#endif
#ifndef N31_ACCEPT_ROLE
#define N31_ACCEPT_ROLE 1
#endif
static uint8_t accept_role=N31_ACCEPT_ROLE;
uint8_t ds5_nano_accept_role(void) { return accept_role; }
void ds5_nano_set_accept_role(uint8_t role) { accept_role=role ? 1 : 0; }
static void ds5_wake_service(uint32_t now)
{
    if (!cmd_credits || wake.scan_pending) return;
    if (disc!=NO_ACL_HANDLE) {
        if (!idle_sleeping || USEC-retry_t0<5000000u) return;
        disc=NO_ACL_HANDLE; /* Same grace period as the board driver's queued manual page. */
    }
    bool listen=idle_sleeping && bt.step==BT_READY && (bond_count || unbonded_wake());
    bool accept=listen && wake.incoming && wake_allowed(wake.incoming_addr);
    if (idle_sleeping && (accept || wake.manual)) {
        if (UART(0x18)&0x200u) return;
        uint8_t args[13];
        if (accept) memcpy(bt.peer,wake.incoming_addr,6);
        memcpy(args,bt.peer,6);
        /* Manual page uses the same packet types and role policy as page(). */
        const uint8_t page_args[]={0x18,0xcc,1,0,0,0,1};
        memcpy(args+6,page_args,sizeof(page_args));
        if (accept) args[6]=accept_role; /* the Pico remains peripheral (0x01) */
        wake.incoming=wake.manual=false;
        link_clear();
        check_device_id=false;
        incoming_wake=accept;
        step(BT_CONNECT);
        phase(BT_PH_PAGE);
        expect=accept ? 0x0409 : 0x0405;
        ds5_submit_command(expect,args,accept ? 7 : 13);
    } else if (listen!=wake.scanning &&
               (!wake.scan_failed || now-wake.failed_ms>=1000u)) {
        if (UART(0x18)&0x200u) return;
        uint8_t mode=listen ? 2 : 0;
        wake.scan_pending=true;
        ds5_submit_command(WRITE_SCAN_ENABLE,&mode,1);
    } else if (listen && wake.scanning && !wake.pending_setup && wake.setup != PAGE_CONFIGURED) {
        if (UART(0x18) & 0x200u) return;
        /* DS5Dongle uses 18 slots for both window and interval (11.25 ms)
         * and interlaced scan. Enable listening before attempting either. */
        static const uint8_t activity[] = {0x12, 0, 0x12, 0};
        static const uint8_t interlaced = 1;
        if (wake.setup == PAGE_INTERVAL) {
            wake.pending_setup = WRITE_PAGE_SCAN_ACTIVITY;
            ds5_submit_command(wake.pending_setup, activity, sizeof(activity));
        } else {
            wake.pending_setup = WRITE_PAGE_SCAN_TYPE;
            ds5_submit_command(wake.pending_setup, &interlaced, 1);
        }
    }
}
bool ds5_nano_wake_listening(void) { return idle_sleeping && wake.scanning && (bond_count || unbonded_wake()); }
bool ds5_nano_idle_sleeping(void) { return idle_sleeping; }
void ds5_nano_pair_button(void)
{
    const uint8_t *preset=switching_enabled ? switched_target : default_target;
    bool direct_page=!central && bt.handle==NO_ACL_HANDLE && eq6(bt.peer,preset) &&
        (search_waiting==SEARCH_PAGE || (bt.step==BT_CONNECT && expect==0x0405));
    if (!direct_page && bt.step!=BT_HID && !(idle_sleeping && bt.step==BT_READY)) return;
    switching_enabled=true;
    memset(switched_target,0,sizeof(switched_target));
    central=0;
    if (direct_page) {
        /* An H4 command already started must finish, including a partial
         * UART write. Its completion or page timeout will schedule inquiry. */
        if (search_waiting==SEARCH_PAGE) search();
        else page_switch=CANCEL_PAGE;
        return;
    }
    if (idle_sleeping && !idle_bonded()) {
        /* A pad without a link key cannot wake us. Try its known address
         * once, then let search() fall back to inquiry if that page fails. */
        wake.incoming=false;
        wake.manual=true;
        return;
    }
    wake.incoming=wake.manual=false;
    bt_disconnect();
    search_after_down();
}
#ifdef N31_INPUT_STATS
struct ds5_rx_stamp ds5_nano_input_start(void) { return ds5_acl.pdu_start; }
#endif
static void ds5_l2cap_data(unsigned cid,const uint8_t *p,unsigned n)
{
    if (bt.step==BT_HID && (cid==CID_CTRL || cid==CID_INTR)) {
        if (ds5_link_receive(cid==CID_CTRL,p,n)) {
            ++bt.reports;
            ds5_power_input(p,n);
        }
    } else if (cid==1) signalling(p,n);
    else if (cid==CID_SDP_SERVER) sdp_server_request(p,n);
    else if (cid==CID_SDP && bt.step==BT_CONNECT) did_response(p,n);
}
static void acl(const uint8_t *p,unsigned n)
{
    ++bt.acl;
    TRACE_ACL();
    n31_acl_input(&ds5_acl,bt.handle,p,n,ds5_l2cap_data);
}
static void ds5_send(bool control,const uint8_t *data,unsigned size)
{
    ds5_uart_size=n31_acl_start(&ds5_tx,bt.handle,remote[control?0:1],data,size,ds5_uart_frame);
    if (!ds5_uart_size) ds5_tx_full=true;
}
/* Read RSSI is optional housekeeping. The USB control callback never waits
 * for HCI, and an RSSI command never forces a partially sent ACL frame out. */
static bool signal_requested, signal_pending, signal_publish, signal_started;
static char board_serial[18];
static bool serial_query, serial_pending;
const char *ds5_nano_board_serial(void)
{
    if (board_serial[0]) return board_serial;
    if (!serial_pending) serial_query=true;
    return NULL;
}
static void ds5_serial_complete(const uint8_t *p,unsigned n)
{
    if (!serial_pending) return;
    serial_pending=false;
    if (n!=13 || p[6]) return;
    const uint8_t *address=p+7;
    unsigned any=0, all=255;
    uint64_t hash=UINT64_C(14695981039346656037);
    for (unsigned i=0;i<6;i++) {
        any|=address[i]; all&=address[i];
        hash=(hash^address[i])*UINT64_C(1099511628211);
    }
    if (!any || all==255) return;
    static const char hex[]="0123456789ABCDEF";
    for (int i=15;i>=0;i--) { board_serial[i]=hex[hash&15u]; hash>>=4; }
    board_serial[16]='2'; /* Same two-channel microphone descriptor revision as Pico. */
    ds5_usb_serial_ready();
}
static uint32_t signal_since;
static uint16_t signal_handle;
static int8_t signal_value;
static bool signal_valid;
int8_t ds5_nano_read_rssi(void)
{
    signal_requested=true;
    return signal_value;
}
bool ds5_nano_rssi_valid(void) { return signal_valid; }
static void ds5_signal_reset(void)
{
    signal_value=0;
    signal_valid=false;
    signal_requested=signal_publish=signal_started=false;
    /* The reset path discards an unstarted frame. Restore its reserved credit. */
    if (signal_pending && ds5_uart_size && !ds5_uart_pos &&
        ds5_uart_frame[0]==1 && ds5_uart_frame[1]==5 && ds5_uart_frame[2]==0x14) {
        signal_pending=false;
        ++cmd_credits;
    }
    /* A command already on the wire still owns its completion after reconnect. */
}
static void ds5_signal_complete(const uint8_t *p,unsigned n)
{
    if (!signal_pending) return;
    if (n>=9 && (p[7]|(p[8]<<8))!=signal_handle) return;
    signal_pending=false;
    if (signal_publish && n==10 && !p[6] && signal_handle==bt.handle &&
        p[9]!=0x7f) { signal_value=(int8_t)p[9]; signal_valid=true; }
}
static bool ds5_signal_service(uint32_t now_ms)
{
    if (bt.step!=BT_HID || !cmd_credits || signal_pending ||
        (signal_started && now_ms-signal_since<100u)) return false;
    signal_requested=false;
    signal_started=signal_pending=signal_publish=true;
    signal_since=now_ms;
    signal_handle=bt.handle;
    const uint8_t params[]={(uint8_t)bt.handle,(uint8_t)(bt.handle>>8)};
    ds5_submit_command(0x1405,params,sizeof(params));
    return ds5_uart_size!=0; /* Otherwise ACL can use the same service pass. */
}
bool ds5_nano_request_disconnect(void)
{
    if (bt.handle==NO_ACL_HANDLE || bt.step!=BT_HID || idle_pending || !cmd_credits ||
        ds5_uart_size || (UART(0x18)&0x200u)) return false;
    const uint8_t params[]={(uint8_t)bt.handle,(uint8_t)(bt.handle>>8),0x13};
    idle_pending=true;
    ds5_submit_command(0x0406,params,sizeof(params));
    return true;
}
/* disc outlives bt.handle until the controller acknowledges the disconnect.
 * Reserve a command credit only when its first byte can enter the FIFO. */
static void ds5_service_teardown(void)
{
    if (!teardown || ds5_uart_size) return;
    if (teardown==DROP_QUEUED) {
        if (!cmd_credits || (UART(0x18)&0x200u)) return;
        uint8_t params[]={(uint8_t)disc,(uint8_t)(disc>>8),0x13};
        teardown=DROP_SENDING;
        ds5_submit_command(0x0406,params,sizeof(params));
        if (ds5_uart_size) return;
    }
    teardown=DROP_NONE;
    retry_t0=USEC;
}
void ds5_nano_service(uint32_t now_ms)
{
    ds5_uart_pump();
    if (ds5_uart_size) return;
    if (teardown) { ds5_service_teardown(); return; }
    if (bt.step==BT_INQ) {
        if (cancel_waiting) { cancel_inquiry(); return; }
        if (name_waiting) { request_name(); return; }
    }
    if (did.stage==ID_AUTH) {
        did_authenticate();
        if (ds5_uart_size) return;
    }
    if (search_waiting) { begin_search(search_waiting); return; }
    if (idle_sleeping || (wake.scanning && (bt.step==BT_INQ || bt.step==BT_HID))) {
        ds5_wake_service(now_ms);
        if (ds5_uart_size) return;
    }
    if (bt.handle==NO_ACL_HANDLE) {
        if (page_switch==CANCEL_PAGE && cmd_credits && !(UART(0x18)&0x200u)) {
            page_switch=FINISH_PAGE;
            /* Create Connection Cancel leaves the original Connection
             * Complete event responsible for settling the old page. */
            ds5_submit_command(0x0408,bt.peer,6);
        }
        return;
    }
    if (ds5_tx_full) { fail(0x07); return; }
    /* A peer shutting down may close HID before the ACL link. Drain its
     * signalling response first and stop feeding new audio/game packets. */
    bool close_link=idle_channel_closed ? !ds5_tx.count :
        ((suspend_disconnect && now_ms-suspend_ms>=3000u && suspend_epoch==ds5_link_epoch()) ||
         (dock_state==DOCK_CONFIRMED && ds5_link_config()->disconnect_dock) ||
         (idle_due_minutes && idle_due_minutes==ds5_link_config()->inactive_minutes));
    if (close_link && bt.step==BT_HID && !idle_pending && cmd_credits) {
        if (UART(0x18)&0x200u) return; /* Reserve the next H4 frame boundary. */
        if (ds5_nano_request_disconnect()) suspend_disconnect=false;
        return;
    }
    /* Keep newly queued HID work until Disconnect is refused or the link
     * ends. Previously started L2CAP fragments and signalling still drain. */
    bool hid_open=bt.step==BT_HID && !idle_pending && !idle_channel_closed;
#ifdef N31_AFH_CONTROL
    if (hid_open && afh_service()) return;
#endif
    if (hid_open && signal_requested && ds5_signal_service(now_ms)) return;
    if (hid_open && serial_query && ds5_link_config()->serial &&
        cmd_credits && !(UART(0x18)&0x200u)) {
        serial_query=false;
        serial_pending=true;
        ds5_submit_command(0x1009,NULL,0); /* Read local BD_ADDR */
        if (ds5_uart_size) return;
    }
    if (hid_open && remote[0] && remote[1] && !ds5_tx.count && ds5_tx.flight<ds5_tx.limit) {
        /* Scheduling consumes the playback samples. Keep them in their stream
         * until the first H4 byte can be written, so closing it can drop them. */
        if (UART(0x18)&0x200u) return;
#if defined(DS5_TEST_RGB) || defined(N31_PANEL_PEER)
        bool light=ds5_nano_is_panel_peer() && ds5_link_lightbar_tick(now_ms,ds5_send);
        if (!light)
#endif
            ds5_link_service(now_ms,ds5_send);
    } else {
        ds5_uart_size=n31_acl_take(&ds5_tx,bt.handle,ds5_uart_frame);
    }
#ifdef N31_INPUT_STATS
    if (ds5_uart_size) {
        ++ds5_output_counters.acl_issued;
        ds5_output_pressure_changed();
    }
#endif
    ds5_uart_pump();
}

#if defined(N31_SPEAKER) || defined(N31_INPUT_STATS)
static uint32_t uart_khz(void);
#endif
#ifdef N31_INPUT_STATS
/* All three endpoints (USB, HCI and the foreground clock) have one owner.
 * Account durations at queue/credit transitions, including across EP0 reads. */
struct ds5_output_snapshot ds5_output_counters={.magic=0x3154554fu}; /* OUT1 */
enum { HOST_QUEUED=1, USB_RESERVE=2, HOST_NO_CREDIT=4, ACL_NO_CREDIT=8, UART_ACL_PENDING=16 };
static unsigned output_flags;
static uint32_t pressure_since;

static void add_pressure_time(struct ds5_output_snapshot *out,uint32_t now)
{
    for (unsigned i=0;i<5;i++)
        if (output_flags&(1u<<i)) out->residence_ms[i]+=now-pressure_since;
}

void ds5_output_pressure_changed(void)
{
    unsigned depth=ds5_link_queue_depth();
    unsigned next=depth ? HOST_QUEUED : 0;
    /* The USB driver reserves room for a control transfer alongside interrupt OUT. */
    if (depth && ds5_link_room()<2) next|=USB_RESERVE;
    if (ds5_tx.flight>=ds5_tx.limit) {
        if (depth) next|=HOST_NO_CREDIT;
        if (ds5_tx.count) next|=ACL_NO_CREDIT;
    }
    if (ds5_uart_size && ds5_uart_frame[0]==2) next|=UART_ACL_PENDING;
    if (next==output_flags) return;
    uint32_t now=tusb_time_millis_api();
    add_pressure_time(&ds5_output_counters,now);
    pressure_since=now;
    output_flags=next;
}

void ds5_nano_output_snapshot(uint32_t now,struct ds5_output_snapshot *out)
{
    *out=ds5_output_counters;
    add_pressure_time(out,now);
    out->queued=ds5_link_queue_depth();
    out->acl_queued=ds5_tx.count;
    out->in_flight=ds5_tx.flight;
    out->credit_limit=ds5_tx.limit;
    out->uart_acl_remaining=ds5_uart_frame[0]==2 ? ds5_uart_size-ds5_uart_pos : 0;
}
/* Baseband mode observations use the device clock shared with the USB sample. */
static struct ds5_mode_snapshot link_mode = {.magic=0x314b4e4cu, .mode=DS5_MODE_UNKNOWN};
static uint32_t mode_since;
static void ds5_set_mode(unsigned mode, uint16_t interval)
{
    uint32_t now=tusb_time_millis_api();
    link_mode.time_ms[link_mode.mode]+=now-mode_since;
    mode_since=now;
    link_mode.mode=mode;
    link_mode.interval=interval;
}
static void ds5_mode_event(const uint8_t *p, unsigned n)
{
    if (n!=9 || bt.handle==NO_ACL_HANDLE || (p[4]|(p[5]<<8))!=bt.handle) return;
    if (p[3] || p[6]>=DS5_MODE_UNKNOWN) { ++link_mode.rejected; return; }
    ++link_mode.events;
    ds5_set_mode(p[6], p[6] ? p[7]|(p[8]<<8) : 0);
}
void ds5_nano_mode_snapshot(uint32_t now, struct ds5_mode_snapshot *out)
{
    *out=link_mode;
    out->time_ms[out->mode]+=now-mode_since;
}
uint32_t ds5_nano_uart_baud(void)
{
    uint32_t divider=UART(0x28);
    if (UART(0x2c) || divider>65535u) return 0;
    return uart_khz()*1000u/(16u*(divider+1u));
}
#endif
#ifdef N31_SPEAKER
bool ds5_speaker_transport_fast(void)
{
    return uart_khz()==24000 && !UART(0x28) && !UART(0x2c);
}
#endif
