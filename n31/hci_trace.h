/* Diagnostic HCI trace for the standalone bridge (N31_INPUT_STATS builds).
 * Records commands, events (except completed-packet credits), L2CAP
 * signalling, link steps and the silence before a disconnect. */
#ifndef N31_HCI_TRACE_H
#define N31_HCI_TRACE_H
#ifdef N31_INPUT_STATS
uint32_t tusb_time_millis_api(void);
enum {
    TRACE_EVENT = 1,    /* code: event, value: parameter bytes */
    TRACE_COMMAND = 2,  /* code: parameter bytes, value: opcode */
    TRACE_SIG_RX = 3,   /* code: signalling code, value: id << 8 | length */
    TRACE_SIG_TX = 4,
    TRACE_STEP = 5,     /* code: new step, value: phase */
    TRACE_ACL_IDLE = 6, /* value: ms since the last ACL packet, at Disconnection Complete */
    TRACE_SDP_RX = 7    /* code: SDP PDU, value: length, data: parameters */
};
static struct ds5_trace hci_trace = {.magic = 0x31435254u}; /* TRC1 */
static uint32_t trace_acl_ms;
static void trace_add(unsigned kind, unsigned code, unsigned value, const uint8_t *d, unsigned n)
{
    struct ds5_trace_entry *e = &hci_trace.entry[hci_trace.count % DS5_TRACE_ENTRIES];
    e->ms = tusb_time_millis_api();
    e->kind = (uint8_t)kind;
    e->code = (uint8_t)code;
    e->value = (uint16_t)value;
    for (unsigned i = 0; i < sizeof e->data; i++) e->data[i] = i < n ? d[i] : 0;
    ++hci_trace.count;
}
const struct ds5_trace *ds5_nano_hci_trace(void)
{
    hci_trace.now_ms = tusb_time_millis_api();
    hci_trace.accept_role = ds5_nano_accept_role();
    return &hci_trace;
}
#define TRACE(kind, code, value, d, n) trace_add(kind, code, value, d, n)
#define TRACE_ACL() (trace_acl_ms = tusb_time_millis_api())
#else
#define TRACE(kind, code, value, d, n) ((void)0)
#define TRACE_ACL() ((void)0)
#endif
#endif
