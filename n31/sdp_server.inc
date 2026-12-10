/* An SDP server without records, like BTstack's sdp_init() on the Pico.
 * A bonded DualSense that reconnects on its own opens SDP right after
 * encryption. If its L2CAP request gets no answer, it drops the link 30 s
 * later and pages again. Included in the NanoOS driver after its L2CAP
 * helpers. */
enum { CID_SDP_SERVER = 0x44 };

enum {
    L2CAP_REFUSED_PSM = 0x0002,
    L2CAP_REFUSED_RESOURCES = 0x0004,
    SDP_ERROR_RESPONSE = 0x01,
    SDP_SEARCH_REQUEST = 0x02,
    SDP_SEARCH_RESPONSE = 0x03,
    SDP_ATTRIBUTE_REQUEST = 0x04,
    SDP_SEARCH_ATTRIBUTE_REQUEST = 0x06,
    SDP_SEARCH_ATTRIBUTE_RESPONSE = 0x07,
    SDP_INVALID_RECORD_HANDLE = 0x0002,
    SDP_INVALID_SYNTAX = 0x0003
};

static void l2cap_refuse(uint8_t id, const uint8_t *d, unsigned result)
{
    uint8_t r[8] = {0, 0, d[2], d[3], (uint8_t)result, (uint8_t)(result >> 8), 0, 0};
    sig(0x03, id, r, 8);
}

/* Connection Request for a PSM other than HID control and interrupt. */
static void sdp_server_connect(unsigned psm, uint8_t id, const uint8_t *d)
{
    if (psm != 0x0001) { l2cap_refuse(id, d, L2CAP_REFUSED_PSM); return; }
    if (bt.step - BT_AUTH > BT_HID - BT_AUTH) { l2cap_refuse(id, d, L2CAP_REFUSED_RESOURCES); return; }
    sdp_remote = (uint16_t)(d[2] | d[3] << 8);
    uint8_t r[8] = {CID_SDP_SERVER, 0, d[2], d[3], 0, 0, 0, 0};
    sig(0x03, id, r, 8);
    uint8_t c[4] = {d[2], d[3], 0, 0};
    sig(0x04, ident++, c, 4);
}

/* Configuration Request for our SDP channel: accept the peer's options. */
static bool sdp_server_config(uint8_t id, const uint8_t *d)
{
    if ((d[0] | d[1] << 8) != CID_SDP_SERVER || !sdp_remote) return false;
    uint8_t r[6] = {(uint8_t)sdp_remote, (uint8_t)(sdp_remote >> 8), 0, 0, 0, 0};
    sig(0x05, id, r, 6);
    return true;
}

/* Disconnection Request for our SDP channel. HID stays open. */
static bool sdp_server_disconnect(uint8_t id, const uint8_t *d)
{
    if ((d[0] | d[1] << 8) != CID_SDP_SERVER) return false;
    sig(0x07, id, d, 4);
    sdp_remote = 0;
    return true;
}

/* Answer as an empty BTstack SDP database does. */
static void sdp_server_request(const uint8_t *p, unsigned n)
{
    if (n < 5 || !sdp_remote) return;
    TRACE(TRACE_SDP_RX, p[0], n, p + 5, n - 5);
    uint8_t r[10] = {0, p[1], p[2], 0, 5, 0, 0, 0, 0, 0};
    unsigned size = 10;
    if (p[0] == SDP_SEARCH_REQUEST) {
        r[0] = SDP_SEARCH_RESPONSE;             /* no records, no continuation */
    } else if (p[0] == SDP_SEARCH_ATTRIBUTE_REQUEST) {
        r[0] = SDP_SEARCH_ATTRIBUTE_RESPONSE;   /* an empty list: 35 00 */
        r[6] = 2;
        r[7] = 0x35;
    } else {
        unsigned error = p[0] == SDP_ATTRIBUTE_REQUEST ? SDP_INVALID_RECORD_HANDLE : SDP_INVALID_SYNTAX;
        r[0] = SDP_ERROR_RESPONSE;
        r[4] = 2;
        r[6] = (uint8_t)error;
        size = 7;
    }
    acl_send(sdp_remote, r, size);
}
