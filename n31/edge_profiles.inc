/* Edge profile blocks share the Classic HID control channel with feature
 * discovery. USB may abandon a read while its Bluetooth reply is in flight. */
enum { LIVE_BLOCKS = 12, AUX_BLOCKS = 7, PROFILE_WAIT_MS = 250, PROFILE_WRITES = 12 };
#include "peer_features.h"
#define PEER_ENTRY(id, usage, size) {id, size},
/* The first seven background reads belong only to a native Edge. Keep
 * their cache next to the twelve live blocks for invalidation on writes. */
static const struct { uint8_t id, count; } peer_reports[] = {
    {0x60,63}, {0x61,63}, {0x62,63}, {0x63,63}, {0x64,63}, {0x65,63}, {0x68,63},
    DS5_PEER_FEATURES(PEER_ENTRY, 15)
};
#undef PEER_ENTRY
enum { PEER_COUNT = sizeof(peer_reports) / sizeof(peer_reports[0]) };
_Static_assert(PEER_COUNT <= 32, "one refresh bit per peer report");
static struct ds5_profile_state {
    uint8_t length[LIVE_BLOCKS + PEER_COUNT];
    uint32_t refresh;
    unsigned head, count, next_refresh;
    uint8_t requested, active, cache_id;
    bool done, current, reading, yield_once;
    uint32_t since;
    /* Only lengths and the write queue count publish valid payloads. */
    uint8_t cache[LIVE_BLOCKS + PEER_COUNT][64];
    struct { uint8_t packet[66], size; } writes[PROFILE_WRITES];
} profiles;

bool ds5_profile_writable(unsigned id) { return id >= 0x60 && id <= 0x62; }
bool ds5_profile_readable(unsigned id) { return (id >= 0x60 && id <= 0x65) || id == 0x68 || (id >= 0x70 && id <= 0x7b); }
static unsigned peer_index(uint8_t id)
{
    for (unsigned i = 0; i < PEER_COUNT; ++i)
        if (peer_reports[i].id == id) return i;
    return PEER_COUNT;
}
unsigned ds5_peer_size(uint8_t id, bool edge, bool native_edge)
{
    unsigned i = peer_index(id);
    if (i == PEER_COUNT || (i < AUX_BLOCKS && !native_edge)) return 0;
    return 1u + (id == 0xf2 && edge ? 52 : peer_reports[i].count);
}
static unsigned profile_index(uint8_t id)
{
    if (id >= 0x70 && id <= 0x7b) return id - 0x70;
    return LIVE_BLOCKS + peer_index(id);
}
static unsigned cached_report(unsigned index, uint8_t id, uint8_t data[64])
{
    unsigned n = profiles.length[index];
    if (n) memcpy(data, profiles.cache[index], n);
    else data[0] = id;
    return n ? n : 1;
}
unsigned ds5_peer_cached(uint8_t id, uint8_t data[64])
{
    unsigned i = peer_index(id);
    if (i == PEER_COUNT) return 0;
    if (!profiles.length[LIVE_BLOCKS + i] || (id >= 0x63 && id <= 0x65))
        profiles.refresh |= 1u << i;
    return cached_report(LIVE_BLOCKS + i, id, data);
}
void ds5_profile_request(uint8_t id)
{
    profiles.requested = id;
    profiles.done = false;
    profiles.current = false;
}
unsigned ds5_profile_result(uint8_t data[64], bool timeout)
{
    uint8_t id = profiles.requested;
    if (!id || (!profiles.done && !timeout)) return 0;
    unsigned index = profile_index(id);
    ds5_profile_request(0);
    return cached_report(index, id, data);
}
bool ds5_profile_write_room(void) { return profiles.count < PROFILE_WRITES; }

bool ds5_profile_write(uint8_t id, const uint8_t *body, unsigned length)
{
    if (length < 4 || length > 64 || !ds5_profile_writable(id) || !ds5_profile_write_room()) return false;
    unsigned slot = (profiles.head + profiles.count) % PROFILE_WRITES;
    uint8_t *packet = profiles.writes[slot].packet;
    profiles.writes[slot].size = (uint8_t)(length + 2);
    packet[0] = 0x53; /* HIDP SET_REPORT (Feature) */
    packet[1] = id;
    memcpy(packet + 2, body, length - 4);
    unsigned crc_offset = length - 2;
    uint32_t crc = ~ds5_crc32_extend(0xffffffffu, packet, crc_offset);
    ds5_crc32_write_trailer(packet+crc_offset,crc);
    ++profiles.count;
    /* A reply to a GET issued before this write must not republish old data. */
    if (ds5_profile_readable(profiles.cache_id)) {
        profiles.cache_id = 0;
        profiles.current = false;
    }
    memset(profiles.length, 0, LIVE_BLOCKS + AUX_BLOCKS);
    return true;
}
static void profile_reply(const uint8_t *p, unsigned n)
{
    uint8_t id = profiles.active;
    if (!id) return;
    if (profiles.reading && n >= 3 && p[0] == 0xa3 && p[1] != 5) {
        uint8_t report_id = p[1];
        if (ds5_profile_readable(report_id) && n != 65) return;
        /* EP0 may have timed out or moved on to another SETUP. The reply
         * still updates the last-known body until a write invalidates it
         * or the calibration barrier settles the earlier transaction. */
        if (profiles.cache_id && report_id == profiles.cache_id) {
            unsigned index = profile_index(report_id);
            unsigned len = n > 65 ? 64 : n - 1;
            memcpy(profiles.cache[index], p + 1, len);
            profiles.length[index] = (uint8_t)len;
            if (index >= LIVE_BLOCKS) profiles.refresh &= ~(1u << (index - LIVE_BLOCKS));
            profiles.cache_id = 0;
        }
        if (report_id != id) return;
        if (profiles.current) profiles.done = true;
    } else if (id == 5) {
        /* After a lost reply, this different GET forms an ordering barrier on
         * the reliable HID control channel before any profile ID is reused. */
        if (n != 42 || p[0] != 0xa3 || !ds5_feature_valid(5, p + 1, n - 1)) return;
    } else if (n == 1 && (p[0] & 0xf0) == 0) {
        /* SET's handshake ends the command. For GET, fall back to the last
         * response on HIDP error (a successful GET carries data). */
        if (profiles.reading && !p[0]) return;
        if (profiles.reading && profiles.current) profiles.done = true;
    } else
        return;
    profiles.active = 0;
    profiles.cache_id = 0;
    profiles.current = false;
}
static bool profile_service(uint32_t now, ds5_send_fn send)
{
    if (profiles.active && now - profiles.since < PROFILE_WAIT_MS) return false;
    if (profiles.active) {
        if (profiles.current) {
            profiles.done = true;
            profiles.current = false;
        }
        if (!profiles.refresh && !profiles.count && (!profiles.requested || profiles.done)) return false;
        const uint8_t get_calibration[] = {0x43, 5};
        send(true, get_calibration, sizeof(get_calibration));
        profiles.active = 5;
        profiles.reading = true;
        profiles.since = now;
        profiles.yield_once = true;
        return true;
    }
    if (profiles.count) {
        uint8_t *packet = profiles.writes[profiles.head].packet;
        profiles.active = packet[1];
        profiles.reading = false;
        send(true, packet, profiles.writes[profiles.head].size);
        profiles.head = (profiles.head + 1) % PROFILE_WRITES;
        --profiles.count;
        memset(profiles.length, 0, LIVE_BLOCKS + AUX_BLOCKS);
        profiles.current = false;
    } else if ((profiles.requested && !profiles.done) || profiles.refresh) {
        bool background = !profiles.requested || profiles.done;
        uint8_t id = profiles.requested;
        if (background) {
            /* Repeated status reads must not starve other queued reports. */
            uint32_t after = profiles.refresh & (UINT32_MAX << profiles.next_refresh);
            unsigned i = (unsigned)__builtin_ctz(after ? after : profiles.refresh);
            profiles.next_refresh = (i + 1) % 32;
            profiles.refresh &= ~(1u << i);
            id = peer_reports[i].id;
        }
        uint8_t get[] = {0x43, id};
        profiles.active = get[1];
        profiles.reading = true;
        profiles.current = !background;
        profiles.cache_id = id;
        send(true, get, sizeof(get));
    } else
        return false;
    profiles.since = now;
    profiles.yield_once = true;
    return true;
}
