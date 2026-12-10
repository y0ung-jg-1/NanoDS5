/* DS5Dongle v5 shortcut wire and gesture semantics (MIT, see LICENSE.DS5Dongle).
 * Runs on the USB/radio foreground loop. No timer or ISR owns this state. */
enum {
    SLOT_COUNT = 9,
    TAP = 0xfd,
    DOUBLE_TAP = 0xfe,
    DISABLED = 0xff,
    DOUBLE_CHORD = 1,
    HOLD = 2,
    MOD_HOLD = 4,
    KEY = 0,
    DISCONNECT_PAD = 1,
    MEDIA = 2
};
struct shortcut_slot {
    uint8_t a, b, action, payload[3], flags;
};
static struct shortcut_slot slots[SLOT_COUNT];
_Static_assert(sizeof(slots) == 63, "Pico 0xfb wire layout");
static uint16_t slot_mask, double_partners;
static bool slots_initialized;
static struct {
    uint16_t engaged, claimed, mod_hold, pending;
    uint32_t previous_buttons;
    bool previous_valid, tap_waiting;
    uint8_t sticks, taps[SLOT_COUNT], held[8], key_ack[8], media_ack[2];
    uint8_t pulse[3]; /* action, modifier/usage low, key/usage high */
    enum { PULSE_NONE, PULSE_DOWN, PULSE_HOLD, PULSE_UP } phase;
    uint32_t deadlines[SLOT_COUNT], pulse_ms, learn_start, media_ms;
    bool learning, key_flight, media_flight, key_clear, media_clear;
} shortcuts;

static bool shortcut_trigger(uint8_t b) { return b < 27 || (b >= 28 && b <= 35); }
static bool tap_slot(const struct shortcut_slot *s) { return s->b == TAP || s->b == DOUBLE_TAP; }
static bool double_slot(const struct shortcut_slot *s)
{
    return s->b == DOUBLE_TAP || (s->flags & DOUBLE_CHORD);
}
static bool valid_slot(const struct shortcut_slot *s)
{
    if (!shortcut_trigger(s->a) || (s->flags & ~7u)) return false;
    if (tap_slot(s)) {
        if (s->flags & DOUBLE_CHORD) return false;
    } else if (!shortcut_trigger(s->b) || s->a == s->b || (s->a < 8 && s->b < 8) ||
               (s->a >= 28 && s->b >= 28 && ((s->a - 28) ^ (s->b - 28)) == 1))
        return false;
    if ((s->flags & MOD_HOLD) &&
        (s->flags != MOD_HOLD || s->action != KEY || tap_slot(s) || !s->payload[0] || s->payload[1] < 4))
        return false;
    if ((s->flags & HOLD) && (s->action != KEY || double_slot(s))) return false;
    if (s->action == KEY) return s->payload[1] <= 0x73 && (s->payload[0] || s->payload[1]);
    if (s->action == MEDIA) return s->payload[1] <= 2 && (s->payload[0] || s->payload[1]);
    return s->action == DISCONNECT_PAD;
}
static void clear_gestures(void)
{
    shortcuts.previous_valid = shortcuts.tap_waiting = false;
    shortcuts.key_clear |= shortcuts.key_flight || shortcuts.key_ack[0] || shortcuts.key_ack[2];
    shortcuts.media_clear |= shortcuts.media_flight || shortcuts.media_ack[0] || shortcuts.media_ack[1];
    if (shortcuts.key_clear || shortcuts.media_clear) shortcut_work = true;
    shortcuts.engaged = shortcuts.claimed = shortcuts.mod_hold = shortcuts.pending = 0;
    shortcuts.sticks = 0;
    shortcuts.phase = PULSE_NONE;
    memset(shortcuts.taps, 0, sizeof(shortcuts.taps));
    memset(shortcuts.held, 0, sizeof(shortcuts.held));
}
/* Reset endpoints only after their old transfers have been cancelled. */
static void mount_shortcuts(void)
{
    clear_gestures();
    shortcut_work = false;
    shortcuts.key_clear = shortcuts.media_clear = false;
    shortcuts.key_flight = shortcuts.media_flight = false;
    memset(shortcuts.key_ack, 0, 8);
    memset(shortcuts.media_ack, 0, 2);
}
static void init_slots(void)
{
    if (slots_initialized) return;
    for (unsigned i = 0; i < SLOT_COUNT; i++)
        slots[i].a = slots[i].b = DISABLED;
    slots_initialized = true;
}
static void write_slots(const uint8_t *data, unsigned n)
{
    init_slots();
    clear_gestures();
    memcpy(slots, data, n < sizeof(slots) ? n : sizeof(slots));
    slot_mask = double_partners = 0;
    for (unsigned i = 0; i < SLOT_COUNT; i++) {
        struct shortcut_slot *s = &slots[i];
        if (!valid_slot(s)) {
            *s = (struct shortcut_slot){.a = DISABLED, .b = DISABLED};
            continue;
        }
        slot_mask |= 1u << i;
        s->payload[2] = 0;
        if (s->action == DISCONNECT_PAD) memset(s->payload, 0, 3);
    }
    for (unsigned i = 0; i < SLOT_COUNT; i++)
        for (unsigned j = 0; j < SLOT_COUNT; j++) {
            const struct shortcut_slot *s = &slots[i], *t = &slots[j];
            if (i == j || !(slot_mask & (1u << j)) || !double_slot(t)) continue;
            bool same = tap_slot(t) ? tap_slot(s) && s->a == t->a
                                    : ((s->a == t->a && s->b == t->b) || (s->b == t->a && s->a == t->b));
            if (same) double_partners |= 1u << i;
        }
}
static bool shortcut_pressed(const uint8_t *r, unsigned b)
{
    if (b < 8) return (r[8] & 15) == b;
    if (b >= 28) return (shortcuts.sticks >> (b - 28)) & 1;
    unsigned bit = b - 4 + (b >= 23);
    return (r[8 + bit / 8] >> (bit % 8)) & 1;
}
static void add_key(uint8_t keys[8], uint8_t modifiers, uint8_t key)
{
    keys[0] |= modifiers;
    if (!key || (keys[2] == 1 && keys[7] == 1)) return;
    for (unsigned i = 2; i < 8; i++)
        if (keys[i] == key) return;
    if (keys[7]) {
        memset(keys + 2, 1, 6);
        return;
    }
    unsigned pos = 2;
    while (pos < 7 && keys[pos] && keys[pos] < key)
        ++pos;
    for (unsigned i = 7; i > pos; i--)
        keys[i] = keys[i - 1];
    keys[pos] = key;
}
static bool shortcut_edge(unsigned i, bool down, bool guarded, bool claimed, uint32_t now)
{
    unsigned bit = 1u << i;
    uint8_t *count = &shortcuts.taps[i];
    bool twice = double_slot(&slots[i]), partner = (double_partners & bit) != 0;
    if (claimed) shortcuts.claimed |= bit;
    if (shortcuts.claimed & bit) {
        if (!down) {
            shortcuts.claimed &= ~bit;
            *count = 0;
        }
        return false;
    }
    if (down && !(shortcuts.engaged & bit)) {
        if (!*count) {
            if (!guarded && !twice && !partner) return true;
            *count = 1;
            shortcuts.deadlines[i] = now + 250;
        } else if (guarded)
            *count = 2;
        else {
            *count = 0;
            return twice;
        }
    } else if ((!guarded || !down) && *count) {
        if (guarded && *count == 2) {
            *count = 0;
            return twice;
        }
        if ((guarded && !twice && !partner) || (int32_t)(now - shortcuts.deadlines[i]) >= 0) {
            *count = 0;
            return !twice;
        }
    }
    return false;
}
static bool shortcut_key_enabled(void)
{
    return product && (keyboard_at_attach || wake_at_attach) &&
           (ds5_link_config()->keyboard || ds5_link_config()->wake);
}
static bool shortcut_wake_busy(void)
{
    return wake_key.remaining || wake_key.down || wake_key.signalled || wake_key.count_press;
}
void ds5_usb_shortcut_input(const uint8_t *r)
{
    if (!slot_mask || !ds5_usb_native_current() || !tud_ready() || reconnect || shortcut_wake_busy()) return;
    uint32_t now = tusb_time_millis_api();
    if (shortcuts.learning && now - shortcuts.learn_start < 5000u) return;
    shortcuts.learning = false;
    unsigned previous_sticks = shortcuts.sticks;
    const int deflections[] = {128 - r[2], r[2] - 128, 128 - r[1], r[1] - 128,
                               128 - r[4], r[4] - 128, 128 - r[3], r[3] - 128};
    for (unsigned d = 0; d < 8; d++) {
        unsigned bit = 1u << d;
        if (deflections[d] >= ((shortcuts.sticks & bit) ? 56 : 80))
            shortcuts.sticks |= bit;
        else
            shortcuts.sticks &= ~bit;
    }
    /* Gyro and touch samples often change with every report. Only physical
     * buttons, stick threshold crossings and pending tap deadlines matter here. */
    uint32_t buttons = r[8] | ((uint32_t)r[9] << 8) | ((uint32_t)r[10] << 16);
    if (shortcuts.previous_valid && !shortcuts.tap_waiting && shortcuts.previous_buttons == buttons &&
        previous_sticks == shortcuts.sticks) {
        if (shortcut_work) service_shortcuts(now);
        return;
    }
    shortcuts.previous_valid = true;
    shortcuts.previous_buttons = buttons;
    shortcuts.tap_waiting = false;
    uint16_t pulses = 0, down = 0, modifiers = 0;
    uint64_t chords = 0, claimed = 0;
    memset(shortcuts.held, 0, 8);
    for (unsigned i = 0; i < SLOT_COUNT; i++) {
        unsigned bit = 1u << i;
        const struct shortcut_slot *s = &slots[i];
        if (!(slot_mask & bit) || (s->action == KEY && !shortcut_key_enabled()) ||
            (s->action == MEDIA && !(keyboard_at_attach && ds5_link_config()->keyboard)))
            continue;
        bool a = shortcut_pressed(r, s->a), b = tap_slot(s) || shortcut_pressed(r, s->b);
        if (s->flags & HOLD) {
            if (a && b) add_key(shortcuts.held, s->payload[0], s->payload[1]);
            continue;
        }
        uint64_t buttons = UINT64_C(1) << s->a;
        if (!tap_slot(s)) {
            buttons |= UINT64_C(1) << s->b;
            chords |= buttons;
            if (a && b) claimed |= buttons;
        }
        if (s->flags & MOD_HOLD) {
            if (a && (b || (shortcuts.mod_hold & bit))) {
                modifiers |= bit;
                claimed |= buttons;
                add_key(shortcuts.held, s->payload[0], b ? s->payload[1] : 0);
            }
        } else {
            pulses |= bit;
            if (a && b) down |= bit;
        }
    }
    for (unsigned i = 0; i < SLOT_COUNT; i++)
        if (pulses & (1u << i)) {
            uint64_t button = UINT64_C(1) << slots[i].a;
            bool guarded = tap_slot(&slots[i]) && (chords & button);
            if (shortcut_edge(i, down & (1u << i), guarded, guarded && (claimed & button), now))
                shortcuts.pending |= 1u << i;
            shortcuts.tap_waiting |= shortcuts.taps[i] != 0;
        }
    shortcuts.mod_hold = modifiers;
    shortcuts.engaged = down;
    shortcuts.claimed &= pulses;
    shortcuts.pending &= pulses;
    service_shortcuts(now);
}
static void service_shortcuts(uint32_t now)
{
    if (!ds5_usb_native_current() || !tud_ready() || reconnect || shortcut_wake_busy()) return;
    shortcut_work = true;
    if (shortcuts.phase == PULSE_HOLD && now - shortcuts.pulse_ms >= 30) shortcuts.phase = PULSE_UP;
    if (shortcuts.pending) {
        for (unsigned i = 0; i < SLOT_COUNT; i++)
            if (shortcuts.pending & (1u << i)) {
                const struct shortcut_slot *s = &slots[i];
                if (s->action == DISCONNECT_PAD) {
                    if (!ds5_nano_request_disconnect()) continue;
                } else {
                    uint8_t instance = s->action == KEY ? keyboard_instance() : MOUSE_INSTANCE;
                    if (shortcuts.phase != PULSE_NONE || !tud_hid_n_ready(instance)) continue;
                    shortcuts.pulse[0] = s->action;
                    memcpy(shortcuts.pulse + 1, s->payload, 2);
                    shortcuts.phase = PULSE_DOWN;
                }
                shortcuts.pending &= ~(1u << i);
                break;
            }
    }
    uint8_t key[8], media[2] = {0};
    memcpy(key, shortcuts.held, sizeof(key));
    bool pulsing = shortcuts.phase == PULSE_DOWN || shortcuts.phase == PULSE_HOLD;
    if (pulsing) {
        if (shortcuts.pulse[0] == KEY)
            add_key(key, shortcuts.pulse[1], shortcuts.pulse[2]);
        else
            memcpy(media, shortcuts.pulse + 1, 2);
    }
    /* A cancelled press may have failed before the host ever saw it. */
    if (!shortcuts.key_flight && !shortcuts.key_ack[0] && !shortcuts.key_ack[2]) shortcuts.key_clear = false;
    if (!shortcuts.media_flight && !shortcuts.media_ack[0] && !shortcuts.media_ack[1])
        shortcuts.media_clear = false;
    if (shortcuts.key_clear || !shortcut_key_enabled()) memset(key, 0, 8);
    if (shortcuts.media_clear || !ds5_link_config()->keyboard) memset(media, 0, 2);
    bool idle = slot_mask && wake_key.idle_rate && now - wake_key.last_ms >= 4u * wake_key.idle_rate;
    if ((keyboard_at_attach || wake_at_attach) && !shortcuts.key_flight && !wake_key.in_flight &&
        (memcmp(key, shortcuts.key_ack, 8) || idle) && tud_hid_n_ready(keyboard_instance()))
        shortcuts.key_flight = tud_hid_n_report(keyboard_instance(), 0, key, 8);
    if (keyboard_at_attach && !shortcuts.media_flight &&
        (memcmp(media, shortcuts.media_ack, 2) ||
         (mouse_idle && now - shortcuts.media_ms >= 4u * mouse_idle)) &&
        tud_hid_n_ready(MOUSE_INSTANCE))
        shortcuts.media_flight = tud_hid_n_report(MOUSE_INSTANCE, 1, media, 2);
    bool delivered =
        shortcuts.pulse[0] == KEY
            ? !shortcuts.key_clear && !shortcuts.key_flight && !memcmp(key, shortcuts.key_ack, 8)
            : !shortcuts.media_clear && !shortcuts.media_flight && !memcmp(media, shortcuts.media_ack, 2);
    if (delivered && shortcuts.phase == PULSE_DOWN) {
        shortcuts.phase = PULSE_HOLD;
        shortcuts.pulse_ms = now;
    } else if (delivered && shortcuts.phase == PULSE_UP)
        shortcuts.phase = PULSE_NONE;
    if (!shortcuts.pending && shortcuts.phase == PULSE_NONE && !shortcuts.key_flight &&
        !shortcuts.media_flight && !(slot_mask && wake_key.idle_rate) &&
        !(keyboard_at_attach && mouse_idle) && !memcmp(key, shortcuts.key_ack, 8) &&
        !memcmp(media, shortcuts.media_ack, 2))
        shortcut_work = false;
}
/* A failed USB transaction leaves the acknowledged state untouched for retry. */
static void shortcut_complete(bool keyboard, const uint8_t *report)
{
    if (keyboard) {
        shortcuts.key_flight = false;
        memcpy(shortcuts.key_ack, report, 8);
        wake_key.last_ms = tusb_time_millis_api();
    } else {
        shortcuts.media_flight = false;
        memcpy(shortcuts.media_ack, report + 1, 2);
        shortcuts.media_ms = tusb_time_millis_api();
    }
    service_shortcuts(tusb_time_millis_api());
}
