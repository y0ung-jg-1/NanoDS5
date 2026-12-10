/* Touch settings screen of the standalone DS5 bridge (ui.h).
 *
 * Everything is drawn into a cached canvas laid out like the LCD buffers
 * (logical column x is 240 words, y running downwards from the end). A
 * change queues the screen area it touches; each ui_service() call then
 * works for about FRAME_BUDGET_US: it redraws queued areas a slice at a
 * time, or copies canvas columns into the LCD back buffer, which is
 * uncached, and presents it. The bridge loop keeps serving USB and
 * Bluetooth in between. Each LCD buffer keeps its own list of canvas
 * areas it does not show yet. */
#include <string.h>
#include "ui.h"

struct ui_glyph { uint32_t code, offset; uint8_t w, h; int8_t dx, dy; uint8_t adv; };
struct ui_font { const struct ui_glyph *glyph; unsigned count; const uint8_t *bits; unsigned line; };
#include "ui_font.h"
#define BIG(s) s   /* ui_font.py also bakes these characters at the large size */

enum { W = 432, H = 240, SIDE = 84, CX = SIDE, CW = W - SIDE, TAB_H = 40, ROW_H = 52 };
enum { FRAME_BUDGET_US = 60, SAVE_DELAY_MS = 1000, REENUM_DELAY_MS = 1500, LIGHT_GAP_MS = 60 };
/* A lift counts once the panel has reported no finger for RELEASE_MS: it
 * sometimes drops a contact for a report or two during a press. A held
 * stepper repeats after REPEAT_DELAY_MS. */
enum { RELEASE_MS = 40, REPEAT_DELAY_MS = 450, REPEAT_MS = 110 };

#define C_BG     0xff0e1318u
#define C_SIDE   0xff151b21u
#define C_TABSEL 0xff1f2830u
#define C_LINE   0xff1f2730u
#define C_CTRL   0xff242d36u
#define C_PRESS  0xff36434fu
#define C_ACCENT 0xff2f7fe8u
#define C_TEXT   0xffe6ebf0u
#define C_DIM    0xff8794a1u
#define C_GOOD   0xff3cc46au
#define C_WARN   0xffe8a838u
#define C_BAD    0xffe5534bu
#define C_BLUE   0xff4f95f0u

/* ---- canvas ---------------------------------------------------------- */

static uint32_t canvas[W * H];
static int clip_x0, clip_y0, clip_x1 = W, clip_y1 = H;
struct rect { int x0, y0, x1, y1; };
enum { PEND_MAX = 8, QUEUE_MAX = 16, SLICE_PX = 1536 };
/* per LCD buffer: canvas areas it does not show yet */
static struct { struct rect r[PEND_MAX]; unsigned n; } pend[2];
static uint32_t *fb_seen[2];
/* canvas areas to draw again */
static struct rect queue[QUEUE_MAX];
static unsigned queued;

static inline uint32_t *at(int x, int y) { return canvas + x * H + (H - 1 - y); }
static void clip(int x0, int y0, int x1, int y1)
{
    clip_x0 = x0 < 0 ? 0 : x0; clip_y0 = y0 < 0 ? 0 : y0;
    clip_x1 = x1 > W ? W : x1; clip_y1 = y1 > H ? H : y1;
}
/* clamp a box to the clip; false when nothing is left */
static bool box(int *x0, int *y0, int *x1, int *y1)
{
    if (*x0 < clip_x0) *x0 = clip_x0;
    if (*y0 < clip_y0) *y0 = clip_y0;
    if (*x1 > clip_x1) *x1 = clip_x1;
    if (*y1 > clip_y1) *y1 = clip_y1;
    return *x0 < *x1 && *y0 < *y1;
}
static bool covers(struct rect a, struct rect b)
{
    return a.x0 <= b.x0 && a.y0 <= b.y0 && a.x1 >= b.x1 && a.y1 >= b.y1;
}
/* Add r to a short list: skip it when covered, drop what it covers, and
 * merge everything into one box when the list is full. */
static void add_rect(struct rect *list, unsigned *n, unsigned max, struct rect r)
{
    unsigned k = 0;
    for (unsigned i = 0; i < *n; ++i) if (covers(list[i], r)) return;
    for (unsigned i = 0; i < *n; ++i) if (!covers(r, list[i])) list[k++] = list[i];
    if (k == max) {
        for (unsigned i = 0; i < k; ++i) {
            if (list[i].x0 < r.x0) r.x0 = list[i].x0;
            if (list[i].y0 < r.y0) r.y0 = list[i].y0;
            if (list[i].x1 > r.x1) r.x1 = list[i].x1;
            if (list[i].y1 > r.y1) r.y1 = list[i].y1;
        }
        k = 0;
    }
    list[k++] = r;
    *n = k;
}
static void mark(struct rect r)
{
    for (unsigned b = 0; b < 2; ++b) add_rect(pend[b].r, &pend[b].n, PEND_MAX, r);
}
static void ui_dirty(int x0, int y0, int x1, int y1)
{
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > W) x1 = W;
    if (y1 > H) y1 = H;
    if (x0 < x1 && y0 < y1) add_rect(queue, &queued, QUEUE_MAX, (struct rect){x0, y0, x1, y1});
}
static void fill(int x0, int y0, int x1, int y1, uint32_t c)
{
    if (!box(&x0, &y0, &x1, &y1)) return;
    for (int x = x0; x < x1; ++x) {
        uint32_t *p = at(x, y1 - 1);
        for (int n = y1 - y0; n > 0; --n) *p++ = c;
    }
}
static inline uint32_t mix(uint32_t d, uint32_t s, unsigned a)   /* a: 0..15 */
{
    if (a >= 15) return s;
    uint32_t k = a * 17, j = 256 - k;
    uint32_t rb = ((s & 0xff00ffu) * k + (d & 0xff00ffu) * j) >> 8 & 0xff00ffu;
    uint32_t g = ((s & 0xff00u) * k + (d & 0xff00u) * j) >> 8 & 0xff00u;
    return 0xff000000u | rb | g;
}
/* blend one pixel the caller has clipped */
static inline void put(int x, int y, uint32_t c, unsigned a)
{
    uint32_t *p = at(x, y);
    *p = mix(*p, c, a);
}
/* Coverage 0..15 by a disc of radius r centred on a pixel corner (cx, cy),
 * distances in half pixels, the edge ramp spread over one pixel. */
struct circle { int cx2, cy2, in, out, inv; };
static struct circle circle(int cx, int cy, int r)
{
    int R = 2 * r;
    struct circle k = {2 * cx, 2 * cy, (R - 1) * (R - 1), (R + 1) * (R + 1), 0};
    k.inv = (15 << 16) / (k.out - k.in);
    return k;
}
static inline unsigned cover(const struct circle *k, int x, int y)
{
    int X = 2 * x + 1 - k->cx2, Y = 2 * y + 1 - k->cy2, d = X * X + Y * Y;
    if (d <= k->in) return 15;
    if (d >= k->out) return 0;
    return (unsigned)((k->out - d) * k->inv >> 16);
}
static void disc(int cx, int cy, int r, uint32_t c)
{
    int x0 = cx - r, y0 = cy - r, x1 = cx + r, y1 = cy + r;
    if (!box(&x0, &y0, &x1, &y1)) return;
    struct circle k = circle(cx, cy, r);
    for (int y = y0; y < y1; ++y)
        for (int x = x0; x < x1; ++x) {
            unsigned a = cover(&k, x, y);
            if (a) put(x, y, c, a);
        }
}
static void ring(int cx, int cy, int r, int width, uint32_t c)
{
    int x0 = cx - r, y0 = cy - r, x1 = cx + r, y1 = cy + r;
    if (!box(&x0, &y0, &x1, &y1)) return;
    struct circle o = circle(cx, cy, r), i = circle(cx, cy, r - width);
    for (int y = y0; y < y1; ++y)
        for (int x = x0; x < x1; ++x) {
            int a = (int)cover(&o, x, y) - (int)cover(&i, x, y);
            if (a > 0) put(x, y, c, (unsigned)a);
        }
}
/* Anti-aliased segment, every coordinate in 1/16 pixel, r its half width. */
static void segment(int x0, int y0, int x1, int y1, int r, uint32_t c)
{
    int dx = x1 - x0, dy = y1 - y0, len2 = dx * dx + dy * dy;
    int in = r > 8 ? (r - 8) * (r - 8) : 0, out = (r + 8) * (r + 8);
    int bx0 = ((x0 < x1 ? x0 : x1) - r) / 16 - 1, bx1 = ((x0 > x1 ? x0 : x1) + r) / 16 + 2;
    int by0 = ((y0 < y1 ? y0 : y1) - r) / 16 - 1, by1 = ((y0 > y1 ? y0 : y1) + r) / 16 + 2;
    if (!box(&bx0, &by0, &bx1, &by1)) return;
    for (int y = by0; y < by1; ++y)
        for (int x = bx0; x < bx1; ++x) {
            int px = x * 16 + 8 - x0, py = y * 16 + 8 - y0, t = px * dx + py * dy, ex = px, ey = py;
            if (t >= len2) { ex = px - dx; ey = py - dy; }
            else if (t > 0) { ex = px - dx * t / len2; ey = py - dy * t / len2; }
            int d = ex * ex + ey * ey;
            if (d < out) put(x, y, c, d <= in ? 15u : (unsigned)((out - d) * 15 / (out - in)));
        }
}
/* chevron pointing right (dir 1) or left (-1), h pixels high */
static void chevron(int cx, int cy, int h, int dir, uint32_t c)
{
    int x0 = cx * 16 - dir * h * 4, x1 = cx * 16 + dir * h * 4, y = cy * 16;
    segment(x0, y - h * 8, x1, y, 20, c);
    segment(x1, y, x0, y + h * 8, 20, c);
}
static void plus_minus(int cx, int cy, bool plus, uint32_t c)
{
    fill(cx - 7, cy - 1, cx + 7, cy + 1, c);
    if (plus) fill(cx - 1, cy - 7, cx + 1, cy + 7, c);
}
static void corner(int bx, int by, int cx, int cy, int r, uint32_t c)
{
    int x0 = bx, y0 = by, x1 = bx + r, y1 = by + r;
    if (!box(&x0, &y0, &x1, &y1)) return;
    struct circle k = circle(cx, cy, r);
    for (int y = y0; y < y1; ++y)
        for (int x = x0; x < x1; ++x) {
            unsigned a = cover(&k, x, y);
            if (a) put(x, y, c, a);
        }
}
static void rrect(int x0, int y0, int x1, int y1, int r, uint32_t c)
{
    if (2 * r > x1 - x0) r = (x1 - x0) / 2;
    if (2 * r > y1 - y0) r = (y1 - y0) / 2;
    fill(x0 + r, y0, x1 - r, y1, c);
    fill(x0, y0 + r, x0 + r, y1 - r, c);
    fill(x1 - r, y0 + r, x1, y1 - r, c);
    if (r <= 0) return;
    corner(x0, y0, x0 + r, y0 + r, r, c);
    corner(x1 - r, y0, x1 - r, y0 + r, r, c);
    corner(x0, y1 - r, x0 + r, y1 - r, r, c);
    corner(x1 - r, y1 - r, x1 - r, y1 - r, r, c);
}

/* ---- text ------------------------------------------------------------ */

static uint32_t next_code(const char **s)
{
    const uint8_t *p = (const uint8_t *)*s;
    uint32_t c = *p++;
    if (c >= 0xf0) { c = (c & 7) << 18 | (p[0] & 63u) << 12 | (p[1] & 63u) << 6 | (p[2] & 63u); p += 3; }
    else if (c >= 0xe0) { c = (c & 15) << 12 | (p[0] & 63u) << 6 | (p[1] & 63u); p += 2; }
    else if (c >= 0xc0) { c = (c & 31) << 6 | (p[0] & 63u); p += 1; }
    *s = (const char *)p;
    return c;
}
static const struct ui_glyph *glyph(const struct ui_font *f, uint32_t code)
{
    unsigned lo = 0, hi = f->count;
    while (lo < hi) {
        unsigned mid = (lo + hi) / 2;
        if (f->glyph[mid].code < code) lo = mid + 1;
        else hi = mid;
    }
    return lo < f->count && f->glyph[lo].code == code ? &f->glyph[lo] : NULL;
}
static int text_w(const struct ui_font *f, const char *s)
{
    int w = 0;
    while (*s) {
        const struct ui_glyph *g = glyph(f, next_code(&s));
        if (g) w += g->adv;
    }
    return w;
}
/* y is the top of the line box; returns the pen position after the text */
static int text(const struct ui_font *f, int x, int y, const char *s, uint32_t c)
{
    while (*s) {
        const struct ui_glyph *g = glyph(f, next_code(&s));
        if (!g) continue;
        const uint8_t *bits = f->bits + g->offset;
        unsigned stride = (g->w + 1u) / 2;
        int gx = x + g->dx, gy = y + g->dy, x0 = gx, y0 = gy, x1 = gx + g->w, y1 = gy + g->h;
        x += g->adv;
        if (!box(&x0, &y0, &x1, &y1)) continue;
        for (int py = y0; py < y1; ++py) {
            const uint8_t *row = bits + (py - gy) * stride;
            for (int px = x0; px < x1; ++px) {
                unsigned q = (unsigned)(px - gx), a = row[q / 2] >> (q & 1) * 4 & 15u;
                if (a) put(px, py, c, a);
            }
        }
    }
    return x;
}
static void text_mid(const struct ui_font *f, int x0, int x1, int y0, int y1, const char *s, uint32_t c)
{
    text(f, x0 + (x1 - x0 - text_w(f, s)) / 2, y0 + (y1 - y0 - (int)f->line) / 2, s, c);
}
static void text_right(const struct ui_font *f, int x1, int y0, int y1, const char *s, uint32_t c)
{
    text(f, x1 - text_w(f, s), y0 + (y1 - y0 - (int)f->line) / 2, s, c);
}
static char *fmt_uint(char *p, unsigned v)
{
    char tmp[10];
    int n = 0;
    do tmp[n++] = (char)('0' + v % 10); while (v /= 10);
    while (n) *p++ = tmp[--n];
    *p = 0;
    return p;
}
static char *append(char *p, const char *s)
{
    while (*s) *p++ = *s++;
    *p = 0;
    return p;
}
static char *fmt_db(char *p, int v)
{
    if (v > 0) *p++ = '+';
    else if (v < 0) { *p++ = '-'; v = -v; }
    return append(fmt_uint(p, (unsigned)v), " dB");
}

/* ---- settings -------------------------------------------------------- */

enum field {
    F_NONE, F_POLL, F_MOUSE, F_SPEED, F_ACCEL, F_SCROLL, F_INVERT, F_TAP, F_KEYBOARD,
    F_SPEAKER, F_MIC, F_HAPTIC, F_SPK_GAIN, F_VOLLOCK, F_PACKET, F_BUFFER,
    F_TRIG_RED, F_IDLE, F_DOCK_DISC, F_DOCK_SLEEP, F_WAKE, F_CONTROLLER,
    F_SIGNAL, F_SCREEN_OFF, F_CHARGE_LIM, F_IPOD_BATT,
    F_RED, F_GREEN, F_BLUE, F_MAP_SRC, F_MAP_DST, F_LEFT, F_RIGHT,
    A_PAIR, A_DISCONNECT, A_EXIT, A_REMAP, A_BACK, A_MAP_RESET,
};

static struct ui_settings st;
static unsigned map_src = 11;   /* Triangle */
static bool cfg_pending, save_due, reenum_due, light_due, preset_due;
static uint32_t save_at, reenum_at, light_at;

static const char *const key_name[28] = {
    "上", "右上", "右", "右下", "下", "左下", "左", "左上", "方块", "叉", "圆圈", "三角",
    "L1", "R1", "L2", "R2", "创建", "选项", "L3", "R3", "PS", "触摸板", "静音",
    "左功能键", "右功能键", "左背键", "右背键", "禁用",
};
static const uint8_t idle_steps[] = {0, 5, 10, 15, 20, 30, 45, 60};
static const uint16_t screen_timeout_s[6] = {0, 30, 60, 120, 300, 600};
static const char *const screen_timeout_label[6] = {"关闭", "30 秒", "1 分钟", "2 分钟", "5 分钟", "10 分钟"};

/* haptics gain 1.0 .. 2.0 (IEEE single, little endian) in tenths above 1 */
static unsigned haptic_tenths(void)
{
    uint32_t bits;
    memcpy(&bits, st.config.gain_le, sizeof(bits));
    if (bits >= 0x40000000u) return 10;
    if (bits <= 0x3f800000u) return 0;
    return ((bits & 0x7fffffu) * 10u + 0x400000u) >> 23;
}
static int get(unsigned f)
{
    const struct ds5_config_wire *c = &st.config;
    switch (f) {
    case F_POLL: return c->poll;
    case F_MOUSE: return c->mouse;
    case F_SPEED: return c->speed;
    case F_ACCEL: return c->accel;
    case F_SCROLL: return c->scroll;
    case F_INVERT: return c->invert;
    case F_TAP: return !c->tap_disable;
    case F_KEYBOARD: return c->keyboard;
    case F_SPEAKER: return c->speaker;
    case F_MIC: return c->mic;
    case F_HAPTIC: return (int)haptic_tenths();
    case F_SPK_GAIN: return c->speaker_gain;
    case F_VOLLOCK: return c->volume_lock;
    case F_PACKET: return c->packet;
    case F_BUFFER: return c->buffer;
    case F_TRIG_RED: return c->trigger;
    case F_IDLE: return c->inactive_minutes;
    case F_DOCK_DISC: return c->disconnect_dock;
    case F_DOCK_SLEEP: return c->sleep_dock;
    case F_WAKE: return c->wake;
    case F_CONTROLLER: return c->controller == 2 ? 0 : c->controller + 1;   /* follow, standard, Edge */
    case F_SIGNAL: return st.signal_db ? 1 : 0;
    case F_SCREEN_OFF: return st.screen_timeout;
    case F_CHARGE_LIM: return st.charge_limit ? 1 : 0;
    case F_RED: return (int)(st.rgb >> 16 & 255);
    case F_GREEN: return (int)(st.rgb >> 8 & 255);
    case F_BLUE: return (int)(st.rgb & 255);
    case F_MAP_SRC: return (int)map_src;
    case F_MAP_DST: return st.remap[map_src];
    default: return 0;
    }
}
static void schedule_save(void) { save_due = true; save_at = uib_ms() + SAVE_DELAY_MS; }
static void schedule_reenum(void) { reenum_due = true; reenum_at = uib_ms() + REENUM_DELAY_MS; }
static void set(unsigned f, int v)
{
    struct ds5_config_wire *c = &st.config;
    bool reenum = false;
    switch (f) {
    case F_POLL: reenum = c->poll != v; c->poll = (uint8_t)v; break;
    case F_MOUSE: reenum = !c->mouse != !v; c->mouse = (uint8_t)v; break;
    case F_SPEED: c->speed = (uint8_t)v; break;
    case F_ACCEL: c->accel = (uint8_t)v; break;
    case F_SCROLL: c->scroll = (uint8_t)v; break;
    case F_INVERT: c->invert = (uint8_t)v; break;
    case F_TAP: c->tap_disable = (uint8_t)!v; break;
    case F_KEYBOARD: reenum = c->keyboard != v; c->keyboard = (uint8_t)v; break;
    case F_SPEAKER: c->speaker = (uint8_t)v; break;
    case F_MIC: c->mic = (uint8_t)v; break;
    case F_HAPTIC: {
        uint32_t bits = v >= 10 ? 0x40000000u : 0x3f800000u + (((uint32_t)v << 23) + 5u) / 10u;
        memcpy(c->gain_le, &bits, sizeof(bits));
        break;
    }
    case F_SPK_GAIN: c->speaker_gain = (uint8_t)v; break;
    case F_VOLLOCK: c->volume_lock = (uint8_t)v; break;
    case F_PACKET: c->packet = (uint8_t)v; break;
    case F_BUFFER: c->buffer = (uint8_t)v; break;
    case F_TRIG_RED: c->trigger = (uint8_t)v; break;
    case F_IDLE: c->inactive_minutes = (uint8_t)v; break;
    case F_DOCK_DISC: c->disconnect_dock = (uint8_t)v; break;
    case F_DOCK_SLEEP: c->sleep_dock = (uint8_t)v; break;
    case F_WAKE: reenum = c->wake != v; c->wake = (uint8_t)v; break;
    case F_CONTROLLER: {
        uint8_t m = v == 0 ? 2 : (uint8_t)(v - 1);
        reenum = c->controller != m;
        c->controller = m;
        break;
    }
    case F_SIGNAL: st.signal_db = (uint8_t)(v != 0); schedule_save(); return;
    case F_SCREEN_OFF: st.screen_timeout = (uint8_t)v; schedule_save(); return;
    case F_CHARGE_LIM: st.charge_limit = (uint8_t)(v != 0); uib_set_charge_limit(st.charge_limit != 0); schedule_save(); return;
    case F_RED: st.rgb = (st.rgb & 0x00ffffu) | (uint32_t)v << 16; light_due = true; schedule_save(); return;
    case F_GREEN: st.rgb = (st.rgb & 0xff00ffu) | (uint32_t)v << 8; light_due = true; schedule_save(); return;
    case F_BLUE: st.rgb = (st.rgb & 0xffff00u) | (uint32_t)v; light_due = true; schedule_save(); return;
    case F_MAP_SRC: map_src = (unsigned)v; return;
    case F_MAP_DST: st.remap[map_src] = (uint8_t)v; uib_remap(st.remap); schedule_save(); return;
    default: return;
    }
    cfg_pending = true;
    if (reenum) schedule_reenum();
    schedule_save();
}
/* stepper: the next value in direction dir (+1 / -1), or v at the end */
static int step(unsigned f, int v, int dir)
{
    int lo = 0, hi = 0, inc = 1;
    switch (f) {
    case F_SPEED: case F_SCROLL: lo = 1; hi = 20; break;
    case F_ACCEL: case F_HAPTIC: case F_TRIG_RED: hi = 10; break;
    case F_SPK_GAIN: hi = 7; break;
    case F_SCREEN_OFF: hi = 5; break;
    case F_BUFFER: lo = 16; hi = 128; inc = 8; break;
    case F_MAP_SRC: hi = 26; break;
    case F_MAP_DST: hi = 27; break;
    case F_IDLE: {
        unsigned n = sizeof(idle_steps);
        if (dir > 0) { for (unsigned i = 0; i < n; ++i) if (idle_steps[i] > v) return idle_steps[i]; return v; }
        for (unsigned i = n; i--;) if (idle_steps[i] < v) return idle_steps[i];
        return v;
    }
    default: return v;
    }
    if (f == F_MAP_SRC || f == F_MAP_DST) return (v + dir + hi + 1) % (hi + 1);   /* wraps */
    v += dir * inc;
    if (f == F_BUFFER && dir > 0 && v % inc) v -= v % inc;
    return v < lo ? lo : v > hi ? hi : v;
}
static void value_text(unsigned f, int v, char *out)
{
    switch (f) {
    case F_HAPTIC: {
        char *p = fmt_uint(out, 1 + (unsigned)v / 10);
        *p++ = '.';
        p = fmt_uint(p, (unsigned)v % 10);
        append(p, "×");
        return;
    }
    case F_TRIG_RED: if (!v) { append(out, "自动"); return; } break;
    case F_IDLE: if (!v) { append(out, "关闭"); return; } append(fmt_uint(out, (unsigned)v), " 分钟"); return;
    case F_SCREEN_OFF: append(out, screen_timeout_label[v < 0 ? 0 : v > 5 ? 5 : v]); return;
    case F_MAP_SRC: case F_MAP_DST: append(out, key_name[v]); return;
    default: break;
    }
    fmt_uint(out, (unsigned)v);
}

/* ---- views ----------------------------------------------------------- */

enum kind { K_SEG, K_STEP, K_TOGGLE, K_INFO, K_BUTTON, K_NAV, K_BACK, K_HEAD, K_STICK, K_TRIG, K_STATS,
            K_SWATCH, K_SLIDER, K_PRESET };
struct row {
    uint8_t kind, field;
    const char *label;
    const char *const *opt;
    uint8_t n;
    int16_t x, y, w, h;     /* content coordinates; h 0: a full-width list row */
};
#define OPTS(a) a, (uint8_t)(sizeof(a) / sizeof(a[0]))
static const char *const o_play[] = {"自动", "扬声器", "耳机", "关闭"};
static const char *const o_mic[] = {"自动", "内置", "耳麦", "关闭"};
static const char *const o_lock[] = {"关闭", "游戏", "系统"};
static const char *const o_packet[] = {"双帧", "单帧"};
static const char *const o_poll[] = {"250", "500", "1000", "实时"};
static const char *const o_mouse[] = {"关闭", "共享", "鼠标"};
static const char *const o_ctrl[] = {"跟随", "标准", "Edge"};
static const char *const o_signal[] = {"信号条", "dB"};
static const char *const o_preset[] = {"关闭", "阻力", "段落", "振动", "弓弦", "律动", "连发"};

static struct row v_status[] = {
    {K_HEAD, 0, NULL, NULL, 0, 0, 0, CW, 60},
    {K_STICK, F_LEFT, NULL, NULL, 0, 0, 60, 118, 116},
    {K_STICK, F_RIGHT, NULL, NULL, 0, 118, 60, 118, 116},
    {K_TRIG, 0, NULL, NULL, 0, 236, 60, 112, 116},
    {K_STATS, 0, NULL, NULL, 0, 0, 176, CW, 64},
};
static struct row v_light[] = {
    {K_SWATCH, 0, NULL, NULL, 0, 0, 0, CW, 106},
    {K_SLIDER, F_RED, "红", NULL, 0, 0, 106, CW, 44},
    {K_SLIDER, F_GREEN, "绿", NULL, 0, 0, 150, CW, 44},
    {K_SLIDER, F_BLUE, "蓝", NULL, 0, 0, 194, CW, 44},
};
static struct row v_trigger[] = {
    {K_PRESET, 0, NULL, OPTS(o_preset), 0, 0, CW, 128},
    {K_STEP, F_TRIG_RED, "力度衰减", NULL, 0, 0, 128, CW, ROW_H},
};
static struct row v_audio[] = {
    {K_SEG, F_SPEAKER, "播放", OPTS(o_play), 0, 0, 0, 0},
    {K_SEG, F_MIC, "麦克风", OPTS(o_mic), 0, 0, 0, 0},
    {K_STEP, F_HAPTIC, "触觉强度", NULL, 0, 0, 0, 0, 0},
    {K_STEP, F_SPK_GAIN, "扬声器增益", NULL, 0, 0, 0, 0, 0},
    {K_SEG, F_VOLLOCK, "音量锁", OPTS(o_lock), 0, 0, 0, 0},
    {K_SEG, F_PACKET, "音频分包", OPTS(o_packet), 0, 0, 0, 0},
    {K_STEP, F_BUFFER, "音频缓冲", NULL, 0, 0, 0, 0, 0},
};
static struct row v_input[] = {
    {K_SEG, F_POLL, "USB 轮询", OPTS(o_poll), 0, 0, 0, 0},
    {K_SEG, F_MOUSE, "触摸板", OPTS(o_mouse), 0, 0, 0, 0},
    {K_STEP, F_SPEED, "指针速度", NULL, 0, 0, 0, 0, 0},
    {K_STEP, F_ACCEL, "指针加速", NULL, 0, 0, 0, 0, 0},
    {K_STEP, F_SCROLL, "滚动速度", NULL, 0, 0, 0, 0, 0},
    {K_TOGGLE, F_INVERT, "反向滚动", NULL, 0, 0, 0, 0, 0},
    {K_TOGGLE, F_TAP, "轻点触摸板点击", NULL, 0, 0, 0, 0, 0},
    {K_TOGGLE, F_KEYBOARD, "键盘快捷键", NULL, 0, 0, 0, 0, 0},
    {K_NAV, A_REMAP, "按键映射", NULL, 0, 0, 0, 0, 0},
};
static struct row v_system[] = {
    {K_SEG, F_CONTROLLER, "USB 型号", OPTS(o_ctrl), 0, 0, 0, 0},
    {K_SEG, F_SIGNAL, "信号显示", OPTS(o_signal), 0, 0, 0, 0},
    {K_STEP, F_SCREEN_OFF, "自动熄屏", NULL, 0, 0, 0, 0, 0},
    {K_TOGGLE, F_CHARGE_LIM, "充电上限 80%", NULL, 0, 0, 0, 0, 0},
    {K_INFO, F_IPOD_BATT, "电池", NULL, 0, 0, 0, 0, 0},
    {K_STEP, F_IDLE, "空闲断开", NULL, 0, 0, 0, 0, 0},
    {K_TOGGLE, F_DOCK_DISC, "放上底座时断开", NULL, 0, 0, 0, 0, 0},
    {K_TOGGLE, F_DOCK_SLEEP, "放上底座时电脑休眠", NULL, 0, 0, 0, 0, 0},
    {K_TOGGLE, F_WAKE, "手柄唤醒电脑", NULL, 0, 0, 0, 0, 0},
    {K_BUTTON, A_PAIR, "配对新手柄", NULL, 0, 0, 0, 0, 0},
    {K_BUTTON, A_DISCONNECT, "断开手柄", NULL, 0, 0, 0, 0, 0},
    {K_BUTTON, A_EXIT, "返回 iPod", NULL, 0, 0, 0, 0, 0},
};
static struct row v_remap[] = {
    {K_BACK, A_BACK, "按键映射", NULL, 0, 0, 0, 0, 0},
    {K_STEP, F_MAP_SRC, "实体按键", NULL, 0, 0, 0, 0, 0},
    {K_STEP, F_MAP_DST, "映射为", NULL, 0, 0, 0, 0, 0},
    {K_BUTTON, A_MAP_RESET, "全部恢复默认", NULL, 0, 0, 0, 0, 0},
};
struct view { const char *tab; struct row *row; unsigned n; int height; };
#define VIEW(t, a) {t, a, sizeof(a) / sizeof(a[0]), 0}
static struct view views[] = {
    VIEW("状态", v_status), VIEW("灯条", v_light), VIEW("扳机", v_trigger),
    VIEW("音频", v_audio), VIEW("输入", v_input), VIEW("系统", v_system), VIEW(NULL, v_remap),
};
enum { V_STATUS, V_LIGHT, V_TRIGGER, V_AUDIO, V_INPUT, V_SYSTEM, V_REMAP, TABS = V_REMAP };
static unsigned view, tab;
static int scroll;

static const uint32_t swatch[10] = {
    0xb60000, 0xff2020, 0xff7a00, 0xffd000, 0x20d060, 0x00c8d8, 0x2060ff, 0x8a3cff, 0xffffff, 0x000000,
};

/* ---- live status ----------------------------------------------------- */

static enum ui_link link = UI_LINK_NO_HOST;
static const char *link_error;
static uint8_t input[64];
static bool have_input, enhanced, edge;
static uint32_t rate_ms, usb_sent, usb_hz, fast_ms;
static int rssi = -128;
static int stick_px[4];      /* LX LY RX RY in widget pixels */
static uint8_t trig_px[2], stick_press;
static int battery = -1;     /* percent, -1 unknown */
static uint8_t charge;
static struct ui_battery ipod_batt;

/* ---- touch & standby state -------------------------------------------- */

static int press_row = -1, press_part = -1;   /* press_row -2: the tab bar */
static bool touching, dragging, sliding, repeated;
static int t_x0, t_y0, t_x, t_y, scroll0;
static uint32_t press_ms, repeat_ms, seen_ms, exit_armed_ms;
static bool exit_armed;
static bool screen_on = true, wake_swallow;
static uint32_t active_ms, sleep_touch_ms;
enum { SLEEP_TOUCH_MS = 50 };

/* ---- redraw ----------------------------------------------------------- */

static struct { bool active; unsigned i, n; int x; struct rect r[PEND_MAX]; uint32_t *dst; } copy;
static int scroll_to;        /* where a drag wants the page; taken between frames */

static struct view *cur(void) { return &views[view]; }
static int max_scroll(void)
{
    int m = cur()->height - H;
    return m > 0 ? m : 0;
}
static struct rect row_rect(const struct row *r);
static bool part_rect(const struct row *r, int part, struct rect *o);
static void dirty_rect(struct rect r) { ui_dirty(r.x0, r.y0, r.x1, r.y1); }
static void redraw_content(void) { ui_dirty(CX, 0, W, H); }
static void redraw_row(unsigned i) { if (i < cur()->n) dirty_rect(row_rect(&cur()->row[i])); }
static void redraw_part(unsigned i, int part)
{
    struct rect p;
    if (i < cur()->n && part_rect(&cur()->row[i], part, &p)) ui_dirty(p.x0 - 6, p.y0 - 6, p.x1 + 6, p.y1 + 6);
}
static void redraw_field(unsigned f)
{
    for (unsigned i = 0; i < cur()->n; ++i)
        if (cur()->row[i].field == f) redraw_row(i);
}
static void redraw_kind(unsigned k)
{
    for (unsigned i = 0; i < cur()->n; ++i)
        if (cur()->row[i].kind == k) redraw_row(i);
}
/* press feedback: only the pressed part where a row has several */
static void redraw_press(int ri, int part)
{
    if (ri == -2) { ui_dirty(0, part * TAB_H, SIDE, (part + 1) * TAB_H); return; }
    if (ri < 0) return;
    switch (cur()->row[ri].kind) {
    case K_SEG: case K_STEP: case K_SWATCH: case K_PRESET: redraw_part((unsigned)ri, part); return;
    default: redraw_row((unsigned)ri); return;
    }
}
static void show(unsigned v)
{
    view = v;
    if (v < TABS) tab = v;
    scroll = scroll_to = 0;
    press_row = press_part = -1;
    exit_armed = false;
    ui_dirty(0, 0, W, H);
}

/* ---- row geometry ----------------------------------------------------- */

static struct rect row_rect(const struct row *r)
{
    int x = CX + r->x, y = r->y - scroll;
    return (struct rect){x, y, x + r->w, y + r->h};
}
static int seg_w(const struct row *r, unsigned i)
{
    int w = text_w(&ui_font_body, r->opt[i]) + 18;
    return w < 48 ? 48 : w;
}
static bool part_rect(const struct row *r, int part, struct rect *o)
{
    struct rect b = row_rect(r);
    int my = (b.y0 + b.y1) / 2;
    switch (r->kind) {
    case K_SEG: {
        if (part < 0 || part >= r->n) return false;
        int total = 0, x;
        for (unsigned i = 0; i < r->n; ++i) total += seg_w(r, i);
        x = b.x1 - 12 - total;
        for (int i = 0; i < part; ++i) x += seg_w(r, (unsigned)i);
        *o = (struct rect){x, my - 18, x + seg_w(r, (unsigned)part), my + 18};
        return true;
    }
    case K_STEP: {
        if (part < 0 || part > 1) return false;
        int x = part ? b.x1 - 12 - 46 : b.x1 - 12 - 46 - 96 - 46;
        *o = (struct rect){x, my - 18, x + 46, my + 18};
        return true;
    }
    case K_SWATCH: {
        if (part < 0 || part > 9) return false;
        int x = b.x0 + 14 + (part % 5) * 66, y = b.y0 + 12 + (part / 5) * 48;
        *o = (struct rect){x, y, x + 56, y + 38};
        return true;
    }
    case K_PRESET: {
        if (part < 0 || part > 6) return false;
        int col = part < 4 ? part : part - 4, x = b.x0 + (part < 4 ? 10 : 52) + col * 84;
        int y = b.y0 + (part < 4 ? 14 : 70);
        *o = (struct rect){x, y, x + 76, y + 46};
        return true;
    }
    case K_SLIDER:
        *o = (struct rect){b.x0 + 52, my - 4, b.x1 - 64, my + 4};
        return true;
    default:
        *o = b;
        return true;
    }
}

/* ---- drawing ---------------------------------------------------------- */

static void draw_sidebar(void)
{
    fill(0, 0, SIDE, H, C_SIDE);
    for (unsigned i = 0; i < TABS; ++i) {
        int y = (int)i * TAB_H;
        bool sel = i == tab, down = press_row == -2 && press_part == (int)i;
        if (sel || down) fill(0, y, SIDE, y + TAB_H, down ? C_PRESS : C_TABSEL);
        if (sel) fill(0, y + 8, 4, y + TAB_H - 8, C_ACCENT);
        text_mid(&ui_font_body, 0, SIDE, y, y + TAB_H, views[i].tab, sel ? C_TEXT : C_DIM);
    }
}
static void draw_label(const struct row *r, struct rect b)
{
    text(&ui_font_body, b.x0 + 14, (b.y0 + b.y1 - (int)ui_font_body.line) / 2, r->label, C_TEXT);
}
static void separator(struct rect b) { fill(b.x0 + 14, b.y1 - 1, b.x1, b.y1, C_LINE); }
static void draw_head(struct rect b)
{
    static const struct { const char *s; uint32_t c; } state[] = {
        [UI_LINK_ERROR] = {BIG("USB 不可用"), C_BAD},
        [UI_LINK_NO_HOST] = {BIG("等待电脑"), C_DIM},
        [UI_LINK_SEARCHING] = {BIG("正在寻找手柄"), C_WARN},
        [UI_LINK_WAKE] = {BIG("按 PS 键重连"), C_BLUE},
        [UI_LINK_IDLE] = {BIG("手柄空闲"), C_DIM},
        [UI_LINK_READING] = {BIG("正在连接"), C_WARN},
        [UI_LINK_CONNECTED] = {BIG("已连接"), C_GOOD},
    };
    int my = (b.y0 + b.y1) / 2;
    disc(b.x0 + 22, my, 6, state[link].c);
    text(&ui_font_big, b.x0 + 38, my - (int)ui_font_big.line / 2, state[link].s, C_TEXT);
    const char *right = link == UI_LINK_ERROR ? link_error :
                        link == UI_LINK_CONNECTED || link == UI_LINK_READING ?
                        (edge ? "DualSense Edge" : "DualSense") : NULL;
    if (right) text_right(&ui_font_body, b.x1 - 14, b.y0, b.y1, right, C_DIM);
    separator(b);
}
static void draw_stick(const struct row *r, struct rect b)
{
    int cx = (b.x0 + b.x1) / 2, cy = (b.y0 + b.y1) / 2, k = r->field == F_RIGHT;
    ring(cx, cy, 44, 2, C_CTRL);
    fill(cx - 36, cy, cx + 36, cy + 1, C_LINE);
    fill(cx, cy - 36, cx + 1, cy + 36, C_LINE);
    uint32_t c = !have_input ? C_CTRL : stick_press >> k & 1 ? C_TEXT : C_ACCENT;
    disc(cx + stick_px[2 * k], cy + stick_px[2 * k + 1], 8, c);
}
static void draw_trig(struct rect b)
{
    static const char *const name[2] = {"L2", "R2"};
    for (int k = 0; k < 2; ++k) {
        int x = b.x0 + 18 + k * 44, y0 = b.y0 + 30, y1 = b.y1 - 10;
        text_mid(&ui_font_body, x - 8, x + 34, b.y0 + 2, b.y0 + 28, name[k], C_DIM);
        rrect(x, y0, x + 26, y1, 6, C_CTRL);
        int h = (y1 - y0) * trig_px[k] / 255;
        if (h > 0 && have_input) {
            int saved = clip_y0;
            if (clip_y0 < y1 - h) clip_y0 = y1 - h;
            rrect(x, y0, x + 26, y1, 6, C_ACCENT);
            clip_y0 = saved;
        }
    }
}
static void draw_stats(struct rect b)
{
    char s[24];
    int my = (b.y0 + b.y1) / 2, x = b.x0 + 18;
    /* battery: body, cap, level */
    uint32_t lc = battery < 0 ? C_CTRL : charge == 1 || charge == 2 ? C_GOOD : battery <= 20 ? C_BAD : C_TEXT;
    rrect(x, my - 9, x + 34, my + 9, 3, C_DIM);
    rrect(x + 2, my - 7, x + 32, my + 7, 2, C_BG);
    fill(x + 34, my - 4, x + 37, my + 4, C_DIM);
    if (battery > 0) rrect(x + 3, my - 6, x + 3 + 28 * (battery > 100 ? 100 : battery) / 100, my + 6, 2, lc);
    if (battery >= 0) { fmt_uint(s, (unsigned)battery); append(s + strlen(s), "%"); }
    else append(s, "—");
    text(&ui_font_body, x + 46, my - (int)ui_font_body.line / 2, s, C_TEXT);
    /* signal: bars or signed dB relative to golden receive range */
    if (st.signal_db) {
        x = b.x0 + 132;
        uint32_t sc = C_DIM;
        if (!have_input || rssi == -128) {
            append(s, "— dB");
        } else {
            fmt_db(s, rssi);
            sc = rssi >= 0 ? C_GOOD : rssi >= -6 ? C_TEXT : rssi >= -12 ? C_WARN : C_BAD;
        }
        text(&ui_font_body, x, my - (int)ui_font_body.line / 2, s, sc);
    } else {
        x = b.x0 + 140;
        int bars = !have_input || rssi == -128 ? 0 : rssi >= 0 ? 4 : rssi >= -6 ? 3 : rssi >= -12 ? 2 : 1;
        for (int i = 0; i < 4; ++i) {
            int h = 6 + i * 4;
            fill(x + i * 8, my + 9 - h, x + i * 8 + 5, my + 9, i < bars ? C_TEXT : C_CTRL);
        }
    }
    /* the rate the computer takes gamepad reports at */
    char *p = append(s, "USB ");
    if (usb_hz) append(fmt_uint(p, usb_hz), " Hz");
    else append(p, "— Hz");
    text_right(&ui_font_body, b.x1 - 14, b.y0, b.y1, s, C_TEXT);
}
static void draw_control(const struct row *r, struct rect b, int ri)
{
    char s[24];
    struct rect p;
    int my = (b.y0 + b.y1) / 2;
    switch (r->kind) {
    case K_SEG: {
        int v = get(r->field);
        struct rect first, last;
        part_rect(r, 0, &first);
        part_rect(r, r->n - 1, &last);
        rrect(first.x0, first.y0, last.x1, last.y1, 9, C_CTRL);
        for (int i = 0; i < r->n; ++i) {
            part_rect(r, i, &p);
            bool sel = i == v, down = press_row == ri && press_part == i;
            if (sel || down) rrect(p.x0 + 2, p.y0 + 2, p.x1 - 2, p.y1 - 2, 7, sel ? C_ACCENT : C_PRESS);
            text_mid(&ui_font_body, p.x0, p.x1, p.y0, p.y1, r->opt[i], sel ? C_TEXT : C_DIM);
        }
        break;
    }
    case K_STEP: {
        int v = get(r->field);
        bool wrap = r->field == F_MAP_SRC || r->field == F_MAP_DST;
        for (int i = 0; i < 2; ++i) {
            part_rect(r, i, &p);
            bool end = !wrap && step(r->field, v, i ? 1 : -1) == v;
            rrect(p.x0, p.y0, p.x1, p.y1, 9, press_row == ri && press_part == i ? C_PRESS : C_CTRL);
            int cx = (p.x0 + p.x1) / 2, cy = (p.y0 + p.y1) / 2;
            if (wrap) chevron(cx, cy, 12, i ? 1 : -1, C_TEXT);
            else plus_minus(cx, cy, i, end ? C_LINE : C_TEXT);
        }
        value_text(r->field, v, s);
        part_rect(r, 0, &p);
        text_mid(&ui_font_body, p.x1, p.x1 + 96, p.y0, p.y1, s, C_TEXT);
        break;
    }
    case K_TOGGLE: {
        bool on = get(r->field);
        int x1 = b.x1 - 14, x0 = x1 - 52;
        rrect(x0, my - 15, x1, my + 15, 15, on ? C_ACCENT : C_CTRL);
        disc(on ? x1 - 15 : x0 + 15, my, 12, press_row == ri ? C_DIM : C_TEXT);
        break;
    }
    case K_INFO: {
        char info[48];
        if (!ipod_batt.valid) {
            text_right(&ui_font_body, b.x1 - 14, b.y0, b.y1, "—", C_DIM);
            break;
        }
        char *p = append(fmt_uint(info, ipod_batt.pct), "% · ");
        p = append(fmt_uint(p, ipod_batt.mv), " mV");
        if (ipod_batt.limited) append(p, " · 已限充");
        else if (ipod_batt.reg05 & 0x08u) append(p, " · 充电中");
        uint32_t ic = ipod_batt.limited ? C_WARN : (ipod_batt.reg05 & 0x08u) ? C_GOOD : C_DIM;
        text_right(&ui_font_body, b.x1 - 14, b.y0, b.y1, info, ic);
        break;
    }
    case K_NAV:
        chevron(b.x1 - 22, my, 12, 1, C_DIM);
        break;
    default:
        break;
    }
}
static void draw_row(int i)
{
    const struct row *r = &cur()->row[i];
    struct rect b = row_rect(r), p;
    switch (r->kind) {
    case K_HEAD: draw_head(b); return;
    case K_STICK: draw_stick(r, b); return;
    case K_TRIG: draw_trig(b); return;
    case K_STATS: draw_stats(b); return;
    case K_SWATCH:
        for (int k = 0; k < 10; ++k) {
            part_rect(r, k, &p);
            if (swatch[k] == st.rgb) {
                rrect(p.x0 - 4, p.y0 - 4, p.x1 + 4, p.y1 + 4, 12, C_TEXT);
                rrect(p.x0 - 2, p.y0 - 2, p.x1 + 2, p.y1 + 2, 10, C_BG);
            } else if (press_row == i && press_part == k) {
                rrect(p.x0 - 4, p.y0 - 4, p.x1 + 4, p.y1 + 4, 12, C_PRESS);
                rrect(p.x0 - 2, p.y0 - 2, p.x1 + 2, p.y1 + 2, 10, C_BG);
            }
            rrect(p.x0, p.y0, p.x1, p.y1, 8, swatch[k] ? 0xff000000u | swatch[k] : C_LINE);
            if (!swatch[k]) text_mid(&ui_font_body, p.x0, p.x1, p.y0, p.y1, "关", C_DIM);
        }
        return;
    case K_SLIDER: {
        static const uint32_t tint[3] = {C_BAD, C_GOOD, C_BLUE};
        unsigned k = r->field - F_RED;
        int v = get(r->field), my = (b.y0 + b.y1) / 2;
        char s[8];
        draw_label(r, b);
        part_rect(r, 0, &p);
        rrect(p.x0, p.y0, p.x1, p.y1, 4, C_CTRL);
        int kx = p.x0 + (p.x1 - p.x0) * v / 255;
        if (kx > p.x0 + 4) rrect(p.x0, p.y0, kx, p.y1, 4, tint[k]);
        disc(kx, my, 11, C_TEXT);
        fmt_uint(s, (unsigned)v);
        text_right(&ui_font_body, b.x1 - 14, b.y0, b.y1, s, C_TEXT);
        return;
    }
    case K_PRESET:
        for (int k = 0; k < 7; ++k) {
            part_rect(r, k, &p);
            bool sel = k == st.preset, down = press_row == i && press_part == k;
            rrect(p.x0, p.y0, p.x1, p.y1, 10, sel ? C_ACCENT : down ? C_PRESS : C_CTRL);
            text_mid(&ui_font_body, p.x0, p.x1, p.y0, p.y1, r->opt[k], sel ? C_TEXT : C_DIM);
        }
        return;
    case K_BUTTON: {
        bool exit_row = r->field == A_EXIT && exit_armed;
        uint32_t c = exit_row ? C_BAD : press_row == i ? C_PRESS : C_CTRL;
        rrect(b.x0 + 12, b.y0 + 7, b.x1 - 12, b.y1 - 7, 10, c);
        text_mid(&ui_font_body, b.x0, b.x1, b.y0, b.y1, exit_row ? "再点一次返回 iPod" : r->label,
                 r->field == A_EXIT && !exit_row ? C_BAD : C_TEXT);
        return;
    }
    case K_BACK:
        if (press_row == i) fill(b.x0, b.y0, b.x1, b.y1, C_PRESS);
        chevron(b.x0 + 22, (b.y0 + b.y1) / 2, 14, -1, C_ACCENT);
        text_mid(&ui_font_body, b.x0, b.x1, b.y0, b.y1, r->label, C_TEXT);
        separator(b);
        return;
    default:
        if (r->kind == K_NAV && press_row == i) fill(b.x0, b.y0, b.x1, b.y1, C_PRESS);
        draw_label(r, b);
        draw_control(r, b, i);
        separator(b);
        return;
    }
}
static void draw_scrollbar(void)
{
    int m = max_scroll();
    if (!m) return;
    int h = H * H / cur()->height, y = (H - h) * scroll / m;
    fill(W - 4, 0, W, H, C_BG);
    rrect(W - 4, y, W - 1, y + h, 1, C_LINE);
}
static void draw_area(struct rect a)
{
    if (a.x0 < SIDE) {
        clip(a.x0, a.y0, a.x1 < SIDE ? a.x1 : SIDE, a.y1);
        draw_sidebar();
    }
    if (a.x1 > CX) {
        clip(a.x0 > CX ? a.x0 : CX, a.y0, a.x1, a.y1);
        fill(clip_x0, clip_y0, clip_x1, clip_y1, C_BG);
        for (unsigned i = 0; i < cur()->n; ++i) {
            struct rect b = row_rect(&cur()->row[i]);
            if (b.x0 < clip_x1 && b.x1 > clip_x0 && b.y0 < clip_y1 && b.y1 > clip_y0) draw_row((int)i);
        }
        draw_scrollbar();
    }
    mark(a);
}
/* redraw the top slice of the first queued area */
static void draw_step(void)
{
    struct rect a = queue[0];
    int h = SLICE_PX / (a.x1 - a.x0);
    if (h < 1) h = 1;
    if (a.y1 - a.y0 > h) {
        a.y1 = a.y0 + h;
        queue[0].y0 = a.y1;
    } else {
        --queued;
        memmove(queue, queue + 1, queued * sizeof(queue[0]));
    }
    draw_area(a);
}

/* ---- touch ------------------------------------------------------------ */

static int hit_row(int x, int y, int *part)
{
    for (unsigned i = 0; i < cur()->n; ++i) {
        const struct row *r = &cur()->row[i];
        struct rect b = row_rect(r), p;
        if (x < b.x0 || x >= b.x1 || y < b.y0 || y >= b.y1) continue;
        switch (r->kind) {
        case K_SEG: case K_STEP: case K_SWATCH: case K_PRESET:
            for (int k = 0; k < (r->kind == K_STEP ? 2 : r->kind == K_SWATCH ? 10 : r->n); ++k)
                if (part_rect(r, k, &p) && x >= p.x0 - 4 && x < p.x1 + 4 && y >= p.y0 - 6 && y < p.y1 + 6) {
                    *part = k;
                    return (int)i;
                }
            return -1;
        case K_TOGGLE: case K_BUTTON: case K_NAV: case K_BACK: case K_SLIDER:
            *part = 0;
            return (int)i;
        default:
            return -1;
        }
    }
    return -1;
}
static int swatch_of(uint32_t rgb)
{
    for (int k = 0; k < 10; ++k) if (swatch[k] == rgb) return k;
    return -1;
}
static void slide(int x)
{
    const struct row *r = &cur()->row[press_row];
    struct rect p;
    part_rect(r, 0, &p);
    int v = (x - p.x0) * 255 / (p.x1 - p.x0), old = get(r->field);
    v = v < 0 ? 0 : v > 255 ? 255 : v;
    if (v == old) return;
    int s0 = swatch_of(st.rgb);
    set(r->field, v);
    /* the knob's old and new place, and the number */
    struct rect b = row_rect(r);
    int k0 = p.x0 + (p.x1 - p.x0) * old / 255, k1 = p.x0 + (p.x1 - p.x0) * v / 255;
    ui_dirty((k0 < k1 ? k0 : k1) - 14, b.y0, (k0 > k1 ? k0 : k1) + 14, b.y1);
    ui_dirty(b.x1 - 60, b.y0, b.x1, b.y1);
    int s1 = swatch_of(st.rgb);
    if (s0 != s1) { redraw_part(0, s0); redraw_part(0, s1); }
}
static void activate(int ri, int part)
{
    const struct row *r = &cur()->row[ri];
    uint32_t now = uib_ms();
    switch (r->kind) {
    case K_SEG: {
        int v = part;
        if (get(r->field) != v) set(r->field, v);
        break;
    }
    case K_STEP: {
        int v = get(r->field), n = step(r->field, v, part ? 1 : -1);
        if (n != v) set(r->field, n);
        if (r->field == F_MAP_SRC) redraw_field(F_MAP_DST);
        break;
    }
    case K_TOGGLE: set(r->field, !get(r->field)); break;
    case K_SWATCH:
        st.rgb = swatch[part];
        light_due = true;
        schedule_save();
        redraw_content();
        return;
    case K_PRESET:
        redraw_part((unsigned)ri, st.preset);
        redraw_part((unsigned)ri, part);
        st.preset = (uint8_t)part;
        preset_due = true;
        schedule_save();
        return;
    case K_NAV: if (r->field == A_REMAP) show(V_REMAP); return;
    case K_BACK: show(V_INPUT); return;
    case K_BUTTON:
        switch (r->field) {
        case A_PAIR: uib_pair(); show(V_STATUS); return;
        case A_DISCONNECT: uib_disconnect(); show(V_STATUS); return;
        case A_MAP_RESET:
            for (unsigned k = 0; k < sizeof(st.remap); ++k) st.remap[k] = (uint8_t)k;
            uib_remap(st.remap);
            schedule_save();
            redraw_content();
            return;
        case A_EXIT:
            if (exit_armed && now - exit_armed_ms < 3000) { ui_flush(); uib_exit(); }
            exit_armed = true;
            exit_armed_ms = now;
            break;
        }
        break;
    default:
        break;
    }
    redraw_row((unsigned)ri);
}
static void release_press(void)
{
    redraw_press(press_row, press_part);
    press_row = press_part = -1;
}
static void touch_begin(int x, int y)
{
    t_x0 = t_x = x;
    t_y0 = t_y = y;
    scroll0 = scroll_to;
    dragging = sliding = repeated = false;
    press_ms = repeat_ms = uib_ms();
    if (x < SIDE) {
        int i = y / TAB_H;
        if (i >= 0 && i < TABS) { press_row = -2; press_part = i; redraw_press(-2, i); }
        return;
    }
    int part = -1, ri = hit_row(x, y, &part);
    if (ri < 0) return;
    press_row = ri;
    press_part = part;
    if (cur()->row[ri].kind == K_SLIDER) { sliding = true; slide(x); }
    redraw_press(ri, part);
}
static void touch_move(int x, int y)
{
    t_x = x;
    t_y = y;
    if (sliding) { slide(x); return; }
    int dy = y - t_y0, dx = x - t_x0;
    if (!dragging && (dy > 10 || dy < -10 || dx > 14 || dx < -14)) {
        dragging = true;
        release_press();
    }
    if (dragging && press_row == -1 && max_scroll() && t_x0 >= SIDE) {
        int s = scroll0 - dy;
        s = s < 0 ? 0 : s > max_scroll() ? max_scroll() : s;
        scroll_to = s;
    }
}
static void touch_end(void)
{
    if (sliding) { sliding = false; light_due = true; release_press(); return; }
    if (repeated) { release_press(); return; }     /* a held stepper already stepped */
    if (dragging || press_row == -1) { press_row = press_part = -1; return; }
    int ri = press_row, part = press_part;
    release_press();
    if (ri == -2) { if ((unsigned)part != tab || view != (unsigned)part) show((unsigned)part); return; }
    activate(ri, part);
}
static void set_screen(bool on, uint32_t now)
{
    if (on == screen_on) return;
    screen_on = on;
    uib_set_backlight(on);
    if (!on) {
        if (touching) {
            touching = dragging = sliding = repeated = false;
            release_press();
        }
        if (exit_armed) { exit_armed = false; redraw_field(A_EXIT); }
        sleep_touch_ms = now;
    } else {
        active_ms = now;
        fast_ms = now - 33u;
        rate_ms = now - 1000u;
    }
}
bool ui_screen_on(void) { return screen_on; }
void ui_wake(void) { set_screen(true, uib_ms()); }
void ui_toggle_screen(void) { set_screen(!screen_on, uib_ms()); }
void ui_note_activity(void) { active_ms = uib_ms(); }

static void poll_touch(uint32_t now)
{
    int x, y;
    bool down = uib_touch(&x, &y);
    if (wake_swallow) {
        if (down) { seen_ms = active_ms = now; }
        else if (now - seen_ms >= RELEASE_MS) { wake_swallow = false; }
        return;
    }
    if (down) {
        seen_ms = active_ms = now;
        if (!touching) touch_begin(x, y);
        else if (x != t_x || y != t_y) touch_move(x, y);
        touching = true;
    } else if (touching && now - seen_ms >= RELEASE_MS) {
        touching = false;
        touch_end();
    }
    /* a held stepper button repeats */
    if (down && !dragging && press_row >= 0 && cur()->row[press_row].kind == K_STEP &&
        now - press_ms >= REPEAT_DELAY_MS && now - repeat_ms >= REPEAT_MS) {
        repeat_ms = now;
        repeated = true;
        activate(press_row, press_part);
    }
}

/* ---- status ----------------------------------------------------------- */

static void refresh(uint32_t now, enum ui_link l, const char *error)
{
    bool on_status = view == V_STATUS;
    if (l != link || error != link_error) {
        link = l;
        link_error = error;
        if (on_status) redraw_kind(K_HEAD);
    }
    if (now - fast_ms < 33) return;
    fast_ms = now;
    uint32_t rev = 0;
    bool was = have_input;
    have_input = uib_input(input, &rev, &enhanced, &edge);
    if (now - rate_ms >= 1000) {
        uint32_t sent = uib_usb_reports(), span = now - rate_ms;
        uint32_t uhz = ((sent - usb_sent) * 1000u + span / 2) / span;
        usb_sent = sent;
        rate_ms = now;
        int b = -1;
        uint8_t ch = 0;
        if (have_input && enhanced) {
            unsigned level = input[53] & 15u;
            b = (int)(level >= 10 ? 100 : level * 10 + 5);
            ch = input[53] >> 4;
        }
        int r = have_input ? uib_rssi() : -128;
        if (have_input && uib_adopt_pad()) schedule_save();
        if (uhz != usb_hz || b != battery || ch != charge || r != rssi) {
            usb_hz = uhz;
            battery = b;
            charge = ch;
            rssi = r;
            if (on_status) redraw_kind(K_STATS);
        }
        struct ui_battery nb;
        uib_battery(&nb);
        if (nb.valid != ipod_batt.valid || nb.mv != ipod_batt.mv || nb.pct != ipod_batt.pct ||
            nb.reg05 != ipod_batt.reg05 || nb.reg29 != ipod_batt.reg29 || nb.limited != ipod_batt.limited) {
            ipod_batt = nb;
            if (view == V_SYSTEM) redraw_field(F_IPOD_BATT);
        }
    }
    if (!on_status) return;
    if (was != have_input) { redraw_kind(K_STICK); redraw_kind(K_TRIG); redraw_kind(K_STATS); }
    if (!have_input) return;
    int px[4];
    for (int i = 0; i < 4; ++i) px[i] = ((int)input[1 + i] - 128) * 34 / 128;
    uint8_t press = (uint8_t)((input[9] >> 6 & 1) | (input[9] >> 7 & 1) << 1);
    for (int k = 0; k < 2; ++k) {
        int *o = stick_px + 2 * k, *n = px + 2 * k;
        if (o[0] == n[0] && o[1] == n[1] && (press >> k & 1) == (stick_press >> k & 1)) continue;
        /* the dot's old and new place */
        struct rect b = row_rect(&cur()->row[1 + k]);
        int cx = (b.x0 + b.x1) / 2, cy = (b.y0 + b.y1) / 2;
        ui_dirty(cx + (o[0] < n[0] ? o[0] : n[0]) - 10, cy + (o[1] < n[1] ? o[1] : n[1]) - 10,
              cx + (o[0] > n[0] ? o[0] : n[0]) + 10, cy + (o[1] > n[1] ? o[1] : n[1]) + 10);
    }
    memcpy(stick_px, px, sizeof(px));
    stick_press = press;
    for (int k = 0; k < 2; ++k) {
        uint8_t t = input[5 + k] & 0xf8;
        if (t == trig_px[k]) continue;
        trig_px[k] = t;
        struct rect b = row_rect(&cur()->row[3]);
        int x = b.x0 + 18 + k * 44;
        ui_dirty(x - 1, b.y0 + 29, x + 27, b.y1 - 9);
    }
}

/* ---- settings to the bridge ------------------------------------------- */

static void push(uint32_t now)
{
    if (cfg_pending) {
        int r = uib_apply_config(&st.config);
        if (r > 0) cfg_pending = false;
        else if (r < 0) {      /* rejected: show what the bridge kept */
            cfg_pending = false;
            struct ui_settings k;
            uib_load(&k);
            st.config = k.config;
            redraw_content();
        }
    }
    if ((light_due || preset_due) && now - light_at >= LIGHT_GAP_MS && !sliding) {
        uib_style(st.rgb, st.preset, light_due, preset_due);
        light_due = preset_due = false;
        light_at = now;
    } else if (light_due && sliding && now - light_at >= LIGHT_GAP_MS) {
        uib_style(st.rgb, st.preset, true, false);
        light_due = false;
        light_at = now;
    }
    if (reenum_due && !cfg_pending && (int32_t)(now - reenum_at) >= 0) { reenum_due = false; uib_reenumerate(); }
    if (save_due && !cfg_pending && (int32_t)(now - save_at) >= 0) { save_due = false; uib_save(&st, false); }
    if (exit_armed && now - exit_armed_ms >= 3000) { exit_armed = false; redraw_field(A_EXIT); }
}
void ui_flush(void)
{
    /* A config edit still waiting for Bluetooth queue space is saved as
     * edited; a rejected one is not. */
    bool unapplied = false;
    if (cfg_pending) {
        unapplied = uib_apply_config(&st.config) == 0;
        cfg_pending = false;
        save_due = true;
    }
    if (save_due) { save_due = false; uib_save(&st, unapplied); }
}

/* ---- frame ------------------------------------------------------------ */

static unsigned buffer_index(uint32_t *fb)
{
    for (unsigned i = 0; i < 2; ++i) {
        if (fb_seen[i] == fb) return i;
        if (!fb_seen[i]) { fb_seen[i] = fb; return i; }
    }
    return 0;
}
/* A word loop: the libc memcpy here moves bytes. Kept from turning into a
 * memcpy call. */
#if defined(__GNUC__) && !defined(__clang__)
__attribute__((optimize("no-tree-loop-distribute-patterns")))
#endif
static void copy_words(uint32_t *dst, const uint32_t *src, unsigned n)
{
    for (; n >= 8; n -= 8, src += 8, dst += 8) {
        uint32_t a = src[0], b = src[1], c = src[2], d = src[3], e = src[4], f = src[5], g = src[6], h = src[7];
        dst[0] = a; dst[1] = b; dst[2] = c; dst[3] = d; dst[4] = e; dst[5] = f; dst[6] = g; dst[7] = h;
    }
    while (n--) *dst++ = *src++;
}
/* one canvas column of the current area into the back buffer */
static void copy_step(void)
{
    const struct rect *r = &copy.r[copy.i];
    unsigned off = (unsigned)(copy.x * H + (H - r->y1));
    copy_words(copy.dst + off, canvas + off, (unsigned)(r->y1 - r->y0));
    if (++copy.x < r->x1) return;
    if (++copy.i < copy.n) { copy.x = copy.r[copy.i].x0; return; }
    copy.active = false;
    uib_present();
}
static bool start_copy(void)
{
    if (!uib_ready()) return false;
    uint32_t *fb = uib_back();
    unsigned b = buffer_index(fb);
    if (!pend[b].n) return false;
    memcpy(copy.r, pend[b].r, sizeof(copy.r));
    copy.n = pend[b].n;
    pend[b].n = 0;
    copy.i = 0;
    copy.x = copy.r[0].x0;
    copy.dst = fb;
    copy.active = true;
    return true;
}
static void render(uint32_t t0)
{
    do {
        if (copy.active) copy_step();
        else if (queued) draw_step();
        else if (start_copy()) continue;
        /* a drag moves the page once the last frame is out */
        else if (scroll_to != scroll) { scroll = scroll_to; redraw_content(); }
        else return;
    } while (uib_us() - t0 < FRAME_BUDGET_US);
}

void ui_start(void)
{
    for (unsigned v = 0; v < sizeof(views) / sizeof(views[0]); ++v) {
        int y = 0;
        for (unsigned i = 0; i < views[v].n; ++i) {
            struct row *r = &views[v].row[i];
            if (!r->h) { r->x = 0; r->y = (int16_t)y; r->w = CW; r->h = ROW_H; }
            if (r->y + r->h > y) y = r->y + r->h;
        }
        views[v].height = y;
    }
    uib_load(&st);
    if (st.preset > 6) st.preset = 0;
    if (st.signal_db > 1) st.signal_db = 0;
    if (st.screen_timeout > 5) st.screen_timeout = 3;
    if (st.charge_limit > 1) st.charge_limit = 0;
    uib_set_charge_limit(st.charge_limit != 0);
    uib_battery(&ipod_batt);
    rate_ms = fast_ms = active_ms = uib_ms();
    /* The whole first frame now, before USB starts; the other buffer
     * catches up in the loop. */
    draw_area((struct rect){0, 0, W, H});
    uint32_t *fb = uib_back();
    copy_words(fb, canvas, W * H);
    pend[buffer_index(fb)].n = 0;
    uib_present();
}

#ifdef UI_TEST
/* The whole screen drawn from scratch into out, the canvas left as it was:
 * the host test compares it with what the queued redraws put on glass. */
void ui_test_redraw(uint32_t *out)
{
    static uint32_t keep[W * H];
    struct rect saved[2][PEND_MAX];
    unsigned n[2] = {pend[0].n, pend[1].n};
    memcpy(saved[0], pend[0].r, sizeof(saved[0]));
    memcpy(saved[1], pend[1].r, sizeof(saved[1]));
    memcpy(keep, canvas, sizeof(keep));
    draw_area((struct rect){0, 0, W, H});
    memcpy(out, canvas, sizeof(canvas));
    memcpy(canvas, keep, sizeof(keep));
    memcpy(pend[0].r, saved[0], sizeof(saved[0]));
    memcpy(pend[1].r, saved[1], sizeof(saved[1]));
    pend[0].n = n[0];
    pend[1].n = n[1];
}
#endif

void ui_service(enum ui_link l, const char *error)
{
    uint32_t t0 = uib_us(), now = uib_ms();
    if (!screen_on) {
        if (now - sleep_touch_ms >= SLEEP_TOUCH_MS) {
            int x, y;
            sleep_touch_ms = now;
            if (uib_touch(&x, &y)) {
                wake_swallow = true;
                seen_ms = now;
                set_screen(true, now);
            }
        }
        /* Remember a pad paired while dark. The input and have_input stay
         * as last drawn, so refresh() redraws whatever changed on wake. */
        if (now - rate_ms >= 1000) {
            rate_ms = now;
            usb_sent = uib_usb_reports();
            if (uib_adopt_pad()) schedule_save();
        }
        push(now);
        return;
    }
    poll_touch(now);
    uint16_t timeout_s = st.screen_timeout < 6 ? screen_timeout_s[st.screen_timeout] : 0;
    if (timeout_s && !touching && !wake_swallow && now - active_ms >= (uint32_t)timeout_s * 1000u) {
        set_screen(false, now);
        push(now);
        return;
    }
    refresh(now, l, error);
    push(now);
    render(t0);
}
