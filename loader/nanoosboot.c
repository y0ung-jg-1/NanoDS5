/*
 * NanoDS5 launcher for the NanoApps home screen (RetailOS 1.1.2).
 *
 * Reads /Apps/NanoDS5/kernel.bin while RetailOS still owns the filesystem,
 * then escalates through the svc #70 selector 7 slot exactly as NanoApps'
 * iOS launcher does, and hands the CPU to takeover.S.
 *
 * Settings changed on NanoOS's own screen come back through DRAM
 * (n31/gui_store.h): the newest intact copy is saved to /Data, then handed
 * to the kernel as the NPAK entry "ds5-gui.bin" appended to the image.
 * Those files are all it writes; nothing goes to flash.
 */
#include <stdint.h>
#include <stdbool.h>
#include "hb_sdk.h"
#include "hb_heap.h"
#include "hb_raw_surface.h"
#include "gui_import.h"

#define KERNEL_PATH   "/Apps/NanoDS5/kernel.bin"
#define KERNEL_MIN    0x1000u
#define KERNEL_MAX    0x00100000u
#define NANOOS_START  0xf10c01c0u   /* cpsid aif, the first word of NanoOS _start */

#define SVC_TABLE     0x08917714u   /* RetailOS 1.1.2 svc #70 dispatch table */
#define SVC_SLOT7     (SVC_TABLE + 7u * 4u)
#define CALL_MAGIC    0x4c4f4e4eu
#define KERNEL_TEXT_LO 0x08000000u
#define KERNEL_TEXT_HI 0x08900000u

struct nl_args { uint32_t src, size, flags; };
volatile struct nl_args nl_args;
uint8_t nl_stack[4096] __attribute__((aligned(16)));
extern void nl_takeover(void);

/* Same dispatch stub as apps/ios: any other caller of selector 7 falls
 * through to the original handler. */
static const uint32_t k_stub[11] = {
    0xe59f2018u, /* ldr r2, =MAGIC */
    0xe1510002u, /* cmp r1, r2 */
    0x159ff014u, /* ldrne pc, =ORIG */
    0xe92d4008u, /* stmdb sp!, {r3, lr} */
    0xe59f3010u, /* ldr r3, =TAKEOVER */
    0xe12fff33u, /* blx r3 */
    0xe8bd4008u, /* ldmia sp!, {r3, lr} */
    0xe12fff1eu, /* bx lr */
    CALL_MAGIC,
    0, /* ORIG */
    0, /* TAKEOVER */
};
static uint32_t s_stub[16] __attribute__((aligned(32)));

enum { ST_SHOW, ST_ERROR };
static int s_state, s_frames;
static const char *s_error;
/* RetailOS commits a new file's size some time after hb_fs_write returns;
 * taking the CPU at once left a saved settings file empty. */
#define SETTLE_MS 3000u
static struct gui_store s_settings;
static int s_have_settings;
static uint32_t s_boot_ms;

__attribute__((noinline))
static void flush_range(uint32_t addr, uint32_t size)
{
    register uint32_t sel __asm__("r12") = 7;
    register uint32_t a   __asm__("r0")  = addr;
    register uint32_t s   __asm__("r1")  = size;
    __asm__ volatile("svc #70" : "+r"(sel), "+r"(a), "+r"(s) :: "r2", "r3", "cc", "memory");
}

__attribute__((noinline))
static void svc7_call(uint32_t magic)
{
    register uint32_t sel __asm__("r12") = 7;
    register uint32_t a   __asm__("r0")  = 0;
    register uint32_t m   __asm__("r1")  = magic;
    __asm__ volatile("svc #70" : "+r"(sel), "+r"(a), "+r"(m) :: "r2", "r3", "cc", "memory");
}

static void draw_text(const char *s, int scale, int y, uint32_t rgb)
{
    uint32_t *fb = hb_raw_fb();
    int w = hb_raw_w(), h = hb_raw_h(), n = 0;
    while (s[n]) n++;
    int x0 = (w - n * 8 * scale) / 2;
    for (int i = 0; i < n; i++) {
        const uint8_t *g = hb_font8x8_glyph(s[i]);
        for (int r = 0; r < 8; r++)
            for (int c = 0; c < 8; c++) {
                if (!(g[r] & (0x80u >> c))) continue;
                for (int dy = 0; dy < scale; dy++)
                    for (int dx = 0; dx < scale; dx++) {
                        int x = x0 + (i * 8 + c) * scale + dx, yy = y + r * scale + dy;
                        if (x >= 0 && x < w && yy >= 0 && yy < h) fb[yy * w + x] = rgb;
                    }
            }
    }
}

static void draw(void)
{
    int h = hb_raw_h();
    hb_raw_fill(0x000000);
    draw_text("NanoDS5", 4, h / 2 - 48, 0xffffff);
    if (s_state == ST_ERROR) draw_text(s_error, 2, h / 2 + 16, 0xff5a4a);
}

static void fail(const char *msg)
{
    s_state = ST_ERROR;
    s_error = msg;
    draw();
}

static void boot(void)
{
    uint32_t size = hb_fs_size(KERNEL_PATH);
    if (!size) { fail("No kernel.bin"); return; }
    if (size < KERNEL_MIN || size > KERNEL_MAX) { fail("Bad kernel.bin"); return; }

    uint32_t orig = *(volatile uint32_t *)SVC_SLOT7;
    if (orig < KERNEL_TEXT_LO || orig >= KERNEL_TEXT_HI) { fail("Bad firmware"); return; }

    uint32_t room = (size + PACK_ROOM + 4u + 31u) & ~31u;
    uint8_t *buf = hb_os_alloc(room);
    if (!buf) { fail("Out of memory"); return; }
    uint32_t pa = (uint32_t)(uintptr_t)buf;
    if (pa < KERNEL_TEXT_LO || pa + room > 0x0c000000u) { hb_os_free(buf); fail("Out of memory"); return; }

    for (uint32_t i = size; i < room; i++) buf[i] = 0;
    if (hb_fs_read_chunked(KERNEL_PATH, buf, size) != size) { hb_os_free(buf); fail("Read failed"); return; }
    if (*(const uint32_t *)buf != NANOOS_START) { hb_os_free(buf); fail("Bad kernel.bin"); return; }
    if (s_have_settings) size = pack_settings(buf, size, &s_settings);

    /* The copy loop runs in place with the MMU off: it, its stack and the
     * staging buffer must all lie above the range it overwrites. */
    uint32_t copied_end = KERNEL_TEXT_LO + room;
    if ((uint32_t)(uintptr_t)nl_takeover < copied_end || (uint32_t)(uintptr_t)nl_stack < copied_end ||
        pa < KERNEL_TEXT_LO) {
        hb_os_free(buf);
        fail("Bad memory map");
        return;
    }

    nl_args.src = pa;
    nl_args.size = size;
    nl_args.flags = 0;

    for (unsigned i = 0; i < 11u; i++) s_stub[i] = k_stub[i];
    s_stub[9]  = orig;
    s_stub[10] = (uint32_t)(uintptr_t)nl_takeover;   /* ARM code: bit 0 clear */
    flush_range((uint32_t)(uintptr_t)s_stub, sizeof s_stub);

    *(volatile uint32_t *)SVC_SLOT7 = (uint32_t)(uintptr_t)s_stub;
    svc7_call(CALL_MAGIC);

    /* Only reached if the hook did not run. */
    *(volatile uint32_t *)SVC_SLOT7 = orig;
    hb_os_free(buf);
    fail("Boot failed");
}

void hb_raw_init(int w, int h)
{
    (void)w; (void)h;
    s_state = ST_SHOW;
    s_frames = 0;
    s_error = 0;
    draw();
    int wrote;
    s_have_settings = settings_load(&s_settings, &wrote);
    s_boot_ms = hb_time_uptime_ms() + (wrote ? SETTLE_MS : 0u);
}

void hb_raw_frame(const hb_spoint_t *touch)
{
    (void)touch;
    if (s_state == ST_SHOW && ++s_frames >= 20 && (int32_t)(hb_time_uptime_ms() - s_boot_ms) >= 0) boot();
}
