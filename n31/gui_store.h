#ifndef N31_GUI_STORE_H
#define N31_GUI_STORE_H
/* Settings edited on the iPod screen, shared by the NanoOS kernel and the
 * home-screen launcher (loader/nanoosboot.c).
 *
 * NanoOS cannot write the disk. Each change is copied to the DRAM windows
 * below; leaving NanoOS is a watchdog reset into RetailOS, which does not
 * clear DRAM. The next launch reads the newest intact copy, saves it to
 * /Data on RetailOS's filesystem and appends it to kernel.bin as the NPAK
 * entry "ds5-gui.bin". The windows are the NanoOS report mirrors
 * (src/report.h), all-zero in every RetailOS snapshot taken by upstream;
 * this kernel writes no reports there. */
#include <stdint.h>

#define GUI_STORE_MAGIC   0x31475344u   /* "DSG1" */
#define GUI_STORE_VERSION_LEGACY 1u
#define GUI_STORE_VERSION 2u
#define GUI_STORE_ASSET   "ds5-gui.bin"
#define GUI_STORE_FILE_A  "/Data/NanoDS5-A.bin"
#define GUI_STORE_FILE_B  "/Data/NanoDS5-B.bin"
#define GUI_STORE_SLOTS   6u
static const uint32_t gui_store_slot[GUI_STORE_SLOTS] = {
    0x0af60000u, 0x0acb0000u, 0x0a0d0000u, 0x0a300000u, 0x0ba00000u, 0x0be60000u,
};

struct gui_store {
    uint32_t magic;
    uint16_t size, version;
    uint32_t serial;        /* grows by one per saved change */
    uint8_t boot[122];      /* ds5-v5.bin: v5 config (31), remap (28), shortcuts (63) */
    uint8_t rgb[3];         /* light bar colour for the configured pad */
    uint8_t preset;         /* trigger preset 0..6 (bluetooth/panel.h) */
    uint8_t pad[6];         /* the remembered DualSense, HCI byte order; zero: none */
    uint8_t signal_db;      /* 0: bars (default), 1: dB number */
    uint8_t screen_timeout; /* 0: off, 1: 30s, 2: 1m, 3: 2m, 4: 5m, 5: 10m */
    uint8_t charge_limit;   /* 0: off (default), 1: stop charging at ~80% */
    uint8_t reserved;
    uint32_t crc;           /* CRC-32 (zlib) of every byte before it */
};
_Static_assert(sizeof(struct gui_store) == 152, "gui_store layout");

static inline uint32_t gui_store_crc(const void *data, uint32_t n)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t c = ~0u;
    while (n--) {
        c ^= *p++;
        for (int k = 0; k < 8; ++k) c = (c >> 1) ^ (0xedb88320u & -(c & 1u));
    }
    return ~c;
}

static inline void gui_store_seal(struct gui_store *s)
{
    s->magic = GUI_STORE_MAGIC;
    s->size = sizeof(*s);
    s->version = GUI_STORE_VERSION;
    s->crc = gui_store_crc(s, __builtin_offsetof(struct gui_store, crc));
}

static inline int gui_store_valid(const volatile struct gui_store *v)
{
    struct gui_store s;
    const volatile uint8_t *src = (const volatile uint8_t *)v;
    uint8_t *dst = (uint8_t *)&s;
    for (unsigned i = 0; i < sizeof(s); ++i) dst[i] = src[i];
    return s.magic == GUI_STORE_MAGIC && s.size == sizeof(s) &&
           s.boot[0] == 5 && s.preset < 7 &&
           s.crc == gui_store_crc(&s, __builtin_offsetof(struct gui_store, crc)) &&
           (s.version == GUI_STORE_VERSION_LEGACY ||
            (s.version == GUI_STORE_VERSION &&
             s.signal_db <= 1 && s.screen_timeout <= 5 && s.charge_limit <= 1));
}

static inline int gui_store_newer(const struct gui_store *a, const struct gui_store *b)
{
    /* v0.1.2 could restart the serial at 1 when it ignored a v1 save. */
    if (a->version != b->version) return a->version > b->version;
    return (int32_t)(a->serial - b->serial) > 0;
}

#endif
