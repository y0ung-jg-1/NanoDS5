#ifndef NANOOSBOOT_GUI_IMPORT_H
#define NANOOSBOOT_GUI_IMPORT_H
/* Settings changed on NanoOS's own screen, brought back to the launcher
 * (n31/gui_store.h): saved to /Data and appended to the kernel image as an
 * NPAK entry (NanoOS src/asset.h, installer/npak.py). Needs hb_fs_*. */
#include <stdint.h>
#include "gui_store.h"

#define PACK_MAGIC    0x4b41504eu   /* "NPAK" */
#define PACK_ALIGN    4096u
#define PACK_ROOM     (2u * PACK_ALIGN)   /* a new pack: header page + one data page */
#ifndef GUI_SLOT_ADDR                     /* the host test points it elsewhere */
#define GUI_SLOT_ADDR(i) gui_store_slot[i]
#endif

struct npak_entry { char name[32]; uint32_t off, size, padded, crc, sector, rsv[3]; };

static int store_read(const char *path, struct gui_store *out)
{
    if (hb_fs_size(path) != sizeof(*out)) return 0;
    if (hb_fs_read(path, out, sizeof(*out)) != sizeof(*out)) return 0;
    return gui_store_valid(out);
}

static int store_same(const struct gui_store *a, const struct gui_store *b)
{
    const uint8_t *x = (const uint8_t *)a, *y = (const uint8_t *)b;
    for (unsigned i = 0; i < sizeof(*a); i++) if (x[i] != y[i]) return 0;
    return 1;
}

/* On the device a file that hb_fs_write had to create stayed empty, while
 * writing over an existing one (even an empty one) kept its contents. So
 * create it first, then write it and read it back, once more if needed. */
static int store_write(const char *path, const struct gui_store *g)
{
    static struct gui_store check;
    if (!hb_fs_exists(path)) (void)hb_fs_write(path, g, sizeof(*g));
    for (int i = 0; i < 2; i++)
        if (hb_fs_write(path, g, sizeof(*g)) && store_read(path, &check) && store_same(&check, g)) return 1;
    return 0;
}

static void store_copy(struct gui_store *dst, const volatile struct gui_store *src)
{
    const volatile uint8_t *s = (const volatile uint8_t *)src;
    uint8_t *d = (uint8_t *)dst;
    for (unsigned i = 0; i < sizeof(*dst); i++) d[i] = s[i];
}

/* The settings for this launch: the newest of the two files and the DRAM
 * windows. A newer DRAM copy replaces the older file, so a write cut short
 * still leaves the other one; *wrote tells whether a file was written. */
static int settings_load(struct gui_store *best, int *wrote)
{
    *wrote = 0;
    static struct gui_store a, b;
    int have_a = store_read(GUI_STORE_FILE_A, &a), have_b = store_read(GUI_STORE_FILE_B, &b);
    int have = have_a || have_b;
    int newest_a = have_a && (!have_b || gui_store_newer(&a, &b));
    if (have) *best = newest_a ? a : b;

    struct gui_store ram;
    int have_ram = 0;
    for (unsigned i = 0; i < GUI_STORE_SLOTS; i++) {
        const volatile struct gui_store *slot = (const volatile struct gui_store *)GUI_SLOT_ADDR(i);
        if (!gui_store_valid(slot)) continue;
        struct gui_store s;
        store_copy(&s, slot);
        if (gui_store_valid(&s) && (!have_ram || gui_store_newer(&s, &ram))) { ram = s; have_ram = 1; }
    }
    if (!have_ram || (have && !gui_store_newer(&ram, best))) return have;

    const char *older = newest_a ? GUI_STORE_FILE_B : GUI_STORE_FILE_A;
    if (!hb_fs_is_dir("/Data")) (void)hb_fs_mkdir("/Data");
    *wrote = store_write(older, &ram);
    *best = ram;    /* used for this launch even when the file could not be written */
    return 1;
}

/* Start of the NPAK pack already appended to the image (the one whose last
 * entry ends at the file end), or size when there is none. */
static uint32_t pack_start(const uint8_t *buf, uint32_t size)
{
    for (uint32_t o = 0; o + 16u <= size; o += 4u) {
        const uint32_t *h = (const uint32_t *)(buf + o);
        if (h[0] != PACK_MAGIC || h[1] != 1u || h[2] == 0 || h[2] > 62u || h[3] != PACK_ALIGN) continue;
        if (16u + h[2] * 64u > size - o) continue;
        const struct npak_entry *e = (const struct npak_entry *)(buf + o + 16u + (h[2] - 1u) * 64u);
        if (e->off <= size - o && e->padded == size - o - e->off) return o;
    }
    return size;
}

/* Add the settings to the image as the NPAK entry GUI_STORE_ASSET; the
 * buffer has PACK_ROOM zeroed bytes after size. Returns the new size. */
static uint32_t pack_settings(uint8_t *buf, uint32_t size, const struct gui_store *g)
{
    if (size & 3u) return size;
    uint32_t o = pack_start(buf, size);
    uint32_t *h = (uint32_t *)(buf + o);
    if (o == size) {
        h[0] = PACK_MAGIC;
        h[1] = 1;
        h[2] = 0;
        h[3] = PACK_ALIGN;
    }
    struct npak_entry *e = (struct npak_entry *)(buf + o + 16u), *new_e = e + h[2];
    for (uint32_t i = 0; i < h[2]; i++) {
        const char *n = GUI_STORE_ASSET;
        unsigned j = 0;
        while (n[j] && n[j] == e[i].name[j]) j++;
        if (!n[j] && !e[i].name[j]) return size;    /* already packed: keep it */
    }
    uint32_t off = o == size ? PACK_ALIGN : size - o;
    for (unsigned i = 0; i < 32u; i++) new_e->name[i] = 0;
    for (unsigned i = 0; GUI_STORE_ASSET[i]; i++) new_e->name[i] = GUI_STORE_ASSET[i];
    new_e->off = off;
    new_e->size = sizeof(*g);
    new_e->padded = PACK_ALIGN;
    new_e->crc = gui_store_crc(g, sizeof(*g));
    new_e->sector = off / PACK_ALIGN;
    new_e->rsv[0] = new_e->rsv[1] = new_e->rsv[2] = 0;
    const uint8_t *src = (const uint8_t *)g;
    for (unsigned i = 0; i < sizeof(*g); i++) buf[o + off + i] = src[i];
    h[2] += 1;
    return o + off + PACK_ALIGN;
}

#endif
