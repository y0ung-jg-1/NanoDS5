/* Host test of gui_import.h: picking the newest settings among the two
 * files and the DRAM windows, and the NPAK pack the kernel's startup.s and
 * asset_find() read back.
 * Build: cc -std=c11 -Wall -Wextra -Werror -I. -I../n31 test_gui_import.c */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static struct { const char *path; unsigned char data[256]; unsigned size; bool exists; } files[2];
static unsigned writes;
static bool fail_writes;

static int file_index(const char *path) { return strcmp(path, "/Data/NanoDS5-A.bin") == 0 ? 0 : 1; }
uint32_t hb_fs_size(const char *path)
{
    int i = file_index(path);
    return files[i].exists ? files[i].size : 0;
}
uint32_t hb_fs_read(const char *path, void *buf, uint32_t max)
{
    int i = file_index(path);
    if (!files[i].exists) return 0;
    uint32_t n = files[i].size < max ? files[i].size : max;
    memcpy(buf, files[i].data, n);
    return n;
}
bool hb_fs_write(const char *path, const void *data, uint32_t size)
{
    ++writes;
    if (fail_writes) return false;
    int i = file_index(path);
    memcpy(files[i].data, data, size);
    files[i].size = size;
    files[i].exists = true;
    return true;
}
bool hb_fs_is_dir(const char *path) { (void)path; return true; }
bool hb_fs_exists(const char *path) { return files[file_index(path)].exists; }
bool hb_fs_mkdir(const char *path) { (void)path; return true; }

static unsigned char slots[6][152];
#define GUI_SLOT_ADDR(i) ((uintptr_t)slots[i])
#include "gui_import.h"

static struct gui_store make(uint32_t serial, uint8_t mark)
{
    struct gui_store g;
    memset(&g, 0, sizeof(g));
    g.serial = serial;
    g.boot[0] = 5;
    g.boot[10] = mark;
    g.preset = 2;
    g.signal_db = 1;
    g.screen_timeout = 3;
    g.charge_limit = 1;
    gui_store_seal(&g);
    return g;
}
static void put_file(int i, struct gui_store g)
{
    memcpy(files[i].data, &g, sizeof(g));
    files[i].size = sizeof(g);
    files[i].exists = true;
}
static void reset(void)
{
    memset(files, 0, sizeof(files));
    memset(slots, 0, sizeof(slots));
    writes = 0;
    fail_writes = false;
}
static uint32_t file_serial(int i) { return ((const struct gui_store *)files[i].data)->serial; }

/* startup.s: the pack at __data_end (= image size) or the next 4 KiB, its
 * size from the last entry; then asset_find(name). */
static const void *kernel_asset(const uint8_t *img, uint32_t data_end, const char *name, uint32_t *size)
{
    uint32_t o = data_end;
    if (*(const uint32_t *)(img + o) != PACK_MAGIC) o = (o + 4095u) & ~4095u;
    const uint32_t *h = (const uint32_t *)(img + o);
    if (h[0] != PACK_MAGIC || h[2] - 1u > 63u) return NULL;
    const struct npak_entry *e = (const struct npak_entry *)(h + 4);
    assert(e[h[2] - 1].off + e[h[2] - 1].padded <= 0x100000u);
    for (uint32_t i = 0; i < h[2]; ++i)
        if (!strncmp(e[i].name, name, 32)) {
            const uint8_t *p = img + o + e[i].off;
            if (gui_store_crc(p, e[i].size) != e[i].crc) return NULL;
            *size = e[i].size;
            return p;
        }
    return NULL;
}

int main(void)
{
    struct gui_store best;
    int wrote;

    /* nothing anywhere */
    reset();
    assert(!settings_load(&best, &wrote) && !writes);

    /* Restore v0.1.1 settings from disk, then keep a v0.1.2 save even if its
     * serial restarted below the old one. */
    struct gui_store legacy = make(900, 1);
    legacy.version = GUI_STORE_VERSION_LEGACY;
    legacy.boot[16] = 1;  /* explicit speaker route */
    legacy.crc = gui_store_crc(&legacy, __builtin_offsetof(struct gui_store, crc));
    put_file(0, legacy);
    assert(settings_load(&best, &wrote) && !wrote && store_same(&best, &legacy));
    struct gui_store current = make(1, 3);
    memcpy(slots[0], &current, sizeof(current));
    memcpy(slots[1], &legacy, sizeof(legacy));
    assert(settings_load(&best, &wrote) && wrote && store_same(&best, &current));
    memset(slots[0], 0, sizeof(current));
    assert(settings_load(&best, &wrote) && !wrote && store_same(&best, &current));

    /* only DRAM: saved to file A */
    reset();
    struct gui_store g = make(7, 1);
    memcpy(slots[3], &g, sizeof(g));
    assert(settings_load(&best, &wrote) && best.serial == 7 && writes == 2 && wrote);   /* create, then write */
    assert(files[0].exists && file_serial(0) == 7 && !files[1].exists);

    /* A 7 on disk, DRAM 8 in two windows, a newer but broken copy in a third:
     * 8 goes to B, A stays as the fallback */
    reset();
    put_file(0, make(7, 1));
    g = make(8, 2);
    memcpy(slots[0], &g, sizeof(g));
    memcpy(slots[5], &g, sizeof(g));
    g = make(9, 3);
    memcpy(slots[1], &g, sizeof(g));
    slots[1][20] ^= 0x40;
    assert(settings_load(&best, &wrote) && best.serial == 8 && best.boot[10] == 2);
    assert(writes == 2 && file_serial(0) == 7 && file_serial(1) == 8);

    /* B left empty by an earlier launch: written over in place */
    reset();
    put_file(0, make(7, 1));
    files[1].exists = true;
    g = make(8, 2);
    memcpy(slots[0], &g, sizeof(g));
    assert(settings_load(&best, &wrote) && wrote && writes == 1 && file_serial(1) == 8);

    /* B 8 newest, DRAM still 8 from before: no write */
    reset();
    put_file(0, make(7, 1));
    put_file(1, make(8, 2));
    g = make(8, 2);
    memcpy(slots[2], &g, sizeof(g));
    assert(settings_load(&best, &wrote) && best.serial == 8 && !writes && !wrote);

    /* stale DRAM older than the files: the files win */
    reset();
    put_file(0, make(12, 4));
    put_file(1, make(11, 5));
    g = make(10, 6);
    memcpy(slots[4], &g, sizeof(g));
    assert(settings_load(&best, &wrote) && best.serial == 12 && best.boot[10] == 4 && !writes);

    /* a file of the wrong size or with a bad CRC is skipped */
    reset();
    put_file(0, make(20, 7));
    files[0].data[40] ^= 1;
    put_file(1, make(3, 8));
    files[1].size = 100;
    assert(!settings_load(&best, &wrote));

    /* the disk refuses the write: still used for this launch */
    reset();
    g = make(4, 9);
    memcpy(slots[0], &g, sizeof(g));
    fail_writes = true;
    assert(settings_load(&best, &wrote) && best.serial == 4 && writes == 3 && !wrote);   /* create, two tries */

    /* serial wrap-around */
    reset();
    put_file(0, make(0xffffffffu, 1));
    g = make(0, 2);
    memcpy(slots[0], &g, sizeof(g));
    assert(settings_load(&best, &wrote) && best.serial == 0 && file_serial(1) == 0);

    /* a kernel with no pack */
    static uint32_t image_words[(0x52000 + PACK_ROOM) / 4];
    uint8_t *img = (uint8_t *)image_words;
    uint32_t size = 0x51798;
    for (uint32_t i = 0; i < size; ++i) img[i] = (uint8_t)(i * 7 + 3);
    img[0x1000] = 'N'; img[0x1001] = 'P'; img[0x1002] = 'A'; img[0x1003] = 'K';   /* a stray magic */
    g = make(5, 10);
    uint32_t n = pack_settings(img, size, &g);
    assert(n == size + 2 * PACK_ALIGN);
    uint32_t got = 0;
    const struct gui_store *p = kernel_asset(img, size, GUI_STORE_ASSET, &got);
    assert(p && got == sizeof(g) && !memcmp(p, &g, sizeof(g)) && gui_store_valid(p));
    assert(pack_settings(img, n, &g) == n);   /* already packed */

    /* a kernel built with ds5-v5.bin appended: one more entry */
    memset(img, 0, sizeof(image_words));
    for (uint32_t i = 0; i < size; ++i) img[i] = (uint8_t)(i * 5 + 1);
    uint8_t boot[122];
    for (unsigned i = 0; i < sizeof(boot); ++i) boot[i] = (uint8_t)(i + 5);
    uint32_t *h = (uint32_t *)(img + size);
    h[0] = PACK_MAGIC; h[1] = 1; h[2] = 1; h[3] = PACK_ALIGN;
    struct npak_entry *e = (struct npak_entry *)(h + 4);
    strcpy(e->name, "ds5-v5.bin");
    e->off = PACK_ALIGN; e->size = sizeof(boot); e->padded = PACK_ALIGN;
    e->crc = gui_store_crc(boot, sizeof(boot)); e->sector = 1;
    memcpy(img + size + PACK_ALIGN, boot, sizeof(boot));
    uint32_t with_pack = size + 2 * PACK_ALIGN;
    assert(pack_start(img, with_pack) == size);
    n = pack_settings(img, with_pack, &g);
    assert(n == with_pack + PACK_ALIGN);
    p = kernel_asset(img, size, GUI_STORE_ASSET, &got);
    assert(p && got == sizeof(g) && !memcmp(p, &g, sizeof(g)));
    const uint8_t *b = kernel_asset(img, size, "ds5-v5.bin", &got);
    assert(b && got == sizeof(boot) && !memcmp(b, boot, sizeof(boot)));

    /* an image whose size is not a multiple of 4 is left alone */
    assert(pack_settings(img, size + 1, &g) == size + 1);

    puts("loader: newest settings picked from files and DRAM, older file replaced, NPAK appended or merged");
    return 0;
}
