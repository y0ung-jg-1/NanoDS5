#ifndef DS5_REMAP_H
#define DS5_REMAP_H

#include <stdint.h>
#include <stdbool.h>

/* IDs follow DS5Dongle button_utils.h: eight hat positions, 19 buttons,
 * then Disable. An identity map preserves the complete original report. */
enum { DS5_BUTTONS = 27, DS5_DISABLED = 27 };

struct ds5_remap_table {
    uint8_t target[DS5_DISABLED+1];
    bool initialized;
    uint32_t changed;
};
static inline void ds5_remap_init(struct ds5_remap_table *map)
{
    if (map->initialized) return;
    for (unsigned i=0;i<sizeof(map->target);i++) map->target[i]=(uint8_t)i;
    map->changed=0;
    map->initialized=true;
}
/* One bit per source ID. Rebuild only when a host changes the table. */
static inline uint32_t ds5_remap_mask(const uint8_t map[DS5_BUTTONS])
{
    uint32_t changed = 0;
    for (unsigned i = 0; i < DS5_BUTTONS; ++i)
        if (map[i] != i && map[i] <= DS5_DISABLED) changed |= 1u << i;
    return changed;
}

static inline void ds5_remap_write(struct ds5_remap_table *map,const uint8_t *data,unsigned n)
{
    ds5_remap_init(map);
    if (n>sizeof(map->target)) n=sizeof(map->target);
    for (unsigned i=0;i<n;i++)
        map->target[i]=data[i]<=DS5_DISABLED ? data[i] : (uint8_t)i;
    map->changed = ds5_remap_mask(map->target);
}

static inline uint32_t ds5_remap_value(uint32_t buttons, const uint8_t map[DS5_BUTTONS],
                                       uint32_t changed)
{
    /* Source IDs 8..22 are contiguous in the wire report. The Edge's four
     * additional buttons follow one reserved bit. The hat names one direction. */
    const uint32_t standard = 0x07fff0u, edge = 0xf00000u;
    uint32_t pressed = ((buttons & standard) << 4) | ((buttons & edge) << 3);
    unsigned hat = buttons & 15;
    if (hat < 8) pressed |= 1u << hat;
    pressed &= changed;
    if (!pressed) return buttons;

    /* Clear sources before adding targets so swaps and shared targets work.
     * In a direction collision Pico's highest pressed source ID wins. */
    buttons &= ~(((pressed >> 4) & standard) | ((pressed >> 3) & edge));
    if (pressed & 0xffu) buttons = (buttons & ~15u) | 8u;
    while (pressed) {
        unsigned source = (unsigned)__builtin_ctz(pressed);
        pressed &= pressed - 1;
        unsigned target = map[source];
        if (target < 8)
            buttons = (buttons & ~15u) | target;
        else if (target < DS5_DISABLED)
            buttons |= 1u << (target - 4 + (target >= 23));
    }
    return buttons;
}

static inline void ds5_remap_buttons(uint8_t state[64], const uint8_t map[DS5_BUTTONS],
                                     uint32_t changed)
{
    uint32_t raw = state[8] | ((uint32_t)state[9] << 8) | ((uint32_t)state[10] << 16);
    uint32_t buttons = ds5_remap_value(raw, map, changed);
    state[8] = (uint8_t)buttons;
    state[9] = (uint8_t)(buttons >> 8);
    state[10] = (uint8_t)(buttons >> 16);
}
#endif
