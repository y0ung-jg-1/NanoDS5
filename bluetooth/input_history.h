#ifndef N31_INPUT_HISTORY_H
#define N31_INPUT_HISTORY_H
#include <stdint.h>
#include <string.h>
#include "copy_report.h"

/* Caller serializes access. Keep at most three earlier button/contact states plus
 * the current sample. Keep the endpoints of a swipe and coalesce its interior. */
enum { N31_INPUT_HISTORY_SLOTS = 3 };
enum { N31_TOUCH_MOTION, N31_CONTACT_EDGE, N31_BUTTON_EDGE };
struct n31_input_history {
    uint8_t earlier[N31_INPUT_HISTORY_SLOTS][64];
    uint32_t last_buttons;
    uint16_t last_contacts;
    uint32_t last_xy[2];
    uint8_t order[N31_INPUT_HISTORY_SLOTS], priority[N31_INPUT_HISTORY_SLOTS];
    unsigned count;
    int active;
};

static inline uint32_t n31_buttons(const uint8_t state[64])
{
    if (!state[0]) return 8; /* Neutral hat in an empty panel snapshot. */
    return state[8] | ((uint32_t)state[9] << 8) | ((uint32_t)(state[10] & 0xf7) << 16);
}

/* An inactive contact's seven-bit ID is unspecified. Coordinates can change
 * freely without starting a new contact. */
static inline uint16_t n31_contacts(const uint8_t state[64])
{
    if (!state[0]) return 0x8080;
    unsigned first=state[33], second=state[37];
    return (first & 0x80 ? 0x80 : first) | ((second & 0x80 ? 0x80 : second) << 8);
}

static inline int n31_history_changed(const struct n31_input_history *h, const uint8_t state[64])
{
    return n31_buttons(state)!=h->last_buttons || n31_contacts(state)!=h->last_contacts;
}

/* Coordinates occupy three bytes after the contact ID in each four-byte slot. */
static inline uint32_t n31_touch_xy(const uint8_t *finger)
{
    return finger[1] | ((uint32_t)finger[2]<<8) | ((uint32_t)finger[3]<<16);
}

static inline int n31_same_positions(const uint8_t a[64], const uint8_t b[64], uint16_t contacts)
{
    return ((contacts & 0x80) || n31_touch_xy(a+33)==n31_touch_xy(b+33)) &&
           ((contacts & 0x8000) || n31_touch_xy(a+37)==n31_touch_xy(b+37));
}

static inline int n31_swipe_boundary(const struct n31_input_history *h,
                                     const uint8_t current[64], const uint8_t next[64])
{
    for (unsigned slot=0;slot<2;slot++) {
        const uint8_t *finger=current+33+4*slot, *following=next+33+4*slot;
        if (*finger & 0x80) continue;
        unsigned prior_id=(h->last_contacts >> (8*slot)) & 0xff;
        if (*finger == *following) {
            if (*finger != prior_id && n31_touch_xy(finger)!=n31_touch_xy(following)) return 1;
        } else if (*finger == prior_id && n31_touch_xy(finger)!=h->last_xy[slot]) {
            return 1;
        }
    }
    return 0;
}

static inline void n31_history_remember(struct n31_input_history *h, const uint8_t state[64],
                                        uint32_t buttons, uint16_t contacts)
{
    h->last_buttons=buttons;
    h->last_contacts=contacts;
    if (contacts!=0x8080) {
        h->last_xy[0]=n31_touch_xy(state+33);
        h->last_xy[1]=n31_touch_xy(state+37);
    }
}

static inline void n31_history_reset(struct n31_input_history *h, int active,
                                     const uint8_t current[64])
{
    h->active = active;
    h->count = 0;
    for (unsigned i=0;i<N31_INPUT_HISTORY_SLOTS;i++) h->order[i]=i;
    n31_history_remember(h,current,n31_buttons(current),n31_contacts(current));
}

/* Move just the indices. Reports and their optional timing data stay together. */
static inline void n31_history_remove(struct n31_input_history *h,unsigned index)
{
    uint8_t slot=h->order[index];
    for (unsigned i=index+1;i<h->count;i++) h->order[i-1]=h->order[i];
    h->order[--h->count]=slot;
}

static inline int n31_history_archive(struct n31_input_history *h, const uint8_t current[64],
                                      const uint8_t next[64])
{
    if (!h->active || !current[0]) return -1;
    uint32_t buttons = n31_buttons(current);
    uint16_t contacts = n31_contacts(current);
    unsigned priority = buttons != h->last_buttons ? N31_BUTTON_EDGE :
                        contacts != h->last_contacts ? N31_CONTACT_EDGE : N31_TOUCH_MOTION;
    uint16_t next_contacts=n31_contacts(next);
    int changing = priority!=N31_TOUCH_MOTION &&
                   (contacts!=next_contacts || buttons!=n31_buttons(next));
    if (!changing) {
        /* A steady contact needs history only at the last position before
         * release, or the first position before a newly landed finger moves. */
        if (contacts==0x8080 || (priority==N31_TOUCH_MOTION && contacts==next_contacts)) return -1;
        if (!n31_swipe_boundary(h,current,next)) return -1;
    }

    if (h->count == N31_INPUT_HISTORY_SLOTS) {
        unsigned oldest=0;
        for (unsigned i=1;i<h->count;i++) {
            if (h->priority[h->order[i]] < h->priority[h->order[oldest]]) oldest=i;
        }
        if (priority < h->priority[h->order[oldest]]) return -1;
        n31_history_remove(h,oldest);
    }
    unsigned slot=h->order[h->count++];
    n31_copy_report(h->earlier[slot], current);
    h->priority[slot]=priority;
    n31_history_remember(h,current,buttons,contacts);
    return (int)slot;
}

static inline void n31_history_consume(struct n31_input_history *h, const uint8_t current[64])
{
    if (h->count) {
        n31_history_remove(h,0);
    } else {
        n31_history_remember(h,current,n31_buttons(current),n31_contacts(current));
    }
}
#endif
