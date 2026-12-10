#ifndef N31_DS5_FEATURE_H
#define N31_DS5_FEATURE_H
#include <stdint.h>
#include <string.h>
#include "ds5_crc32.h"

/* Sizes include the report ID and, on Bluetooth, the trailing CRC. */
enum { DS5_FEATURE_COUNT=3 };
static const struct { uint8_t id, size; } ds5_features[DS5_FEATURE_COUNT]={
    {5,41}, {9,20}, {0x20,64}
};
struct ds5_feature_cache {
    uint8_t report[DS5_FEATURE_COUNT][64];
};
static inline int ds5_feature_slot(unsigned id)
{
    for (int i=0;i<DS5_FEATURE_COUNT;i++)
        if (ds5_features[i].id==id) return i;
    return -1;
}
static inline int ds5_feature_valid(unsigned id,const uint8_t *p,unsigned n)
{
    int slot=ds5_feature_slot(id);
    if (slot<0 || n!=ds5_features[slot].size || p[0]!=id) return 0;
    uint32_t crc=~ds5_crc32_extend(ds5_crc32_byte(0xffffffffu,0xa3),p,n-4);
    return crc==ds5_crc32_trailer(p+n-4);
}
static inline unsigned ds5_feature_copy(const struct ds5_feature_cache *cache,
                                        unsigned id,uint8_t *out)
{
    int slot=ds5_feature_slot(id);
    if (slot<0 || cache->report[slot][0]!=id) return 0;
    unsigned size=ds5_features[slot].size;
    memcpy(out,cache->report[slot],size);
    return size;
}
#endif
