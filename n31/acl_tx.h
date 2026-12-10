#ifndef N31_ACL_TX_H
#define N31_ACL_TX_H
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* One HCI handle. Signalling and HID share the FIFO, since a continuation
 * packet has no channel ID. Each emitted HCI packet consumes one credit. */
#ifdef N31_SPEAKER
enum { N31_ACL_SLOTS=8, N31_ACL_DATA=548 };
#else
enum { N31_ACL_SLOTS=8, N31_ACL_DATA=143 };
#endif
struct n31_acl_tx {
    unsigned mtu, limit, flight, head, count, offset;
    struct { uint16_t cid,size; uint8_t bytes[N31_ACL_DATA]; } queue[N31_ACL_SLOTS];
};
static inline void n31_acl_tx_reset(struct n31_acl_tx *tx)
{
    tx->flight=tx->head=tx->count=tx->offset=0;
}
static inline void n31_acl_limits(struct n31_acl_tx *tx,unsigned mtu,unsigned limit)
{
    tx->mtu=mtu>4 && limit ? mtu : 27;
    tx->limit=mtu>4 && limit ? limit : 1;
}
static inline void n31_acl_completed(struct n31_acl_tx *tx,unsigned count)
{
    tx->flight=count<tx->flight ? tx->flight-count : 0;
}
static inline bool n31_acl_enqueue(struct n31_acl_tx *tx,unsigned cid,const uint8_t *data,unsigned size)
{
    if (!size || size>N31_ACL_DATA || tx->count==N31_ACL_SLOTS) return false;
    unsigned index=(tx->head+tx->count)%N31_ACL_SLOTS;
    tx->queue[index].cid=(uint16_t)cid; tx->queue[index].size=(uint16_t)size;
    memcpy(tx->queue[index].bytes,data,size);
    ++tx->count;
    return true;
}
/* Only the first H4 fragment carries the four-byte L2CAP header. */
static inline unsigned n31_acl_frame(unsigned handle,unsigned cid,unsigned size,unsigned header,
                                     const uint8_t *data,unsigned n,uint8_t *h4)
{
    h4[0]=2; h4[1]=(uint8_t)handle;
    h4[2]=(uint8_t)((handle>>8)|(header?0x20:0x10));
    h4[3]=(uint8_t)(header+n); h4[4]=(uint8_t)((header+n)>>8);
    if (header) {
        h4[5]=(uint8_t)size; h4[6]=(uint8_t)(size>>8);
        h4[7]=(uint8_t)cid; h4[8]=(uint8_t)(cid>>8);
    }
    memcpy(h4+5+header,data,n);
    return 5+header+n;
}

/* The HID scheduler has an empty queue, an idle UART frame buffer and a
 * controller credit. Only the unsent tail must outlive the producer. */
static inline unsigned n31_acl_start(struct n31_acl_tx *tx,unsigned handle,unsigned cid,
                                     const uint8_t *data,unsigned size,uint8_t *h4)
{
    if (handle>0x0eff || !size || size>N31_ACL_DATA) return 0;
    unsigned sent=size;
    if (sent>tx->mtu-4) sent=tx->mtu-4;
    ++tx->flight;
    unsigned frame=n31_acl_frame(handle,cid,size,4,data,sent,h4);
    if (sent<size) {
        unsigned i=tx->head;
        tx->queue[i].cid=(uint16_t)cid; tx->queue[i].size=(uint16_t)size;
        memcpy(tx->queue[i].bytes+sent,data+sent,size-sent);
        tx->offset=sent;
        tx->count=1;
    }
    return frame;
}

static inline unsigned n31_acl_take(struct n31_acl_tx *tx,unsigned handle,uint8_t h4[9+N31_ACL_DATA])
{
    if (handle>0x0eff || !tx->count || tx->flight>=tx->limit) return 0;
    unsigned i=tx->head, size=tx->queue[i].size;
    unsigned header=tx->offset?0:4, n=size-tx->offset;
    if (n>tx->mtu-header) n=tx->mtu-header;
    unsigned frame=n31_acl_frame(handle,tx->queue[i].cid,size,header,tx->queue[i].bytes+tx->offset,n,h4);
    tx->offset+=n;
    ++tx->flight;
    if (tx->offset==size) {
        tx->head=(i+1)%N31_ACL_SLOTS; --tx->count; tx->offset=0;
    }
    return frame;
}
#endif
