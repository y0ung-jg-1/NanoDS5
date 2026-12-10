#ifndef N31_HCI_ACL_H
#define N31_HCI_ACL_H
#include <stdint.h>
#include <string.h>
#ifdef N31_INPUT_STATS
#include "ds5_link.h"
#endif

/* Reassemble one L2CAP PDU on the controller's single connected ACL link.
 * Track the boundary explicitly: continuation fragments do not repeat a CID. */
struct n31_acl {
    unsigned size, used;
    /* Two HIDP bytes precede the tag and common state in an enhanced PDU.
     * A 16-bit CID places that 64-byte copy on a word boundary. */
    uint16_t cid;
    uint8_t data[1024];
#ifdef N31_INPUT_STATS
    struct ds5_rx_stamp h4_start, pdu_start;
#endif
};
typedef void (*n31_l2cap_fn)(unsigned cid,const uint8_t *data,unsigned size);
static inline void n31_acl_input(struct n31_acl *a,unsigned handle,const uint8_t *p,
                                 unsigned n,n31_l2cap_fn deliver)
{
    if (n<5 || p[0]!=2 || (p[1]|((p[2]&15u)<<8))!=handle || (p[2]&0xc0)) return;
    unsigned flags=(p[2]>>4)&3, count=p[3]|((unsigned)p[4]<<8);
    if (count!=n-5) { a->size=0; return; }
    p+=5;
    if (flags!=1) {
        a->size=0;
        if (count<4) return;
        unsigned size=p[0]|((unsigned)p[1]<<8);
        if (!size || size>sizeof(a->data)) return;
        a->cid=p[2]|((unsigned)p[3]<<8);
        a->used=0; a->size=size;
#ifdef N31_INPUT_STATS
        a->pdu_start=a->h4_start;
#endif
        p+=4; count-=4;
        if (flags==3 && count!=size) { a->size=0; return; }
    } else if (!a->size) return;
    if (count>a->size-a->used) { a->size=0; return; }
    if (!a->used && count==a->size) {
        a->size=0; deliver(a->cid,p,count); return;
    }
    memcpy(a->data+a->used,p,count);
    a->used+=count;
    if (a->used==a->size) { a->size=0; deliver(a->cid,a->data,a->used); }
}
#endif
