#ifndef N31_DS5_OUTPUT_QUEUE_H
#define N31_DS5_OUTPUT_QUEUE_H
#include <stdint.h>
#include <string.h>

/* One USB producer and one Bluetooth consumer. Epoch zero closes admission.
 * A delayed producer from an old connection cannot target its successor. */
enum { DS5_OUT_SLOTS=8, DS5_OUT_SIZE=63 };
struct ds5_output_queue {
    uint32_t head, tail, epoch;
    struct {
        uint32_t epoch;
        uint8_t state[DS5_OUT_SIZE];
    } slots[DS5_OUT_SLOTS];
};
/* The sole producer can finish its settings edits before publishing head.
 * A staged slot is invisible to the consumer until ds5_output_publish. */
static inline int ds5_output_stage(struct ds5_output_queue *q,const uint8_t *src,unsigned size,
                                   uint32_t origin,uint32_t *position)
{
    uint32_t epoch=__atomic_load_n(&q->epoch,__ATOMIC_ACQUIRE);
    uint32_t head=__atomic_load_n(&q->head,__ATOMIC_RELAXED);
    uint32_t tail=__atomic_load_n(&q->tail,__ATOMIC_ACQUIRE);
    if (!epoch || epoch!=origin || !size || size>DS5_OUT_SIZE) return -1;
    if (head-tail>=DS5_OUT_SLOTS) return 0;
    unsigned i=head%DS5_OUT_SLOTS;
    q->slots[i].epoch=epoch;
    memcpy(q->slots[i].state,src,size);
    if (size<DS5_OUT_SIZE) memset(q->slots[i].state+size,0,DS5_OUT_SIZE-size);
    *position=head;
    return 1;
}
static inline void ds5_output_publish(struct ds5_output_queue *q,uint32_t position)
{
    __atomic_store_n(&q->head,position+1,__ATOMIC_RELEASE);
}
static inline void ds5_pop(struct ds5_output_queue *q)
{
    uint32_t tail=__atomic_load_n(&q->tail,__ATOMIC_RELAXED);
    __atomic_store_n(&q->tail,tail+1,__ATOMIC_RELEASE);
}
static inline const uint8_t *ds5_peek(struct ds5_output_queue *q,uint32_t epoch)
{
    uint32_t head=__atomic_load_n(&q->head,__ATOMIC_ACQUIRE);
    uint32_t tail=__atomic_load_n(&q->tail,__ATOMIC_RELAXED);
    while (tail!=head) {
        unsigned i=tail%DS5_OUT_SLOTS;
        if (q->slots[i].epoch==epoch) return q->slots[i].state;
        ds5_pop(q);
        ++tail;
    }
    return 0;
}
#endif
