#include "panel.h"
#include "output_queue.h"
#include <assert.h>
#include <stdio.h>
static int enqueue_helper(struct ds5_output_queue *q,const uint8_t *src,unsigned size,uint32_t epoch)
{
    uint32_t pos;
    int r=ds5_output_stage(q,src,size,epoch,&pos);
    if (r>0) ds5_output_publish(q,pos);
    return r;
}
int main(void)
{
    uint8_t input[79]={0xa1,1,10,20,30,40,0x81,0x42,1,127,254};
    uint8_t state[64];
    ds5_panel_input(input,state);
    assert(state[0]==1 && state[4]==40 && state[5]==127 && state[6]==254);
    assert(state[8]==0x81 && state[9]==0x42 && state[10]==1 && !state[53]);
    assert(state[33]==0x80 && state[37]==0x80);
    input[1]=0x31;
    for(unsigned i=0;i<63;i++) input[3+i]=(uint8_t)i;
    ds5_panel_input(input,state);
    assert(state[0]==0x31 && !memcmp(state+1,input+3,63));
    uint8_t out[77];
    const uint8_t modes[]={5,0x21,0x25,0x26,0x22,0x23,0x27};
    for(unsigned i=0;i<7;i++) {
        uint8_t s[63]={0};
        ds5_panel_triggers(s,i,0x0c);
        assert(s[0]==0x0c && s[10]==modes[i] && !memcmp(s+10,s+21,10));
    }
    uint8_t lb[79];
    ds5_lightbar_report(lb,17,false,0x123456);
    assert(lb[0]==0xa2 && lb[1]==0x31 && lb[2]==16 && lb[3]==16 && lb[5]==4);
    assert(lb[48]==0x12 && lb[49]==0x34 && lb[50]==0x56);
    struct ds5_output_queue q={0};
    uint8_t body[63];
    for (unsigned i=0;i<sizeof(body);i++) body[i]=(uint8_t)(i+1);
    assert(enqueue_helper(&q,body,47,0)<0);
    q.epoch=1;
    uint32_t position;
    assert(ds5_output_stage(&q,body,47,1,&position)==1);
    assert(!ds5_peek(&q,1));
    q.slots[position%DS5_OUT_SLOTS].state[36]=0x51;
    ds5_output_publish(&q,position);
    assert(ds5_peek(&q,1)[36]==0x51 && !ds5_peek(&q,1)[47]);
    ds5_pop(&q);
    for (unsigned i=0;i<DS5_OUT_SLOTS;i++) {
        body[0]=(uint8_t)i;
        assert(enqueue_helper(&q,body,i+1,1)==1);
    }
    assert(enqueue_helper(&q,body,47,1)==0);
    for (unsigned i=0;i<DS5_OUT_SLOTS;i++) {
        const uint8_t *entry=ds5_peek(&q,1);
        assert(entry && entry[0]==i && !entry[i+1]);
        ds5_pop(&q);
    }
    assert(!ds5_peek(&q,1));
    q.head=q.tail=UINT32_MAX;
    assert(enqueue_helper(&q,body,47,1)==1);
    q.epoch=2;
    assert(enqueue_helper(&q,body,47,1)<0 && !ds5_peek(&q,2));
    assert(enqueue_helper(&q,body,sizeof(body),2)==1);
    ds5_host_output(out,31,ds5_peek(&q,2));
    assert(out[0]==0xf0 && out[1]==0x10 && !memcmp(out+2,body,sizeof(body)));
    for (unsigned i=65;i<73;i++) assert(!out[i]);
    ds5_output_crc(out);
    uint8_t s_oob[63]={0};
    ds5_panel_triggers(s_oob,7,0x0c);
    assert(s_oob[10]==5);
    puts("panel & output_queue tests passed");
}
