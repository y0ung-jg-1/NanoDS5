#ifndef N31_TOUCH_MOUSE_H
#define N31_TOUCH_MOUSE_H
#include <math.h>
#include <stdint.h>
#include <string.h>

enum { MOUSE_DEFAULT=(10<<2)|(10<<7)|(3<<12) };
struct mouse_contact { int x,y,id,down; };
struct touch_mouse {
    struct mouse_contact prev[2];
    float accum[4];
    int travel[2];
    uint32_t start, pressed_at;
    unsigned max_fingers, clicked, last_pad, chord, disabled;
    unsigned physical, head, count, last_sent, tap, tap_held;
    uint8_t edges[8];
};
static inline int mouse_abs(int x) { return x<0?-x:x; }
static inline int mouse_min(int a,int b) { return a<b?a:b; }
static inline void mouse_add(float *value,float delta)
{
    *value+=delta;
    if (*value>1024.0f) *value=1024.0f;
    if (*value<-1024.0f) *value=-1024.0f;
}
static inline void mouse_edge(struct touch_mouse *m,unsigned buttons)
{
    m->physical=buttons;
    if (m->count==8) return;
    m->edges[(m->head+m->count++)%8]=(uint8_t)buttons;
}
static inline void mouse_clear(struct touch_mouse *m,int mounted)
{
    unsigned sent=mounted?m->last_sent:0, disabled=m->disabled;
    memset(m,0,sizeof(*m));
    m->disabled=disabled; m->last_sent=sent;
    if (sent) mouse_edge(m,0);
}
static inline void mouse_input(struct touch_mouse *m,const uint8_t state[64],uint32_t cfg,uint32_t now)
{
    unsigned pad=(state[10]>>1)&1;
    if (!m->chord && !m->last_pad && pad && (state[10]&1)) {
        mouse_clear(m,1); m->disabled^=1; m->chord=1;
    }
    if (!pad) m->chord=0;
    if (m->disabled) { m->last_pad=pad; return; }
    unsigned fingers=0,single=0;
    int dx[2]={0,0}, dy[2]={0,0}, moved[2]={0,0};
    for (unsigned i=0;i<2;i++) {
        const uint8_t *p=state+33+4*i;
        struct mouse_contact f={p[1]|((p[2]&15)<<8),(p[2]>>4)|(p[3]<<4),p[0]&127,
                                state[0]==0x31 && !(p[0]&128)};
        if (f.down) {
            fingers++; single=i;
            if (m->prev[i].down && m->prev[i].id==f.id) {
                moved[i]=1; dx[i]=f.x-m->prev[i].x; dy[i]=f.y-m->prev[i].y;
            }
        }
        m->prev[i]=f;
    }
    if (!m->max_fingers && fingers) {
        m->start=now; m->travel[0]=m->travel[1]=0; m->clicked=pad;
    }
    if (fingers>m->max_fingers) m->max_fingers=fingers;
    if (!m->chord) {
        if (pad && !m->last_pad) { mouse_edge(m,fingers==2?2:1); m->clicked=1; }
        if (!pad && m->physical) mouse_edge(m,0);
    }
    m->last_pad=pad;
    for (unsigned i=0;i<2;i++)
        if (m->travel[i]<=40) m->travel[i]+=mouse_abs(dx[i])+mouse_abs(dy[i]);
    if (fingers==2 && moved[0] && moved[1]) {
        float gain=(float)((cfg>>7)&31)/400.0f;
        if (cfg&(1u<<16)) gain=-gain;
        mouse_add(&m->accum[2],(dy[0]+dy[1])*0.5f*gain);
        mouse_add(&m->accum[3],-(dx[0]+dx[1])*0.5f*gain);
    } else if (fingers==1 && m->max_fingers==1 && moved[single]) {
        int x=dx[single], y=dy[single], square=x*x+y*y;
        float gain=(float)((cfg>>2)&31)/10.0f;
        unsigned accel=(cfg>>12)&15;
        if (accel) {
            float strength=(float)accel/10.0f;
            float factor=1.0f+strength*2.0f;
            if (square<48*48) factor=1.0f+strength*sqrtf((float)square)/24.0f;
            gain*=factor;
        }
        mouse_add(&m->accum[0],dx[single]*gain);
        mouse_add(&m->accum[1],dy[single]*gain);
    } else if (!fingers && m->max_fingers) {
        if (!m->clicked && !m->chord && !(cfg&(1u<<17)) && now-m->start<=180 &&
            m->travel[0]<=40 && m->travel[1]<=40 && !m->tap)
            m->tap=m->max_fingers==2?2:1;
        m->max_fingers=0;
        for (unsigned i=0;i<4;i++) m->accum[i]=(float)(int)m->accum[i];
    }
}
/* Called only after the endpoint has space. Return one HID mouse input report. */
static inline int mouse_send(struct touch_mouse *m,uint32_t now,uint8_t data[6],
                             int (*submit)(const uint8_t *))
{
    unsigned buttons=m->physical;
    int queued=!m->tap_held && m->count;
    if (queued) buttons=m->edges[m->head];
    int press=m->tap && !m->tap_held && !queued && !buttons && !m->last_sent;
    int release=m->tap_held && now-m->pressed_at>=20;
    if (m->tap_held || press) buttons=release?0:m->tap;
    int changed=queued || buttons!=m->last_sent;
    data[0]=3; data[1]=(uint8_t)buttons;
    for (unsigned i=0;i<4;i++) {
        int delta=(int)m->accum[i];
        int value=delta<0 ? -mouse_min(-delta,127):mouse_min(delta,127);
        data[2+i]=(uint8_t)value;
        changed|=value!=0;
    }
    if (!changed) return 0;
    if (submit && !submit(data)) return -1;
    for (unsigned i=0;i<4;i++) m->accum[i]-=(float)(int8_t)data[2+i];
    m->last_sent=buttons;
    if (queued) { m->head=(m->head+1)%8; --m->count; }
    if (press) { m->tap_held=1; m->pressed_at=now; }
    if (release) { m->tap=0; m->tap_held=0; }
    return 1;
}
#endif
