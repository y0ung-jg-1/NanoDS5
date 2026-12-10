/* The NanoOS foreground loop owns the USB and Bluetooth callbacks. */
#include <stddef.h>
#include "ds5_link.h"
#include "../bluetooth/input_history.h"
#include "../bluetooth/game_settings.h"
#include "../bluetooth/feature.h"
#include "../bluetooth/haptics.h"
#include "../bluetooth/output_queue.h"
#include "../bluetooth/panel.h"

static struct ds5_feature_cache features;
static struct ds5_output_queue output;
static bool interrupt_armed;
_Alignas(4) static uint8_t input[64];
static uint32_t session, feature_since, input_revision;
static unsigned cursor, tries, sequence;
static bool waiting, startup_pending;
static uint32_t startup_rgb;
#if defined(DS5_TEST_RGB) || defined(N31_PANEL_PEER)
#ifdef DS5_TEST_RGB
static uint32_t panel_rgb=DS5_TEST_RGB;
#else
static uint32_t panel_rgb=0x1000000u; /* No selected-peer colour configured. */
#endif
#endif
#ifdef N31_PANEL_PEER
static uint8_t startup_trigger_sides;
static unsigned panel_preset;
void ds5_link_panel_style(uint32_t rgb,unsigned preset)
{
    panel_rgb=rgb;
    panel_preset=preset;
}
#endif
#ifdef N31_SPEAKER
/* Only fields explicitly set by the USB host are restored. Snapshot them
 * at link-up, before processing any game or audio writes for the new peer. */
static uint8_t saved_uac[10], startup_uac[10];
static bool uac_slot[DS5_OUT_SLOTS];
#endif
void ds5_link_hid_opened(uint32_t rgb)
{
    startup_rgb = rgb;
#ifdef N31_PANEL_PEER
    bool selected=ds5_nano_is_panel_peer();
    if (selected && panel_rgb<=0xffffffu) startup_rgb=panel_rgb;
    startup_trigger_sides=selected && panel_preset ? 0x0c : 0;
#endif
#ifdef N31_SPEAKER
    memcpy(startup_uac,saved_uac,sizeof(startup_uac));
#endif
    startup_pending = true;
}
static struct ds5_haptics playback;
static unsigned audio_counter, interrupt_mtu=672;
static bool last_was_audio;
/* Basic HID reports carry neither the headset jack nor the mute switch. */
static uint8_t controller_audio_status;
static bool mute_light_pending;
/* Deliver the latest light transition after USB outputs already accepted. */
static uint32_t mute_light_after;
/* The upstream v5 settings payload is a packed byte layout. Keep settings
 * for this boot across USB resets and Bluetooth link replacement. */
static struct ds5_config_wire config={
    .version=5,.gain_le={0,0,128,63},.speaker_volume=100,.headset_volume=100,
#ifdef N31_SPEAKER
    .speaker_gain=2,
#endif
    .buffer=48,
    .inactive_minutes=30,.poll=N31_POLL_MODE,.controller=2,.gpio=255,.speed=10,.scroll=10,.accel=3
};
static uint32_t gain_extra;
const struct ds5_config_wire *ds5_link_config(void) { return &config; }
static struct ds5_game_controls last_controls;
static uint32_t game_settings(const struct ds5_config_wire *c)
{
    return c->trigger | ((uint32_t)c->speaker_gain<<8) | ((uint32_t)c->mic<<16) |
           ((uint32_t)(c->volume_lock==1)<<24);
}
#ifdef N31_INPUT_STATS
#include "timer.h"
uint32_t tusb_time_millis_api(void);
static struct { uint32_t ms,us; } queue_time[DS5_OUT_SLOTS];
unsigned ds5_link_queue_depth(void) { return output.head-output.tail; }
#endif
enum output_origin { GAME_OUTPUT, CONFIG_OUTPUT, UAC_OUTPUT };
static bool enqueue_state(const uint8_t *state,unsigned size,uint32_t epoch,enum output_origin origin)
{
    if (origin!=GAME_OUTPUT && !ds5_link_control_room()) return false;
    uint32_t position;
    if (ds5_output_stage(&output,state,size,epoch,&position)<=0) return false;
    unsigned slot=position%DS5_OUT_SLOTS;
    if (origin==GAME_OUTPUT) {
        uint8_t *body=output.slots[slot].state;
        ds5_apply_game_report(body,&last_controls,ds5_unpack_settings(game_settings(&config)));
    }
#ifdef N31_SPEAKER
    uac_slot[slot]=origin==UAC_OUTPUT;
#endif
#ifdef N31_INPUT_STATS
    queue_time[slot].ms=tusb_time_millis_api();
    queue_time[slot].us=USEC;
    if (origin==GAME_OUTPUT) ++ds5_output_counters.host_queued;
    else ++ds5_output_counters.internal_queued;
#endif
    ds5_output_publish(&output,position);
#ifdef N31_INPUT_STATS
    ds5_output_pressure_changed();
#endif
    return true;
}
static bool queue_settings(uint32_t old,uint32_t next)
{
    uint8_t state[DS5_OUT_SIZE]={0};
    ds5_settings_update(state,&last_controls,old,next);
    return enqueue_state(state,sizeof(state),session,CONFIG_OUTPUT);
}
#ifdef N31_SPEAKER
#include "speaker.h"
#include "microphone.h"
#include "mic_elastic.h"
static struct n31_mic_elastic microphone;
static struct n31_mic_frame mic_queue[8];
static unsigned mic_epoch, mic_number, mic_head, mic_count;
static bool mic_active, mic_sent, mic_sync_pending;
static bool mic_enabled(void) { return mic_active && config.mic!=3; }
static bool muted[2];
static int16_t volume[2]={0,48*256};
static void reset_mic_data(void)
{
    if (!++mic_epoch) ++mic_epoch;
    mic_number=mic_head=mic_count=0;
    n31_elastic_reset(&microphone);
}
int ds5_uac_get(bool mic,unsigned selector)
{
    return selector==1 ? (int)muted[mic] : volume[mic];
}
static bool apply_uac(uint8_t state[10],bool mic,unsigned selector,int value)
{
    if (selector==1 && (value==0 || value==1)) {
        bool mic_mute=mic ? value : muted[1];
        bool spk_mute=mic ? muted[0] : value;
        state[1]=2;
        state[9]=(mic_mute?0x10:0)|(spk_mute?0x60:0);
    } else if (selector==2 && value>=(mic?0:-100*256) && value<=(mic?48*256:0)) {
        state[0]|=mic ? 0x40 : 0x30;
        if (mic) state[6]=(uint8_t)(value/256);
        else state[4]=state[5]=(uint8_t)((100*256+value)/256);
    } else return false;
    return true;
}
bool ds5_uac_set(uint32_t epoch,bool mic,unsigned selector,int value)
{
    uint8_t state[10]={0};
    if (!apply_uac(state,mic,selector,value)) return false;
    if (config.volume_lock==2) return epoch==session && ds5_link_product();
    if (!enqueue_state(state,sizeof(state),epoch,UAC_OUTPUT)) return false;
    apply_uac(saved_uac,mic,selector,value);
    if (selector==1) {
        if (mic && muted[1]!=(bool)value) {
            /* USB must not release samples buffered before a mute transition. */
            reset_mic_data();
        }
        muted[mic]=(bool)value;
    } else volume[mic]=(int16_t)value;
    return true;
}
bool ds5_capture_set(bool active)
{
    if (active && (!ds5_link_product() || interrupt_mtu<143 || !ds5_speaker_transport_fast())) return false;
    mic_active=active;
    reset_mic_data();
    return true;
}
unsigned ds5_capture_usb(int16_t stereo[98])
{
    return mic_enabled() ? n31_elastic_read(&microphone,stereo) : 0;
}
static void receive_mic(const uint8_t *p,unsigned size)
{
    if (!mic_enabled() || muted[1] || size!=79 || p[0]!=0xa1 || p[1]!=0x31 || !(p[2]&2)) return;
    uint32_t crc=~ds5_crc32_extend(0xffffffffu,p,size-4);
    if (crc!=ds5_crc32_trailer(p+size-4)) return;
    struct n31_mic_frame *f=&mic_queue[mic_head];
    f->epoch=mic_epoch;
    f->number=++mic_number;
    memcpy(f->opus,p+4,sizeof(f->opus));
    mic_head=(mic_head+1)%8;
    if (mic_count<8) ++mic_count;
}
bool ds5_capture_work(struct n31_mic_frame *frame)
{
    if (!mic_count) return false;
    *frame=mic_queue[(mic_head+8-mic_count)%8];
    --mic_count;
    return true;
}
bool ds5_capture_current(const struct n31_mic_frame *frame)
{
    return mic_enabled() && frame->epoch==mic_epoch && mic_number-frame->number<=8;
}
void ds5_capture_result(const struct n31_mic_frame *frame,const int16_t mono[480])
{
    if (ds5_capture_current(frame)) n31_elastic_push(&microphone,mono);
}
void ds5_capture_failed(const struct n31_mic_frame *frame)
{
    if (ds5_capture_current(frame)) ds5_capture_set(false);
}
enum { SPEAKER_HAPTICS_ONLY=3 };
static unsigned playback_epoch;
bool ds5_codec_current(const struct n31_encoded_frame *work)
{
    if (work->epoch!=playback_epoch || !playback.capture || !playback.count) return false;
    unsigned first=(playback.head+6-playback.count)%6;
    return work->frame-playback.speaker_frame[first]<playback.count;
}
const int16_t *ds5_codec_work(struct n31_encoded_frame *work)
{
    if (interrupt_mtu<399) return NULL;
    const int16_t *pcm=ds5_speaker_take_pcm(&playback,&work->frame);
    if (pcm) work->epoch=playback_epoch;
    return pcm;
}
bool ds5_codec_result(const struct n31_encoded_frame *frame)
{
    return ds5_speaker_result(&playback,playback_epoch,frame);
}
void ds5_codec_failed(unsigned epoch)
{
    if (epoch==playback_epoch) playback.capture=0;
}
#endif

/* Ignore unassigned board pins and preserve the option fallbacks supported
 * by earlier saved N31 profiles. The other saved fields are checked strictly. */
static void normalize_device_options(struct ds5_config_wire *c)
{
    if (c->inactive_minutes>60) c->inactive_minutes=30;
    if (c->disable_led>1) c->disable_led=0;
    if (c->controller>2) c->controller=2;
    if (c->serial>1) c->serial=0;
    if (c->keyboard>1) c->keyboard=0;
    if (c->wake>1) c->wake=0;
    c->gpio=255;
    if (c->disconnect_dock>1) c->disconnect_dock=0;
    if (c->sleep_dock>1) c->sleep_dock=0;
}

/* Pico v5 validates each member after overlaying the received prefix. A
 * foreign version resets the whole body. The nano has no external status pin. */
static void normalize_config(struct ds5_config_wire *c)
{
    if (c->version!=5) {
        memset(c,0xff,sizeof(*c));
        c->version=5;
    }
    uint32_t gain;
    memcpy(&gain,c->gain_le,sizeof(gain));
    if (gain<0x3f800000u || gain>0x40000000u) {
        gain=0x3f800000u;
        memcpy(c->gain_le,&gain,sizeof(gain));
    }
    normalize_device_options(c);
    if (c->speaker_volume>127) c->speaker_volume=100;
    if (c->headset_volume>127) c->headset_volume=100;
    if (c->speaker_gain>7) c->speaker_gain=2;
    if (c->poll>3) c->poll=1;
    if (c->buffer<16 || c->buffer>128) c->buffer=48;
    if (c->mic>3) c->mic=0;
    if (c->speaker>3) c->speaker=0;
    if (c->trigger>10) c->trigger=0;
    if (c->volume_lock>2) c->volume_lock=0;
    if (c->gpio_mode>1) c->gpio_mode=0;
    if (c->packet>1) c->packet=0;
    if (c->mouse>2) c->mouse=0;
    if (c->speed<1 || c->speed>20) c->speed=10;
    if (c->scroll<1 || c->scroll>20) c->scroll=10;
    if (c->invert>1) c->invert=0;
    if (c->tap_disable>1) c->tap_disable=0;
    if (c->accel>10) c->accel=3;
}

static enum ds5_write_result apply_config(struct ds5_config_wire next)
{
#ifndef N31_SPEAKER
    if (next.volume_lock==2 || next.speaker!=config.speaker) return DS5_WRITE_REJECTED;
#endif
    uint32_t before=game_settings(&config), after=game_settings(&next);
    /* Keep the setting change ordered with game output already acknowledged by USB. */
    if (((before^after)&0xffffffu) && ds5_link_product() && !queue_settings(before,after))
        return DS5_WRITE_BUSY;
#ifdef N31_SPEAKER
    bool change_mic=config.mic!=next.mic;
    bool change_speaker=(config.speaker==3)!=(next.speaker==3);
#endif
    if (config.disconnect_dock!=next.disconnect_dock || config.sleep_dock!=next.sleep_dock)
        ds5_nano_dock_reset(config.sleep_dock!=next.sleep_dock);
    if (next.serial && !config.serial) (void)ds5_nano_board_serial();
    config=next;
    ds5_usb_mouse_config(&config);
#ifdef N31_SPEAKER
    if (change_mic) {
        reset_mic_data();
        ds5_capture_flush_usb();
    }
    if (change_speaker && playback.active) {
        ++playback_epoch;
        playback.capture=config.speaker!=3 && ds5_speaker_transport_fast();
        /* Keep queued rear-channel waveforms. Discard front-channel audio from
         * the previous route, including samples of a partially collected frame. */
        if (playback.capture) {
            for (unsigned i=0;i<6;i++) playback.speaker_state[i]=SPEAKER_HAPTICS_ONLY;
            memset(playback.pcm[playback.pcm_head],0,(playback.pcm_frames%512)*2*sizeof(int16_t));
        }
    }
#endif
    uint32_t gain;
    memcpy(&gain,next.gain_le,sizeof(gain));
    gain_extra=gain-0x3f800000u;
    playback.gain_extra_q23=gain_extra;
    return DS5_WRITE_ACCEPTED;
}

enum ds5_write_result ds5_link_try_config_update(const uint8_t *data,unsigned size)
{
    if (!size) return DS5_WRITE_ACCEPTED; /* Config command with an empty prefix. */
    struct ds5_config_wire next=config;
    if (size>sizeof(next)) size=sizeof(next);
    memcpy(&next,data,size);
    normalize_config(&next);
    return apply_config(next);
}

bool ds5_link_config_update(const uint8_t *data,unsigned size)
{
    return ds5_link_try_config_update(data,size)==DS5_WRITE_ACCEPTED;
}

bool ds5_link_config_restore(const struct ds5_config_wire *saved)
{
    struct ds5_config_wire portable=*saved;
    normalize_device_options(&portable);
    struct ds5_config_wire next=portable;
    normalize_config(&next);
    return !memcmp(&next,&portable,sizeof(next)) && apply_config(next)==DS5_WRITE_ACCEPTED;
}


uint8_t ds5_link_audio_flags(void)
{
#ifdef N31_SPEAKER
    return 0x80 | (mic_enabled() ? 1 : 0) |
           (playback.capture && interrupt_mtu>=399 ? 2 : 0);
#else
    return 0x80;
#endif
}

void ds5_link_playback(bool active)
{
    /* Empty the ring and restart sample counters. Every PCM slot is filled
     * before encoding, and only a completed encode publishes an Opus slot. */
    memset(&playback,0,offsetof(struct ds5_haptics,pcm));
    playback.active=active;
    playback.gain_extra_q23=gain_extra;
#ifdef N31_SPEAKER
    if (!++playback_epoch) ++playback_epoch;
    playback.capture=active && config.speaker!=3 && ds5_speaker_transport_fast();
#endif
    last_was_audio=false;
}
void ds5_link_pcm(const uint8_t *pcm,unsigned size)
{
    ds5_haptics_pcm(&playback,pcm,size);
}
void ds5_link_mtu(unsigned mtu) { interrupt_mtu=mtu; }

#if defined(DS5_TEST_RGB) || defined(N31_PANEL_PEER)
static enum { LIGHT_WAIT_LINK, LIGHT_WAIT_ANIMATION, LIGHT_WAIT_COLOR,
              LIGHT_COLOR_SENT, LIGHT_GAME_CONTROL } light_stage;
static uint32_t light_since;
bool ds5_link_lightbar_tick(uint32_t now_ms,ds5_send_fn send)
{
    if (panel_rgb>0xffffffu) return false;
    if (light_stage==LIGHT_WAIT_LINK) { light_since=now_ms; light_stage=LIGHT_WAIT_ANIMATION; }
    if (light_stage>=LIGHT_COLOR_SENT || interrupt_mtu<79) return false;
    bool setup=light_stage==LIGHT_WAIT_ANIMATION;
    if (setup) {
        uint32_t sensor_ticks;
        memcpy(&sensor_ticks,input+28,sizeof(sensor_ticks));
        /* SDL observes the end of the wireless pairing animation at this
         * sensor timestamp. Basic reports have no sensor clock. */
        bool animation_finished=!startup_pending && input[0]==0x31 && sensor_ticks>=10200000u;
        if (!animation_finished && now_ms-light_since<12000u) return false;
    } else if (now_ms-light_since<100u) return false;
    uint8_t packet[79];
    ds5_lightbar_report(packet,sequence++,setup,panel_rgb);
    send(false,packet,sizeof(packet));
    light_stage=setup ? LIGHT_WAIT_COLOR : LIGHT_COLOR_SENT;
    light_since=now_ms;
    return true;
}
#endif

#include "edge_profiles.inc"

void ds5_link_reset(void)
{
    ds5_nano_dock_reset(true);
    if (!++session) ++session;
    memset(&features,0,sizeof(features));
    memset(&profiles,0,offsetof(struct ds5_profile_state,cache));
    interrupt_armed=false;
    output.epoch=output.head=output.tail=0;
#ifdef N31_INPUT_STATS
    ds5_output_pressure_changed();
#endif
    memset(&last_controls,0,sizeof(last_controls));
    memset(input,0,sizeof(input));
    controller_audio_status=0;
    mute_light_pending=false;
    ++input_revision;
    waiting=startup_pending=false;
#if defined(DS5_TEST_RGB) || defined(N31_PANEL_PEER)
    light_stage=LIGHT_WAIT_LINK;
#endif
    ds5_link_playback(false);
#ifdef N31_SPEAKER
    ds5_capture_set(false);
    mic_sent=mic_sync_pending=false;
#endif
    interrupt_mtu=672;
    cursor=tries=sequence=audio_counter=0;
}
uint32_t ds5_link_epoch(void) { return session; }
unsigned ds5_link_product(void)
{
    if (!output.epoch || interrupt_mtu<79) return 0;
    return features.report[2][22]==0x44 ? DS5_EDGE_PID : DS5_STANDARD_PID;
}
bool ds5_link_receive(bool control,const uint8_t *p,unsigned size)
{
    if (!session || !size) return false;
    if (!control) {
#ifdef N31_SPEAKER
        if (size>2 && p[1]==0x31 && (p[2]&2)) { receive_mic(p,size); return false; }
#endif
        uint8_t basic[5];
        if (!ds5_decode(p,size,basic)) return false;
        ds5_panel_input(p,input);
        if (input[0]==0x31) {
            if ((input[54]^controller_audio_status)&4) {
                mute_light_pending=true;
                mute_light_after=output.head;
            }
            controller_audio_status=input[54];
        }
#ifdef N31_INPUT_STATS
        ds5_usb_stamp_input(input,session);
#endif
        if (config.wake) ds5_usb_wake_input(input);
        if (input[0]==0x31 && config.mouse) ds5_usb_touch_input(input);
        ++input_revision;
        ds5_usb_input_arrived(input);
        if (ds5_shortcuts_configured && input[0]==0x31) ds5_usb_shortcut_input(input);
        return true;
    }
    if (cursor>=DS5_FEATURE_COUNT) { profile_reply(p,size); return false; }
    if (!waiting) return false;
    unsigned id=ds5_features[cursor].id;
    if (p[0]==0xa3 && size>=2 && p[1]==id) {
        if (ds5_feature_valid(id,p+1,size-1)) {
            memcpy(features.report[cursor],p+1,size-1);
            tries=0;
            if (++cursor==DS5_FEATURE_COUNT) {
                output.epoch=session;
                /* Reapply manual controls to the new peer before game output. */
                uint32_t settings=game_settings(&config);
#ifdef N31_SPEAKER
                const uint32_t defaults=2u<<8;
#else
                const uint32_t defaults=0;
#endif
                if ((settings&0xffffffu)!=defaults) (void)queue_settings(defaults,settings);
            }
        }
        waiting=false;
    } else if (size==1 && (p[0]&0xf0)==0) {
        waiting=false; /* HID handshake in lieu of data */
    }
    return false;
}
bool ds5_link_has_input(void) { return input[0]!=0; }
bool ds5_link_enhanced(void) { return input[0]==0x31; }
uint32_t ds5_link_input_revision(void) { return input_revision; }
void ds5_link_input(uint8_t data[64])
{
    n31_copy_report(data,input);
    if (!input[0]) { memset(data+1,128,4); data[8]=8; }
    if (input[0]!=0x31) data[33]=data[37]=0x80;
    data[0]=1;
}
unsigned ds5_link_feature(unsigned id,uint8_t data[64])
{
    return ds5_feature_copy(&features,id,data);
}
unsigned ds5_link_room(void)
{
    return output.epoch ? DS5_OUT_SLOTS-(output.head-output.tail) : 0;
}
/* An interrupt OUT posted to the USB controller can already be ACKed on
 * the bus before the foreground sees its completion. Keep its slot until
 * the HID driver consumes or cancels that transfer. */
void ds5_link_interrupt_armed(bool armed)
{
    interrupt_armed=armed;
}
bool ds5_link_control_room(void)
{
    return ds5_link_room()>(unsigned)interrupt_armed;
}
bool ds5_link_queue(uint32_t epoch,const uint8_t *data,unsigned size)
{
    if (!ds5_link_product() || !enqueue_state(data,size,epoch,GAME_OUTPUT)) return false;
#ifdef N31_PANEL_PEER
    /* Only an accepted game write takes ownership, independently for L2/R2. */
    if (startup_pending) startup_trigger_sides&=(uint8_t)~data[0];
#endif
#if defined(DS5_TEST_RGB) || defined(N31_PANEL_PEER)
    /* Release, RGB and fade each take ownership of the wireless lightbar.
     * Player LEDs, brightness and improved rumble can coexist with saved RGB. */
    if (light_stage<LIGHT_COLOR_SENT && ((size>1 && (data[1]&0x0c)) ||
                                         (size>38 && (data[38]&2))))
        light_stage=LIGHT_GAME_CONTROL;
#endif
    return true;
}
/* Pico update_state carries 63 state bytes in its fixed-tag 0x32 report.
 * Both commands here use the common 47-byte state prefix. The small-MTU
 * fallback uses a sequenced 0x31 report on the same interrupt channel. */
static void send_controller_state(ds5_send_fn send, const uint8_t *state, unsigned used)
{
    uint8_t packet[143] = {0xa2};
    unsigned size;
    if (interrupt_mtu >= sizeof(packet)) {
        packet[1] = 0x32;
        packet[2] = 0x10;
        packet[3] = 0x90;
        packet[4] = 0x3f;
        memcpy(packet + 5, state, used);
        size = sizeof(packet);
    } else {
        packet[1] = 0x31;
        packet[2] = (uint8_t)(sequence++ << 4);
        packet[3] = 0x10;
        memcpy(packet + 4, state, used);
        size = 79;
    }
    ds5_audio_crc(packet + 2, size - 2, packet[1]);
    send(false, packet, size);
}

static void send_startup_state(ds5_send_fn send)
{
    uint8_t state[47] = {0};
#ifdef N31_SPEAKER
    memcpy(state,startup_uac,sizeof(startup_uac));
#endif
#ifdef N31_PANEL_PEER
    ds5_panel_triggers(state,panel_preset,startup_trigger_sides);
    if (startup_trigger_sides && config.trigger) {
        state[1]|=0x40;
        state[36]=(last_controls.motor_power&15u)|(config.trigger<<4);
    }
#endif
    state[0] |= 0x80;              /* Apply audio routing. */
    state[7] = 0x08 | config.mic;  /* Noise cancellation and selected source. */
    state[1] |= 0x04;
    state[38] = 3;                 /* Apply brightness and fade. */
    state[41] = 2;                 /* Fade out the wireless connection light. */
    state[44] = (uint8_t)(startup_rgb >> 16);
    state[45] = (uint8_t)(startup_rgb >> 8);
    state[46] = (uint8_t)startup_rgb;
    send_controller_state(send, state, sizeof(state));
    startup_pending = false;
    profiles.refresh |= 1u << peer_index(0x22);
#ifdef N31_SPEAKER
    mic_sync_pending = true;
#endif
}

static void send_mute_light(ds5_send_fn send)
{
    const uint8_t state[9] = {[1] = 1, [8] = (controller_audio_status & 4) != 0};
    send_controller_state(send, state, sizeof(state));
    mute_light_pending=false;
}
void ds5_link_service(uint32_t now_ms,ds5_send_fn send)
{
    if (!session) return;
    if (cursor<DS5_FEATURE_COUNT) {
        /* Slow or busy peers can miss more than two requests. Keep accepting
         * a late matching reply while spacing further attempts up to 6.4 s. */
        uint32_t interval = tries < 2 ? (waiting ? 800u : 0u) : 800u << (tries - 1u);
        if (tries && now_ms - feature_since < interval) return;
        uint8_t request[]={0x43,ds5_features[cursor].id}; /* HIDP GET_REPORT Feature */
        send(true,request,sizeof(request));
        if (tries < 4) ++tries;
        waiting=true;
        feature_since=now_ms;
        return;
    }
    if (startup_pending && interrupt_mtu>=79) {
        send_startup_state(send);
        return;
    }
#ifdef N31_SPEAKER
    if (interrupt_mtu>=143 && (mic_sync_pending || mic_sent!=mic_enabled())) {
        uint8_t packet[143]={0xa2};
        ds5_mic_control_report(mic_enabled(),sequence++,packet+1);
        send(false,packet,sizeof(packet));
        mic_sent=mic_enabled();
        mic_sync_pending=false;
        return;
    }
#endif
    const uint8_t *state=ds5_peek(&output,session);
    bool send_light=mute_light_pending && output.tail==mute_light_after;
    bool game_ready=(state || send_light) && interrupt_mtu>=79;
    bool profile_pending=profiles.count || profiles.requested || profiles.refresh;
    /* Once an audio PDU finishes, give an already accepted game output its
     * interrupt-channel turn before sending another HID control transaction. */
    if (profile_pending && !profiles.yield_once && !(last_was_audio && game_ready) &&
        profile_service(now_ms,send)) return;
    if (playback.active && interrupt_mtu>=143 && (!game_ready || !last_was_audio)) {
        unsigned frames=config.packet ? 1 : 2;
        bool speaker=false;
#ifdef N31_SPEAKER
        uint8_t packet[548];
        speaker=playback.capture && interrupt_mtu>=399;
        if (speaker && interrupt_mtu<548) frames=1;
        if (speaker && playback.count) {
            unsigned first=(playback.head+6-playback.count)%6;
            if (playback.speaker_state[first]==SPEAKER_HAPTICS_ONLY) {
                speaker=false;
                if (playback.count==1 || playback.speaker_state[(first+1)%6]!=SPEAKER_HAPTICS_ONLY)
                    frames=1;
            }
        }
#else
        uint8_t packet[143];
#endif
        unsigned last_frame;
        bool headset=config.speaker==2 || (!config.speaker && (controller_audio_status&1));
        unsigned size=ds5_audio_body(&playback,packet+2,frames,speaker,headset,sequence,audio_counter,config.buffer,&last_frame);
        if (size) {
            packet[0]=0xa2;
            packet[1]=speaker ? (frames==1 ? 0x36 : 0x39) : 0x32;
#ifdef N31_SPEAKER
            if (mic_enabled()) packet[5]|=1;
#endif
            ds5_audio_crc(packet+2,size,packet[1]);
            send(false,packet,size+2);
            ds5_audio_commit(&playback,last_frame);
            ++playback.submitted; ++sequence; audio_counter+=frames;
            profiles.yield_once=false;
            last_was_audio=true;
            return;
        }
    }
    if (!game_ready) {
        /* Yield to actual audio or game traffic, without wasting a radio
         * opportunity when only a profile command can make progress. */
        if (profile_pending && profiles.yield_once) profile_service(now_ms,send);
        return;
    }
    profiles.yield_once=false;
    last_was_audio=false;
    if (send_light) {
        send_mute_light(send);
        return;
    }
#ifdef N31_SPEAKER
    if (uac_slot[output.tail%DS5_OUT_SLOTS]) send_controller_state(send,state,sizeof(saved_uac));
    else
#endif
    {
        _Alignas(4) uint8_t report[79];
        report[0]=0xa2;
        report[1]=0x31;
        ds5_host_output(report+2,sequence++,state);
        ds5_output_crc(report+2);
        send(false,report,sizeof(report));
    }
    ds5_pop(&output);
#ifdef N31_INPUT_STATS
    unsigned slot=(output.tail-1)%DS5_OUT_SLOTS;
    unsigned bin=ds5_latency_bin(queue_time[slot].ms,queue_time[slot].us);
    ++ds5_output_counters.queue_latency[bin];
    ++ds5_output_counters.handed_off;
    ds5_output_pressure_changed();
#endif
}
