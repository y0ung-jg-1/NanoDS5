#ifndef N31_GAME_SETTINGS_H
#define N31_GAME_SETTINGS_H
#include <stdint.h>

/* The sysctl word stores one upstream setting per byte, least significant first. */
struct ds5_game_settings {
    uint8_t trigger_reduction, speaker_gain, mic_source, lock_game_volume;
};
static inline struct ds5_game_settings ds5_unpack_settings(uint32_t word)
{
    struct ds5_game_settings s={(uint8_t)word,(uint8_t)(word>>8),
                                (uint8_t)(word>>16),(uint8_t)(word>>24)};
    return s;
}
static inline int ds5_valid_settings(uint32_t word)
{
    struct ds5_game_settings s=ds5_unpack_settings(word);
    return s.trigger_reduction<=10 && s.speaker_gain<=7 &&
           s.mic_source<=3 && s.lock_game_volume<=1;
}

/* The USB and Bluetooth common output bodies have the same field offsets. */
struct ds5_game_controls {
    uint8_t motor_power, audio_control, audio_control2;
};
static inline void ds5_remember_controls(struct ds5_game_controls *last,const uint8_t *body)
{
    if (body[1]&0x40) last->motor_power=body[36];
    if (body[0]&0x80) last->audio_control=body[7];
    if (body[1]&0x80) last->audio_control2=body[37];
}
static inline void ds5_apply_settings(uint8_t *body,const struct ds5_game_controls *last,
                                      struct ds5_game_settings s)
{
    if (s.trigger_reduction) {
        body[1]|=0x40;
        body[36]=(last->motor_power&15)|(s.trigger_reduction<<4);
    }
    if (s.speaker_gain) {
        body[1]|=0x80;
        body[37]=(last->audio_control2&0xf8)|s.speaker_gain;
    }
    if (s.mic_source) {
        body[0]|=0x80;
        body[7]=(last->audio_control&0xfc)|s.mic_source;
    }
    if (body[0]&0x80) body[7]|=0x08;
    if (s.lock_game_volume) {
        body[0]&=(uint8_t)~0x70;
        body[1]&=(uint8_t)~0x03;
    }
}
/* Apply a game's own sibling bits to this report. Only fields explicitly
 * enabled by the host are remembered for a later return to Auto. */
static inline void ds5_apply_game_report(uint8_t *body,struct ds5_game_controls *last,
                                         struct ds5_game_settings settings)
{
    struct ds5_game_controls current={body[36],body[7],body[37]};
    ds5_remember_controls(last,body);
    ds5_apply_settings(body,&current,settings);
}
/* Restore the game's most recent value when a manual override returns to Auto. */
static inline void ds5_settings_update(uint8_t *body,const struct ds5_game_controls *last,
                                       uint32_t old_word,uint32_t new_word)
{
    struct ds5_game_settings old=ds5_unpack_settings(old_word),s=ds5_unpack_settings(new_word);
    if (s.trigger_reduction!=old.trigger_reduction) { body[1]|=0x40; body[36]=last->motor_power; }
    if (s.speaker_gain!=old.speaker_gain) { body[1]|=0x80; body[37]=last->audio_control2; }
    if (s.mic_source!=old.mic_source) { body[0]|=0x80; body[7]=last->audio_control; }
    ds5_apply_settings(body,last,s);
}
#endif
