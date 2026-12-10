#ifndef DS5_CONFIG_WIRE_H
#define DS5_CONFIG_WIRE_H
#include <stdint.h>

/* Config_body v5, as transferred by DS5Dongle 5ecd384. Each member has
 * byte alignment, including the little-endian IEEE 754 haptics gain. */
struct ds5_config_wire {
    uint8_t version, gain_le[4], speaker_volume, headset_volume, speaker_gain;
    uint8_t inactive_minutes, disable_led, poll, buffer, controller, serial, keyboard;
    uint8_t mic, speaker, wake, trigger, volume_lock, gpio, gpio_mode, packet;
    uint8_t disconnect_dock, sleep_dock, mouse, speed, scroll, invert, tap_disable, accel;
};
_Static_assert(sizeof(struct ds5_config_wire)==31,"DS5 config wire layout");
#endif
