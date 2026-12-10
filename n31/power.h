#ifndef N31_POWER_H
#define N31_POWER_H
/* PMU backlight switch and iPod battery / 80% charge limit control.
 * Shares I2C1 (PMU slave 0x73) via NanoOS input_pmu_read/write; never
 * runs while Home polling or BT radio power-up owns the bus. */
#include <stdbool.h>
#include <stdint.h>

struct ipod_battery {
    bool valid;
    uint16_t mv;      /* battery voltage in mV (ADC ch4) */
    uint8_t pct;      /* estimated 5..100% from voltage */
    uint8_t reg05;    /* PMU reg 0x05: bit6 ext power, bit3 charger good */
    uint8_t reg29;    /* PMU reg 0x29: bit2 charger enable, bits1:0 limit */
    bool limited;     /* true while charging is paused by the 80% limit */
};

void power_set_backlight(bool on);
bool power_backlight_on(void);
void power_set_charge_limit(bool enable);
void power_battery(struct ipod_battery *out);
void power_service(uint32_t now_ms, bool pmu_busy);
/* Call before watchdog reset back to RetailOS (after n31_home_finish). */
void power_shutdown(void);

#endif
