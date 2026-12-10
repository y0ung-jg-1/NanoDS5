/* Host unit test of power.c: PMU backlight bit0, battery ADC ch4 voltage,
 * 80% charge limit hysteresis/debounce, bad-read protection, and exit restore.
 * Build: cc -std=c11 -Wall -Wextra -Werror -In31 -I$NANOOS/src n31/test_power.c n31/power.c */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "power.h"

static uint8_t regs[256];
static bool fail_reads, fail_writes;
static unsigned writes_29, writes_26;

static void set_mv(unsigned mv)
{
    unsigned raw = ((mv - 2500u) * 1023u + 1000u) / 2000u;
    regs[0x31] = (uint8_t)(raw & 3u);
    regs[0x32] = (uint8_t)(raw >> 2);
}

int input_pmu_read(unsigned reg)
{
    if (fail_reads) return -1;
    return regs[reg & 0xffu];
}

int input_pmu_write(unsigned reg, unsigned val)
{
    if (fail_writes) return -1;
    uint8_t r = (uint8_t)reg, v = (uint8_t)val;
    if (r == 0x26) ++writes_26;
    if (r == 0x29) ++writes_29;
    regs[r] = v;
    return 0;
}

static void step_ms(uint32_t *now, uint32_t span)
{
    uint32_t end = *now + span;
    while (*now < end) {
        power_service(*now, false);
        *now += 10u;
    }
}

int main(void)
{
    regs[0x05] = 0x48; /* external power + charger good */
    regs[0x26] = 0xa5; /* backlight bit0 set + upper bits preserved */
    regs[0x29] = 0x06; /* charger enabled + 500 mA limit */
    set_mv(4080);

    uint32_t now = 0;

    /* PMU busy defers backlight write until bus is free. */
    power_set_backlight(false);
    power_service(now, true);
    assert(power_backlight_on() && regs[0x26] == 0xa5);
    power_service(now, false);
    assert(!power_backlight_on() && regs[0x26] == 0xa4 && writes_26 == 1);
    power_set_backlight(true);
    power_service(now, false);
    assert(power_backlight_on() && regs[0x26] == 0xa5 && writes_26 == 2);

    /* Initial battery poll with limit off: reads voltage/regs, never touches 0x29. */
    step_ms(&now, 1000);
    struct ipod_battery b;
    power_battery(&b);
    assert(b.valid && b.mv >= 4078 && b.mv <= 4082 && b.pct >= 88 && b.pct <= 92);
    assert(b.reg05 == 0x48 && b.reg29 == 0x06 && !b.limited && writes_29 == 0);

    /* Enable 80% limit at 4080 mV: needs 2 consecutive high votes, then clears bit2 only. */
    power_set_charge_limit(true);
    step_ms(&now, 200);   /* first vote -> fast 500 ms confirm */
    power_battery(&b);
    assert(!b.limited && regs[0x29] == 0x06);
    step_ms(&now, 700);   /* second vote -> pauses charging */
    power_battery(&b);
    assert(b.limited && regs[0x29] == 0x02 && writes_29 == 1);

    /* Voltage dips to 4000 mV (inside hysteresis band): stays paused. */
    set_mv(4000);
    step_ms(&now, 6000);
    power_battery(&b);
    assert(b.limited && regs[0x29] == 0x02 && writes_29 == 1);

    /* Out-of-range ADC reading (2500 mV) is rejected and does not touch 0x29. */
    set_mv(2500);
    step_ms(&now, 6000);
    power_battery(&b);
    assert(!b.valid && regs[0x29] == 0x02 && writes_29 == 1);

    /* Voltage drops to 3940 mV (<= 3950 mV): 2 votes resume charging. */
    set_mv(3940);
    step_ms(&now, 7000);
    power_battery(&b);
    assert(b.valid && !b.limited && regs[0x29] == 0x06 && writes_29 == 2);

    /* Failed write to 0x29 must not flip chg_paused / batt.limited early. */
    set_mv(4100);
    fail_writes = true;
    step_ms(&now, 7000);
    power_battery(&b);
    assert(!b.limited && regs[0x29] == 0x06);
    fail_writes = false;

    /* Pause again, then verify power_shutdown restores both backlight and 0x29. */
    set_mv(4100);
    step_ms(&now, 7000);
    assert(regs[0x29] == 0x02);
    power_set_backlight(false);
    power_service(now, false);
    assert(!power_backlight_on() && regs[0x26] == 0xa4);
    power_shutdown();
    assert(power_backlight_on() && regs[0x26] == 0xa5 && regs[0x29] == 0x06);

    puts("power: backlight, ADC, 80% hysteresis/debounce, invalid-read guard and shutdown restore passed");
    return 0;
}
