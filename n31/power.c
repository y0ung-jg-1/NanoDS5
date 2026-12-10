/* PMU backlight control and iPod battery 80% charge limiter (power.h).
 *
 * PMU registers (I2C1 slave 0x73, Dialog N31 PMU):
 *   0x05  status: bit6 external power, bit3 charger good
 *   0x26  bit0 LCD backlight boost enable (0x24/0x25 keep existing PWM duty)
 *   0x29  charger control: bit2 enable, bits1:0 input current limit code
 *   0x30  ADC control: bits3:0 channel (4 = VBAT), bit4 start/busy
 *   0x31/0x32  10-bit ADC result: raw = (r32 << 2) | (r31 & 3),
 *              mV = 2500 + raw * 2000 / 1023
 */
#include "power.h"
#include "input.h"

enum {
    POLL_PERIOD_MS  = 5000u,
    STEP_GAP_MS     = 20u,
    ADC_WAIT_MS     = 2u,
    BL_RETRY_MS     = 100u,
    MV_MIN_VALID    = 3000u,
    MV_MAX_VALID    = 4500u,
    MV_STOP_CHARGE  = 4050u,   /* ~80% under charge */
    MV_RESUME_CHARGE = 3950u,  /* 100 mV hysteresis */
};

enum pmu_step {
    PMU_IDLE,
    PMU_ADC_START,
    PMU_ADC_LO,
    PMU_ADC_HI,
    PMU_READ_05,
    PMU_READ_29,
    PMU_WRITE_29,
};

static bool bl_on = true, bl_want = true, bl_dirty;
static uint32_t bl_retry_ms;

static bool limit_enabled;
static bool have_orig_r29;
static uint8_t orig_r29;
static bool chg_paused, want_paused_next;
static uint8_t hi_votes, lo_votes;

static struct ipod_battery batt;
static enum pmu_step step = PMU_IDLE;
static uint32_t next_poll_ms = 500u, last_op_ms, adc_start_ms;
static uint8_t adc_lo, cur_r05, cur_r29, want_r29;
static uint16_t cur_mv;

static uint8_t mv_to_pct(uint16_t mv)
{
    if (mv >= 4150u) return 100u;
    if (mv <= 3450u) return 5u;
    return (uint8_t)(5u + ((uint32_t)(mv - 3450u) * 95u) / (4150u - 3450u));
}

void power_set_backlight(bool on)
{
    bl_want = on;
    if (bl_want != bl_on) bl_dirty = true;
}

bool power_backlight_on(void) { return bl_on; }

void power_set_charge_limit(bool enable)
{
    if (limit_enabled == enable) return;
    limit_enabled = enable;
    hi_votes = lo_votes = 0;
    /* Kick a fresh read/update soon so the system page reflects it quickly. */
    if (step == PMU_IDLE) next_poll_ms = last_op_ms;
}

void power_battery(struct ipod_battery *out) { *out = batt; }

static bool apply_backlight(void)
{
    int r26 = input_pmu_read(0x26u);
    if (r26 < 0) return false;
    uint8_t next = bl_want ? (uint8_t)(r26 | 0x01u) : (uint8_t)(r26 & ~0x01u);
    if (next != (uint8_t)r26 && input_pmu_write(0x26u, next) < 0) return false;
    bl_on = bl_want;
    bl_dirty = false;
    return true;
}

static void finish_poll(uint32_t now_ms)
{
    step = PMU_IDLE;
    next_poll_ms = now_ms + ((hi_votes || lo_votes) ? 500u : POLL_PERIOD_MS);
}

void power_service(uint32_t now_ms, bool pmu_busy)
{
    if (pmu_busy) return;

    /* Backlight transitions take priority over periodic battery polling. */
    if (bl_dirty) {
        if ((int32_t)(now_ms - bl_retry_ms) < 0) return;
        last_op_ms = now_ms;
        if (!apply_backlight()) bl_retry_ms = now_ms + BL_RETRY_MS;
        return;
    }

    if (step == PMU_IDLE) {
        if ((int32_t)(now_ms - next_poll_ms) < 0) return;
        step = PMU_ADC_START;
    }

    if (now_ms - last_op_ms < STEP_GAP_MS) return;

    switch (step) {
    case PMU_ADC_START:
        last_op_ms = now_ms;
        if (input_pmu_write(0x30u, 0x14u) < 0) { finish_poll(now_ms); return; }
        adc_start_ms = now_ms;
        step = PMU_ADC_LO;
        return;

    case PMU_ADC_LO: {
        if (now_ms - adc_start_ms < ADC_WAIT_MS) return;
        last_op_ms = now_ms;
        int v = input_pmu_read(0x31u);
        if (v < 0) { finish_poll(now_ms); return; }
        adc_lo = (uint8_t)v;
        step = PMU_ADC_HI;
        return;
    }

    case PMU_ADC_HI: {
        last_op_ms = now_ms;
        int v = input_pmu_read(0x32u);
        if (v < 0) { finish_poll(now_ms); return; }
        unsigned raw = ((unsigned)v << 2) | (adc_lo & 3u);
        cur_mv = (uint16_t)(2500u + (raw * 2000u) / 1023u);
        step = PMU_READ_05;
        return;
    }

    case PMU_READ_05: {
        last_op_ms = now_ms;
        int v = input_pmu_read(0x05u);
        if (v < 0) { finish_poll(now_ms); return; }
        cur_r05 = (uint8_t)v;
        step = PMU_READ_29;
        return;
    }

    case PMU_READ_29: {
        last_op_ms = now_ms;
        int v = input_pmu_read(0x29u);
        if (v < 0) { finish_poll(now_ms); return; }
        cur_r29 = (uint8_t)v;
        if (!have_orig_r29) {
            orig_r29 = cur_r29;
            have_orig_r29 = true;
        }
        bool mv_ok = cur_mv >= MV_MIN_VALID && cur_mv <= MV_MAX_VALID;
        batt.valid = mv_ok;
        batt.mv = cur_mv;
        batt.pct = mv_ok ? mv_to_pct(cur_mv) : 0u;
        batt.reg05 = cur_r05;
        batt.reg29 = cur_r29;

        bool want_paused = chg_paused;
        if (!limit_enabled) {
            want_paused = false;
            hi_votes = lo_votes = 0;
        } else if (mv_ok) {
            if (!chg_paused) {
                lo_votes = 0;
                if (cur_mv >= MV_STOP_CHARGE) {
                    if (++hi_votes >= 2u) { want_paused = true; hi_votes = 0; }
                } else {
                    hi_votes = 0;
                }
            } else {
                hi_votes = 0;
                if (cur_mv <= MV_RESUME_CHARGE) {
                    if (++lo_votes >= 2u) { want_paused = false; lo_votes = 0; }
                } else {
                    lo_votes = 0;
                }
            }
        }

        uint8_t desired = want_paused
            ? (uint8_t)(cur_r29 & ~0x04u)
            : (uint8_t)((cur_r29 & ~0x04u) | (orig_r29 & 0x04u));
        if (desired != cur_r29) {
            want_r29 = desired;
            want_paused_next = want_paused;
            step = PMU_WRITE_29;
            return;
        }
        chg_paused = want_paused;
        batt.limited = chg_paused;
        finish_poll(now_ms);
        return;
    }

    case PMU_WRITE_29:
        last_op_ms = now_ms;
        if (input_pmu_write(0x29u, want_r29) == 0) {
            chg_paused = want_paused_next;
            batt.reg29 = want_r29;
            batt.limited = chg_paused;
        }
        finish_poll(now_ms);
        return;

    default:
        finish_poll(now_ms);
        return;
    }
}

void power_shutdown(void)
{
    if (!bl_on) {
        bl_want = true;
        (void)apply_backlight();
    }
    if (have_orig_r29 && chg_paused) {
        int cur = input_pmu_read(0x29u);
        uint8_t restore = cur >= 0
            ? (uint8_t)(((uint8_t)cur & ~0x04u) | (orig_r29 & 0x04u))
            : orig_r29;
        (void)input_pmu_write(0x29u, restore);
        chg_paused = false;
    }
}
