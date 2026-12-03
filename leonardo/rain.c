#include "rain.h"
#include "adc_hal.h"
#include <string.h>

#ifdef __AVR__
#include <avr/io.h>
#include <util/delay.h>

static void rain_hw_init(void) {
    // D12 / A11 (PD6 / ADC9): Analog input (AO), digital input buffer disabled
    RAIN_AO_DDR  &= (uint8_t)~(1U << RAIN_AO_BIT);
    RAIN_AO_PORT &= (uint8_t)~(1U << RAIN_AO_BIT);
    DIDR2        |= (uint8_t)(1U << ADC9D);
}

static bool rain_hw_read(uint16_t *adc_out) {
    // Select ADC9 once, settle S/H cap across 11 kOhm source Z, discard first read
    adc_hal_select_avcc(1U, RAIN_AO_MUX);
    _delay_us(RAIN_SETTLE_US);

    uint16_t dummy = 0U;
    if (!adc_hal_convert_avcc(&dummy)) {
        adc_hal_select_avcc(0U, 0U);
        return false;
    }

    uint16_t samples[RAIN_BURST_SAMPLES];
    bool ok = true;
    for (uint8_t i = 0U; i < RAIN_BURST_SAMPLES; i++) {
        uint16_t raw = 0U;
        if (!adc_hal_convert_avcc(&raw) || raw > 1023U) {
            ok = false;
            break;
        }
        samples[i] = raw;
    }
    adc_hal_select_avcc(0U, 0U);
    if (!ok) return false;
    *adc_out = midmean_u16(samples, RAIN_BURST_SAMPLES);
    return true;
}
#else
static void rain_hw_init(void) {}
static bool rain_hw_read(uint16_t *adc_out) {
    (void)adc_out;
    return false;
}
#endif

uint16_t rain_adc_to_mv(uint16_t adc) {
    return adc_to_mv(adc);
}

static void rain_record_fault(rain_ctx_t *r) {
    if (++r->err_streak >= RAIN_MAX_ERR) {
        r->err_streak = 0;
        r->fault = true;
        win16_reset(&r->win_adc, true);
        rain_hw_init();
    }
}

void rain_init(rain_ctx_t *r, uint32_t now) {
    memset(r, 0, sizeof(*r));
    win16_init(&r->win_adc, RAIN_WIN_CAP, RAIN_MIN_VALID);
    rain_hw_init();
    r->t_samp = now - RAIN_SAMPLE_MS;
}

void rain_poll(rain_ctx_t *r, uint32_t now, bool adc_busy_external) {
    uint32_t el = now - r->t_samp;
    if (adc_busy_external || el < RAIN_SAMPLE_MS) return;
    r->t_samp = (el < (2UL * RAIN_SAMPLE_MS)) ? (r->t_samp + RAIN_SAMPLE_MS) : now;

    uint16_t adc = 0;
    if (!rain_hw_read(&adc)) {
        rain_record_fault(r);
        return;
    }

    bool spike = false;
    if (!win16_push(&r->win_adc, adc, RAIN_MAX_JUMP_ADC, &spike)) {
        if (spike) rain_record_fault(r);
        return;
    }

    r->fault = false;
    r->err_streak = 0;
}

void rain_finish_window(rain_ctx_t *r) {
    if (win16_finish(&r->win_adc, &r->live_adc)) {
        r->live_mv = rain_adc_to_mv(r->live_adc);
        r->live_valid = true;
    } else {
        r->live_valid = false;
    }
}
