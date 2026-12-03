#include "probe.h"
#include "adc_hal.h"
#include <string.h>

#ifdef __AVR__
#include <avr/io.h>
#include <avr/pgmspace.h>
#include <util/atomic.h>
#include <util/delay.h>

#define PROBE_PIN_COUNT     6U          // P0 (ref) + P1..P5 (levels)
#define PROBE_SWEEP_STEPS   9U          // 0..4: P0-P1..P0-P5 ADC & r; 5..8: P1-P2..P4-P5 ra

static const uint8_t PROBE_ADC_MUX[PROBE_PIN_COUNT] PROGMEM = {
    0x07U,  // P0 -> A0 (PF7 / ADC7)
    0x00U,  // P1 -> A5 (PF0 / ADC0)
    0x01U,  // P2 -> A4 (PF1 / ADC1)
    0x04U,  // P3 -> A3 (PF4 / ADC4)
    0x05U,  // P4 -> A2 (PF5 / ADC5)
    0x06U   // P5 -> A1 (PF6 / ADC6)
};

static volatile uint8_t *const PROBE_PORT_REG[PROBE_PIN_COUNT] PROGMEM = {
    &PORTB, &PORTC, &PORTD, &PORTE, &PORTB, &PORTB
};

static volatile uint8_t *const PROBE_DDR_REG[PROBE_PIN_COUNT] PROGMEM = {
    &DDRB, &DDRC, &DDRD, &DDRE, &DDRB, &DDRB
};

static const uint8_t PROBE_PIN_MASK[PROBE_PIN_COUNT] PROGMEM = {
    (1U << PB6), (1U << PC6), (1U << PD7), (1U << PE6), (1U << PB4), (1U << PB5)
};

static void probe_hw_init_pins(void) {
    // Disable digital input buffers on A0..A5 (PF0, PF1, PF4..PF7)
    DIDR0 |= (1 << ADC7D) | (1 << ADC6D) | (1 << ADC5D) |
             (1 << ADC4D) | (1 << ADC1D) | (1 << ADC0D);
}

static void probe_hiz_all(void) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        DDRB  &= (uint8_t)~((1 << PB4) | (1 << PB5) | (1 << PB6));
        PORTB &= (uint8_t)~((1 << PB4) | (1 << PB5) | (1 << PB6));
        DDRC  &= (uint8_t)~(1 << PC6);
        PORTC &= (uint8_t)~(1 << PC6);
        DDRD  &= (uint8_t)~(1 << PD7);
        PORTD &= (uint8_t)~(1 << PD7);
        DDRE  &= (uint8_t)~(1 << PE6);
        PORTE &= (uint8_t)~(1 << PE6);
    }
}

static void probe_drive_pin(uint8_t pin_idx, bool high) {
    if (pin_idx >= PROBE_PIN_COUNT) return;
    uint8_t mask = pgm_read_byte(&PROBE_PIN_MASK[pin_idx]);
    volatile uint8_t *port = (volatile uint8_t *)pgm_read_ptr(&PROBE_PORT_REG[pin_idx]);
    volatile uint8_t *ddr  = (volatile uint8_t *)pgm_read_ptr(&PROBE_DDR_REG[pin_idx]);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        if (high) *port |= mask;
        else *port &= (uint8_t)~mask;
        *ddr |= mask;
    }
}

static void probe_ch_fault(probe_ctx_t *p, probe_ch_t *ch) {
    ch->fault = 1U;
    p->fault = true;
    if (++ch->err_streak >= PROBE_MAX_ERR) {
        ch->err_streak = 0U;
        win16_meta_reset(&ch->win_adc_meta, true);
        win16_meta_reset(&ch->win_r_meta, true);
    }
}

static void probe_adj_fault(probe_adj_t *adj) {
    if (++adj->err_streak >= PROBE_MAX_ERR) {
        adj->err_streak = 0U;
        win16_meta_reset(&adj->win_r_meta, true);
    }
}

/* ============================================================================
 * ZERO-SKEW MICRO-PULSED BIPHASIC EXCITATION
 *   - Every ADC channel (Pa and Pb) is captured ~184 us per half-cycle with
 *     sample-by-sample polarity alternation for net-zero DC polarization.
 * ========================================================================== */
static bool probe_capture_single_tap(uint8_t pa, uint8_t pb, bool pa_high, bool pb_high,
                                     uint8_t adc_mux, uint16_t *adc_out) {
    probe_hiz_all();
    probe_drive_pin(pa, pa_high);
    probe_drive_pin(pb, pb_high);
    adc_hal_select_avcc(0U, adc_mux);
    _delay_us(PROBE_SETTLE_US);

    bool ok = adc_hal_convert_avcc(adc_out);
    probe_hiz_all();
    _delay_us(PROBE_DEADTIME_US);
    return ok;
}

static bool probe_pulse_half(uint8_t pa, uint8_t pb, bool pa_high, bool pb_high,
                             uint8_t ma, uint8_t mb,
                             uint16_t *adc_first, uint16_t *adc_second) {
    uint8_t m1 = pa_high ? ma : mb;
    uint8_t m2 = pa_high ? mb : ma;
    return probe_capture_single_tap(pa, pb, pa_high, pb_high, m1, adc_first) &&
           probe_capture_single_tap(pa, pb, pa_high, pb_high, m2, adc_second);
}

static bool probe_pair_sane(uint16_t a, uint16_t b, uint16_t c, uint16_t d) {
    return a <= 1023U && b <= 1023U && c <= 1023U && d <= 1023U;
}

static void probe_push_r_sample(win16_meta_t *meta, uint16_t *buf,
                                uint16_t adc_bf, uint16_t adc_af,
                                uint16_t adc_ar, uint16_t adc_br) {
    uint16_t r_ohm = probe_calc_r1_ohm(adc_bf, adc_af, adc_ar, adc_br);
    if (r_ohm >= PROBE_R_REPORT_MIN_OHM && r_ohm <= PROBE_R_REPORT_MAX_OHM) {
        bool spike_r = false;
        (void)win16_meta_push(meta, buf, r_ohm, PROBE_R_JUMP_OHM, &spike_r);
    } else {
        meta->has_prev = 0U;
        meta->jump_streak = 0U;
    }
}

static void probe_record_adc(probe_ctx_t *p, probe_ch_t *ch,
                             uint16_t adc_bf, uint16_t adc_af,
                             uint16_t adc_ar, uint16_t adc_br) {
    uint16_t df = (adc_bf > adc_af) ? (uint16_t)(adc_bf - adc_af) : 0U;
    uint16_t dr = (adc_ar > adc_br) ? (uint16_t)(adc_ar - adc_br) : 0U;
    uint16_t adc_diff = (uint16_t)((df + dr + 1U) >> 1);
    if (adc_diff > 1023U) adc_diff = 1023U;

    bool spike = false;
    if (win16_meta_push(&ch->win_adc_meta, ch->win_adc_buf, adc_diff,
                        PROBE_MAX_JUMP_ADC, &spike)) {
        ch->err_streak = 0U;
        ch->fault = 0U;
    } else if (spike) {
        probe_ch_fault(p, ch);
    }
}

static void probe_sample_pair(probe_ctx_t *p, uint8_t pa, uint8_t pb,
                              uint8_t idx, bool is_adj) {
    uint8_t ma = pgm_read_byte(&PROBE_ADC_MUX[pa]);
    uint8_t mb = pgm_read_byte(&PROBE_ADC_MUX[pb]);
    uint16_t adc_bf = 0, adc_af = 0, adc_ar = 0, adc_br = 0;

    bool ok_f = false;
    bool ok_r = false;
    if (!p->polarity_flip) {
        ok_f = probe_pulse_half(pa, pb, false, true, ma, mb, &adc_bf, &adc_af);
        ok_r = probe_pulse_half(pa, pb, true, false, ma, mb, &adc_ar, &adc_br);
    } else {
        ok_r = probe_pulse_half(pa, pb, true, false, ma, mb, &adc_ar, &adc_br);
        ok_f = probe_pulse_half(pa, pb, false, true, ma, mb, &adc_bf, &adc_af);
    }
    probe_hiz_all();

    if (!ok_f || !ok_r || !probe_pair_sane(adc_bf, adc_af, adc_ar, adc_br) ||
        !probe_pair_rails_ok(adc_bf, adc_af, adc_ar, adc_br, is_adj)) {
        if (is_adj) probe_adj_fault(&p->adj[idx]);
        else        probe_ch_fault(p, &p->ch[idx]);
        return;
    }
    if (is_adj) {
        probe_adj_t *adj = &p->adj[idx];
        adj->err_streak = 0U;
        probe_push_r_sample(&adj->win_r_meta, adj->win_r_buf, adc_bf, adc_af, adc_ar, adc_br);
        return;
    }
    probe_ch_t *ch = &p->ch[idx];
    probe_record_adc(p, ch, adc_bf, adc_af, adc_ar, adc_br);
    probe_push_r_sample(&ch->win_r_meta, ch->win_r_buf, adc_bf, adc_af, adc_ar, adc_br);
}

static void probe_sample_step(probe_ctx_t *p, uint8_t step) {
    if (step < PROBE_LEVEL_COUNT) {
        probe_sample_pair(p, 0U, (uint8_t)(step + 1U), step, false);
        return;
    }
    uint8_t adj_idx = (uint8_t)(step - PROBE_LEVEL_COUNT);
    probe_sample_pair(p, (uint8_t)(adj_idx + 1U), (uint8_t)(adj_idx + 2U), adj_idx, true);
}
#else
#define PROBE_SWEEP_STEPS   9U
static void probe_hw_init_pins(void) {}
static void probe_hiz_all(void) {}
static void probe_sample_step(probe_ctx_t *p, uint8_t step) { (void)p; (void)step; }

void probe_test_feed_r(win16_meta_t *meta, uint16_t *buf,
                       uint16_t adc_bf, uint16_t adc_af,
                       uint16_t adc_ar, uint16_t adc_br) {
    uint16_t r_ohm = probe_calc_r1_ohm(adc_bf, adc_af, adc_ar, adc_br);
    if (r_ohm >= PROBE_R_REPORT_MIN_OHM && r_ohm <= PROBE_R_REPORT_MAX_OHM) {
        bool spike_r = false;
        (void)win16_meta_push(meta, buf, r_ohm, PROBE_R_JUMP_OHM, &spike_r);
    } else {
        meta->has_prev = 0U;
        meta->jump_streak = 0U;
    }
}
#endif

bool probe_pair_rails_ok(uint16_t adc_bf, uint16_t adc_af,
                         uint16_t adc_ar, uint16_t adc_br, bool is_adj) {
    uint16_t sum_b = (uint16_t)(adc_bf + adc_br);
    uint16_t sum_a = (uint16_t)(adc_af + adc_ar);
    if (sum_b < PROBE_SYM_SUM_MIN || sum_b > PROBE_SYM_SUM_MAX) return false;
    if (sum_a < PROBE_SYM_SUM_MIN || sum_a > PROBE_SYM_SUM_MAX) return false;
    if (!is_adj && (adc_af > PROBE_AF_MAX_ADC || adc_ar < PROBE_AR_MIN_ADC)) {
        return false;
    }
    return true;
}

/* ============================================================================
 * PURE 32-BIT FIXED-POINT HARDWARE BRIDGE & WINDOW AGGREGATION
 * ========================================================================== */
uint16_t probe_adc_to_mv(uint16_t adc) {
    return adc_to_mv(adc);
}

uint16_t probe_calc_r1_ohm(uint16_t adc_pk_f, uint16_t adc_p0_f,
                           uint16_t adc_p0_r, uint16_t adc_pk_r) {
    uint16_t df = (adc_pk_f > adc_p0_f) ? (uint16_t)(adc_pk_f - adc_p0_f) : 0U;
    uint16_t dr = (adc_p0_r > adc_pk_r) ? (uint16_t)(adc_p0_r - adc_pk_r) : 0U;
    uint16_t den_f = (adc_pk_f < 1023U) ? (uint16_t)(1023U - adc_pk_f) : 0U;
    uint16_t den_r = adc_pk_r;

    if (df == 0U || dr == 0U || den_f == 0U || den_r == 0U) {
        return 0U;
    }

    uint32_t rf = ((uint32_t)PROBE_REFF_OHM * df + (den_f >> 1)) / den_f;
    uint32_t rr = ((uint32_t)PROBE_REFF_OHM * dr + (den_r >> 1)) / den_r;
    uint32_t r_avg = (rf + rr + 1UL) >> 1;
    if (r_avg > 65535UL) r_avg = 65535UL;
    return (uint16_t)r_avg;
}

void probe_init(probe_ctx_t *p, uint32_t now) {
    memset(p, 0, sizeof(*p));
    for (uint8_t i = 0; i < PROBE_LEVEL_COUNT; i++) {
        win16_meta_init(&p->ch[i].win_adc_meta, p->ch[i].win_adc_buf, PROBE_WIN_CAP, PROBE_MIN_VALID);
        win16_meta_init(&p->ch[i].win_r_meta, p->ch[i].win_r_buf, PROBE_WIN_CAP, PROBE_MIN_VALID);
    }
    for (uint8_t i = 0; i < PROBE_ADJ_COUNT; i++) {
        win16_meta_init(&p->adj[i].win_r_meta, p->adj[i].win_r_buf, PROBE_WIN_CAP, PROBE_MIN_VALID);
    }
    probe_hiz_all();
    probe_hw_init_pins();
    p->t_mark = now - PROBE_SAMPLE_MS;
    p->t_burst = now - PROBE_SAMPLE_MS;
}

bool probe_is_adc_busy(const probe_ctx_t *p) {
    return p->burst_active;
}

bool probe_poll(probe_ctx_t *p, uint32_t now) {
    if (!p->burst_active) {
        uint32_t el = now - p->t_burst;
        if (el < PROBE_SAMPLE_MS) return false;
        p->t_burst = (el < (2UL * PROBE_SAMPLE_MS)) ? (p->t_burst + PROBE_SAMPLE_MS) : now;
        p->t_mark = now;
        p->step_idx = 0;
        p->burst_active = true;
        return false;
    }

    if ((now - p->t_mark) < PROBE_STEP_MS) return false;
    p->t_mark = now;

    probe_sample_step(p, p->step_idx);
    p->step_idx++;
    if (p->step_idx >= PROBE_SWEEP_STEPS) {
        p->burst_active = false;
        p->polarity_flip = !p->polarity_flip;
        bool any_ch_fault = false;
        for (uint8_t i = 0; i < PROBE_LEVEL_COUNT; i++) {
            if (p->ch[i].fault) any_ch_fault = true;
        }
        p->fault = any_ch_fault;
        return true;
    }
    return false;
}

void probe_finish_window(probe_ctx_t *p) {
    for (uint8_t i = 0; i < PROBE_LEVEL_COUNT; i++) {
        probe_ch_t *ch = &p->ch[i];
        ch->live_valid = win16_meta_finish(&ch->win_adc_meta, ch->win_adc_buf, &ch->live_adc) ? 1U : 0U;
        ch->r_valid = win16_meta_finish(&ch->win_r_meta, ch->win_r_buf, &ch->live_r_ohm) ? 1U : 0U;
    }
    for (uint8_t i = 0; i < PROBE_ADJ_COUNT; i++) {
        probe_adj_t *adj = &p->adj[i];
        adj->r_valid = win16_meta_finish(&adj->win_r_meta, adj->win_r_buf, &adj->live_r_ohm) ? 1U : 0U;
    }
}
