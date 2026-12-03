#include "sampler.h"
#include <stddef.h>
#include <string.h>

#ifdef __AVR__
#include <avr/pgmspace.h>
#else
#define PROGMEM
#define pgm_read_dword(addr) (*(const uint32_t *)(addr))
#endif

static uint8_t win_eff_cap(uint8_t cap) {
    return (cap > 0U && cap <= WIN_MAX_SAMPLES) ? cap : (uint8_t)MAX_SAMPLES;
}

static uint8_t win_eff_min(uint8_t min_valid) {
    return (min_valid > 0U) ? min_valid : (uint8_t)MIN_VALID;
}

/* ============================================================================
 * 1. SLEW-GUARDED SAMPLE WINDOWS
 * ========================================================================== */
void win16_meta_init(win16_meta_t *m, uint16_t *buf, uint8_t cap, uint8_t min_valid) {
    uint8_t eff_cap = win_eff_cap(cap);
    memset(m, 0, sizeof(*m));
    memset(buf, 0, (size_t)eff_cap * sizeof(uint16_t));
    m->cap = (uint8_t)(eff_cap & 0x0FU);
    m->min_valid = (uint8_t)(win_eff_min(min_valid) & 0x0FU);
}

void win16_meta_reset(win16_meta_t *m, bool clear_history) {
    m->cnt = 0;
    if (clear_history) {
        m->has_prev = 0U;
        m->jump_streak = 0U;
    }
}

static void win16_meta_commit(win16_meta_t *m, uint16_t *buf, uint16_t val) {
    m->prev = val;
    m->has_prev = 1U;
    m->jump_streak = 0U;
    if (m->cnt < win_eff_cap(m->cap)) {
        buf[m->cnt++] = val;
    }
}

bool win16_meta_push(win16_meta_t *m, uint16_t *buf, uint16_t val, uint16_t max_jump, bool *spike_fault) {
    if (spike_fault) *spike_fault = false;
    if (m->has_prev && abs_diff_u16(val, m->prev) > max_jump) {
        if (++m->jump_streak >= 3U) {
            m->has_prev = 0U;
            m->jump_streak = 0U;
            if (spike_fault) *spike_fault = true;
        }
        return false;
    }

    win16_meta_commit(m, buf, val);
    return true;
}

bool win16_meta_finish(win16_meta_t *m, uint16_t *buf, uint16_t *live_out) {
    uint8_t n = m->cnt;
    m->cnt = 0;
    if (n < win_eff_min(m->min_valid)) return false;
    *live_out = midmean_u16(buf, n);
    return true;
}

void win16_init(win16_t *w, uint8_t cap, uint8_t min_valid) {
    win16_meta_init(&w->meta, w->buf, cap, min_valid);
}

void win16_reset(win16_t *w, bool clear_history) {
    win16_meta_reset(&w->meta, clear_history);
}

bool win16_push(win16_t *w, uint16_t val, uint16_t max_jump, bool *spike_fault) {
    return win16_meta_push(&w->meta, w->buf, val, max_jump, spike_fault);
}

bool win16_finish(win16_t *w, uint16_t *live_out) {
    return win16_meta_finish(&w->meta, w->buf, live_out);
}

void win32_init(win32_t *w, uint8_t cap, uint8_t min_valid) {
    memset(w, 0, sizeof(*w));
    w->cap = (uint8_t)(win_eff_cap(cap) & 0x0FU);
    w->min_valid = (uint8_t)(win_eff_min(min_valid) & 0x0FU);
}

void win32_reset(win32_t *w, bool clear_history) {
    w->cnt = 0;
    if (clear_history) {
        w->has_prev = 0U;
        w->jump_streak = 0U;
    }
}

static void win32_commit(win32_t *w, uint32_t val) {
    w->prev = val;
    w->has_prev = 1U;
    w->jump_streak = 0U;
    if (w->cnt < win_eff_cap(w->cap)) {
        w->buf[w->cnt++] = val;
    }
}

bool win32_push(win32_t *w, uint32_t val, uint32_t max_jump, bool *spike_fault) {
    if (spike_fault) *spike_fault = false;
    if (w->has_prev && abs_diff_u32(val, w->prev) > max_jump) {
        if (++w->jump_streak >= 3U) {
            w->has_prev = 0U;
            w->jump_streak = 0U;
            if (spike_fault) *spike_fault = true;
        }
        return false;
    }

    win32_commit(w, val);
    return true;
}

bool win32_finish(win32_t *w, uint32_t *live_out) {
    uint8_t n = w->cnt;
    w->cnt = 0;
    if (n < win_eff_min(w->min_valid)) return false;
    *live_out = midmean_u32(w->buf, n);
    return true;
}

static bool win16_is_jump(const win16_meta_t *m, uint16_t val, uint16_t max_jump) {
    return m->has_prev && abs_diff_u16(val, m->prev) > max_jump;
}

static bool win16_record_jump(win16_meta_t *m) {
    if (++m->jump_streak < 3U) return false;
    m->has_prev = 0U;
    m->jump_streak = 0U;
    return true;
}

static bool win32_record_jump(win32_t *w) {
    if (++w->jump_streak < 3U) return false;
    w->has_prev = 0U;
    w->jump_streak = 0U;
    return true;
}

bool win16_pair_push(win16_t *a, uint16_t va, uint16_t max_ja,
                     win16_t *b, uint16_t vb, uint16_t max_jb, bool *spike_fault) {
    if (spike_fault) *spike_fault = false;
    bool rej_a = win16_is_jump(&a->meta, va, max_ja);
    bool rej_b = win16_is_jump(&b->meta, vb, max_jb);
    if (rej_a || rej_b) {
        bool fa = rej_a && win16_record_jump(&a->meta);
        bool fb = rej_b && win16_record_jump(&b->meta);
        if (spike_fault) *spike_fault = (fa || fb);
        return false;
    }
    win16_meta_commit(&a->meta, a->buf, va);
    win16_meta_commit(&b->meta, b->buf, vb);
    return true;
}

bool win16_win32_pair_push(win16_t *a, uint16_t va, uint16_t max_ja,
                           win32_t *b, uint32_t vb, uint32_t max_jb, bool *spike_fault) {
    if (spike_fault) *spike_fault = false;
    bool rej_a = win16_is_jump(&a->meta, va, max_ja);
    bool rej_b = b->has_prev && abs_diff_u32(vb, b->prev) > max_jb;
    if (rej_a || rej_b) {
        bool fa = rej_a && win16_record_jump(&a->meta);
        bool fb = rej_b && win32_record_jump(b);
        if (spike_fault) *spike_fault = (fa || fb);
        return false;
    }
    win16_meta_commit(&a->meta, a->buf, va);
    win32_commit(b, vb);
    return true;
}

/* ============================================================================
 * 2. O(1) 24-HOUR ROLLING ACCUMULATOR HELPERS
 * ========================================================================== */
void stat16_push(stat16_t *s, uint16_t v, uint16_t count) {
    if (count == 0U) {
        s->min = s->max = v;
        s->sum = v;
        return;
    }
    if (v < s->min) s->min = v;
    if (v > s->max) s->max = v;
    s->sum += v;
}

void stat32_push(stat32_t *s, uint32_t v, uint16_t count) {
    if (count == 0U) {
        s->min = s->max = v;
        s->sum = v;
        return;
    }
    if (v < s->min) s->min = v;
    if (v > s->max) s->max = v;
    s->sum += v;
}

/* ============================================================================
 * 3. PURE FIXED-POINT MATH, FILTERING & CRC HELPERS
 * ========================================================================== */
uint16_t udiv16_round(uint32_t num, uint16_t den) {
    if (den == 0U) return 0U;
    return (uint16_t)((num + (uint32_t)(den >> 1)) / (uint32_t)den);
}

uint32_t udiv32_round(uint32_t num, uint16_t den) {
    if (den == 0U) return 0UL;
    return (num + (uint32_t)(den >> 1)) / (uint32_t)den;
}

uint16_t abs_diff_u16(uint16_t a, uint16_t b) {
    return (a >= b) ? (uint16_t)(a - b) : (uint16_t)(b - a);
}

uint32_t abs_diff_u32(uint32_t a, uint32_t b) {
    return (a >= b) ? (a - b) : (b - a);
}

uint16_t adc_to_mv(uint16_t adc) {
    if (adc > 1023U) adc = 1023U;
    return (uint16_t)(((uint32_t)adc * PROBE_VREF_MV + 511UL) / 1023UL);
}

static uint8_t trim_count(uint8_t n) {
    return (n == 3U) ? 1U : (uint8_t)(n >> 2);
}

uint16_t midmean_u16(uint16_t *a, uint8_t n) {
    for (uint8_t i = 1U; i < n; i++) {
        uint16_t v = a[i];
        uint8_t j = i;
        while (j > 0U && a[j - 1U] > v) {
            a[j] = a[j - 1U];
            j--;
        }
        a[j] = v;
    }
    uint8_t trim = trim_count(n);
    uint32_t sum = 0;
    for (uint8_t i = trim; i < n - trim; i++) sum += a[i];
    return udiv16_round(sum, (uint16_t)(n - (trim << 1)));
}

int16_t midmean_i16(const int16_t *a, uint8_t n) {
    if (n == 0U) return 0;
    uint16_t u[WIN_MAX_SAMPLES];
    if (n > WIN_MAX_SAMPLES) n = WIN_MAX_SAMPLES;
    for (uint8_t i = 0; i < n; i++) {
        u[i] = (uint16_t)((uint16_t)a[i] ^ 0x8000U);
    }
    return (int16_t)(midmean_u16(u, n) ^ 0x8000U);
}

/* Caller precondition: up to WIN_MAX_SAMPLES values (< 2^30 each) so mid-sum fits uint32_t */
uint32_t midmean_u32(uint32_t *a, uint8_t n) {
    for (uint8_t i = 1U; i < n; i++) {
        uint32_t v = a[i];
        uint8_t j = i;
        while (j > 0U && a[j - 1U] > v) {
            a[j] = a[j - 1U];
            j--;
        }
        a[j] = v;
    }
    uint8_t trim = trim_count(n);
    uint32_t sum = 0;
    for (uint8_t i = trim; i < n - trim; i++) sum += a[i];
    return udiv32_round(sum, (uint16_t)(n - (trim << 1)));
}

// Sensirion MSB-first CRC-8 (poly 0x31, init 0xFF)
uint8_t crc8_sensirion(const uint8_t *d, uint8_t len) {
    uint8_t c = 0xFFU;
    for (uint8_t i = 0; i < len; i++) {
        c ^= d[i];
        for (uint8_t b = 0; b < 8U; b++) {
            c = (c & 0x80U) ? (uint8_t)((c << 1) ^ 0x31U) : (uint8_t)(c << 1);
        }
    }
    return c;
}

// Dallas/Maxim 1-Wire reflected CRC-8 (poly 0x8C, init 0x00)
uint8_t crc8_maxim(const uint8_t *d, uint8_t len) {
    uint8_t crc = 0x00U;
    for (uint8_t i = 0; i < len; i++) {
        uint8_t in = d[i];
        for (uint8_t b = 0; b < 8U; b++) {
            uint8_t mix = (crc ^ in) & 0x01U;
            crc >>= 1;
            if (mix) crc ^= 0x8CU;
            in >>= 1;
        }
    }
    return crc;
}

// Exact rounded (raw * span) / 65535 without 32-bit division
uint16_t scale_sht40(uint16_t raw, uint16_t span) {
    uint32_t prod = (uint32_t)raw * (uint32_t)span;
    return (uint16_t)((prod + 32768UL + (prod >> 16)) >> 16);
}

// Exact rounded conversion from DS18B20 12-bit raw (-880..2000) to offset centi-C (0..18000)
uint16_t ds18b20_raw_to_off(int16_t raw) {
    if (raw <= DS_RAW_MIN) return 0U;
    if (raw >= DS_RAW_MAX) return DS_T_MAX_OFF;
    uint16_t u_raw = (uint16_t)((uint16_t)raw - (uint16_t)(int16_t)DS_RAW_MIN);
    return (uint16_t)(((uint32_t)u_raw * 25U + 2U) >> 2);
}

// International Standard Atmosphere (ISA) altitude LUT in 0.1 m (+1000.0 m offset)
// Grid: P = 30000 + 1250 * k Pa (k = 0..64, spanning 300.00..1100.00 hPa at P0=101325 Pa)
static const uint32_t ALT_LUT_DM[65] PROGMEM = {
    101652UL, 98909UL, 96254UL, 93681UL, 91183UL, 88757UL, 86398UL, 84101UL,
     81864UL, 79683UL, 77554UL, 75476UL, 73445UL, 71459UL, 69516UL, 67615UL,
     65752UL, 63927UL, 62137UL, 60382UL, 58659UL, 56968UL, 55307UL, 53674UL,
     52070UL, 50493UL, 48941UL, 47415UL, 45912UL, 44433UL, 42976UL, 41540UL,
     40126UL, 38732UL, 37358UL, 36003UL, 34666UL, 33347UL, 32045UL, 30761UL,
     29493UL, 28240UL, 27004UL, 25782UL, 24575UL, 23382UL, 22204UL, 21038UL,
     19886UL, 18747UL, 17621UL, 16507UL, 15404UL, 14314UL, 13234UL, 12166UL,
     11109UL, 10062UL,  9026UL,  8000UL,  6984UL,  5978UL,  4981UL,  3994UL,
      3016UL
};

uint32_t pressure_pa_to_alt_dm(uint32_t p_pa) {
    uint32_t p_std = p_pa;
#if SEA_LEVEL_PA != 101325UL
    p_std = (uint32_t)(((uint64_t)p_pa * 101325ULL + (SEA_LEVEL_PA >> 1)) / SEA_LEVEL_PA);
#endif
    if (p_std <= BMP_P_MIN_PA) return pgm_read_dword(&ALT_LUT_DM[0]);
    if (p_std >= BMP_P_MAX_PA) return pgm_read_dword(&ALT_LUT_DM[64]);

    uint32_t delta = p_std - BMP_P_MIN_PA;
    uint8_t idx = (uint8_t)(delta / 1250UL);
    uint16_t rem = (uint16_t)(delta % 1250UL);
    uint32_t hi = pgm_read_dword(&ALT_LUT_DM[idx]);
    uint32_t lo = pgm_read_dword(&ALT_LUT_DM[idx + 1U]);
    return hi - (((hi - lo) * rem + 625UL) / 1250UL);
}
