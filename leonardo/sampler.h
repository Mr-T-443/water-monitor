#ifndef SAMPLER_H
#define SAMPLER_H

#include "config.h"

/* ============================================================================
 * 1. COMPACT O(1) 24-HOUR ROLLING STATS TYPES
 * ========================================================================== */
typedef struct {
    uint16_t min;
    uint16_t max;
    uint32_t sum;
} stat16_t;

typedef struct {
    uint32_t min;
    uint32_t max;
    uint32_t sum;
} stat32_t;

/* ============================================================================
 * 2. SLEW-GUARDED SAMPLE WINDOW TYPES (Up to 16 Samples Per 4 s Window)
 *    - When cap/min_valid are 0 (default zero-init), defaults to MAX_SAMPLES (4)
 *      and MIN_VALID (3), preserving probe.c behavior without modification.
 * ========================================================================== */
typedef struct {
    uint16_t prev;
    uint8_t  cap         : 4;
    uint8_t  min_valid   : 4;
    uint8_t  cnt         : 4;
    uint8_t  jump_streak : 2;
    uint8_t  has_prev    : 1;
} win16_meta_t;

typedef struct {
    uint16_t     buf[WIN_MAX_SAMPLES];
    win16_meta_t meta;
} win16_t;

typedef struct {
    uint32_t buf[WIN_MAX_SAMPLES];
    uint32_t prev;
    uint8_t  cap         : 4;
    uint8_t  min_valid   : 4;
    uint8_t  cnt         : 4;
    uint8_t  jump_streak : 2;
    uint8_t  has_prev    : 1;
} win32_t;

void win16_meta_init(win16_meta_t *m, uint16_t *buf, uint8_t cap, uint8_t min_valid);
void win16_meta_reset(win16_meta_t *m, bool clear_history);
bool win16_meta_push(win16_meta_t *m, uint16_t *buf, uint16_t val, uint16_t max_jump, bool *spike_fault);
bool win16_meta_finish(win16_meta_t *m, uint16_t *buf, uint16_t *live_out);

void win16_init(win16_t *w, uint8_t cap, uint8_t min_valid);
void win16_reset(win16_t *w, bool clear_history);
bool win16_push(win16_t *w, uint16_t val, uint16_t max_jump, bool *spike_fault);
bool win16_finish(win16_t *w, uint16_t *live_out);

void win32_init(win32_t *w, uint8_t cap, uint8_t min_valid);
void win32_reset(win32_t *w, bool clear_history);
bool win32_push(win32_t *w, uint32_t val, uint32_t max_jump, bool *spike_fault);
bool win32_finish(win32_t *w, uint32_t *live_out);

/* Atomic dual-channel slew guards (commit both windows iff both pass) */
bool win16_pair_push(win16_t *a, uint16_t va, uint16_t max_ja,
                     win16_t *b, uint16_t vb, uint16_t max_jb, bool *spike_fault);
bool win16_win32_pair_push(win16_t *a, uint16_t va, uint16_t max_ja,
                           win32_t *b, uint32_t vb, uint32_t max_jb, bool *spike_fault);

/* ============================================================================
 * 3. O(1) 24-HOUR ROLLING ACCUMULATOR HELPERS
 * ========================================================================== */
void stat16_push(stat16_t *s, uint16_t v, uint16_t count);
void stat32_push(stat32_t *s, uint32_t v, uint16_t count);

/* ============================================================================
 * 4. PURE FIXED-POINT MATH, FILTERING & CRC HELPERS
 * ========================================================================== */
uint16_t udiv16_round(uint32_t num, uint16_t den);
uint32_t udiv32_round(uint32_t num, uint16_t den);
uint16_t abs_diff_u16(uint16_t a, uint16_t b);
uint32_t abs_diff_u32(uint32_t a, uint32_t b);
uint16_t adc_to_mv(uint16_t adc);

uint16_t midmean_u16(uint16_t *a, uint8_t n);
int16_t  midmean_i16(const int16_t *a, uint8_t n);
uint32_t midmean_u32(uint32_t *a, uint8_t n);

uint8_t  crc8_sensirion(const uint8_t *d, uint8_t len);
uint8_t  crc8_maxim(const uint8_t *d, uint8_t len);

uint16_t scale_sht40(uint16_t raw, uint16_t span);
uint16_t ds18b20_raw_to_off(int16_t raw);
uint32_t pressure_pa_to_alt_dm(uint32_t p_pa);

#endif /* SAMPLER_H */
