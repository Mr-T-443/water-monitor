#ifndef PROBE_H
#define PROBE_H

#include "sampler.h"

typedef struct {
    win16_meta_t win_adc_meta;
    uint16_t     win_adc_buf[PROBE_WIN_CAP];
    win16_meta_t win_r_meta;
    uint16_t     win_r_buf[PROBE_WIN_CAP];
    uint16_t     live_adc;
    uint16_t     live_r_ohm;
    uint8_t      err_streak : 4;
    uint8_t      live_valid : 1;
    uint8_t      r_valid    : 1;
    uint8_t      fault      : 1;
} probe_ch_t;

typedef struct {
    win16_meta_t win_r_meta;
    uint16_t     win_r_buf[PROBE_WIN_CAP];
    uint16_t     live_r_ohm;
    uint8_t      err_streak : 4;
    uint8_t      r_valid    : 1;
} probe_adj_t;

typedef struct {
    probe_ch_t  ch[PROBE_LEVEL_COUNT];
    probe_adj_t adj[PROBE_ADJ_COUNT];
    uint8_t     step_idx;
    uint8_t     polarity_flip : 1;
    uint8_t     burst_active  : 1;
    uint8_t     fault         : 1;
    uint32_t    t_mark;
    uint32_t    t_burst;
} probe_ctx_t;

void     probe_init(probe_ctx_t *p, uint32_t now);
bool     probe_poll(probe_ctx_t *p, uint32_t now);
void     probe_finish_window(probe_ctx_t *p);
bool     probe_is_adc_busy(const probe_ctx_t *p);

/* Pure fixed-point math helpers exposed for host unit & boundary verification */
bool     probe_pair_rails_ok(uint16_t adc_bf, uint16_t adc_af,
                             uint16_t adc_ar, uint16_t adc_br, bool is_adj);
uint16_t probe_calc_r1_ohm(uint16_t adc_pk_f, uint16_t adc_p0_f,
                           uint16_t adc_p0_r, uint16_t adc_pk_r);
uint16_t probe_adc_to_mv(uint16_t adc);

#ifndef __AVR__
void     probe_test_feed_r(win16_meta_t *meta, uint16_t *buf,
                           uint16_t adc_bf, uint16_t adc_af,
                           uint16_t adc_ar, uint16_t adc_br);
#endif

#endif /* PROBE_H */
