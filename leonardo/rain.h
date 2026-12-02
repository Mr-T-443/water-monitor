#ifndef RAIN_H
#define RAIN_H

#include "sampler.h"

typedef struct {
    win16_t  win_adc;
    uint16_t live_adc;
    uint16_t live_mv;
    uint8_t  err_streak;
    uint8_t  live_valid : 1;
    uint8_t  fault      : 1;
    uint32_t t_samp;
} rain_ctx_t;

void     rain_init(rain_ctx_t *r, uint32_t now);
void     rain_poll(rain_ctx_t *r, uint32_t now, bool adc_busy_external);
void     rain_finish_window(rain_ctx_t *r);
uint16_t rain_adc_to_mv(uint16_t adc);

#endif /* RAIN_H */
