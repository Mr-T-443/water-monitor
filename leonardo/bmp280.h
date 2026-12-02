#ifndef BMP280_H
#define BMP280_H

#include "sampler.h"

typedef struct {
    uint16_t dig_T1;
    int16_t  dig_T2;
    int16_t  dig_T3;
    uint16_t dig_P1;
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;
} bmp280_cal_t;

typedef struct {
    uint8_t      state;
    uint8_t      addr;
    uint8_t      io[12];
    bmp280_cal_t cal;
    win16_t      win_t;
    win32_t      win_p;
    uint16_t     live_t;
    uint32_t     live_p;
    uint32_t     live_alt;
    uint8_t      err_streak;
    uint8_t      ready       : 1;
    uint8_t      live_valid  : 1;
    uint8_t      fault       : 1;
    uint8_t      need_reinit : 1;
    uint32_t     t_mark;
    stat16_t     st_t;
    stat32_t     st_p;
    stat32_t     st_alt;
    uint16_t     stat_cnt;
    uint32_t     stat_epoch_ms;
} bmp280_ctx_t;

void bmp280_init(bmp280_ctx_t *b, uint32_t now);
void bmp280_poll(bmp280_ctx_t *b, uint32_t now);
void bmp280_finish_window(bmp280_ctx_t *b, uint32_t now);
void bmp280_on_bus_timeout(bmp280_ctx_t *b);

/* Pure compensation functions exposed for host unit tests */
int32_t  bmp280_comp_t(const bmp280_cal_t *cal, int32_t adc_t, int32_t *t_fine_out);
uint32_t bmp280_comp_p(const bmp280_cal_t *cal, int32_t adc_p, int32_t t_fine);

#endif /* BMP280_H */
