#ifndef MAIN_H
#define MAIN_H

#include "sampler.h"

typedef struct {
    uint16_t     win_buf[CPU_TEMP_WIN_CAP];
    win16_meta_t win_meta;
    uint16_t     live_off;
    uint8_t      err_streak : 4;
    uint8_t      phase      : 2;
    uint8_t      live_valid : 1;
    uint8_t      fault      : 1;
    uint32_t     t_samp;
    uint32_t     t_step;
    stat16_t     st_t;
    uint16_t     stat_cnt;
    uint32_t     stat_epoch_ms;
} cpu_temp_t;

#endif /* MAIN_H */
