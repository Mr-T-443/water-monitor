#ifndef SHT40_H
#define SHT40_H

#include "sampler.h"

typedef struct {
    uint8_t  state;
    uint8_t  cmd_buf;
    uint8_t  rx[6];
    win16_t  win_t;
    win16_t  win_rh;
    uint16_t live_t;
    uint16_t live_rh;
    uint8_t  err_streak;
    uint8_t  high_rh_streak;
    uint8_t  live_valid  : 1;
    uint8_t  fault       : 1;
    uint8_t  need_reinit : 1;
    uint8_t  has_heated  : 1;
    uint32_t t_mark;
    uint32_t t_heat;
    stat16_t st_t;
    stat16_t st_rh;
    uint16_t stat_cnt;
    uint32_t stat_epoch_ms;
} sht40_ctx_t;

void sht40_init(sht40_ctx_t *c, uint32_t now);
void sht40_poll(sht40_ctx_t *c, uint32_t now);
void sht40_finish_window(sht40_ctx_t *c, uint32_t now);
void sht40_on_bus_timeout(sht40_ctx_t *c);

#endif /* SHT40_H */
