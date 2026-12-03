#ifndef INA3221_H
#define INA3221_H

#include "sampler.h"

typedef struct {
    win16_t  win_v;
    win16_t  win_sv_bias;
    uint16_t live_v_mv;
    int16_t  live_sv_10uv;
    int32_t  live_i_0p1ma;
    int32_t  live_w_mw;
    uint8_t  err_streak;
    uint8_t  live_valid : 1;
    uint8_t  fault      : 1;
} ina3221_ch_t;

typedef struct {
    ina3221_ch_t ch[INA3221_CHANNELS];
    uint8_t      state;
    uint8_t      addr_idx;
    uint8_t      reg_idx;
    uint8_t      io[3];
    uint16_t     raw_sh;
    uint8_t      err_streak;
    uint8_t      mask_retries;
    uint8_t      ready       : 1;
    uint8_t      fault       : 1;
    uint8_t      need_reinit : 1;
    uint32_t     t_mark;
} ina3221_ctx_t;

void ina3221_init(ina3221_ctx_t *m, uint32_t now);
void ina3221_poll(ina3221_ctx_t *m, uint32_t now);
void ina3221_finish_window(ina3221_ctx_t *m);
void ina3221_on_bus_timeout(ina3221_ctx_t *m);

/* Pure math helpers exposed for host unit tests */
int32_t ina3221_shunt_to_curr_0p1ma(int16_t shunt_10uv, uint16_t shunt_mohm);
int32_t ina3221_power_mw(uint16_t vbus_mv, int32_t curr_0p1ma);

#endif /* INA3221_H */
