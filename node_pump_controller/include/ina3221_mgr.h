#ifndef INA3221_MGR_H
#define INA3221_MGR_H

#include "config.h"

#define INA3221_CH_COUNT  3U
#define INA3221_WIN_CAP   8U

typedef enum : uint8_t {
    INA_ST_PROBE     = 0,
    INA_ST_IDLE      = 1,
    INA_ST_WAIT_CONV = 2,
    INA_ST_FAULT     = 3
} ina_state_t;

typedef struct {
    uint16_t bus_win[INA3221_WIN_CAP];
    int16_t  shunt_win[INA3221_WIN_CAP];
    uint8_t  win_idx;
    uint8_t  win_cnt;

    bool     valid;
    uint16_t bus_mv;         // mV (0..32760) -> V = bus_mv / 1000.0
    int16_t  shunt_0p01mv;   // 0.01 mV (signed) -> mV = shunt_0p01mv / 100.0
    int32_t  cur_0p1ma;      // 0.1 mA (signed)  -> mA = cur_0p1ma / 10.0
    int32_t  pwr_mw;         // mW (signed)      -> W  = pwr_mw / 1000.0
} ina_rail_t;

typedef struct {
    ina_state_t state;
    uint8_t     addr;
    uint8_t     addr_idx;
    uint8_t     err_streak;
    uint32_t    err_total;
    uint32_t    state_since_ms;
    uint32_t    last_sample_ms;
    uint32_t    backoff_ms;
    bool        online;
    ina_rail_t  rail[INA3221_CH_COUNT]; // [0]=24V, [1]=5V, [2]=3.3V
} ina3221_mgr_t;

void     ina3221_mgr_init(ina3221_mgr_t *ctx, uint32_t now_ms);
uint16_t ina3221_raw_bus_to_mv(uint16_t raw_reg);
int16_t  ina3221_raw_shunt_to_0p01mv(int16_t raw_reg);
int32_t  ina3221_calc_cur_0p1ma(int16_t shunt_0p01mv, uint16_t shunt_mohm);
int32_t  ina3221_calc_pwr_mw(uint16_t bus_mv, int32_t cur_0p1ma);
bool     ina3221_feed_raw_sample(ina3221_mgr_t *ctx, uint8_t ch,
                                 uint16_t raw_bus, int16_t raw_shunt);

#ifndef UNIT_TEST_HOST
void ina3221_hw_init(ina3221_mgr_t *ctx, uint32_t now_ms);
void ina3221_mgr_poll(ina3221_mgr_t *ctx, uint32_t now_ms);
#endif

#endif /* INA3221_MGR_H */
