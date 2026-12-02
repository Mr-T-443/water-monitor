#ifndef LEVEL_ARBITER_H
#define LEVEL_ARBITER_H

#include "config.h"
#include "espnow_rx.h"

typedef enum : uint8_t {
    LVL_SRC_NONE   = 0,
    LVL_SRC_MQTT   = 1,
    LVL_SRC_ESPNOW = 2
} lvl_source_t;

typedef enum : uint8_t {
    PUMP_MODE_AUTO       = 0,
    PUMP_MODE_MANUAL_ON  = 1,
    PUMP_MODE_MANUAL_OFF = 2
} pump_mode_t;

typedef struct {
    lvl_source_t active_src;
    pump_mode_t  pump_mode;
    uint8_t      level;
    bool         valid;
    bool         pump_on;
    bool         run_timeout_lockout;
    bool         rx_pulse_pending;

    uint32_t     last_seq;
    uint32_t     last_rx_ms;
    uint32_t     last_mqtt_ms;
    uint32_t     last_espnow_ms;
    uint32_t     pump_on_since_ms;

    uint32_t     mqtt_rx_ok;
    uint32_t     espnow_rx_ok;
    uint32_t     espnow_ignored_mqtt;
    uint32_t     dup_drops;
    uint32_t     stale_drops;
} level_arbiter_t;

const char *lvl_source_name(lvl_source_t src);
const char *pump_mode_name(pump_mode_t mode);

void level_arbiter_init(level_arbiter_t *ctx, uint32_t now_ms);
bool level_arbiter_on_mqtt(level_arbiter_t *ctx, uint32_t now_ms,
                           uint32_t local_epoch_s, uint8_t level,
                           uint32_t seq, uint32_t msg_epoch_s);
bool level_arbiter_on_espnow(level_arbiter_t *ctx, uint32_t now_ms,
                             uint32_t local_epoch_s,
                             const watlvl_espnow_pkt_t *pkt);
void level_arbiter_set_mode(level_arbiter_t *ctx, pump_mode_t mode, uint32_t now_ms);
void level_arbiter_poll(level_arbiter_t *ctx, uint32_t now_ms, bool mqtt_connected);
bool level_arbiter_consume_rx_pulse(level_arbiter_t *ctx);

#ifndef UNIT_TEST_HOST
void pump_relay_hw_init(void);
void pump_relay_hw_write(bool on);
#endif

#endif /* LEVEL_ARBITER_H */
