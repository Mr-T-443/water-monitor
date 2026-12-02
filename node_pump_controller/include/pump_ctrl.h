#ifndef PUMP_CTRL_H
#define PUMP_CTRL_H

#include "config.h"
#include "espnow_rx.h"
#include "input_mgr.h"
#include "nv_store.h"

typedef enum : uint8_t {
    LVL_SRC_NONE   = 0,
    LVL_SRC_MQTT   = 1,
    LVL_SRC_ESPNOW = 2
} lvl_source_t;

typedef enum : uint8_t {
    PUMP_FAULT_NONE        = 0,
    PUMP_FAULT_TIMEOUT_30M = 1,
    PUMP_FAULT_NO_FILL_5M  = 2
} pump_fault_t;

typedef enum : uint8_t {
    RUN_REASON_NONE     = 0,
    RUN_REASON_AUTO_LOW = 1,
    RUN_REASON_SCHEDULE = 2,
    RUN_REASON_RECOVERY = 3,
    RUN_REASON_BTN      = 4,
    RUN_REASON_MQTT     = 5
} pump_run_reason_t;

typedef enum : uint8_t {
    PUMP_EVT_NONE             = 0,
    PUMP_EVT_START_AUTO       = 1,
    PUMP_EVT_START_SCHEDULE   = 2,
    PUMP_EVT_START_RECOVERY   = 3,
    PUMP_EVT_START_USER       = 4,
    PUMP_EVT_STOP_FULL        = 5,
    PUMP_EVT_STOP_USER        = 6,
    PUMP_EVT_STOP_MODE_CHG    = 7,
    PUMP_EVT_STOP_LINK_LOSS   = 8,
    PUMP_EVT_SCHED_SKIP_FULL  = 9,
    PUMP_EVT_RECOVER_FULL     = 10,
    PUMP_EVT_FAULT_30M        = 11,
    PUMP_EVT_FAULT_5M         = 12,
    PUMP_EVT_FAULT_ACK        = 13,
    PUMP_EVT_FAULT_AUTO_CLEAR = 14,
    PUMP_EVT_MODE_CHANGED     = 15
} pump_event_t;

typedef struct {
    // Water-level arbitration state
    lvl_source_t      active_src;
    uint8_t           level;
    bool              lvl_valid;
    bool              rx_pulse_pending;
    uint32_t          last_seq;
    uint32_t          last_rx_ms;
    uint32_t          last_mqtt_ms;
    uint32_t          last_espnow_ms;
    uint32_t          mqtt_rx_ok;
    uint32_t          espnow_rx_ok;
    uint32_t          espnow_ignored_mqtt;
    uint32_t          dup_drops;
    uint32_t          stale_drops;

    // Operating mode & pump execution state
    op_mode_t         op_mode;
    bool              pump_on;
    pump_run_reason_t run_reason;
    uint32_t          pump_on_since_ms;
    uint32_t          last_run_s;
    bool              fill_verified;

    // Safety fault state (3-hour lockout unless dual-button 3 s ACK)
    pump_fault_t      fault;
    uint32_t          fault_since_ms;
    uint32_t          fault_until_epoch;
    uint32_t          fault_count;

    // Daily schedule & power-loss recovery state
    bool              recovery_pending;
    uint32_t          last_sched_day_id;

    // Bounded event ring (drained by mqtt_mgr to /events JSONL)
    pump_event_t      evt_ring[8];
    uint8_t           evt_head;
    uint8_t           evt_tail;
    uint8_t           evt_count;
} pump_ctrl_t;

const char *lvl_source_name(lvl_source_t src);
const char *pump_fault_name(pump_fault_t fault);
const char *pump_run_reason_name(pump_run_reason_t reason);
const char *pump_event_name(pump_event_t evt);

void         pump_ctrl_init(pump_ctrl_t *ctx, nv_store_t *nv, op_mode_t initial_mode,
                            uint32_t now_ms);
bool         pump_ctrl_on_mqtt(pump_ctrl_t *ctx, uint32_t now_ms, uint32_t local_epoch_s,
                               uint8_t level, uint32_t seq, uint32_t msg_epoch_s);
bool         pump_ctrl_on_espnow(pump_ctrl_t *ctx, uint32_t now_ms, uint32_t local_epoch_s,
                                 const watlvl_espnow_pkt_t *pkt);

void         pump_ctrl_set_op_mode(pump_ctrl_t *ctx, nv_store_t *nv, op_mode_t mode,
                                   uint32_t now_ms);
bool         pump_ctrl_request_start(pump_ctrl_t *ctx, nv_store_t *nv, bool from_mqtt,
                                     uint32_t now_ms);
bool         pump_ctrl_request_stop(pump_ctrl_t *ctx, nv_store_t *nv, uint32_t now_ms,
                                    uint32_t epoch_s);
bool         pump_ctrl_ack_fault(pump_ctrl_t *ctx, nv_store_t *nv, uint32_t now_ms);

void         pump_ctrl_poll(pump_ctrl_t *ctx, nv_store_t *nv, uint32_t now_ms,
                            bool mqtt_connected, bool epoch_valid, uint32_t epoch_s);

bool         pump_ctrl_consume_rx_pulse(pump_ctrl_t *ctx);
pump_event_t pump_ctrl_pop_event(pump_ctrl_t *ctx);
uint32_t     pump_ctrl_current_run_s(const pump_ctrl_t *ctx, uint32_t now_ms);
uint32_t     pump_ctrl_fault_rem_s(const pump_ctrl_t *ctx, uint32_t now_ms,
                                   bool epoch_valid, uint32_t epoch_s);
uint32_t     pump_ctrl_local_day_id(uint32_t epoch_s, uint32_t *sec_of_day_out);

#ifndef UNIT_TEST_HOST
void pump_ssr_hw_init(void);
void pump_ssr_hw_write(bool on);
#endif

#endif /* PUMP_CTRL_H */
