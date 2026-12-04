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
    RELAY_SEQ_OFF      = 0,  // Mech Relay OFF (HIGH), SSR OFF (LOW)
    RELAY_SEQ_STARTING = 1,  // Mech Relay ON  (LOW),  SSR OFF (LOW) -> 2 s settle
    RELAY_SEQ_ON       = 2,  // Mech Relay ON  (LOW),  SSR ON  (HIGH)
    RELAY_SEQ_STOPPING = 3   // Mech Relay ON  (LOW),  SSR OFF (LOW) -> 3 s cooldown
} relay_seq_state_t;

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

#define PUMP_FILL_FLAG_VALID      0x01U
#define PUMP_FILL_FLAG_EPOCH_SYNC 0x02U
#define PUMP_FILL_FLAG_LOCKOUT    0x04U
#define PUMP_FILL_FAULT_SHIFT     4U
#define PUMP_FILL_FAULT_MASK      0x30U

typedef struct __attribute__((packed)) {
    uint32_t start_epoch_s;   // UTC epoch when run started (0 if unsynced)
    uint32_t end_epoch_s;     // UTC epoch when level 5 completed or lockout tripped (0 if unsynced)
    uint16_t duration_s;      // Monotonic elapsed seconds ((end_ms - start_ms) / 1000)
    uint8_t  run_reason;      // pump_run_reason_t
    uint8_t  flags;           // PUMP_FILL_FLAG_* + (pump_fault_t << PUMP_FILL_FAULT_SHIFT)
} pump_fill_log_entry_t;

static_assert(sizeof(pump_fill_log_entry_t) == 12U,
              "pump_fill_log_entry_t must be 12 packed bytes");

typedef struct {
    uint32_t              day_id;
    uint16_t              total_count;    // Total daily completed 0->5 fills
    uint16_t              lockout_count;  // Total daily safety lockout events
    uint8_t               count;
    uint8_t               head_idx;
    pump_fill_log_entry_t entries[PUMP_FILL_LOG_CAP];
    bool                  track_active;
    uint32_t              track_start_ms;
    uint32_t              track_start_epoch_s;
    pump_run_reason_t     track_reason;
    bool                  dirty;
} pump_fill_hist_t;

typedef struct {
    bool     has_wlvl;
    uint8_t  wlvl;
    bool     has_ulvl;
    uint8_t  ulvl;
    uint32_t seq;
    uint32_t epoch_s;
} watlvl_rx_t;

typedef struct {
    uint8_t on_streak;    // Consecutive valid readings == PUMP_AUTO_START_LVL (0)
    uint8_t off_streak;   // Consecutive valid readings >= PUMP_AUTO_STOP_LVL (5)
    uint8_t last_lvl;     // Latest valid level (0..5)
    bool    valid;
} lvl_consec_t;

typedef struct {
    // Water-level arbitration state
    lvl_source_t      active_src;
    uint8_t           level;
    bool              lvl_valid;
    bool              rx_pulse_pending;
    uint32_t          last_seq;
    uint32_t          last_msg_epoch_s;
    uint32_t          last_rx_ms;
    uint32_t          last_mqtt_ms;
    uint32_t          last_espnow_ms;
    uint32_t          mqtt_rx_ok;
    uint32_t          espnow_rx_ok;
    uint32_t          espnow_ignored_mqtt;
    uint32_t          dup_drops;
    uint32_t          stale_drops;
    lvl_consec_t      wlvl_trk;
    lvl_consec_t      ulvl_trk;

    // Operating mode & pump execution state
    op_mode_t         op_mode;
    bool              pump_on;
    relay_seq_state_t relay_seq;
    uint32_t          relay_seq_since_ms;
    uint32_t          ssr_off_ms;
    bool              ssr_cooldown_active;
    bool              mech_relay_on;
    bool              ssr_on;
    pump_run_reason_t run_reason;
    uint32_t          pump_on_since_ms;
    uint32_t          last_run_s;
    bool              fill_verified;
    bool              fill_start_lvl_known;
    uint8_t           fill_start_lvl;
    uint8_t           fill_target_lvl;
    bool              auto_low_inhibit;

    // Safety fault state (3-hour lockout unless dual-button 3 s ACK)
    pump_fault_t      fault;
    uint32_t          fault_since_ms;
    uint32_t          fault_until_epoch;
    uint32_t          fault_count;

    // Daily schedule, power-loss recovery & daily RAM 0->5 fill history
    bool              recovery_pending;
    uint32_t          last_sched_day_id;
    uint8_t           sched_done_mask;
    uint8_t           active_sched_mask;
    pump_fill_hist_t  fill_hist;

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
const char *relay_seq_name(relay_seq_state_t seq);

void         pump_ctrl_init(pump_ctrl_t *ctx, nv_store_t *nv, op_mode_t initial_mode,
                            uint32_t now_ms);
bool         pump_ctrl_on_mqtt(pump_ctrl_t *ctx, uint32_t now_ms, uint32_t local_epoch_s,
                               uint8_t level, uint32_t seq, uint32_t msg_epoch_s);
bool         pump_ctrl_on_mqtt_frame(pump_ctrl_t *ctx, uint32_t now_ms, uint32_t local_epoch_s,
                                     const watlvl_rx_t *rx);
bool         pump_ctrl_on_espnow(pump_ctrl_t *ctx, uint32_t now_ms, uint32_t local_epoch_s,
                                 const watlvl_espnow_pkt_t *pkt);

void         pump_ctrl_set_op_mode(pump_ctrl_t *ctx, nv_store_t *nv, op_mode_t mode,
                                   uint32_t now_ms, uint32_t epoch_s = 0UL);
bool         pump_ctrl_can_manual_start(const pump_ctrl_t *ctx);
bool         pump_ctrl_request_start(pump_ctrl_t *ctx, nv_store_t *nv, bool from_mqtt,
                                     uint32_t now_ms, uint32_t epoch_s = 0UL);
bool         pump_ctrl_request_stop(pump_ctrl_t *ctx, nv_store_t *nv, uint32_t now_ms,
                                    uint32_t epoch_s);
bool         pump_ctrl_ack_fault(pump_ctrl_t *ctx, nv_store_t *nv, uint32_t now_ms);
void         pump_ctrl_force_off(pump_ctrl_t *ctx, nv_store_t *nv, uint32_t now_ms,
                                 uint32_t epoch_s);

void         pump_ctrl_poll(pump_ctrl_t *ctx, nv_store_t *nv, uint32_t now_ms,
                            bool mqtt_connected, bool epoch_valid, uint32_t epoch_s);
void         pump_ctrl_step_relays(pump_ctrl_t *ctx, uint32_t now_ms);
bool         pump_ctrl_relays_active(const pump_ctrl_t *ctx);

bool         pump_ctrl_consume_rx_pulse(pump_ctrl_t *ctx);
bool         pump_ctrl_consume_fill_hist_dirty(pump_ctrl_t *ctx);
pump_event_t pump_ctrl_pop_event(pump_ctrl_t *ctx);
uint8_t      pump_ctrl_get_fill_logs(const pump_ctrl_t *ctx,
                                     pump_fill_log_entry_t *out_chronological,
                                     uint8_t max_out);
uint32_t     pump_ctrl_current_run_s(const pump_ctrl_t *ctx, uint32_t now_ms);
uint32_t     pump_ctrl_fault_rem_s(const pump_ctrl_t *ctx, uint32_t now_ms,
                                   bool epoch_valid, uint32_t epoch_s);
uint32_t     pump_ctrl_local_day_id(uint32_t epoch_s, uint32_t *sec_of_day_out);
uint8_t      pump_ctrl_sched_due_mask(uint32_t sec_of_day);

#ifndef UNIT_TEST_HOST
void pump_ssr_hw_init(void);
void pump_ssr_hw_write(bool on); // Legacy single-arg wrapper -> forces mech_relay = on
void pump_hw_write(bool ssr_on, bool mech_on);
void pump_hw_force_off(void);
#endif

#endif /* PUMP_CTRL_H */
