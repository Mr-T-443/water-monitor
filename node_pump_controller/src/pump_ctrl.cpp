#include "pump_ctrl.h"
#include <string.h>

#ifndef UNIT_TEST_HOST
#include <Arduino.h>
#endif

static const char *const kSrcNames[] = { "none", "mqtt", "espnow" };
static const char *const kFaultNames[] = { "none", "timeout_30m", "no_fill_5m" };
static const char *const kReasonNames[] = {
    "none", "auto_low", "schedule", "recovery", "button", "mqtt"
};
static const char *const kEvtNames[] = {
    "none", "start_auto", "start_schedule", "start_recovery", "start_user",
    "stop_full", "stop_user", "stop_mode_change", "stop_link_loss",
    "sched_skip_full", "recover_full", "fault_timeout_30m", "fault_no_fill_5m",
    "fault_ack", "fault_auto_clear", "mode_changed"
};

const char *lvl_source_name(lvl_source_t src) {
    return (src <= LVL_SRC_ESPNOW) ? kSrcNames[src] : "none";
}

const char *pump_fault_name(pump_fault_t fault) {
    return (fault <= PUMP_FAULT_NO_FILL_5M) ? kFaultNames[fault] : "none";
}

const char *pump_run_reason_name(pump_run_reason_t reason) {
    return (reason <= RUN_REASON_MQTT) ? kReasonNames[reason] : "none";
}

const char *pump_event_name(pump_event_t evt) {
    return (evt <= PUMP_EVT_MODE_CHANGED) ? kEvtNames[evt] : "none";
}

static void push_evt(pump_ctrl_t *ctx, pump_event_t evt) {
    if (!ctx || evt == PUMP_EVT_NONE) return;
    if (ctx->evt_count >= 8U) {
        ctx->evt_tail = static_cast<uint8_t>((ctx->evt_tail + 1U) & 7U);
        ctx->evt_count--;
    }
    ctx->evt_ring[ctx->evt_head] = evt;
    ctx->evt_head = static_cast<uint8_t>((ctx->evt_head + 1U) & 7U);
    ctx->evt_count++;
}

pump_event_t pump_ctrl_pop_event(pump_ctrl_t *ctx) {
    if (!ctx || ctx->evt_count == 0U) return PUMP_EVT_NONE;
    pump_event_t evt = ctx->evt_ring[ctx->evt_tail];
    ctx->evt_tail = static_cast<uint8_t>((ctx->evt_tail + 1U) & 7U);
    ctx->evt_count--;
    return evt;
}

bool pump_ctrl_consume_rx_pulse(pump_ctrl_t *ctx) {
    if (!ctx || !ctx->rx_pulse_pending) return false;
    ctx->rx_pulse_pending = false;
    return true;
}

uint32_t pump_ctrl_local_day_id(uint32_t epoch_s, uint32_t *sec_of_day_out) {
    int64_t local_s = static_cast<int64_t>(epoch_s) + static_cast<int64_t>(SCHEDULE_TZ_OFFSET_S);
    if (local_s < 0LL) local_s = 0LL;
    uint32_t day_id = static_cast<uint32_t>(local_s / 86400LL);
    if (sec_of_day_out) *sec_of_day_out = static_cast<uint32_t>(local_s % 86400LL);
    return day_id;
}

void pump_ctrl_init(pump_ctrl_t *ctx, nv_store_t *nv, op_mode_t initial_mode, uint32_t now_ms) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    ctx->active_src = LVL_SRC_NONE;
    ctx->op_mode = initial_mode;
    ctx->last_rx_ms = now_ms;
    ctx->pump_on = false; // Always boot OFF

    if (!nv) return;
    ctx->last_sched_day_id = nv->live.last_done_day_id;
    ctx->recovery_pending  = (nv->live.run_in_progress != 0U);
    if (nv->live.fault_code == PUMP_FAULT_TIMEOUT_30M ||
        nv->live.fault_code == PUMP_FAULT_NO_FILL_5M) {
        ctx->fault = static_cast<pump_fault_t>(nv->live.fault_code);
        ctx->fault_since_ms = now_ms;
        ctx->fault_until_epoch = nv->live.fault_until_epoch;
    }
}

/* ============================================================================
 * 1. WATER-LEVEL ARBITRATION (MQTT Primary, ESP-NOW Backup)
 * ========================================================================== */
static bool is_msg_stale(uint32_t local_epoch_s, uint32_t msg_epoch_s) {
    if (local_epoch_s < MIN_VALID_EPOCH || msg_epoch_s < MIN_VALID_EPOCH) return false;
    return local_epoch_s > (msg_epoch_s + WATLVL_STALE_AGE_S);
}

static bool is_seq_dup(const pump_ctrl_t *ctx, uint32_t now_ms, uint32_t seq) {
    if (ctx->last_seq == 0UL || seq == 0UL) return false;
    if ((uint32_t)(now_ms - ctx->last_rx_ms) >= WATLVL_SEQ_RESET_MS) return false;
    if (seq == ctx->last_seq) return true;
    return (seq < ctx->last_seq) && ((ctx->last_seq - seq) < 100UL);
}

static bool reject_stale_or_dup(pump_ctrl_t *ctx, uint32_t now_ms,
                                uint32_t local_ep, uint32_t seq, uint32_t msg_ep) {
    if (is_msg_stale(local_ep, msg_ep)) {
        ctx->stale_drops++;
        return true;
    }
    if (is_seq_dup(ctx, now_ms, seq)) {
        ctx->dup_drops++;
        return true;
    }
    return false;
}

static void commit_level(pump_ctrl_t *ctx, lvl_source_t src, uint32_t now_ms,
                         uint8_t level, uint32_t seq) {
    ctx->active_src = src;
    ctx->level = level;
    ctx->lvl_valid = true;
    ctx->last_rx_ms = now_ms;
    if (seq > 0UL) ctx->last_seq = seq;
    ctx->rx_pulse_pending = true;
}

bool pump_ctrl_on_mqtt(pump_ctrl_t *ctx, uint32_t now_ms, uint32_t local_epoch_s,
                       uint8_t level, uint32_t seq, uint32_t msg_epoch_s) {
    if (!ctx || level > 5U) return false;
    if (reject_stale_or_dup(ctx, now_ms, local_epoch_s, seq, msg_epoch_s)) return false;
    ctx->last_mqtt_ms = now_ms;
    ctx->mqtt_rx_ok++;
    commit_level(ctx, LVL_SRC_MQTT, now_ms, level, seq);
    return true;
}

bool pump_ctrl_on_espnow(pump_ctrl_t *ctx, uint32_t now_ms, uint32_t local_epoch_s,
                         const watlvl_espnow_pkt_t *pkt) {
    if (!ctx || !pkt || pkt->level > 5U) return false;
    bool mqtt_healthy = (ctx->active_src == LVL_SRC_MQTT) &&
                        ((uint32_t)(now_ms - ctx->last_mqtt_ms) <= WATLVL_MQTT_TIMEOUT_MS);
    if (mqtt_healthy) {
        ctx->espnow_ignored_mqtt++;
        return false;
    }
    if (reject_stale_or_dup(ctx, now_ms, local_epoch_s, pkt->seq, pkt->epoch_s)) return false;
    ctx->last_espnow_ms = now_ms;
    ctx->espnow_rx_ok++;
    commit_level(ctx, LVL_SRC_ESPNOW, now_ms, pkt->level, pkt->seq);
    return true;
}

static void update_link_timeouts(pump_ctrl_t *ctx, uint32_t now_ms, bool mqtt_connected) {
    if (ctx->active_src == LVL_SRC_MQTT &&
        (!mqtt_connected || (uint32_t)(now_ms - ctx->last_mqtt_ms) > WATLVL_MQTT_TIMEOUT_MS)) {
        ctx->active_src = LVL_SRC_NONE;
    }
    if (ctx->lvl_valid && (uint32_t)(now_ms - ctx->last_rx_ms) > WATLVL_HOLD_TIMEOUT_MS) {
        ctx->lvl_valid = false;
        ctx->active_src = LVL_SRC_NONE;
    }
}

/* ============================================================================
 * 2. PUMP ACTUATION, SAFETY PROTECTIONS & FAULT PERSISTENCE
 * ========================================================================== */
static bool level_meets_min_fill(const pump_ctrl_t *ctx) {
    return ctx->lvl_valid && (static_cast<uint16_t>(ctx->level) * 20U >= PUMP_MIN_FILL_PCT);
}

static void start_pump_internal(pump_ctrl_t *ctx, pump_run_reason_t reason,
                                uint32_t now_ms, pump_event_t evt) {
    ctx->pump_on = true;
    ctx->run_reason = reason;
    ctx->pump_on_since_ms = now_ms;
    ctx->fill_verified = level_meets_min_fill(ctx);
    push_evt(ctx, evt);
}

static void stop_pump_internal(pump_ctrl_t *ctx, uint32_t now_ms, pump_event_t evt) {
    if (ctx->pump_on) {
        ctx->last_run_s = (uint32_t)(now_ms - ctx->pump_on_since_ms) / 1000UL;
    }
    ctx->pump_on = false;
    ctx->run_reason = RUN_REASON_NONE;
    ctx->fill_verified = false;
    if (evt != PUMP_EVT_NONE) push_evt(ctx, evt);
}

static void latch_fault(pump_ctrl_t *ctx, nv_store_t *nv, pump_fault_t fault,
                        uint32_t now_ms, bool epoch_valid, uint32_t epoch_s) {
    pump_event_t evt = (fault == PUMP_FAULT_TIMEOUT_30M)
        ? PUMP_EVT_FAULT_30M : PUMP_EVT_FAULT_5M;
    stop_pump_internal(ctx, now_ms, evt);
    ctx->fault = fault;
    ctx->fault_since_ms = now_ms;
    ctx->fault_until_epoch = epoch_valid ? (epoch_s + (PUMP_FAULT_LOCKOUT_MS / 1000UL)) : 0UL;
    ctx->fault_count++;
    ctx->recovery_pending = false;

    if (nv) {
        (void)nv_store_clear_run_in_progress(nv);
        (void)nv_store_set_fault(nv, static_cast<uint8_t>(fault), ctx->fault_until_epoch);
        (void)nv_store_commit(nv);
    }
}

static void clear_fault_state(pump_ctrl_t *ctx, nv_store_t *nv, pump_event_t evt) {
    ctx->fault = PUMP_FAULT_NONE;
    ctx->fault_until_epoch = 0UL;
    push_evt(ctx, evt);
    if (nv) {
        (void)nv_store_set_fault(nv, 0U, 0UL);
        (void)nv_store_commit(nv);
    }
}

static void eval_active_fault_lockout(pump_ctrl_t *ctx, nv_store_t *nv, uint32_t now_ms,
                                      bool epoch_valid, uint32_t epoch_s) {
    if (ctx->pump_on) stop_pump_internal(ctx, now_ms, PUMP_EVT_NONE);
    bool mono_expired  = (uint32_t)(now_ms - ctx->fault_since_ms) >= PUMP_FAULT_LOCKOUT_MS;
    bool epoch_expired = epoch_valid && ctx->fault_until_epoch >= MIN_VALID_EPOCH &&
                         epoch_s >= ctx->fault_until_epoch;
    if (mono_expired || epoch_expired) {
        clear_fault_state(ctx, nv, PUMP_EVT_FAULT_AUTO_CLEAR);
    }
}

static void eval_safety_protections(pump_ctrl_t *ctx, nv_store_t *nv, uint32_t now_ms,
                                    bool epoch_valid, uint32_t epoch_s) {
    if (ctx->fault != PUMP_FAULT_NONE) {
        eval_active_fault_lockout(ctx, nv, now_ms, epoch_valid, epoch_s);
        return;
    }

    if (!ctx->pump_on) return;
    if (level_meets_min_fill(ctx)) ctx->fill_verified = true;

    uint32_t elapsed_ms = (uint32_t)(now_ms - ctx->pump_on_since_ms);
    if (elapsed_ms >= PUMP_MAX_RUN_MS) {
        latch_fault(ctx, nv, PUMP_FAULT_TIMEOUT_30M, now_ms, epoch_valid, epoch_s);
        return;
    }
    if (elapsed_ms >= PUMP_FILL_CHECK_MS && !ctx->fill_verified) {
        latch_fault(ctx, nv, PUMP_FAULT_NO_FILL_5M, now_ms, epoch_valid, epoch_s);
    }
}

/* ============================================================================
 * 3. AUTOMATIC MODE: POWER-LOSS RECOVERY, 7 AM SCHEDULE & LEVEL CONTROL
 * ========================================================================== */
static void finish_sched_or_recovery(pump_ctrl_t *ctx, nv_store_t *nv,
                                     bool epoch_valid, uint32_t epoch_s) {
    ctx->recovery_pending = false;
    if (!nv) return;

    uint32_t day_id = nv->live.run_day_id;
    if (day_id == 0UL && epoch_valid) {
        day_id = pump_ctrl_local_day_id(epoch_s, nullptr);
    }
    if (day_id > 0UL &&
        (ctx->run_reason == RUN_REASON_SCHEDULE || ctx->run_reason == RUN_REASON_RECOVERY)) {
        (void)nv_store_mark_sched_done(nv, day_id);
        ctx->last_sched_day_id = day_id;
    } else {
        (void)nv_store_clear_run_in_progress(nv);
    }
    (void)nv_store_commit(nv);
}

static void eval_power_loss_recovery(pump_ctrl_t *ctx, nv_store_t *nv, uint32_t now_ms) {
    if (!ctx->recovery_pending || !ctx->lvl_valid) return;
    ctx->recovery_pending = false;

    if (ctx->level >= PUMP_AUTO_STOP_LVL) {
        if (nv) {
            if (nv->live.run_day_id > 0UL) {
                (void)nv_store_mark_sched_done(nv, nv->live.run_day_id);
                ctx->last_sched_day_id = nv->live.run_day_id;
            } else {
                (void)nv_store_clear_run_in_progress(nv);
            }
            (void)nv_store_commit(nv);
        }
        push_evt(ctx, PUMP_EVT_RECOVER_FULL);
        return;
    }

    start_pump_internal(ctx, RUN_REASON_RECOVERY, now_ms, PUMP_EVT_START_RECOVERY);
}

static void eval_daily_schedule(pump_ctrl_t *ctx, nv_store_t *nv, uint32_t now_ms,
                                bool epoch_valid, uint32_t epoch_s) {
#if SCHEDULE_ENABLED
    if (!epoch_valid || !ctx->lvl_valid) return;
    uint32_t sec_of_day = 0UL;
    uint32_t day_id = pump_ctrl_local_day_id(epoch_s, &sec_of_day);
    uint32_t sched_s = static_cast<uint32_t>(SCHEDULE_HOUR) * 3600UL +
                       static_cast<uint32_t>(SCHEDULE_MINUTE) * 60UL;
    if (sec_of_day < sched_s || day_id <= ctx->last_sched_day_id) return;

    if (ctx->level >= PUMP_AUTO_STOP_LVL) {
        ctx->last_sched_day_id = day_id;
        if (nv) {
            (void)nv_store_mark_sched_done(nv, day_id);
            (void)nv_store_commit(nv);
        }
        push_evt(ctx, PUMP_EVT_SCHED_SKIP_FULL);
        return;
    }

    if (ctx->level <= PUMP_SCHED_MAX_START_LVL) {
        if (nv) {
            (void)nv_store_mark_sched_start(nv, day_id);
            (void)nv_store_commit(nv);
        }
        start_pump_internal(ctx, RUN_REASON_SCHEDULE, now_ms, PUMP_EVT_START_SCHEDULE);
    }
#else
    (void)ctx; (void)nv; (void)now_ms; (void)epoch_valid; (void)epoch_s;
#endif
}

static void eval_auto_mode(pump_ctrl_t *ctx, nv_store_t *nv, uint32_t now_ms,
                           bool epoch_valid, uint32_t epoch_s) {
    if (ctx->pump_on) {
        if (!ctx->lvl_valid) {
            stop_pump_internal(ctx, now_ms, PUMP_EVT_STOP_LINK_LOSS);
            return;
        }
        if (ctx->level >= PUMP_AUTO_STOP_LVL) {
            finish_sched_or_recovery(ctx, nv, epoch_valid, epoch_s);
            stop_pump_internal(ctx, now_ms, PUMP_EVT_STOP_FULL);
        } else {
            return;
        }
    }

    eval_power_loss_recovery(ctx, nv, now_ms);
    if (ctx->pump_on) return;

    eval_daily_schedule(ctx, nv, now_ms, epoch_valid, epoch_s);
    if (ctx->pump_on) return;

    if (ctx->lvl_valid && ctx->level <= PUMP_AUTO_START_LVL) {
        if (nv) {
            (void)nv_store_mark_sched_start(nv, 0UL);
            (void)nv_store_commit(nv);
        }
        start_pump_internal(ctx, RUN_REASON_AUTO_LOW, now_ms, PUMP_EVT_START_AUTO);
    }
}

/* ============================================================================
 * 4. PUBLIC CONTROL ACTIONS & MAIN POLL
 * ========================================================================== */
void pump_ctrl_set_op_mode(pump_ctrl_t *ctx, nv_store_t *nv, op_mode_t mode, uint32_t now_ms) {
    if (!ctx || ctx->op_mode == mode) return;
    ctx->op_mode = mode;
    push_evt(ctx, PUMP_EVT_MODE_CHANGED);

    // Leaving Auto stops any automated fill so Manual remains strictly user-initiated
    if (mode == OP_MODE_MANUAL && ctx->pump_on &&
        ctx->run_reason != RUN_REASON_BTN && ctx->run_reason != RUN_REASON_MQTT) {
        stop_pump_internal(ctx, now_ms, PUMP_EVT_STOP_MODE_CHG);
        if (nv) {
            (void)nv_store_clear_run_in_progress(nv);
            (void)nv_store_commit(nv);
        }
    }
}

bool pump_ctrl_request_start(pump_ctrl_t *ctx, nv_store_t *nv, bool from_mqtt, uint32_t now_ms) {
    if (!ctx || ctx->fault != PUMP_FAULT_NONE || ctx->pump_on) return false;
    if (ctx->op_mode == OP_MODE_AUTO &&
        (!ctx->lvl_valid || ctx->level >= PUMP_AUTO_STOP_LVL)) {
        return false;
    }
    if (ctx->op_mode == OP_MODE_AUTO && nv) {
        (void)nv_store_mark_sched_start(nv, 0UL);
        (void)nv_store_commit(nv);
    }
    pump_run_reason_t reason = from_mqtt ? RUN_REASON_MQTT : RUN_REASON_BTN;
    start_pump_internal(ctx, reason, now_ms, PUMP_EVT_START_USER);
    return true;
}

bool pump_ctrl_request_stop(pump_ctrl_t *ctx, nv_store_t *nv, uint32_t now_ms, uint32_t epoch_s) {
    if (!ctx || !ctx->pump_on) return false;
    bool ep_ok = (epoch_s >= MIN_VALID_EPOCH);
    finish_sched_or_recovery(ctx, nv, ep_ok, epoch_s);
    stop_pump_internal(ctx, now_ms, PUMP_EVT_STOP_USER);
    return true;
}

bool pump_ctrl_ack_fault(pump_ctrl_t *ctx, nv_store_t *nv, uint32_t now_ms) {
    (void)now_ms;
    if (!ctx || ctx->fault == PUMP_FAULT_NONE) return false;
    clear_fault_state(ctx, nv, PUMP_EVT_FAULT_ACK);
    return true;
}

void pump_ctrl_poll(pump_ctrl_t *ctx, nv_store_t *nv, uint32_t now_ms,
                    bool mqtt_connected, bool epoch_valid, uint32_t epoch_s) {
    if (!ctx) return;
    update_link_timeouts(ctx, now_ms, mqtt_connected);
    eval_safety_protections(ctx, nv, now_ms, epoch_valid, epoch_s);
    if (ctx->fault != PUMP_FAULT_NONE) return;

    if (ctx->op_mode == OP_MODE_AUTO) {
        eval_auto_mode(ctx, nv, now_ms, epoch_valid, epoch_s);
    }
}

uint32_t pump_ctrl_current_run_s(const pump_ctrl_t *ctx, uint32_t now_ms) {
    if (!ctx || !ctx->pump_on) return 0UL;
    return (uint32_t)(now_ms - ctx->pump_on_since_ms) / 1000UL;
}

uint32_t pump_ctrl_fault_rem_s(const pump_ctrl_t *ctx, uint32_t now_ms,
                               bool epoch_valid, uint32_t epoch_s) {
    if (!ctx || ctx->fault == PUMP_FAULT_NONE) return 0UL;
    if (epoch_valid && ctx->fault_until_epoch >= MIN_VALID_EPOCH) {
        return (ctx->fault_until_epoch > epoch_s) ? (ctx->fault_until_epoch - epoch_s) : 0UL;
    }
    uint32_t elapsed = (uint32_t)(now_ms - ctx->fault_since_ms);
    return (elapsed < PUMP_FAULT_LOCKOUT_MS) ? ((PUMP_FAULT_LOCKOUT_MS - elapsed) / 1000UL) : 0UL;
}

#ifndef UNIT_TEST_HOST
void pump_ssr_hw_init(void) {
#if PUMP_SSR_ENABLED
    digitalWrite(PUMP_SSR_PIN, LOW);
    pinMode(PUMP_SSR_PIN, OUTPUT);
    pump_ssr_hw_write(false);
#endif
}

void pump_ssr_hw_write(bool on) {
#if PUMP_SSR_ENABLED
    static int8_t last_lvl = -1;
    uint8_t lvl = on ? HIGH : LOW;
    if (static_cast<int8_t>(lvl) == last_lvl) return;
    last_lvl = static_cast<int8_t>(lvl);
    digitalWrite(PUMP_SSR_PIN, lvl);
#else
    (void)on;
#endif
}
#endif
