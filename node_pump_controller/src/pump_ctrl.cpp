#include "pump_ctrl.h"
#include <string.h>

#ifndef UNIT_TEST_HOST
#include <Arduino.h>
#include <pgmspace.h>
#else
#define PROGMEM
#define PSTR(s) (s)
#define FPSTR(s) (s)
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

bool pump_ctrl_consume_fill_hist_dirty(pump_ctrl_t *ctx) {
    if (!ctx || !ctx->fill_hist.dirty) return false;
    ctx->fill_hist.dirty = false;
    return true;
}

uint8_t pump_ctrl_get_fill_logs(const pump_ctrl_t *ctx,
                                pump_fill_log_entry_t *out_chronological,
                                uint8_t max_out) {
    if (!ctx || !out_chronological || max_out == 0U || ctx->fill_hist.count == 0U) {
        return 0U;
    }
    uint8_t total = (ctx->fill_hist.count <= PUMP_FILL_LOG_CAP)
        ? ctx->fill_hist.count : PUMP_FILL_LOG_CAP;
    uint8_t oldest = (ctx->fill_hist.count < PUMP_FILL_LOG_CAP)
        ? 0U : ctx->fill_hist.head_idx;
    uint8_t skip = (total > max_out) ? static_cast<uint8_t>(total - max_out) : 0U;
    uint8_t emit = static_cast<uint8_t>(total - skip);
    for (uint8_t i = 0U; i < emit; i++) {
        uint8_t idx = static_cast<uint8_t>((oldest + skip + i) % PUMP_FILL_LOG_CAP);
        out_chronological[i] = ctx->fill_hist.entries[idx];
    }
    return emit;
}

uint32_t pump_ctrl_local_day_id(uint32_t epoch_s, uint32_t *sec_of_day_out) {
    int64_t local_s = static_cast<int64_t>(epoch_s) + static_cast<int64_t>(SCHEDULE_TZ_OFFSET_S);
    if (local_s < 0LL) local_s = 0LL;
    uint32_t day_id = static_cast<uint32_t>(local_s / 86400LL);
    if (sec_of_day_out) *sec_of_day_out = static_cast<uint32_t>(local_s % 86400LL);
    return day_id;
}

static void clear_pending_recovery_nv(pump_ctrl_t *ctx, nv_store_t *nv) {
    if (!nv || nv->live.run_in_progress == 0U) return;
    if (nv->live.run_day_id > 0UL) {
        if (nv->live.run_day_id > ctx->last_sched_day_id) {
            ctx->last_sched_day_id = nv->live.run_day_id;
        }
        (void)nv_store_mark_sched_done(nv, nv->live.run_day_id);
    } else {
        (void)nv_store_clear_run_in_progress(nv);
    }
    (void)nv_store_commit(nv);
}

void pump_ctrl_init(pump_ctrl_t *ctx, nv_store_t *nv, op_mode_t initial_mode, uint32_t now_ms) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    ctx->active_src = LVL_SRC_NONE;
    ctx->op_mode = initial_mode;
    ctx->last_rx_ms = now_ms;
    ctx->pump_on = false;

    if (!nv) return;
    ctx->last_sched_day_id = nv->live.last_done_day_id;
    if (initial_mode == OP_MODE_MANUAL) {
        clear_pending_recovery_nv(ctx, nv);
        ctx->recovery_pending = false;
    } else {
        ctx->recovery_pending = (nv->live.run_in_progress != 0U);
    }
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
    if (elapsed_ms_safe(now_ms, ctx->last_rx_ms) >= WATLVL_SEQ_RESET_MS) return false;
    if (seq == ctx->last_seq) return true;
    return (seq < ctx->last_seq) && ((ctx->last_seq - seq) < 8UL);
}

static bool reject_stale_or_dup(pump_ctrl_t *ctx, uint32_t now_ms,
                                uint32_t local_ep, uint32_t seq, uint32_t msg_ep,
                                bool allow_same_seq_promote) {
    if (is_msg_stale(local_ep, msg_ep)) {
        ctx->stale_drops++;
        return true;
    }
    if (allow_same_seq_promote && seq > 0UL && seq == ctx->last_seq &&
        ctx->active_src != LVL_SRC_MQTT) {
        return false;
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
    if (level > PUMP_AUTO_START_LVL) ctx->auto_low_inhibit = false;
    if (seq > 0UL) ctx->last_seq = seq;
    ctx->rx_pulse_pending = true;
}

bool pump_ctrl_on_mqtt(pump_ctrl_t *ctx, uint32_t now_ms, uint32_t local_epoch_s,
                       uint8_t level, uint32_t seq, uint32_t msg_epoch_s) {
    if (!ctx || level > 5U) return false;
    if (reject_stale_or_dup(ctx, now_ms, local_epoch_s, seq, msg_epoch_s, true)) return false;
    ctx->last_mqtt_ms = now_ms;
    ctx->mqtt_rx_ok++;
    commit_level(ctx, LVL_SRC_MQTT, now_ms, level, seq);
    return true;
}

bool pump_ctrl_on_espnow(pump_ctrl_t *ctx, uint32_t now_ms, uint32_t local_epoch_s,
                         const watlvl_espnow_pkt_t *pkt) {
    if (!ctx || !pkt || pkt->level > 5U) return false;
    bool mqtt_healthy = (ctx->active_src == LVL_SRC_MQTT) &&
                        (elapsed_ms_safe(now_ms, ctx->last_mqtt_ms) <= WATLVL_MQTT_TIMEOUT_MS);
    if (mqtt_healthy) {
        ctx->espnow_ignored_mqtt++;
        return false;
    }
    if (reject_stale_or_dup(ctx, now_ms, local_epoch_s, pkt->seq, pkt->epoch_s, false)) return false;
    ctx->last_espnow_ms = now_ms;
    ctx->espnow_rx_ok++;
    commit_level(ctx, LVL_SRC_ESPNOW, now_ms, pkt->level, pkt->seq);
    return true;
}

static void update_link_timeouts(pump_ctrl_t *ctx, uint32_t now_ms, bool mqtt_connected) {
    if (ctx->active_src == LVL_SRC_MQTT &&
        (!mqtt_connected || elapsed_ms_safe(now_ms, ctx->last_mqtt_ms) > WATLVL_MQTT_TIMEOUT_MS)) {
        ctx->active_src = LVL_SRC_NONE;
    }
    if (ctx->lvl_valid && elapsed_ms_safe(now_ms, ctx->last_rx_ms) > WATLVL_HOLD_TIMEOUT_MS) {
        ctx->lvl_valid = false;
        ctx->active_src = LVL_SRC_NONE;
    }
}

/* ============================================================================
 * 2. DAILY 0->5 FILL-TIME TRACKING IN COMPACT RAM BINARY RING (12 AM RESET)
 * ========================================================================== */
static void fill_hist_check_midnight_reset(pump_ctrl_t *ctx, bool epoch_valid, uint32_t epoch_s) {
    if (!epoch_valid || epoch_s < MIN_VALID_EPOCH) return;
    uint32_t day_id = pump_ctrl_local_day_id(epoch_s, nullptr);
    if (ctx->fill_hist.day_id == 0UL) {
        ctx->fill_hist.day_id = day_id;
        return;
    }
    if (day_id != ctx->fill_hist.day_id) {
        memset(ctx->fill_hist.entries, 0, sizeof(ctx->fill_hist.entries));
        ctx->fill_hist.count = 0U;
        ctx->fill_hist.head_idx = 0U;
        ctx->fill_hist.total_count = 0U;
        ctx->fill_hist.lockout_count = 0U;
        ctx->fill_hist.day_id = day_id;
        ctx->fill_hist.dirty = true;
    }
}

static void fill_hist_arm(pump_ctrl_t *ctx, pump_run_reason_t reason,
                          uint32_t now_ms, bool epoch_valid, uint32_t epoch_s) {
    if (!ctx->lvl_valid || ctx->level != 0U) {
        if (ctx->fill_hist.track_active) ctx->fill_hist.dirty = true;
        ctx->fill_hist.track_active = false;
        return;
    }
    if (!ctx->fill_hist.track_active) ctx->fill_hist.dirty = true;
    ctx->fill_hist.track_active = true;
    ctx->fill_hist.track_start_ms = now_ms;
    ctx->fill_hist.track_start_epoch_s = epoch_valid ? epoch_s : 0UL;
    ctx->fill_hist.track_reason = reason;
}

static void fill_hist_append(pump_fill_hist_t *h, const pump_fill_log_entry_t *entry) {
    h->entries[h->head_idx] = *entry;
    h->head_idx = static_cast<uint8_t>((h->head_idx + 1U) % PUMP_FILL_LOG_CAP);
    if (h->count < PUMP_FILL_LOG_CAP) h->count++;
    if ((entry->flags & PUMP_FILL_FLAG_LOCKOUT) != 0U) {
        h->lockout_count++;
    } else {
        h->total_count++;
    }
    h->dirty = true;
}

static void record_completed_fill(pump_fill_hist_t *h, uint32_t elapsed_s,
                                  bool epoch_valid, uint32_t epoch_s) {
    pump_fill_log_entry_t entry{};
    entry.start_epoch_s = h->track_start_epoch_s;
    entry.end_epoch_s = (epoch_valid && epoch_s >= MIN_VALID_EPOCH) ? epoch_s : 0UL;
    entry.duration_s = (elapsed_s > 65535UL) ? 65535U : static_cast<uint16_t>(elapsed_s);
    entry.run_reason = static_cast<uint8_t>(h->track_reason);
    bool synced = (entry.start_epoch_s >= MIN_VALID_EPOCH && entry.end_epoch_s >= MIN_VALID_EPOCH);
    entry.flags = PUMP_FILL_FLAG_VALID | (synced ? PUMP_FILL_FLAG_EPOCH_SYNC : 0U);
    fill_hist_append(h, &entry);
    h->track_active = false;
}

static void record_lockout_history(pump_ctrl_t *ctx, pump_run_reason_t reason,
                                   pump_fault_t fault, uint32_t run_s,
                                   bool epoch_valid, uint32_t epoch_s) {
    pump_fill_log_entry_t entry{};
    bool ep_ok = epoch_valid && (epoch_s >= MIN_VALID_EPOCH);
    entry.end_epoch_s   = ep_ok ? epoch_s : 0UL;
    entry.start_epoch_s = (ep_ok && epoch_s > run_s) ? (epoch_s - run_s) : 0UL;
    entry.duration_s    = (run_s > 65535UL) ? 65535U : static_cast<uint16_t>(run_s);
    entry.run_reason    = static_cast<uint8_t>(reason);
    uint8_t flt_bits = static_cast<uint8_t>((static_cast<uint8_t>(fault) & 0x03U)
                                            << PUMP_FILL_FAULT_SHIFT);
    entry.flags = PUMP_FILL_FLAG_VALID | PUMP_FILL_FLAG_LOCKOUT | flt_bits |
                  (ep_ok ? PUMP_FILL_FLAG_EPOCH_SYNC : 0U);
    fill_hist_append(&ctx->fill_hist, &entry);
}

static void fill_hist_update(pump_ctrl_t *ctx, uint32_t now_ms, bool epoch_valid, uint32_t epoch_s) {
    pump_fill_hist_t *h = &ctx->fill_hist;
    if (!ctx->pump_on || !h->track_active) return;

    uint32_t elapsed_s = elapsed_ms_safe(now_ms, h->track_start_ms) / 1000UL;
    if (h->track_start_epoch_s == 0UL && epoch_valid && epoch_s >= MIN_VALID_EPOCH) {
        h->track_start_epoch_s = (epoch_s > elapsed_s) ? (epoch_s - elapsed_s) : 0UL;
        if (h->track_start_epoch_s >= MIN_VALID_EPOCH) h->dirty = true;
    }
    if (ctx->lvl_valid && ctx->level >= PUMP_AUTO_STOP_LVL) {
        record_completed_fill(h, elapsed_s, epoch_valid, epoch_s);
    }
}

/* ============================================================================
 * 3. PUMP ACTUATION, UNIVERSAL +1 LVL CHECK & FAULT PERSISTENCE
 * ========================================================================== */
static uint8_t target_level_for_start(uint8_t start_lvl) {
    if (start_lvl >= PUMP_AUTO_STOP_LVL) return PUMP_AUTO_STOP_LVL;
    uint16_t next = static_cast<uint16_t>(start_lvl) + PUMP_MIN_FILL_LVL_STEP;
    return (next >= PUMP_AUTO_STOP_LVL) ? PUMP_AUTO_STOP_LVL : static_cast<uint8_t>(next);
}

static void init_fill_target(pump_ctrl_t *ctx) {
    ctx->fill_start_lvl_known = ctx->lvl_valid;
    if (ctx->lvl_valid) {
        ctx->fill_start_lvl = ctx->level;
        ctx->fill_target_lvl = target_level_for_start(ctx->level);
        ctx->fill_verified = (ctx->level >= PUMP_AUTO_STOP_LVL);
    } else {
        ctx->fill_start_lvl = 0U;
        ctx->fill_target_lvl = PUMP_MIN_FILL_LVL_STEP;
        ctx->fill_verified = false;
    }
}

static void start_pump_internal(pump_ctrl_t *ctx, pump_run_reason_t reason,
                                uint32_t now_ms, pump_event_t evt,
                                bool epoch_valid, uint32_t epoch_s) {
    ctx->pump_on = true;
    ctx->run_reason = reason;
    ctx->pump_on_since_ms = now_ms;
    ctx->auto_low_inhibit = false;
    init_fill_target(ctx);
    fill_hist_arm(ctx, reason, now_ms, epoch_valid, epoch_s);
    push_evt(ctx, evt);
}

static void stop_pump_internal(pump_ctrl_t *ctx, uint32_t now_ms, pump_event_t evt) {
    if (ctx->pump_on) {
        ctx->last_run_s = elapsed_ms_safe(now_ms, ctx->pump_on_since_ms) / 1000UL;
    }
    ctx->pump_on = false;
    ctx->run_reason = RUN_REASON_NONE;
    ctx->fill_verified = false;
    ctx->fill_start_lvl_known = false;
    if (ctx->fill_hist.track_active) {
        ctx->fill_hist.track_active = false;
        ctx->fill_hist.dirty = true;
    }
    if (evt != PUMP_EVT_NONE) push_evt(ctx, evt);
}

static uint32_t resolve_sched_day_id(const nv_store_t *nv, bool epoch_valid, uint32_t epoch_s) {
    if (nv && nv->live.run_day_id > 0UL) return nv->live.run_day_id;
    return epoch_valid ? pump_ctrl_local_day_id(epoch_s, nullptr) : 0UL;
}

static void latch_fault(pump_ctrl_t *ctx, nv_store_t *nv, pump_fault_t fault,
                        uint32_t now_ms, bool epoch_valid, uint32_t epoch_s) {
    pump_event_t evt = (fault == PUMP_FAULT_TIMEOUT_30M)
        ? PUMP_EVT_FAULT_30M : PUMP_EVT_FAULT_5M;
    pump_run_reason_t prior_reason = ctx->run_reason;
    uint32_t run_s = pump_ctrl_current_run_s(ctx, now_ms);
    stop_pump_internal(ctx, now_ms, evt);
    ctx->fault = fault;
    ctx->fault_since_ms = now_ms;
    ctx->fault_until_epoch = epoch_valid ? (epoch_s + (PUMP_FAULT_LOCKOUT_MS / 1000UL)) : 0UL;
    ctx->fault_count++;
    ctx->recovery_pending = false;
    record_lockout_history(ctx, prior_reason, fault, run_s, epoch_valid, epoch_s);

    if (!nv) return;
    if (prior_reason == RUN_REASON_SCHEDULE || prior_reason == RUN_REASON_RECOVERY) {
        uint32_t day_id = resolve_sched_day_id(nv, epoch_valid, epoch_s);
        if (day_id > 0UL) {
            ctx->last_sched_day_id = day_id;
            (void)nv_store_mark_sched_done(nv, day_id);
        } else {
            (void)nv_store_clear_run_in_progress(nv);
        }
    } else {
        (void)nv_store_clear_run_in_progress(nv);
    }
    (void)nv_store_set_fault(nv, static_cast<uint8_t>(fault), ctx->fault_until_epoch);
    (void)nv_store_commit(nv);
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
    bool mono_expired  = elapsed_ms_safe(now_ms, ctx->fault_since_ms) >= PUMP_FAULT_LOCKOUT_MS;
    bool epoch_expired = epoch_valid && ctx->fault_until_epoch >= MIN_VALID_EPOCH &&
                         epoch_s >= ctx->fault_until_epoch;
    if (mono_expired || epoch_expired) {
        clear_fault_state(ctx, nv, PUMP_EVT_FAULT_AUTO_CLEAR);
    }
}

static void update_fill_verification(pump_ctrl_t *ctx) {
    if (!ctx->lvl_valid) return;
    if (!ctx->fill_start_lvl_known) {
        init_fill_target(ctx);
    }
    if (!ctx->fill_verified && ctx->fill_start_lvl_known &&
        ctx->level >= ctx->fill_target_lvl) {
        ctx->fill_verified = true;
    }
}

static void eval_safety_protections(pump_ctrl_t *ctx, nv_store_t *nv, uint32_t now_ms,
                                    bool epoch_valid, uint32_t epoch_s) {
    if (ctx->fault != PUMP_FAULT_NONE) {
        eval_active_fault_lockout(ctx, nv, now_ms, epoch_valid, epoch_s);
        return;
    }
    if (!ctx->pump_on) return;
    update_fill_verification(ctx);

    uint32_t elapsed_ms = elapsed_ms_safe(now_ms, ctx->pump_on_since_ms);
    if (elapsed_ms >= PUMP_MAX_RUN_MS) {
        latch_fault(ctx, nv, PUMP_FAULT_TIMEOUT_30M, now_ms, epoch_valid, epoch_s);
        return;
    }
    if (elapsed_ms >= PUMP_FILL_CHECK_MS && !ctx->fill_verified) {
        latch_fault(ctx, nv, PUMP_FAULT_NO_FILL_5M, now_ms, epoch_valid, epoch_s);
    }
}

/* ============================================================================
 * 4. AUTOMATIC MODE: POWER-LOSS RECOVERY, 7 AM SCHEDULE & LEVEL CONTROL
 * ========================================================================== */
static void finish_sched_or_recovery(pump_ctrl_t *ctx, nv_store_t *nv,
                                     bool epoch_valid, uint32_t epoch_s) {
    ctx->recovery_pending = false;
    if (!nv) return;

    uint32_t day_id = resolve_sched_day_id(nv, epoch_valid, epoch_s);
    if (day_id > 0UL &&
        (ctx->run_reason == RUN_REASON_SCHEDULE || ctx->run_reason == RUN_REASON_RECOVERY)) {
        (void)nv_store_mark_sched_done(nv, day_id);
        ctx->last_sched_day_id = day_id;
    } else if (nv->live.run_in_progress != 0U) {
        (void)nv_store_clear_run_in_progress(nv);
    }
    (void)nv_store_commit(nv);
}

static void eval_power_loss_recovery(pump_ctrl_t *ctx, nv_store_t *nv, uint32_t now_ms,
                                     bool epoch_valid, uint32_t epoch_s) {
    if (!ctx->recovery_pending || !ctx->lvl_valid) return;
    ctx->recovery_pending = false;

    if (ctx->level >= PUMP_AUTO_STOP_LVL) {
        clear_pending_recovery_nv(ctx, nv);
        push_evt(ctx, PUMP_EVT_RECOVER_FULL);
        return;
    }

    start_pump_internal(ctx, RUN_REASON_RECOVERY, now_ms, PUMP_EVT_START_RECOVERY,
                        epoch_valid, epoch_s);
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
        start_pump_internal(ctx, RUN_REASON_SCHEDULE, now_ms, PUMP_EVT_START_SCHEDULE,
                            epoch_valid, epoch_s);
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

    eval_power_loss_recovery(ctx, nv, now_ms, epoch_valid, epoch_s);
    if (ctx->pump_on) return;

    eval_daily_schedule(ctx, nv, now_ms, epoch_valid, epoch_s);
    if (ctx->pump_on) return;

    if (!ctx->auto_low_inhibit && ctx->lvl_valid && ctx->level <= PUMP_AUTO_START_LVL) {
        // Auto-Low runs require no flash write (level == 0 re-triggers naturally on reboot)
        start_pump_internal(ctx, RUN_REASON_AUTO_LOW, now_ms, PUMP_EVT_START_AUTO,
                            epoch_valid, epoch_s);
    }
}

/* ============================================================================
 * 5. PUBLIC CONTROL ACTIONS & MAIN POLL
 * ========================================================================== */
void pump_ctrl_set_op_mode(pump_ctrl_t *ctx, nv_store_t *nv, op_mode_t mode,
                           uint32_t now_ms, uint32_t epoch_s) {
    if (!ctx || ctx->op_mode == mode) return;
    ctx->op_mode = mode;
    ctx->auto_low_inhibit = false;
    push_evt(ctx, PUMP_EVT_MODE_CHANGED);

    if (mode != OP_MODE_MANUAL) return;
    ctx->recovery_pending = false;
    bool ep_ok = (epoch_s >= MIN_VALID_EPOCH);
    if (ctx->pump_on && ctx->run_reason != RUN_REASON_BTN && ctx->run_reason != RUN_REASON_MQTT) {
        finish_sched_or_recovery(ctx, nv, ep_ok, epoch_s);
        stop_pump_internal(ctx, now_ms, PUMP_EVT_STOP_MODE_CHG);
    } else {
        clear_pending_recovery_nv(ctx, nv);
    }
}

bool pump_ctrl_request_start(pump_ctrl_t *ctx, nv_store_t *nv, bool from_mqtt,
                             uint32_t now_ms, uint32_t epoch_s) {
    (void)nv;
    if (!ctx || ctx->fault != PUMP_FAULT_NONE || ctx->pump_on) return false;
    if (ctx->op_mode == OP_MODE_AUTO &&
        (!ctx->lvl_valid || ctx->level >= PUMP_AUTO_STOP_LVL)) {
        return false;
    }
    pump_run_reason_t reason = from_mqtt ? RUN_REASON_MQTT : RUN_REASON_BTN;
    bool ep_ok = (epoch_s >= MIN_VALID_EPOCH);
    start_pump_internal(ctx, reason, now_ms, PUMP_EVT_START_USER, ep_ok, epoch_s);
    return true;
}

bool pump_ctrl_request_stop(pump_ctrl_t *ctx, nv_store_t *nv, uint32_t now_ms, uint32_t epoch_s) {
    if (!ctx || !ctx->pump_on) return false;
    bool ep_ok = (epoch_s >= MIN_VALID_EPOCH);
    if (ctx->op_mode == OP_MODE_AUTO && ctx->lvl_valid && ctx->level <= PUMP_AUTO_START_LVL) {
        ctx->auto_low_inhibit = true;
    }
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
    fill_hist_check_midnight_reset(ctx, epoch_valid, epoch_s);
    fill_hist_update(ctx, now_ms, epoch_valid, epoch_s);
    eval_safety_protections(ctx, nv, now_ms, epoch_valid, epoch_s);
    if (ctx->fault != PUMP_FAULT_NONE) return;

    if (ctx->op_mode == OP_MODE_AUTO) {
        eval_auto_mode(ctx, nv, now_ms, epoch_valid, epoch_s);
    }
}

uint32_t pump_ctrl_current_run_s(const pump_ctrl_t *ctx, uint32_t now_ms) {
    if (!ctx || !ctx->pump_on) return 0UL;
    return elapsed_ms_safe(now_ms, ctx->pump_on_since_ms) / 1000UL;
}

uint32_t pump_ctrl_fault_rem_s(const pump_ctrl_t *ctx, uint32_t now_ms,
                               bool epoch_valid, uint32_t epoch_s) {
    if (!ctx || ctx->fault == PUMP_FAULT_NONE) return 0UL;
    if (epoch_valid && ctx->fault_until_epoch >= MIN_VALID_EPOCH) {
        return (epoch_s < ctx->fault_until_epoch) ? (ctx->fault_until_epoch - epoch_s) : 0UL;
    }
    uint32_t el_ms = elapsed_ms_safe(now_ms, ctx->fault_since_ms);
    return (el_ms < PUMP_FAULT_LOCKOUT_MS) ? ((PUMP_FAULT_LOCKOUT_MS - el_ms) / 1000UL) : 0UL;
}

#ifndef UNIT_TEST_HOST
void pump_ssr_hw_init(void) {
#if PUMP_SSR_ENABLED
    digitalWrite(PUMP_SSR_PIN, LOW);
    pinMode(PUMP_SSR_PIN, OUTPUT);
    digitalWrite(PUMP_SSR_PIN, LOW);
#endif
}

void pump_ssr_hw_write(bool on) {
#if PUMP_SSR_ENABLED
    static int8_t last_lvl = -1;
    int8_t next = on ? 1 : 0;
    if (next == last_lvl) return;
    last_lvl = next;
    digitalWrite(PUMP_SSR_PIN, on ? HIGH : LOW);
#else
    (void)on;
#endif
}
#endif
