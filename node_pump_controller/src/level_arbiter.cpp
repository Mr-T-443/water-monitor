#include "level_arbiter.h"
#include <string.h>

#ifndef UNIT_TEST_HOST
#include <Arduino.h>
#endif

const char *lvl_source_name(lvl_source_t src) {
    switch (src) {
        case LVL_SRC_MQTT:   return "mqtt";
        case LVL_SRC_ESPNOW: return "espnow";
        case LVL_SRC_NONE:
        default:             return "none";
    }
}

const char *pump_mode_name(pump_mode_t mode) {
    switch (mode) {
        case PUMP_MODE_MANUAL_ON:  return "on";
        case PUMP_MODE_MANUAL_OFF: return "off";
        case PUMP_MODE_AUTO:
        default:                   return "auto";
    }
}

void level_arbiter_init(level_arbiter_t *ctx, uint32_t now_ms) {
    memset(ctx, 0, sizeof(*ctx));
    ctx->active_src = LVL_SRC_NONE;
    ctx->pump_mode  = PUMP_MODE_AUTO;
    ctx->last_rx_ms = now_ms;
}

bool level_arbiter_consume_rx_pulse(level_arbiter_t *ctx) {
    if (!ctx || !ctx->rx_pulse_pending) return false;
    ctx->rx_pulse_pending = false;
    return true;
}

static bool is_msg_stale(uint32_t local_epoch_s, uint32_t msg_epoch_s) {
    if (local_epoch_s < MIN_VALID_EPOCH || msg_epoch_s < MIN_VALID_EPOCH) {
        return false;
    }
    return local_epoch_s > (msg_epoch_s + WATLVL_STALE_AGE_S);
}

static bool is_seq_duplicate_or_old(const level_arbiter_t *ctx, uint32_t now_ms,
                                    uint32_t seq) {
    if (ctx->last_seq == 0UL || seq == 0UL) return false;
    if ((uint32_t)(now_ms - ctx->last_rx_ms) >= WATLVL_SEQ_RESET_MS) return false;
    if (seq == ctx->last_seq) return true;
    return (seq < ctx->last_seq) && ((ctx->last_seq - seq) < 100UL);
}

static bool is_mqtt_currently_healthy(const level_arbiter_t *ctx, uint32_t now_ms) {
    return (ctx->active_src == LVL_SRC_MQTT) &&
           ((uint32_t)(now_ms - ctx->last_mqtt_ms) <= WATLVL_MQTT_TIMEOUT_MS);
}

static void commit_level_update(level_arbiter_t *ctx, lvl_source_t src,
                                uint32_t now_ms, uint8_t level, uint32_t seq) {
    ctx->active_src = src;
    ctx->level      = level;
    ctx->valid      = true;
    ctx->last_rx_ms = now_ms;
    if (seq > 0UL) ctx->last_seq = seq;
    ctx->rx_pulse_pending = true;
}

static bool reject_stale_or_dup(level_arbiter_t *ctx, uint32_t now_ms,
                                uint32_t local_epoch_s, uint32_t seq,
                                uint32_t msg_epoch_s) {
    if (is_msg_stale(local_epoch_s, msg_epoch_s)) {
        ctx->stale_drops++;
        return true;
    }
    if (is_seq_duplicate_or_old(ctx, now_ms, seq)) {
        ctx->dup_drops++;
        return true;
    }
    return false;
}

bool level_arbiter_on_mqtt(level_arbiter_t *ctx, uint32_t now_ms,
                           uint32_t local_epoch_s, uint8_t level,
                           uint32_t seq, uint32_t msg_epoch_s) {
    if (!ctx || level > 5U) return false;
    if (reject_stale_or_dup(ctx, now_ms, local_epoch_s, seq, msg_epoch_s)) return false;

    ctx->last_mqtt_ms = now_ms;
    ctx->mqtt_rx_ok++;
    commit_level_update(ctx, LVL_SRC_MQTT, now_ms, level, seq);
    return true;
}

bool level_arbiter_on_espnow(level_arbiter_t *ctx, uint32_t now_ms,
                             uint32_t local_epoch_s,
                             const watlvl_espnow_pkt_t *pkt) {
    if (!ctx || !pkt || pkt->level > 5U) return false;
    if (is_mqtt_currently_healthy(ctx, now_ms)) {
        ctx->espnow_ignored_mqtt++;
        return false;
    }
    if (reject_stale_or_dup(ctx, now_ms, local_epoch_s, pkt->seq, pkt->epoch_s)) return false;

    ctx->last_espnow_ms = now_ms;
    ctx->espnow_rx_ok++;
    commit_level_update(ctx, LVL_SRC_ESPNOW, now_ms, pkt->level, pkt->seq);
    return true;
}

void level_arbiter_set_mode(level_arbiter_t *ctx, pump_mode_t mode, uint32_t now_ms) {
    if (!ctx) return;
    ctx->pump_mode = mode;
    ctx->run_timeout_lockout = false;
    if (mode == PUMP_MODE_MANUAL_ON && !ctx->pump_on) {
        ctx->pump_on_since_ms = now_ms;
    }
}

static void update_link_timeouts(level_arbiter_t *ctx, uint32_t now_ms,
                                 bool mqtt_connected) {
    if (ctx->active_src == LVL_SRC_MQTT &&
        (!mqtt_connected || (uint32_t)(now_ms - ctx->last_mqtt_ms) > WATLVL_MQTT_TIMEOUT_MS)) {
        ctx->active_src = LVL_SRC_NONE;
    }
    if (ctx->valid && (uint32_t)(now_ms - ctx->last_rx_ms) > WATLVL_HOLD_TIMEOUT_MS) {
        ctx->valid = false;
        ctx->active_src = LVL_SRC_NONE;
    }
}

static bool compute_desired_pump(const level_arbiter_t *ctx) {
    if (ctx->run_timeout_lockout) return false;
    if (ctx->pump_mode == PUMP_MODE_MANUAL_OFF) return false;
    if (ctx->pump_mode == PUMP_MODE_MANUAL_ON) {
        return !ctx->valid || (ctx->level < PUMP_OFF_MIN_LVL);
    }
    if (!ctx->valid) return false;
    if (ctx->level >= PUMP_OFF_MIN_LVL) return false;
    if (ctx->level <= PUMP_ON_MAX_LVL) return true;
    return ctx->pump_on;
}

void level_arbiter_poll(level_arbiter_t *ctx, uint32_t now_ms, bool mqtt_connected) {
    if (!ctx) return;
    update_link_timeouts(ctx, now_ms, mqtt_connected);

    bool want_on = compute_desired_pump(ctx);
    if (want_on && !ctx->pump_on) {
        ctx->pump_on = true;
        ctx->pump_on_since_ms = now_ms;
    } else if (!want_on) {
        ctx->pump_on = false;
    }

    if (ctx->pump_on && (uint32_t)(now_ms - ctx->pump_on_since_ms) >= PUMP_MAX_RUN_MS) {
        ctx->pump_on = false;
        ctx->run_timeout_lockout = true;
    }
}

#ifndef UNIT_TEST_HOST
void pump_relay_hw_init(void) {
#if PUMP_RELAY_ENABLED
    pinMode(PUMP_RELAY_PIN, OUTPUT);
    pump_relay_hw_write(false);
#endif
}

void pump_relay_hw_write(bool on) {
#if PUMP_RELAY_ENABLED
    static int8_t last_lvl = -1;
    uint8_t lvl = on ? (PUMP_RELAY_ACTIVE_LOW ? LOW : HIGH)
                     : (PUMP_RELAY_ACTIVE_LOW ? HIGH : LOW);
    if ((int8_t)lvl == last_lvl) return;
    last_lvl = (int8_t)lvl;
    digitalWrite(PUMP_RELAY_PIN, lvl);
#else
    (void)on;
#endif
}
#endif
