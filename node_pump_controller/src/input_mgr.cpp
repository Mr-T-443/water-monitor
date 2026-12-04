#include "input_mgr.h"
#include <string.h>

#ifndef UNIT_TEST_HOST
#include <Arduino.h>
#endif

const char *op_mode_name(op_mode_t mode) {
    return (mode == OP_MODE_MANUAL) ? "manual" : "auto";
}

void input_mgr_init(input_mgr_t *ctx, uint32_t now_ms) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    ctx->last_adc_ms = now_ms;
    ctx->last_btn_ms = now_ms;
    ctx->mode = OP_MODE_AUTO;
    ctx->candidate_mode = OP_MODE_AUTO;
}

static uint16_t median_u16(const uint16_t *ring, uint8_t count) {
    if (count == 0U) return 0U;
    if (count > 5U) count = 5U;
    uint16_t s[5] = {0};
    for (uint8_t i = 0U; i < count; i++) s[i] = ring[i];
    for (uint8_t i = 1U; i < count; i++) {
        uint16_t key = s[i];
        uint8_t j = i;
        while (j > 0U && s[j - 1U] > key) {
            s[j] = s[j - 1U];
            j--;
        }
        s[j] = key;
    }
    return s[count >> 1];
}

static uint16_t push_adc_filter(input_mgr_t *ctx, uint16_t raw_adc) {
    if (raw_adc > 1023U) raw_adc = 1023U;

    ctx->adc_med_ring[ctx->adc_med_idx] = raw_adc;
    ctx->adc_med_idx = (uint8_t)((ctx->adc_med_idx + 1U) % 5U);
    if (ctx->adc_med_cnt < 5U) ctx->adc_med_cnt++;
    uint16_t med = median_u16(ctx->adc_med_ring, ctx->adc_med_cnt);

    ctx->adc_avg_ring[ctx->adc_avg_idx] = med;
    ctx->adc_avg_idx = static_cast<uint8_t>((ctx->adc_avg_idx + 1U) & 3U);
    if (ctx->adc_avg_cnt < 4U) ctx->adc_avg_cnt++;

    uint32_t sum = 0UL;
    for (uint8_t i = 0U; i < ctx->adc_avg_cnt; i++) {
        sum += ctx->adc_avg_ring[i];
    }
    return (uint16_t)((sum + (uint32_t)(ctx->adc_avg_cnt >> 1)) / (uint32_t)ctx->adc_avg_cnt);
}

static bool classify_mode_hysteresis(uint16_t adc, op_mode_t *out_mode) {
    if (adc <= INPUT_MODE_AUTO_MAX_ADC) {
        *out_mode = OP_MODE_AUTO;
        return true;
    }
    if (adc >= INPUT_MODE_MAN_MIN_ADC) {
        *out_mode = OP_MODE_MANUAL;
        return true;
    }
    return false; // Mid-band hysteresis deadzone: keep previous mode
}

void input_mgr_feed_adc(input_mgr_t *ctx, uint16_t raw_adc) {
    if (!ctx) return;
    ctx->adc_filtered = push_adc_filter(ctx, raw_adc);

    if (!ctx->mode_initialized) {
        ctx->mode = (ctx->adc_filtered >= INPUT_MODE_MID_ADC) ? OP_MODE_MANUAL : OP_MODE_AUTO;
        ctx->candidate_mode = ctx->mode;
        ctx->candidate_ticks = 0U;
        ctx->mode_initialized = true;
        return;
    }

    op_mode_t target = ctx->mode;
    if (!classify_mode_hysteresis(ctx->adc_filtered, &target) || target == ctx->mode) {
        ctx->candidate_mode = ctx->mode;
        ctx->candidate_ticks = 0U;
        return;
    }

    if (target != ctx->candidate_mode) {
        ctx->candidate_mode = target;
        ctx->candidate_ticks = 1U;
        return;
    }

    if (++ctx->candidate_ticks >= INPUT_MODE_STABLE_TICKS) {
        ctx->mode = target;
        ctx->candidate_ticks = 0U;
        ctx->mode_changed_flag = true;
    }
}

static void debounce_pin(bool raw_active, bool *debounced, uint8_t *cnt) {
    if (raw_active == *debounced) {
        *cnt = 0U;
        return;
    }
    if (++(*cnt) >= INPUT_BTN_DEBOUNCE_TICKS) {
        *debounced = raw_active;
        *cnt = 0U;
    }
}

static void begin_hold(input_mgr_t *ctx, btn_fsm_state_t st, uint32_t now_ms) {
    ctx->btn_fsm = st;
    ctx->hold_start_ms = now_ms;
    ctx->hold_pct = 0U;
    ctx->last_sec_tick = 0U;
    ctx->hold_tick_flag = true;
}

static void reset_hold_idle(input_mgr_t *ctx) {
    ctx->btn_fsm = BTN_FSM_IDLE;
    ctx->hold_pct = 0U;
    ctx->last_sec_tick = 0U;
}

static void eval_hold_progress(input_mgr_t *ctx, uint32_t now_ms, input_btn_evt_t evt) {
    uint32_t elapsed = elapsed_ms_safe(now_ms, ctx->hold_start_ms);
    if (elapsed >= INPUT_BTN_HOLD_MS) {
        ctx->pending_evt = evt;
        ctx->btn_fsm = BTN_FSM_WAIT_RELEASE;
        ctx->hold_pct = 100U;
        return;
    }
    ctx->hold_pct = (uint8_t)((elapsed * 100UL) / INPUT_BTN_HOLD_MS);
    uint8_t sec = (uint8_t)(elapsed / 1000UL);
    if (sec > ctx->last_sec_tick) {
        ctx->last_sec_tick = sec;
        ctx->hold_tick_flag = true;
    }
}

static void step_single_hold(input_mgr_t *ctx, uint32_t now_ms,
                             bool active, bool both, input_btn_evt_t evt) {
    if (both) {
        begin_hold(ctx, BTN_FSM_HOLD_BOTH, now_ms);
    } else if (!active) {
        reset_hold_idle(ctx);
    } else {
        eval_hold_progress(ctx, now_ms, evt);
    }
}

static void step_btn_fsm_active(input_mgr_t *ctx, uint32_t now_ms,
                                bool s_on, bool p_on) {
    bool both = s_on && p_on;
    if (ctx->btn_fsm == BTN_FSM_HOLD_START) {
        step_single_hold(ctx, now_ms, s_on, both, INPUT_EVT_START);
        return;
    }
    if (ctx->btn_fsm == BTN_FSM_HOLD_STOP) {
        step_single_hold(ctx, now_ms, p_on, both, INPUT_EVT_STOP);
        return;
    }
    if (ctx->btn_fsm == BTN_FSM_HOLD_BOTH) {
        if (!both) {
            ctx->btn_fsm = BTN_FSM_WAIT_RELEASE;
            ctx->hold_pct = 0U;
        } else {
            eval_hold_progress(ctx, now_ms, INPUT_EVT_FAULT_ACK);
        }
    }
}

void input_mgr_feed_buttons(input_mgr_t *ctx, uint32_t now_ms,
                            bool raw_start_active, bool raw_stop_active) {
    if (!ctx) return;
    debounce_pin(raw_start_active, &ctx->start_pressed, &ctx->start_db_cnt);
    debounce_pin(raw_stop_active, &ctx->stop_pressed, &ctx->stop_db_cnt);

    bool s_on = ctx->start_pressed;
    bool p_on = ctx->stop_pressed;

    if (ctx->btn_fsm == BTN_FSM_WAIT_RELEASE) {
        if (!s_on && !p_on) reset_hold_idle(ctx);
        return;
    }
    if (ctx->btn_fsm == BTN_FSM_IDLE) {
        if (s_on && p_on) begin_hold(ctx, BTN_FSM_HOLD_BOTH, now_ms);
        else if (s_on) begin_hold(ctx, BTN_FSM_HOLD_START, now_ms);
        else if (p_on) begin_hold(ctx, BTN_FSM_HOLD_STOP, now_ms);
        return;
    }
    step_btn_fsm_active(ctx, now_ms, s_on, p_on);
}

input_btn_evt_t input_mgr_consume_evt(input_mgr_t *ctx) {
    if (!ctx || ctx->pending_evt == INPUT_EVT_NONE) return INPUT_EVT_NONE;
    input_btn_evt_t evt = ctx->pending_evt;
    ctx->pending_evt = INPUT_EVT_NONE;
    return evt;
}

bool input_mgr_consume_mode_changed(input_mgr_t *ctx) {
    if (!ctx || !ctx->mode_changed_flag) return false;
    ctx->mode_changed_flag = false;
    return true;
}

bool input_mgr_consume_hold_tick(input_mgr_t *ctx) {
    if (!ctx || !ctx->hold_tick_flag) return false;
    ctx->hold_tick_flag = false;
    return true;
}

btn_hold_kind_t input_mgr_hold_kind(const input_mgr_t *ctx) {
    if (!ctx) return HOLD_NONE;
    if (ctx->btn_fsm == BTN_FSM_HOLD_START) return HOLD_START;
    if (ctx->btn_fsm == BTN_FSM_HOLD_STOP)  return HOLD_STOP;
    if (ctx->btn_fsm == BTN_FSM_HOLD_BOTH)  return HOLD_BOTH;
    return HOLD_NONE;
}

#ifndef UNIT_TEST_HOST
void input_mgr_hw_init(input_mgr_t *ctx, uint32_t now_ms) {
    input_mgr_init(ctx, now_ms);
    pinMode(BTN_START_PIN, INPUT_PULLUP);
    pinMode(BTN_STOP_PIN, INPUT_PULLUP);

    // Collect 5 spaced raw ADC readings, seed filter with median before mode init
    for (uint8_t i = 0U; i < 5U; i++) {
        uint16_t raw = static_cast<uint16_t>(analogRead(A0));
        ctx->adc_med_ring[i] = (raw > 1023U) ? 1023U : raw;
        if (i < 4U) delay(2U);
    }
    ctx->adc_med_cnt = 5U;
    ctx->adc_med_idx = 0U;
    uint16_t med = median_u16(ctx->adc_med_ring, 5U);
    for (uint8_t i = 0U; i < 4U; i++) ctx->adc_avg_ring[i] = med;
    ctx->adc_avg_cnt = 4U;
    ctx->adc_avg_idx = 0U;
    ctx->adc_filtered = med;
    ctx->mode = (med >= INPUT_MODE_MID_ADC) ? OP_MODE_MANUAL : OP_MODE_AUTO;
    ctx->candidate_mode = ctx->mode;
    ctx->mode_initialized = true;
    ctx->mode_changed_flag = false;

    // Anti-tiedown safety: if a physical button is held/shorted at boot, require release first
    if (digitalRead(BTN_START_PIN) == LOW || digitalRead(BTN_STOP_PIN) == LOW) {
        ctx->start_pressed = (digitalRead(BTN_START_PIN) == LOW);
        ctx->stop_pressed  = (digitalRead(BTN_STOP_PIN) == LOW);
        ctx->btn_fsm = BTN_FSM_WAIT_RELEASE;
    }
}

void input_mgr_poll(input_mgr_t *ctx, uint32_t now_ms) {
    if (!ctx) return;
    if (elapsed_ms_safe(now_ms, ctx->last_adc_ms) >= INPUT_ADC_PERIOD_MS) {
        ctx->last_adc_ms = now_ms;
        input_mgr_feed_adc(ctx, (uint16_t)analogRead(A0));
    }
    if (elapsed_ms_safe(now_ms, ctx->last_btn_ms) >= INPUT_BTN_PERIOD_MS) {
        ctx->last_btn_ms = now_ms;
        bool start_low = (digitalRead(BTN_START_PIN) == LOW);
        bool stop_low  = (digitalRead(BTN_STOP_PIN) == LOW);
        input_mgr_feed_buttons(ctx, now_ms, start_low, stop_low);
    }
}
#endif
