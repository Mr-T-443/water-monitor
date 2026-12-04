#include "buzzer.h"
#include <string.h>

#ifndef UNIT_TEST_HOST
#include <Arduino.h>
#include <pgmspace.h>
#else
#define PROGMEM
#define pgm_read_word(addr) (*(const uint16_t *)(addr))
#define pgm_read_byte(addr) (*(const uint8_t *)(addr))
#endif

typedef struct {
    uint16_t dur_ms;
    uint8_t  on;
} buz_step_t;

static const buz_step_t kPatHoldTick[] PROGMEM = { { 35U, 1U } };
static const buz_step_t kPatModeChg[]  PROGMEM = { { 60U, 1U } };
static const buz_step_t kPatActionOk[] PROGMEM = { { 90U, 1U }, { 65U, 0U }, { 140U, 1U } };
static const buz_step_t kPatReject[]   PROGMEM = { { 280U, 1U } };
static const buz_step_t kPatRemind[]   PROGMEM = { { 120U, 1U }, { 100U, 0U }, { 120U, 1U } };
static const buz_step_t kPatAlarm[]    PROGMEM = {
    { 220U, 1U }, { 110U, 0U }, { 220U, 1U }, { 110U, 0U },
    { 220U, 1U }, { 110U, 0U }, { 320U, 1U }
};

static const buz_step_t *lookup_pattern(buzzer_pat_t pat, uint8_t *len_out) {
    switch (pat) {
        case BUZ_PAT_HOLD_TICK:    *len_out = 1U; return kPatHoldTick;
        case BUZ_PAT_MODE_CHANGE:  *len_out = 1U; return kPatModeChg;
        case BUZ_PAT_ACTION_OK:    *len_out = 3U; return kPatActionOk;
        case BUZ_PAT_REJECT:       *len_out = 1U; return kPatReject;
        case BUZ_PAT_FAULT_REMIND: *len_out = 3U; return kPatRemind;
        case BUZ_PAT_FAULT_ALARM:  *len_out = 7U; return kPatAlarm;
        case BUZ_PAT_NONE:
        default:                   *len_out = 0U; return nullptr;
    }
}

void buzzer_init(buzzer_t *ctx, uint32_t now_ms) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    ctx->step_since_ms = now_ms;
    ctx->last_remind_ms = now_ms;
}

void buzzer_play(buzzer_t *ctx, buzzer_pat_t pat, uint32_t now_ms) {
    if (!ctx || pat == BUZ_PAT_NONE || pat > BUZ_PAT_FAULT_ALARM) return;
    if (ctx->active_pat != BUZ_PAT_NONE && pat < ctx->active_pat) {
        return; // Keep higher-priority alarm/confirmation intact
    }
    ctx->active_pat = pat;
    ctx->step_idx = 0U;
    ctx->step_since_ms = now_ms;
    if (pat == BUZ_PAT_FAULT_ALARM || pat == BUZ_PAT_FAULT_REMIND) {
        ctx->last_remind_ms = now_ms;
    }
}

bool buzzer_step(buzzer_t *ctx, uint32_t now_ms, bool fault_active) {
    if (!ctx) return false;
    if (!fault_active) {
        ctx->last_remind_ms = now_ms;
    } else if (ctx->active_pat == BUZ_PAT_NONE &&
        elapsed_ms_safe(now_ms, ctx->last_remind_ms) >= BUZZER_FAULT_REPEAT_MS) {
        buzzer_play(ctx, BUZ_PAT_FAULT_REMIND, now_ms);
    }

    uint8_t len = 0U;
    const buz_step_t *seq = lookup_pattern(ctx->active_pat, &len);
    if (!seq || ctx->step_idx >= len) {
        ctx->active_pat = BUZ_PAT_NONE;
        ctx->output_on = false;
        return false;
    }

    uint16_t step_dur = pgm_read_word(&seq[ctx->step_idx].dur_ms);
    if (elapsed_ms_safe(now_ms, ctx->step_since_ms) >= step_dur) {
        ctx->step_idx++;
        ctx->step_since_ms = now_ms;
        if (ctx->step_idx >= len) {
            ctx->active_pat = BUZ_PAT_NONE;
            ctx->output_on = false;
            return false;
        }
    }

    ctx->output_on = (pgm_read_byte(&seq[ctx->step_idx].on) != 0U);
    return ctx->output_on;
}

#ifndef UNIT_TEST_HOST
static void write_buzzer_pin(bool on) {
#if BUZZER_ENABLED
    static int8_t last_state = -1;
    int8_t next = on ? 1 : 0;
    if (next == last_state) return;
    last_state = next;
#if BUZZER_PASSIVE_PWM
    if (on) {
        analogWriteRange(255U);
        analogWriteFreq(BUZZER_PWM_FREQ_HZ);
        analogWrite(BUZZER_PIN, 128);
    } else {
        analogWrite(BUZZER_PIN, 0);
        digitalWrite(BUZZER_PIN, LOW);
    }
#else
    digitalWrite(BUZZER_PIN, on ? HIGH : LOW);
#endif
#else
    (void)on;
#endif
}

void buzzer_hw_init(buzzer_t *ctx, uint32_t now_ms) {
    buzzer_init(ctx, now_ms);
#if BUZZER_ENABLED
    digitalWrite(BUZZER_PIN, LOW);
    pinMode(BUZZER_PIN, OUTPUT);
    write_buzzer_pin(false);
#endif
}

void buzzer_poll(buzzer_t *ctx, uint32_t now_ms, bool fault_active) {
    write_buzzer_pin(buzzer_step(ctx, now_ms, fault_active));
}
#endif
