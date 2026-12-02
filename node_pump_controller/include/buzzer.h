#ifndef BUZZER_H
#define BUZZER_H

#include "config.h"

typedef enum : uint8_t {
    BUZ_PAT_NONE         = 0,
    BUZ_PAT_HOLD_TICK    = 1,
    BUZ_PAT_MODE_CHANGE  = 2,
    BUZ_PAT_ACTION_OK    = 3,
    BUZ_PAT_REJECT       = 4,
    BUZ_PAT_FAULT_REMIND = 5,
    BUZ_PAT_FAULT_ALARM  = 6
} buzzer_pat_t;

typedef struct {
    buzzer_pat_t active_pat;
    uint8_t      step_idx;
    uint32_t     step_since_ms;
    uint32_t     last_remind_ms;
    bool         output_on;
} buzzer_t;

void buzzer_init(buzzer_t *ctx, uint32_t now_ms);
void buzzer_play(buzzer_t *ctx, buzzer_pat_t pat, uint32_t now_ms);
bool buzzer_step(buzzer_t *ctx, uint32_t now_ms, bool fault_active);

#ifndef UNIT_TEST_HOST
void buzzer_hw_init(buzzer_t *ctx, uint32_t now_ms);
void buzzer_poll(buzzer_t *ctx, uint32_t now_ms, bool fault_active);
#endif

#endif /* BUZZER_H */
