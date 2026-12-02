#ifndef INPUT_MGR_H
#define INPUT_MGR_H

#include "config.h"

typedef enum : uint8_t {
    OP_MODE_AUTO   = 0,
    OP_MODE_MANUAL = 1
} op_mode_t;

typedef enum : uint8_t {
    HOLD_NONE  = 0,
    HOLD_START = 1,
    HOLD_STOP  = 2,
    HOLD_BOTH  = 3
} btn_hold_kind_t;

typedef enum : uint8_t {
    INPUT_EVT_NONE      = 0,
    INPUT_EVT_START     = 1,
    INPUT_EVT_STOP      = 2,
    INPUT_EVT_FAULT_ACK = 3
} input_btn_evt_t;

typedef enum : uint8_t {
    BTN_FSM_IDLE         = 0,
    BTN_FSM_HOLD_START   = 1,
    BTN_FSM_HOLD_STOP    = 2,
    BTN_FSM_HOLD_BOTH    = 3,
    BTN_FSM_WAIT_RELEASE = 4
} btn_fsm_state_t;

typedef struct {
    // ADC 3-way slider mode switch (median-5 -> avg-4 -> Schmitt hysteresis)
    uint16_t        adc_med_ring[5];
    uint16_t        adc_avg_ring[4];
    uint8_t         adc_med_idx;
    uint8_t         adc_med_cnt;
    uint8_t         adc_avg_idx;
    uint8_t         adc_avg_cnt;
    uint16_t        adc_filtered;
    uint32_t        last_adc_ms;
    op_mode_t       mode;
    op_mode_t       candidate_mode;
    uint8_t         candidate_ticks;
    bool            mode_initialized;
    bool            mode_changed_flag;

    // Digital START & STOP buttons (debounced + 3 s hold FSM)
    uint32_t        last_btn_ms;
    uint8_t         start_db_cnt;
    uint8_t         stop_db_cnt;
    bool            start_pressed;
    bool            stop_pressed;
    btn_fsm_state_t btn_fsm;
    uint32_t        hold_start_ms;
    uint8_t         hold_pct;
    uint8_t         last_sec_tick;
    bool            hold_tick_flag;
    input_btn_evt_t pending_evt;
} input_mgr_t;

const char      *op_mode_name(op_mode_t mode);
void             input_mgr_init(input_mgr_t *ctx, uint32_t now_ms);
void             input_mgr_feed_adc(input_mgr_t *ctx, uint16_t raw_adc);
void             input_mgr_feed_buttons(input_mgr_t *ctx, uint32_t now_ms,
                                        bool raw_start_active, bool raw_stop_active);
input_btn_evt_t  input_mgr_consume_evt(input_mgr_t *ctx);
bool             input_mgr_consume_mode_changed(input_mgr_t *ctx);
bool             input_mgr_consume_hold_tick(input_mgr_t *ctx);
btn_hold_kind_t  input_mgr_hold_kind(const input_mgr_t *ctx);

#ifndef UNIT_TEST_HOST
void input_mgr_hw_init(input_mgr_t *ctx, uint32_t now_ms);
void input_mgr_poll(input_mgr_t *ctx, uint32_t now_ms);
#endif

#endif /* INPUT_MGR_H */
