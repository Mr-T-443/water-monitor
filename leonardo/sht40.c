#include "sht40.h"
#include "twi.h"
#include <string.h>

enum {
    SHT_IDLE,
    SHT_MEAS_TX,
    SHT_MEAS_WAIT,
    SHT_READ_RX,
    SHT_RESET_TX,
    SHT_RESET_WAIT,
    SHT_HEAT_TX,
    SHT_HEAT_WAIT,
    SHT_HEAT_RX,
    SHT_COOL
};

void sht40_init(sht40_ctx_t *c, uint32_t now) {
    memset(c, 0, sizeof(*c));
    win16_init(&c->win_t, SHT40_WIN_CAP, SHT40_MIN_VALID);
    win16_init(&c->win_rh, SHT40_WIN_CAP, SHT40_MIN_VALID);
    c->state = SHT_IDLE;
    c->need_reinit = true;
    c->t_mark = now - SHT40_SAMPLE_MS;
    c->stat_epoch_ms = now;
}

static void sht40_trigger_reinit(sht40_ctx_t *c) {
    c->fault = true;
    c->need_reinit = true;
    c->state = SHT_IDLE;
}

static void sht40_record_sample_err(sht40_ctx_t *c) {
    if (++c->err_streak >= SHT40_MAX_ERR) {
        sht40_trigger_reinit(c);
    }
}

void sht40_on_bus_timeout(sht40_ctx_t *c) {
    sht40_trigger_reinit(c);
}

static void sht40_accept_sample(sht40_ctx_t *c, uint16_t t_off, uint16_t rh) {
    bool spike = false;
    if (!win16_pair_push(&c->win_t, t_off, SHT40_MAX_JUMP_T,
                         &c->win_rh, rh, SHT40_MAX_JUMP_RH, &spike)) {
        if (spike) sht40_record_sample_err(c);
        return;
    }

    c->err_streak = 0;
    c->fault = false;
    if (rh >= HEAT_RH_THRESH) {
        if (c->high_rh_streak < 255U) c->high_rh_streak++;
    } else {
        c->high_rh_streak = 0;
    }
}

static void sht40_decode_frame(sht40_ctx_t *c) {
    if (twi_has_error()) {
        sht40_record_sample_err(c);
        return;
    }
    if (crc8_sensirion(&c->rx[0], 2U) != c->rx[2] ||
        crc8_sensirion(&c->rx[3], 2U) != c->rx[5]) {
        sht40_record_sample_err(c);
        return;
    }

    uint16_t raw_t  = ((uint16_t)c->rx[0] << 8) | c->rx[1];
    uint16_t raw_rh = ((uint16_t)c->rx[3] << 8) | c->rx[4];
    uint16_t t_off  = (uint16_t)(scale_sht40(raw_t, 17500U) + SHT_T_BASE_OFF);
    uint16_t rh_raw = scale_sht40(raw_rh, 12500U);

    if (t_off < SHT_T_MIN_OFF || t_off > SHT_T_MAX_OFF || rh_raw > RH_RAW_MAX) {
        sht40_record_sample_err(c);
        return;
    }

    uint16_t rh = (rh_raw <= RH_RAW_OFFSET) ? 0U : (uint16_t)(rh_raw - RH_RAW_OFFSET);
    if (rh > RH_CLAMP_MAX) rh = RH_CLAMP_MAX;
    sht40_accept_sample(c, t_off, rh);
}

static void sht40_start_reinit(sht40_ctx_t *c, uint32_t now) {
    if ((now - c->t_mark) < 250UL) return;
    c->cmd_buf = SHT40_CMD_RST;
    if (!twi_acquire(TWI_OWNER_SHT40, SHT40_ADDR, &c->cmd_buf, 1U, false, now)) return;
    win16_reset(&c->win_t, true);
    win16_reset(&c->win_rh, true);
    c->err_streak = 0;
    c->high_rh_streak = 0;
    c->need_reinit = false;
    c->t_mark = now;
    c->state = SHT_RESET_TX;
}

static bool sht40_heater_ready(sht40_ctx_t *c, uint32_t now) {
    if (c->has_heated && (now - c->t_heat) >= HEAT_LOCKOUT_MS) {
        c->has_heated = false;
    }
    return (c->high_rh_streak >= HEAT_STREAK_REQ) &&
           c->win_t.meta.has_prev &&
           (c->win_t.meta.prev < HEAT_MAX_T_OFF) &&
           !c->has_heated;
}

static void sht40_step_idle(sht40_ctx_t *c, uint32_t now) {
    if (c->need_reinit) {
        sht40_start_reinit(c, now);
        return;
    }

    if (sht40_heater_ready(c, now)) {
        c->cmd_buf = SHT40_CMD_HEAT;
        if (!twi_acquire(TWI_OWNER_SHT40, SHT40_ADDR, &c->cmd_buf, 1U, false, now)) return;
        c->high_rh_streak = 0;
        c->has_heated = true;
        c->t_heat = c->t_mark = now;
        c->state = SHT_HEAT_TX;
        return;
    }

    if ((now - c->t_mark) < SHT40_SAMPLE_MS) return;
    c->cmd_buf = SHT40_CMD_MEAS;
    if (!twi_acquire(TWI_OWNER_SHT40, SHT40_ADDR, &c->cmd_buf, 1U, false, now)) return;
    c->t_mark = now;
    c->state = SHT_MEAS_TX;
}

static void sht40_enter_cool(sht40_ctx_t *c, uint32_t now, bool ok) {
    win16_reset(&c->win_t, true);
    win16_reset(&c->win_rh, true);
    c->t_mark = now;
    c->state = SHT_COOL;
    if (ok) {
        c->fault = false;
        c->err_streak = 0;
    } else {
        c->fault = true;
        c->need_reinit = true;
    }
}

static void sht40_start_read_rx(sht40_ctx_t *c, uint8_t next_state, uint32_t now,
                                uint32_t elapsed, uint32_t max_wait) {
    if (twi_acquire(TWI_OWNER_SHT40, SHT40_ADDR, c->rx, 6U, true, now)) {
        c->state = next_state;
    } else if (elapsed >= max_wait) {
        if (next_state == SHT_HEAT_RX) {
            sht40_enter_cool(c, now, false);
        } else {
            sht40_trigger_reinit(c);
        }
    }
}

static void sht40_step_wait(sht40_ctx_t *c, uint32_t now) {
    if (c->state == SHT_COOL) {
        if ((now - c->t_mark) >= HEAT_COOL_MS) {
            c->t_mark = now - SHT40_SAMPLE_MS;
            c->state = SHT_IDLE;
        }
        return;
    }
    if (c->state == SHT_RESET_WAIT) {
        if ((now - c->t_mark) >= 2UL) {
            c->t_mark = now - SHT40_SAMPLE_MS;
            c->state = SHT_IDLE;
        }
    } else if (c->state == SHT_MEAS_WAIT) {
        uint32_t elapsed = now - c->t_mark;
        if (elapsed >= 10UL) sht40_start_read_rx(c, SHT_READ_RX, now, elapsed, 110UL);
    } else if (c->state == SHT_HEAT_WAIT) {
        uint32_t elapsed = now - c->t_heat;
        if (elapsed >= 1120UL) sht40_start_read_rx(c, SHT_HEAT_RX, now, elapsed, 1220UL);
    }
}

static void sht40_on_tx_done(sht40_ctx_t *c, uint32_t now) {
    if (twi_has_error()) {
        if (c->state != SHT_MEAS_TX || ++c->err_streak >= SHT40_MAX_ERR) {
            sht40_trigger_reinit(c);
        } else {
            c->state = SHT_IDLE;
        }
        return;
    }
    if (c->state == SHT_RESET_TX) { c->t_mark = now; c->state = SHT_RESET_WAIT; }
    else if (c->state == SHT_MEAS_TX) { c->t_mark = now; c->state = SHT_MEAS_WAIT; }
    else if (c->state == SHT_HEAT_TX) { c->t_heat = now; c->state = SHT_HEAT_WAIT; }
}

static void sht40_step_bus_done(sht40_ctx_t *c, uint32_t now) {
    twi_release(TWI_OWNER_SHT40);
    if (c->state == SHT_READ_RX) {
        sht40_decode_frame(c);
        c->state = SHT_IDLE;
    } else if (c->state == SHT_HEAT_RX) {
        sht40_enter_cool(c, now, !twi_has_error());
    } else {
        sht40_on_tx_done(c, now);
    }
}

void sht40_poll(sht40_ctx_t *c, uint32_t now) {
    if (c->state == SHT_IDLE) { sht40_step_idle(c, now); return; }
    if (c->state == SHT_COOL || c->state == SHT_RESET_WAIT ||
        c->state == SHT_MEAS_WAIT || c->state == SHT_HEAT_WAIT) {
        sht40_step_wait(c, now);
        return;
    }
    if (!twi_is_busy()) sht40_step_bus_done(c, now);
}

void sht40_finish_window(sht40_ctx_t *c, uint32_t now) {
    if ((now - c->stat_epoch_ms) >= DAY_MS) {
        c->stat_cnt = 0;
        c->stat_epoch_ms = now;
    }
    bool ok_t = win16_finish(&c->win_t, &c->live_t);
    bool ok_rh = win16_finish(&c->win_rh, &c->live_rh);
    if (ok_t && ok_rh) {
        if (c->stat_cnt == UINT16_MAX) c->stat_cnt = 0U;
        c->live_valid = true;
        stat16_push(&c->st_t,  c->live_t,  c->stat_cnt);
        stat16_push(&c->st_rh, c->live_rh, c->stat_cnt);
        c->stat_cnt++;
    } else {
        c->live_valid = false;
    }
}
