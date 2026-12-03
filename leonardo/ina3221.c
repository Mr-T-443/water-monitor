#include "ina3221.h"
#include "twi.h"
#include <string.h>

#define INA3221_REG_CFG     0x00U
#define INA3221_REG_CH1_SH  0x01U
#define INA3221_REG_MASK    0x0FU
#define INA3221_REG_MFG_ID  0xFEU
#define INA3221_REG_DIE_ID  0xFFU
#define INA3221_MFG_ID      0x5449U
#define INA3221_DIE_ID      0x3220U
#define INA3221_CMD_RESET   0x8000U
#define INA3221_CFG_TRIG    0x73B3U     // CH1..3 en, AVG=4, VBUSCT=4.156ms, VSHCT=4.156ms, trig
#define INA3221_VBUS_MAX_MV 32760U
#define INA3221_SH_MIN_10UV (-16384)
#define INA3221_SH_MAX_10UV 16380

enum {
    INA_IDLE, INA_RST_TX, INA_RST_WAIT, INA_MFG_TX, INA_MFG_RX,
    INA_DIE_TX, INA_DIE_RX, INA_TRIG_TX, INA_CONV_WAIT,
    INA_MASK_TX, INA_MASK_RX, INA_REG_TX, INA_REG_RX
};

void ina3221_init(ina3221_ctx_t *m, uint32_t now) {
    memset(m, 0, sizeof(*m));
    for (uint8_t i = 0; i < INA3221_CHANNELS; i++) {
        win16_init(&m->ch[i].win_v, INA3221_WIN_CAP, INA3221_MIN_VALID);
        win16_init(&m->ch[i].win_sv_bias, INA3221_WIN_CAP, INA3221_MIN_VALID);
    }
    m->state = INA_IDLE;
    m->need_reinit = true;
    m->t_mark = now - INA3221_SAMPLE_MS;
}

static uint16_t unpack_u16_be(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static void pack_reg_u16_be(uint8_t *dst, uint8_t reg, uint16_t val) {
    dst[0] = reg;
    dst[1] = (uint8_t)(val >> 8);
    dst[2] = (uint8_t)(val & 0xFFU);
}

int32_t ina3221_shunt_to_curr_0p1ma(int16_t shunt_10uv, uint16_t shunt_mohm) {
    if (shunt_mohm == 0U) return 0L;
    int32_t num = (int32_t)shunt_10uv * 100L;
    int32_t half = (int32_t)(shunt_mohm >> 1);
    return (num >= 0L) ? ((num + half) / (int32_t)shunt_mohm)
                       : ((num - half) / (int32_t)shunt_mohm);
}

int32_t ina3221_power_mw(uint16_t vbus_mv, int32_t curr_0p1ma) {
    uint32_t abs_i = (curr_0p1ma < 0L) ? (0UL - (uint32_t)curr_0p1ma) : (uint32_t)curr_0p1ma;
    uint32_t q = abs_i / 10000UL;
    uint32_t r = abs_i % 10000UL;
    uint32_t mw = (uint32_t)vbus_mv * q + (((uint32_t)vbus_mv * r + 5000UL) / 10000UL);
    if (mw > (uint32_t)INT32_MAX) mw = (uint32_t)INT32_MAX;
    return (curr_0p1ma < 0L) ? -(int32_t)mw : (int32_t)mw;
}

static void ina3221_fail(ina3221_ctx_t *m) {
    m->ready = false;
    m->fault = true;
    for (uint8_t i = 0; i < INA3221_CHANNELS; i++) {
        m->ch[i].fault = true;
        win16_reset(&m->ch[i].win_v, true);
        win16_reset(&m->ch[i].win_sv_bias, true);
    }
    if (++m->err_streak >= INA3221_MAX_ERR) {
        m->err_streak = 0;
        m->addr_idx = (uint8_t)((m->addr_idx + 1U) % INA3221_ADDR_COUNT);
    }
    m->need_reinit = true;
}

void ina3221_on_bus_timeout(ina3221_ctx_t *m) {
    ina3221_fail(m);
    m->state = INA_IDLE;
}

static int16_t sign_extend_13(uint16_t v) {
    v &= 0x1FFFU;
    return (v & 0x1000U) ? (int16_t)(v | 0xE000U) : (int16_t)v;
}

static bool ina3221_parse_pair(uint16_t raw_sh, uint16_t raw_bus,
                               int16_t *sh_out, uint16_t *v_out) {
    if ((raw_sh & 0x0007U) != 0U || (raw_bus & 0x0007U) != 0U) return false;
    int16_t sh_10uv = (int16_t)(sign_extend_13((uint16_t)(raw_sh >> 3)) * 4);
    int16_t bus_raw = sign_extend_13((uint16_t)(raw_bus >> 3));
    if (bus_raw < 0 || sh_10uv < -INA3221_SH_MAX_10UV || sh_10uv > INA3221_SH_MAX_10UV) {
        return false;
    }
    uint16_t v_mv = (uint16_t)((uint16_t)bus_raw * 8U);
    if (v_mv > INA3221_VBUS_MAX_MV) return false;
#if INA3221_INVERT_SHUNT
    *sh_out = (int16_t)(-sh_10uv);
#else
    *sh_out = sh_10uv;
#endif
    *v_out = v_mv;
    return true;
}

static void ina3221_ch_fault(ina3221_ch_t *ch) {
    ch->fault = true;
    ch->err_streak = 0U;
    win16_reset(&ch->win_v, true);
    win16_reset(&ch->win_sv_bias, true);
}

static void ina3221_accept_channel(ina3221_ch_t *ch, uint16_t raw_sh, uint16_t raw_bus) {
    int16_t sh_10uv = 0;
    uint16_t v_mv = 0;
    if (!ina3221_parse_pair(raw_sh, raw_bus, &sh_10uv, &v_mv)) {
        if (++ch->err_streak >= INA3221_MAX_ERR) ina3221_ch_fault(ch);
        return;
    }

    uint16_t sv_bias = (uint16_t)((uint16_t)sh_10uv ^ 0x8000U);
    bool spike = false;
    if (!win16_pair_push(&ch->win_v, v_mv, MAX_JUMP_VBUS_MV,
                         &ch->win_sv_bias, sv_bias, MAX_JUMP_SH_10UV, &spike)) {
        if (spike && ++ch->err_streak >= INA3221_MAX_ERR) {
            ina3221_ch_fault(ch);
        }
        return;
    }

    ch->err_streak = 0;
    ch->fault = false;
}

static void ina3221_step_idle(ina3221_ctx_t *m, uint32_t now) {
    uint8_t addr = (uint8_t)(INA3221_ADDR_BASE + m->addr_idx);
    if (m->need_reinit) {
        if ((now - m->t_mark) < 250UL) return;
        pack_reg_u16_be(m->io, INA3221_REG_CFG, INA3221_CMD_RESET);
        if (!twi_acquire(TWI_OWNER_INA3221, addr, m->io, 3U, false, now)) return;
        m->ready = false;
        m->need_reinit = false;
        m->t_mark = now;
        m->state = INA_RST_TX;
        return;
    }

    if ((now - m->t_mark) < INA3221_SAMPLE_MS) return;
    pack_reg_u16_be(m->io, INA3221_REG_CFG, INA3221_CFG_TRIG);
    if (!twi_acquire(TWI_OWNER_INA3221, addr, m->io, 3U, false, now)) return;
    m->t_mark = now;
    m->state = INA_TRIG_TX;
}

static void ina3221_step_wait(ina3221_ctx_t *m, uint32_t now) {
    uint8_t addr = (uint8_t)(INA3221_ADDR_BASE + m->addr_idx);
    uint32_t elapsed = now - m->t_mark;
    if (m->state == INA_RST_WAIT && elapsed >= 4UL) {
        m->io[0] = INA3221_REG_MFG_ID;
        if (twi_acquire(TWI_OWNER_INA3221, addr, m->io, 1U, false, now)) {
            m->state = INA_MFG_TX;
        } else if (elapsed >= 104UL) {
            ina3221_fail(m);
            m->state = INA_IDLE;
        }
    } else if (m->state == INA_CONV_WAIT) {
        uint32_t next_due = INA3221_CONV_MS + (uint32_t)m->mask_retries * INA3221_RETRY_PACE_MS;
        if (elapsed >= next_due) {
            m->io[0] = INA3221_REG_MASK;
            if (twi_acquire(TWI_OWNER_INA3221, addr, m->io, 1U, false, now)) {
                m->state = INA_MASK_TX;
            } else if (elapsed > 220UL) {
                ina3221_fail(m);
                m->state = INA_IDLE;
            }
        }
    }
}

static void ina3221_acquire_or_fail(ina3221_ctx_t *m, uint8_t addr, uint8_t len,
                                    bool is_read, uint8_t next_state, uint32_t now) {
    if (twi_acquire(TWI_OWNER_INA3221, addr, m->io, len, is_read, now)) {
        m->state = next_state;
    } else {
        ina3221_fail(m);
        m->state = INA_IDLE;
    }
}

static void ina3221_step_probe_bus(ina3221_ctx_t *m, uint32_t now) {
    uint8_t addr = (uint8_t)(INA3221_ADDR_BASE + m->addr_idx);
    if (twi_has_error()) { ina3221_fail(m); m->state = INA_IDLE; return; }

    if (m->state == INA_RST_TX) {
        m->t_mark = now;
        m->state = INA_RST_WAIT;
    } else if (m->state == INA_MFG_TX) {
        ina3221_acquire_or_fail(m, addr, 2U, true, INA_MFG_RX, now);
    } else if (m->state == INA_MFG_RX) {
        if (unpack_u16_be(m->io) != INA3221_MFG_ID) { ina3221_fail(m); m->state = INA_IDLE; return; }
        m->io[0] = INA3221_REG_DIE_ID;
        ina3221_acquire_or_fail(m, addr, 1U, false, INA_DIE_TX, now);
    } else if (m->state == INA_DIE_TX) {
        ina3221_acquire_or_fail(m, addr, 2U, true, INA_DIE_RX, now);
    } else if (m->state == INA_DIE_RX) {
        if (unpack_u16_be(m->io) != INA3221_DIE_ID) { ina3221_fail(m); m->state = INA_IDLE; return; }
        m->ready = true; m->fault = false; m->err_streak = 0;
        m->t_mark = now - INA3221_SAMPLE_MS; m->state = INA_IDLE;
    }
}

static void ina3221_on_mask_rx(ina3221_ctx_t *m, uint8_t addr, uint32_t now) {
    if ((unpack_u16_be(m->io) & 0x0001U) == 0U) {
        if ((now - m->t_mark) > 220UL) {
            ina3221_fail(m);
            m->state = INA_IDLE;
        } else {
            if (m->mask_retries < 250U) m->mask_retries++;
            m->state = INA_CONV_WAIT;
        }
        return;
    }
    m->reg_idx = 0;
    m->io[0] = INA3221_REG_CH1_SH;
    ina3221_acquire_or_fail(m, addr, 1U, false, INA_REG_TX, now);
}

static void ina3221_on_reg_rx(ina3221_ctx_t *m, uint8_t addr, uint32_t now) {
    uint16_t val = unpack_u16_be(m->io);
    if ((m->reg_idx & 1U) == 0U) {
        m->raw_sh = val;
    } else {
        ina3221_accept_channel(&m->ch[m->reg_idx >> 1], m->raw_sh, val);
    }
    m->reg_idx++;
    if (m->reg_idx < 6U) {
        m->io[0] = (uint8_t)(INA3221_REG_CH1_SH + m->reg_idx);
        ina3221_acquire_or_fail(m, addr, 1U, false, INA_REG_TX, now);
        return;
    }
    m->err_streak = 0;
    m->fault = false;
    m->state = INA_IDLE;
}

static void ina3221_step_read_bus(ina3221_ctx_t *m, uint32_t now) {
    uint8_t addr = (uint8_t)(INA3221_ADDR_BASE + m->addr_idx);
    if (twi_has_error()) { ina3221_fail(m); m->state = INA_IDLE; return; }

    if (m->state == INA_TRIG_TX) {
        m->t_mark = now;
        m->mask_retries = 0U;
        m->state = INA_CONV_WAIT;
    } else if (m->state == INA_MASK_TX) ina3221_acquire_or_fail(m, addr, 2U, true, INA_MASK_RX, now);
    else if (m->state == INA_MASK_RX) ina3221_on_mask_rx(m, addr, now);
    else if (m->state == INA_REG_TX) ina3221_acquire_or_fail(m, addr, 2U, true, INA_REG_RX, now);
    else if (m->state == INA_REG_RX) ina3221_on_reg_rx(m, addr, now);
}

void ina3221_poll(ina3221_ctx_t *m, uint32_t now) {
    if (m->state == INA_IDLE) { ina3221_step_idle(m, now); return; }
    if (m->state == INA_RST_WAIT || m->state == INA_CONV_WAIT) {
        ina3221_step_wait(m, now);
        return;
    }
    if (twi_is_busy()) return;
    twi_release(TWI_OWNER_INA3221);
    if (m->state <= INA_DIE_RX) ina3221_step_probe_bus(m, now);
    else ina3221_step_read_bus(m, now);
}

void ina3221_finish_window(ina3221_ctx_t *m) {
    for (uint8_t i = 0; i < INA3221_CHANNELS; i++) {
        ina3221_ch_t *ch = &m->ch[i];
        uint16_t sv_bias = 0;
        bool ok_v = m->ready && win16_finish(&ch->win_v, &ch->live_v_mv);
        bool ok_s = m->ready && win16_finish(&ch->win_sv_bias, &sv_bias);
        if (ok_v && ok_s) {
            ch->live_sv_10uv = (int16_t)(sv_bias ^ 0x8000U);
            ch->live_i_0p1ma = ina3221_shunt_to_curr_0p1ma(ch->live_sv_10uv, INA3221_SHUNT_MOHM);
            ch->live_w_mw    = ina3221_power_mw(ch->live_v_mv, ch->live_i_0p1ma);
            ch->live_valid   = true;
        } else {
            ch->live_valid = false;
        }
    }
}
