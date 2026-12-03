#include "bmp280.h"
#include "twi.h"
#include <string.h>

typedef char bmp280_sum_fits_u32_[(DAY_MS / OUTPUT_MS) <= (UINT32_MAX / BMP_P_MAX_PA) ? 1 : -1];

#define BMP280_REG_CAL      0x88U
#define BMP280_REG_CAL2     0x94U
#define BMP280_REG_ID       0xD0U
#define BMP280_REG_RESET    0xE0U
#define BMP280_REG_STATUS   0xF3U
#define BMP280_REG_CTRL     0xF4U
#define BMP280_REG_CONFIG   0xF5U
#define BMP280_REG_DATA     0xF7U
#define BMP280_CMD_RESET    0xB6U
#define BMP280_CFG_IIR16    0x10U
#define BMP280_CTRL_SLEEP   0x54U
#define BMP280_CTRL_FORCE   0x55U

enum {
    BMP_IDLE, BMP_RST_TX, BMP_RST_WAIT, BMP_ID_TX, BMP_ID_RX,
    BMP_STAT_TX, BMP_STAT_RX, BMP_CAL1_TX, BMP_CAL1_RX,
    BMP_CAL2_TX, BMP_CAL2_RX, BMP_CFG_TX,
    BMP_FORCE_TX, BMP_MEAS_WAIT, BMP_DATA_TX, BMP_DATA_RX
};

void bmp280_init(bmp280_ctx_t *b, uint32_t now) {
    memset(b, 0, sizeof(*b));
    win16_init(&b->win_t, BMP280_WIN_CAP, BMP280_MIN_VALID);
    win32_init(&b->win_p, BMP280_WIN_CAP, BMP280_MIN_VALID);
    b->state = BMP_IDLE;
    b->addr = BMP280_ADDR_PRI;
    b->need_reinit = true;
    b->t_mark = now - BMP280_SAMPLE_MS;
    b->stat_epoch_ms = now;
}

static uint16_t unpack_u16_le(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[1] << 8) | p[0]);
}

static void bmp280_unpack_cal1(bmp280_cal_t *cal, const uint8_t *raw) {
    cal->dig_T1 = unpack_u16_le(&raw[0]);
    cal->dig_T2 = (int16_t)unpack_u16_le(&raw[2]);
    cal->dig_T3 = (int16_t)unpack_u16_le(&raw[4]);
    cal->dig_P1 = unpack_u16_le(&raw[6]);
    cal->dig_P2 = (int16_t)unpack_u16_le(&raw[8]);
    cal->dig_P3 = (int16_t)unpack_u16_le(&raw[10]);
}

static void bmp280_unpack_cal2(bmp280_cal_t *cal, const uint8_t *raw) {
    cal->dig_P4 = (int16_t)unpack_u16_le(&raw[0]);
    cal->dig_P5 = (int16_t)unpack_u16_le(&raw[2]);
    cal->dig_P6 = (int16_t)unpack_u16_le(&raw[4]);
    cal->dig_P7 = (int16_t)unpack_u16_le(&raw[6]);
    cal->dig_P8 = (int16_t)unpack_u16_le(&raw[8]);
    cal->dig_P9 = (int16_t)unpack_u16_le(&raw[10]);
}

AVR_NOINLINE static bool bmp_mul_i32_ok(int32_t a, int32_t b, int32_t *out) {
    uint32_t abs_a = (a < 0L) ? (0UL - (uint32_t)a) : (uint32_t)a;
    uint32_t abs_b = (b < 0L) ? (0UL - (uint32_t)b) : (uint32_t)b;
    if (abs_a == 0UL || abs_b == 0UL) {
        *out = 0L;
        return true;
    }
    if (abs_a > (0x7FFFFFFFUL / abs_b)) return false;
    *out = a * b;
    return true;
}

AVR_NOINLINE static bool bmp_add_i32_ok(int32_t a, int32_t b, int32_t *out) {
    if ((b > 0L && a > (INT32_MAX - b)) || (b < 0L && a < (INT32_MIN - b))) {
        return false;
    }
    *out = a + b;
    return true;
}

int32_t bmp280_comp_t(const bmp280_cal_t *cal, int32_t adc_t, int32_t *t_fine_out) {
    if (!cal || !t_fine_out) return 0L;
    if (adc_t < 0L) adc_t = 0L;
    if (adc_t > 0xFFFFFL) adc_t = 0xFFFFFL;

    int32_t d1 = (adc_t >> 3) - ((int32_t)cal->dig_T1 << 1);
    int32_t v1 = (d1 >= -65535L && d1 <= 65535L)
        ? ((d1 * (int32_t)cal->dig_T2) >> 11)
        : (((d1 >> 1) * (int32_t)cal->dig_T2) >> 10);

    int32_t dt = (adc_t >> 4) - (int32_t)cal->dig_T1;
    uint32_t abs_dt = (dt < 0L) ? (0UL - (uint32_t)dt) : (uint32_t)dt;
    uint32_t dt_sq12 = (abs_dt * abs_dt) >> 12;
    int32_t v2 = (dt_sq12 <= 65535UL)
        ? (((int32_t)dt_sq12 * (int32_t)cal->dig_T3) >> 14)
        : (((int32_t)(dt_sq12 >> 4) * (int32_t)cal->dig_T3) >> 10);

    int32_t tf = v1 + v2;
    *t_fine_out = tf;
    return (tf * 5L + 128L) >> 8;
}

static bool bmp_comp_p_v2(const bmp280_cal_t *cal, int32_t v1, int32_t v1_q, int32_t *v2_out) {
    int32_t m_p6 = 0L, m_p5 = 0L, v2_raw = 0L;
    if (!bmp_mul_i32_ok((v1_q * v1_q) >> 11, (int32_t)cal->dig_P6, &m_p6)) return false;
    if (!bmp_mul_i32_ok(v1, (int32_t)cal->dig_P5, &m_p5)) return false;
    if (m_p5 < -1073741823L || m_p5 > 1073741823L) return false;
    if (!bmp_add_i32_ok(m_p6, m_p5 * 2L, &v2_raw)) return false;
    int32_t off_p4 = (int32_t)((uint32_t)(int32_t)cal->dig_P4 << 16);
    return bmp_add_i32_ok(v2_raw >> 2, off_p4, v2_out);
}

static bool bmp_comp_p_v1(const bmp280_cal_t *cal, int32_t v1, int32_t v1_q, int32_t *v1_out) {
    int32_t m_p3 = 0L, m_p2 = 0L, m_p1 = 0L, v1_sum = 0L;
    if (!bmp_mul_i32_ok((v1_q * v1_q) >> 13, (int32_t)cal->dig_P3, &m_p3)) return false;
    if (!bmp_mul_i32_ok(v1, (int32_t)cal->dig_P2, &m_p2)) return false;
    if (!bmp_add_i32_ok(m_p3 >> 3, m_p2 >> 1, &v1_sum)) return false;
    int32_t scale_in = 32768L + (v1_sum >> 18);
    if (scale_in <= 0L || !bmp_mul_i32_ok(scale_in, (int32_t)cal->dig_P1, &m_p1)) {
        return false;
    }
    *v1_out = m_p1 >> 15;
    return *v1_out > 0L;
}

static uint32_t bmp_comp_p_polish(const bmp280_cal_t *cal, uint32_t p) {
    int32_t p_q = (int32_t)(p >> 3);
    int32_t v1 = ((int32_t)cal->dig_P9 * (int32_t)((p_q * p_q) >> 13)) >> 12;
    int32_t v2 = ((int32_t)(p >> 2) * (int32_t)cal->dig_P8) >> 13;
    int32_t corr = 0L, res = 0L;
    if (!bmp_add_i32_ok(v1, v2, &corr)) return 0UL;
    if (!bmp_add_i32_ok(corr, (int32_t)cal->dig_P7, &corr)) return 0UL;
    if (!bmp_add_i32_ok((int32_t)p, corr >> 4, &res)) return 0UL;
    return (res > 0L) ? (uint32_t)res : 0UL;
}

static bool bmp_p_inputs_valid(const bmp280_cal_t *cal, int32_t adc_p, int32_t t_fine) {
    if (!cal || cal->dig_P1 == 0U) return false;
    if (t_fine < -220000L || t_fine > 460000L) return false;
    return adc_p >= 0L && adc_p <= 0xFFFFFL;
}

uint32_t bmp280_comp_p(const bmp280_cal_t *cal, int32_t adc_p, int32_t t_fine) {
    if (!bmp_p_inputs_valid(cal, adc_p, t_fine)) return 0UL;

    int32_t v1_arg = (t_fine >> 1) - 64000L;
    int32_t v1_q = v1_arg >> 2;
    int32_t v1 = 0L, v2 = 0L, p_raw = 0L;
    if (!bmp_comp_p_v2(cal, v1_arg, v1_q, &v2)) return 0UL;
    if (!bmp_comp_p_v1(cal, v1_arg, v1_q, &v1)) return 0UL;
    if (!bmp_add_i32_ok(1048576L - adc_p, -(v2 >> 12), &p_raw)) return 0UL;
    if (p_raw <= 0L || p_raw > 1374389L) return 0UL;

    uint32_t p = (uint32_t)p_raw * 3125UL;
    p = (p < 0x80000000UL) ? ((p << 1) / (uint32_t)v1) : ((p / (uint32_t)v1) * 2UL);
    if (p > 180000UL) return 0UL;
    return bmp_comp_p_polish(cal, p);
}

static void bmp280_reset_reinit(bmp280_ctx_t *b, bool flip_addr) {
    b->ready = false;
    b->fault = true;
    b->err_streak = 0;
    win16_reset(&b->win_t, true);
    win32_reset(&b->win_p, true);
    if (flip_addr) {
        b->addr = (b->addr == BMP280_ADDR_PRI) ? BMP280_ADDR_SEC : BMP280_ADDR_PRI;
    }
    b->need_reinit = true;
}

static void bmp280_fail(bmp280_ctx_t *b) {
    if (++b->err_streak >= BMP280_MAX_ERR) {
        bmp280_reset_reinit(b, true);
    } else {
        b->ready = false;
        b->fault = true;
        win16_reset(&b->win_t, true);
        win32_reset(&b->win_p, true);
        b->need_reinit = true;
    }
}

static void bmp280_record_sample_err(bmp280_ctx_t *b) {
    if (++b->err_streak >= BMP280_MAX_ERR) {
        bmp280_reset_reinit(b, false);
    }
}

void bmp280_on_bus_timeout(bmp280_ctx_t *b) {
    bmp280_fail(b);
    b->state = BMP_IDLE;
}

static void bmp280_accept_sample(bmp280_ctx_t *b, uint16_t t_off, uint32_t p_pa) {
    bool spike = false;
    if (!win16_win32_pair_push(&b->win_t, t_off, BMP280_MAX_JUMP_T,
                               &b->win_p, p_pa, BMP280_MAX_JUMP_P_PA, &spike)) {
        if (spike) bmp280_record_sample_err(b);
        return;
    }

    b->err_streak = 0;
    b->fault = false;
}

static bool bmp280_raw_adc_valid(uint32_t adc_p, uint32_t adc_t) {
    return adc_p != 0x80000UL && adc_t != 0x80000UL && adc_p != 0UL && adc_t != 0UL;
}

static bool bmp280_comp_valid(int32_t t_off_s, uint32_t p_pa) {
    return t_off_s >= (int32_t)BMP_T_MIN_OFF && t_off_s <= (int32_t)BMP_T_MAX_OFF &&
           p_pa >= BMP_P_MIN_PA && p_pa <= BMP_P_MAX_PA;
}

static void bmp280_decode_frame(bmp280_ctx_t *b) {
    if (twi_has_error()) {
        bmp280_record_sample_err(b);
        return;
    }

    uint32_t adc_p = ((uint32_t)b->io[0] << 12) | ((uint32_t)b->io[1] << 4) | (b->io[2] >> 4);
    uint32_t adc_t = ((uint32_t)b->io[3] << 12) | ((uint32_t)b->io[4] << 4) | (b->io[5] >> 4);
    if (!bmp280_raw_adc_valid(adc_p, adc_t)) {
        bmp280_record_sample_err(b);
        return;
    }

    int32_t t_fine = 0;
    int32_t t_off_s = bmp280_comp_t(&b->cal, (int32_t)adc_t, &t_fine) + (int32_t)T_OFFSET_C100;
    uint32_t p_pa = bmp280_comp_p(&b->cal, (int32_t)adc_p, t_fine);
    if (!bmp280_comp_valid(t_off_s, p_pa)) {
        bmp280_record_sample_err(b);
        return;
    }

    bmp280_accept_sample(b, (uint16_t)t_off_s, p_pa);
}

static void bmp280_step_idle(bmp280_ctx_t *b, uint32_t now) {
    if (b->need_reinit) {
        if ((now - b->t_mark) < 250UL) return;
        b->io[0] = BMP280_REG_RESET;
        b->io[1] = BMP280_CMD_RESET;
        if (!twi_acquire(TWI_OWNER_BMP280, b->addr, b->io, 2U, false, now)) return;
        b->ready = false;
        b->need_reinit = false;
        b->t_mark = now;
        b->state = BMP_RST_TX;
        return;
    }

    if ((now - b->t_mark) < BMP280_SAMPLE_MS) return;
    b->io[0] = BMP280_REG_CTRL;
    b->io[1] = BMP280_CTRL_FORCE;
    if (!twi_acquire(TWI_OWNER_BMP280, b->addr, b->io, 2U, false, now)) return;
    b->t_mark = now;
    b->state = BMP_FORCE_TX;
}

static void bmp280_step_wait(bmp280_ctx_t *b, uint32_t now) {
    uint32_t elapsed = now - b->t_mark;
    if (b->state == BMP_RST_WAIT && elapsed >= 4UL) {
        b->io[0] = BMP280_REG_ID;
        if (twi_acquire(TWI_OWNER_BMP280, b->addr, b->io, 1U, false, now)) {
            b->state = BMP_ID_TX;
        } else if (elapsed >= 104UL) {
            bmp280_fail(b);
            b->state = BMP_IDLE;
        }
    } else if (b->state == BMP_MEAS_WAIT && elapsed >= BMP280_CONV_MS) {
        b->io[0] = BMP280_REG_DATA;
        if (twi_acquire(TWI_OWNER_BMP280, b->addr, b->io, 1U, false, now)) {
            b->state = BMP_DATA_TX;
        } else if (elapsed >= (BMP280_CONV_MS + 100UL)) {
            bmp280_fail(b);
            b->state = BMP_IDLE;
        }
    }
}

static void bmp280_start_reg_read(bmp280_ctx_t *b, uint8_t len, uint8_t next_state, uint32_t now) {
    if (twi_acquire(TWI_OWNER_BMP280, b->addr, b->io, len, true, now)) {
        b->state = next_state;
    } else {
        bmp280_fail(b);
        b->state = BMP_IDLE;
    }
}

static void bmp280_start_reg_addr(bmp280_ctx_t *b, uint8_t reg, uint8_t next_state, uint32_t now) {
    b->io[0] = reg;
    if (twi_acquire(TWI_OWNER_BMP280, b->addr, b->io, 1U, false, now)) {
        b->state = next_state;
    } else {
        bmp280_fail(b);
        b->state = BMP_IDLE;
    }
}

static void bmp280_step_init_bus(bmp280_ctx_t *b, uint32_t now) {
    if (twi_has_error()) { bmp280_fail(b); b->state = BMP_IDLE; return; }

    if (b->state == BMP_RST_TX) {
        b->t_mark = now;
        b->state = BMP_RST_WAIT;
    } else if (b->state == BMP_ID_TX) {
        bmp280_start_reg_read(b, 1U, BMP_ID_RX, now);
    } else if (b->state == BMP_ID_RX) {
        if (b->io[0] != BMP280_CHIP_ID) { bmp280_fail(b); b->state = BMP_IDLE; return; }
        bmp280_start_reg_addr(b, BMP280_REG_STATUS, BMP_STAT_TX, now);
    } else if (b->state == BMP_STAT_TX) {
        bmp280_start_reg_read(b, 1U, BMP_STAT_RX, now);
    } else if (b->state == BMP_STAT_RX) {
        if (b->io[0] & 0x01U) {
            bmp280_record_sample_err(b);
            b->t_mark = now;
            b->state = b->need_reinit ? BMP_IDLE : BMP_RST_WAIT;
            return;
        }
        bmp280_start_reg_addr(b, BMP280_REG_CAL, BMP_CAL1_TX, now);
    }
}

static bool bmp280_cal_valid(const bmp280_cal_t *c) {
    return c->dig_T1 != 0U && c->dig_T1 != 0xFFFFU &&
           c->dig_P1 != 0U && c->dig_P1 != 0xFFFFU;
}

static void bmp280_on_cal2_rx(bmp280_ctx_t *b, uint32_t now) {
    bmp280_unpack_cal2(&b->cal, b->io);
    if (!bmp280_cal_valid(&b->cal)) {
        bmp280_fail(b);
        b->state = BMP_IDLE;
        return;
    }
    b->io[0] = BMP280_REG_CONFIG; b->io[1] = BMP280_CFG_IIR16;
    b->io[2] = BMP280_REG_CTRL;   b->io[3] = BMP280_CTRL_SLEEP;
    if (twi_acquire(TWI_OWNER_BMP280, b->addr, b->io, 4U, false, now)) {
        b->state = BMP_CFG_TX;
    } else {
        bmp280_fail(b);
        b->state = BMP_IDLE;
    }
}

static void bmp280_step_cal_bus(bmp280_ctx_t *b, uint32_t now) {
    if (b->state == BMP_CAL1_TX) {
        bmp280_start_reg_read(b, 12U, BMP_CAL1_RX, now);
    } else if (b->state == BMP_CAL1_RX) {
        bmp280_unpack_cal1(&b->cal, b->io);
        bmp280_start_reg_addr(b, BMP280_REG_CAL2, BMP_CAL2_TX, now);
    } else if (b->state == BMP_CAL2_TX) {
        bmp280_start_reg_read(b, 12U, BMP_CAL2_RX, now);
    } else {
        bmp280_on_cal2_rx(b, now);
    }
}

static void bmp280_step_run_bus(bmp280_ctx_t *b, uint32_t now) {
    if (twi_has_error()) { bmp280_fail(b); b->state = BMP_IDLE; return; }

    if (b->state <= BMP_CAL2_RX) {
        bmp280_step_cal_bus(b, now);
    } else if (b->state == BMP_CFG_TX) {
        b->ready = true; b->fault = false; b->err_streak = 0;
        b->t_mark = now - BMP280_SAMPLE_MS; b->state = BMP_IDLE;
    } else if (b->state == BMP_FORCE_TX) {
        b->t_mark = now;
        b->state = BMP_MEAS_WAIT;
    } else if (b->state == BMP_DATA_TX) {
        bmp280_start_reg_read(b, 6U, BMP_DATA_RX, now);
    } else if (b->state == BMP_DATA_RX) {
        bmp280_decode_frame(b); b->state = BMP_IDLE;
    }
}

void bmp280_poll(bmp280_ctx_t *b, uint32_t now) {
    if (b->state == BMP_IDLE) { bmp280_step_idle(b, now); return; }
    if (b->state == BMP_RST_WAIT || b->state == BMP_MEAS_WAIT) {
        bmp280_step_wait(b, now);
        return;
    }
    if (twi_is_busy()) return;
    twi_release(TWI_OWNER_BMP280);
    if (b->state <= BMP_STAT_RX) bmp280_step_init_bus(b, now);
    else bmp280_step_run_bus(b, now);
}

void bmp280_finish_window(bmp280_ctx_t *b, uint32_t now) {
    if ((now - b->stat_epoch_ms) >= DAY_MS) {
        b->stat_cnt = 0;
        b->stat_epoch_ms = now;
    }
    bool ok_t = b->ready && win16_finish(&b->win_t, &b->live_t);
    bool ok_p = b->ready && win32_finish(&b->win_p, &b->live_p);
    if (ok_t && ok_p) {
        if (b->stat_cnt == UINT16_MAX) b->stat_cnt = 0U;
        b->live_alt = pressure_pa_to_alt_dm(b->live_p);
        b->live_valid = true;
        stat16_push(&b->st_t,   b->live_t,   b->stat_cnt);
        stat32_push(&b->st_p,   b->live_p,   b->stat_cnt);
        stat32_push(&b->st_alt, b->live_alt, b->stat_cnt);
        b->stat_cnt++;
    } else {
        b->live_valid = false;
    }
}
