#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "bmp280.h"
#include "config.h"
#include "ds18b20.h"
#include "ina3221.h"
#include "led.h"
#include "probe.h"
#include "rain.h"
#include "sampler.h"
#include "sht40.h"
#include "uart.h"
#include "ultrasonic.h"

/* Virtual TWI (I2C) slave bus simulator when mock_twi_enabled == true */
#define MOCK_BMP_REG_CAL    0x88U
#define MOCK_BMP_REG_CAL2   0x94U
#define MOCK_BMP_REG_ID     0xD0U
#define MOCK_BMP_REG_STATUS 0xF3U
#define MOCK_BMP_REG_DATA   0xF7U

#define MOCK_INA_REG_MASK   0x0FU
#define MOCK_INA_REG_MFG_ID 0xFEU
#define MOCK_INA_REG_DIE_ID 0xFFU
#define MOCK_INA_MFG_ID     0x5449U
#define MOCK_INA_DIE_ID     0x3220U

static bool    mock_twi_enabled = false;
static bool    mock_twi_err = false;
static bool    mock_twi_busy = false;
static uint8_t mock_bmp_addr = BMP280_ADDR_PRI;
static bool    mock_bmp_bad_cal = false;
static uint8_t mock_bmp_reg = 0U;
static uint8_t mock_ina_addr = INA3221_ADDR_BASE;
static uint8_t mock_ina_reg = 0U;
static bool    mock_ina_cvrf_zero_once = false;
static bool    mock_ina_bad_ch1 = false;
static uint8_t mock_sht_cmd = SHT40_CMD_MEAS;
static bool    mock_sht_wet = false;

static void mock_put_le16(uint8_t *dst, uint16_t v) {
    dst[0] = (uint8_t)(v & 0xFFU);
    dst[1] = (uint8_t)(v >> 8);
}

static void mock_put_be16(uint8_t *dst, uint16_t v) {
    dst[0] = (uint8_t)(v >> 8);
    dst[1] = (uint8_t)(v & 0xFFU);
}

static void mock_sht40_read(uint8_t *buf, uint8_t len) {
    if (len < 6U) return;
    // raw_t = 0x6666 -> 45.00 C (~65.00 off? exact: 25.00 C = 8000 off), raw_rh = 0x7EB8 (~55.0% RH)
    uint16_t raw_t  = 0x6666U;
    uint16_t raw_rh = (mock_sht_cmd == SHT40_CMD_HEAT) ? 0x9000U
                    : (mock_sht_wet ? 0xEC00U : 0x7EB8U);
    mock_put_be16(&buf[0], raw_t);
    buf[2] = crc8_sensirion(&buf[0], 2U);
    mock_put_be16(&buf[3], raw_rh);
    buf[5] = crc8_sensirion(&buf[3], 2U);
}

static void mock_bmp280_fill_cal(uint8_t *buf) {
    // Official Bosch BMP280 datasheet calibration vector
    uint16_t cal_u16[12] = {
        mock_bmp_bad_cal ? 0xFFFFU : 27504U, (uint16_t)26435, (uint16_t)-1000,
        mock_bmp_bad_cal ? 0U : 36477U, (uint16_t)-10685, (uint16_t)3024,
        (uint16_t)2855, (uint16_t)140, (uint16_t)-7,
        (uint16_t)15500, (uint16_t)-14600, (uint16_t)6000
    };
    for (uint8_t i = 0U; i < 12U; i++) {
        mock_put_le16(&buf[i * 2U], cal_u16[i]);
    }
}

static bool mock_bmp280_read(uint8_t *buf, uint8_t len) {
    if (mock_bmp_reg == MOCK_BMP_REG_ID && len >= 1U) {
        buf[0] = BMP280_CHIP_ID;
        return true;
    }
    if (mock_bmp_reg == MOCK_BMP_REG_STATUS && len >= 1U) {
        buf[0] = 0x00U;
        return true;
    }
    if (mock_bmp_reg == MOCK_BMP_REG_CAL && len >= 12U) {
        uint8_t full[24];
        mock_bmp280_fill_cal(full);
        memcpy(buf, full, (len <= 24U) ? len : 24U);
        return true;
    }
    if (mock_bmp_reg == MOCK_BMP_REG_CAL2 && len >= 12U) {
        uint8_t full[24];
        mock_bmp280_fill_cal(full);
        memcpy(buf, &full[12], 12U);
        return true;
    }
    if (mock_bmp_reg == MOCK_BMP_REG_DATA && len >= 6U) {
        // adc_p = 415148 (0x655AC -> <<4 = 0x655AC0), adc_t = 519888 (0x7EED0 -> <<4 = 0x7EED00)
        buf[0] = 0x65U; buf[1] = 0x5AU; buf[2] = 0xC0U;
        buf[3] = 0x7EU; buf[4] = 0xEDU; buf[5] = 0x00U;
        return true;
    }
    return false;
}

static bool mock_ina3221_read(uint8_t *buf, uint8_t len) {
    if (len < 2U) return false;
    if (mock_ina_reg == MOCK_INA_REG_MFG_ID) { mock_put_be16(buf, MOCK_INA_MFG_ID); return true; }
    if (mock_ina_reg == MOCK_INA_REG_DIE_ID) { mock_put_be16(buf, MOCK_INA_DIE_ID); return true; }
    if (mock_ina_reg == MOCK_INA_REG_MASK) {
        uint16_t mask = mock_ina_cvrf_zero_once ? 0x0000U : 0x0001U;
        mock_ina_cvrf_zero_once = false;
        mock_put_be16(buf, mask);
        return true;
    }
    if (mock_ina_reg == 0x01U || mock_ina_reg == 0x03U || mock_ina_reg == 0x05U) {
        // sh = 1050 << 3 = 0x20D0 (42.0 mV across 100 mOhm -> 420.0 mA)
        uint16_t raw = (uint16_t)(1050U << 3);
        if (mock_ina_bad_ch1 && mock_ina_reg == 0x01U) raw |= 0x0001U;
        mock_put_be16(buf, raw);
        return true;
    }
    if (mock_ina_reg == 0x02U || mock_ina_reg == 0x04U || mock_ina_reg == 0x06U) {
        // bus = 625 << 3 = 0x1388 (5000 mV)
        mock_put_be16(buf, (uint16_t)(625U << 3));
        return true;
    }
    return false;
}

bool twi_acquire(uint8_t owner, uint8_t addr, uint8_t *buf, uint8_t len,
                 bool is_read, uint32_t now) {
    (void)owner; (void)now;
    if (!mock_twi_enabled || mock_twi_busy) return false;
    if (mock_twi_err) return true;
    if (!is_read) {
        if (addr == SHT40_ADDR && len >= 1U) mock_sht_cmd = buf[0];
        else if (addr == mock_bmp_addr && len == 1U) mock_bmp_reg = buf[0];
        else if (addr == mock_ina_addr && len == 1U) mock_ina_reg = buf[0];
        return true;
    }
    if (addr == SHT40_ADDR) { mock_sht40_read(buf, len); return true; }
    if (addr == mock_bmp_addr) { return mock_bmp280_read(buf, len); }
    if (addr == mock_ina_addr) { return mock_ina3221_read(buf, len); }
    return true;
}
void twi_release(uint8_t owner) { (void)owner; }
bool twi_is_busy(void) { return mock_twi_enabled && mock_twi_busy; }
bool twi_has_error(void) { return mock_twi_enabled && mock_twi_err; }

static void test_probes_raw(void) {
    assert(probe_adc_to_mv(0U) == 0U);
    assert(probe_adc_to_mv(1023U) == 5000U);
    assert(probe_adc_to_mv(512U) == 2502U);

    // Dry / open & short probes -> 0 Ohm
    assert(probe_calc_r1_ohm(1023U, 0U, 1023U, 0U) == 0U);
    assert(probe_calc_r1_ohm(5U, 5U, 1018U, 1018U) == 0U);

    // Symmetric biphasic bridge with R_water = 450 Ohm
    uint16_t r1 = probe_calc_r1_ohm(346U, 48U, 975U, 677U);
    assert(r1 >= 449U && r1 <= 452U);

    probe_ctx_t prb;
    probe_init(&prb, 1000UL);

    bool spike = false;
    uint16_t probe_vals[PROBE_LEVEL_COUNT] = {300U, 310U, 320U, 1018U, 1020U};
    for (uint8_t ch = 0U; ch < PROBE_LEVEL_COUNT; ch++) {
        uint16_t low_out = (uint16_t)(probe_vals[ch] - 200U);
        uint16_t high_out = (probe_vals[ch] + 200U <= 1023U) ? (uint16_t)(probe_vals[ch] + 200U) : 1023U;
        assert(win16_meta_push(&prb.ch[ch].win_adc_meta, prb.ch[ch].win_adc_buf, low_out, PROBE_MAX_JUMP_ADC, &spike));
        for (uint8_t k = 0U; k < 5U; k++) {
            assert(win16_meta_push(&prb.ch[ch].win_adc_meta, prb.ch[ch].win_adc_buf, probe_vals[ch], PROBE_MAX_JUMP_ADC, &spike));
        }
        assert(win16_meta_push(&prb.ch[ch].win_adc_meta, prb.ch[ch].win_adc_buf, high_out, PROBE_MAX_JUMP_ADC, &spike));
    }
    for (uint8_t ch = 0U; ch < PROBE_LEVEL_COUNT; ch++) {
        uint16_t r_val = (ch == 4U) ? 25000U : (uint16_t)(450U + ch * 30U);
        for (uint8_t i = 0U; i < PROBE_WIN_CAP; i++) {
            assert(win16_meta_push(&prb.ch[ch].win_r_meta, prb.ch[ch].win_r_buf, r_val, PROBE_R_JUMP_OHM, &spike));
        }
    }
    for (uint8_t a = 0U; a < PROBE_ADJ_COUNT; a++) {
        uint16_t ra_val = (uint16_t)(700U + a * 50U);
        for (uint8_t i = 0U; i < PROBE_WIN_CAP; i++) {
            assert(win16_meta_push(&prb.adj[a].win_r_meta, prb.adj[a].win_r_buf, ra_val, PROBE_R_JUMP_OHM, &spike));
        }
    }
    probe_finish_window(&prb);
    assert(prb.ch[0].live_valid && prb.ch[0].live_adc == 300U);
    assert(prb.ch[4].live_valid && prb.ch[4].live_adc == 1020U);
    assert(prb.ch[0].r_valid && prb.ch[0].live_r_ohm == 450U);
    assert(prb.ch[1].r_valid && prb.ch[1].live_r_ohm == 480U);
    assert(prb.ch[2].r_valid && prb.ch[2].live_r_ohm == 510U);
    assert(prb.ch[3].r_valid && prb.ch[3].live_r_ohm == 540U);
    assert(prb.ch[4].r_valid && prb.ch[4].live_r_ohm == 25000U);
    assert(prb.adj[0].r_valid && prb.adj[0].live_r_ohm == 700U);
    assert(prb.adj[3].r_valid && prb.adj[3].live_r_ohm == 850U);

    // Verify 9-step (P0-P1..P0-P5 + P1-P2..P4-P5) burst sweep completes cleanly and flips polarity
    uint32_t sweep_t = 10000UL;
    assert(!probe_poll(&prb, sweep_t));
    assert(prb.burst_active && prb.step_idx == 0U);
    for (uint8_t step = 0U; step < (PROBE_LEVEL_COUNT + PROBE_ADJ_COUNT - 1U); step++) {
        sweep_t += PROBE_STEP_MS;
        assert(!probe_poll(&prb, sweep_t));
    }
    sweep_t += PROBE_STEP_MS;
    assert(probe_poll(&prb, sweep_t));
    assert(!prb.burst_active && prb.polarity_flip);
}

static void test_rain_sensor(void) {
    assert(rain_adc_to_mv(0U) == 0U);
    assert(rain_adc_to_mv(1023U) == 5000U);
    assert(rain_adc_to_mv(2046U) == 5000U); // Clamped to 10-bit max
    assert(rain_adc_to_mv(512U) == 2502U);

    rain_ctx_t r;
    rain_init(&r, 1000UL);
    assert(!r.live_valid);
    assert(!r.fault);

    rain_finish_window(&r);
    assert(!r.live_valid);

    // Populate 8 burst samples with 2 low and 2 high outliers -> 25% trimmed mean = 600
    bool spike = false;
    for (uint8_t i = 0U; i < 2U; i++) assert(win16_push(&r.win_adc, 350U, RAIN_MAX_JUMP_ADC, &spike));
    for (uint8_t i = 0U; i < 4U; i++) assert(win16_push(&r.win_adc, 600U, RAIN_MAX_JUMP_ADC, &spike));
    for (uint8_t i = 0U; i < 2U; i++) assert(win16_push(&r.win_adc, 850U, RAIN_MAX_JUMP_ADC, &spike));
    rain_finish_window(&r);
    assert(r.live_valid);
    assert(r.live_adc == 600U);
    assert(r.live_mv == rain_adc_to_mv(600U));
    assert(udiv16_round(100UL, 0U) == 0U);
    assert(udiv32_round(100UL, 0U) == 0UL);
}

static bool feed_usonic_mm(ultrasonic_ctx_t *u, uint16_t mm, uint32_t now) {
    uint8_t h = (uint8_t)(mm >> 8);
    uint8_t l = (uint8_t)(mm & 0xFFU);
    uint8_t sum = (uint8_t)(USONIC_HDR_BYTE + h + l);
    (void)ultrasonic_feed_byte(u, USONIC_HDR_BYTE, now);
    (void)ultrasonic_feed_byte(u, h, now);
    (void)ultrasonic_feed_byte(u, l, now);
    return ultrasonic_feed_byte(u, sum, now);
}

static void test_ultrasonic_sensor(void) {
    // 1. Direct 4-byte frame parser: valid, checksum error, and physical range bounds
    uint16_t mm = 0U;
    const uint8_t ok_a02[4] = {0xFFU, 0x07U, 0xA1U, 0xA7U}; // 1953 mm (datasheet vector)
    const uint8_t ok_min[4] = {0xFFU, 0x00U, 0x14U, 0x13U}; // 20 mm lower bound
    const uint8_t ok_max[4] = {0xFFU, 0x11U, 0x94U, 0xA4U}; // 4500 mm upper bound
    const uint8_t bad_sum[4] = {0xFFU, 0x07U, 0xA1U, 0xA8U};
    const uint8_t bad_hdr[4] = {0xFEU, 0x07U, 0xA1U, 0xA6U};
    const uint8_t too_low[4] = {0xFFU, 0x00U, 0x13U, 0x12U}; // 19 mm < 20 mm
    const uint8_t too_hi[4]  = {0xFFU, 0x11U, 0x95U, 0xA5U}; // 4501 mm > 4500 mm
    assert(ultrasonic_parse_frame(ok_a02, &mm) && mm == 1953U);
    assert(ultrasonic_parse_frame(ok_min, &mm) && mm == 20U);
    assert(ultrasonic_parse_frame(ok_max, &mm) && mm == 4500U);
    assert(!ultrasonic_parse_frame(bad_sum, &mm));
    assert(!ultrasonic_parse_frame(bad_hdr, &mm));
    assert(!ultrasonic_parse_frame(too_low, &mm));
    assert(!ultrasonic_parse_frame(too_hi, &mm));

    // 2. Sliding 0xFF resync on noise + embedded 0xFF in DATA_L (255 mm = FF 00 FF FE)
    ultrasonic_ctx_t u;
    ultrasonic_init(&u, 1000UL);
    assert(!u.live_valid && !u.fault);
    assert(!ultrasonic_feed_byte(&u, 0x12U, 1000UL));
    assert(!ultrasonic_feed_byte(&u, 0xFFU, 1000UL)); // Spurious 0xFF before real frame
    assert(feed_usonic_mm(&u, 255U, 1000UL));
    assert(u.win_mm.meta.cnt == 1U && u.win_mm.buf[0] == 255U);

    // 3. Out-of-range (< 20 mm and > 4500 mm) and bad checksum rejected before win16_t
    assert(!feed_usonic_mm(&u, 0U, 1500UL));
    assert(!feed_usonic_mm(&u, 19U, 2000UL));
    assert(!feed_usonic_mm(&u, 4501U, 2500UL));
    assert(!feed_usonic_mm(&u, 65535U, 3000UL));
    assert(u.win_mm.meta.cnt == 1U);

    // 4. 8-sample 25% IQR trimmed mean + slew-rate spike rejection + 24h rolling stats
    ultrasonic_init(&u, 1000UL);
    const uint16_t vals[8] = {900U, 910U, 1000U, 1002U, 1004U, 1006U, 1100U, 1110U};
    uint32_t t = 1000UL;
    for (uint8_t i = 0U; i < 8U; i++) {
        if (i == 3U) {
            // Inject > 250 mm acoustic multipath spike; must be rejected without entering win_mm
            assert(feed_usonic_mm(&u, 2200U, t));
            t += 500UL;
        }
        assert(feed_usonic_mm(&u, vals[i], t));
        t += 500UL;
    }
    assert(u.win_mm.meta.cnt == 8U);
    ultrasonic_finish_window(&u, t);
    assert(u.live_valid && !u.fault);
    assert(u.live_mm == 1003U); // Trims {900, 910} & {1100, 1110}; avg(1000,1002,1004,1006) = 1003
    assert(u.stat_cnt == 1U && u.st_mm.min == 1003U && u.st_mm.max == 1003U);

    // Second window at 1200 mm updates O(1) 24h min/max/avg
    for (uint8_t i = 0U; i < 4U; i++) {
        assert(feed_usonic_mm(&u, 1200U, t));
        t += 500UL;
    }
    ultrasonic_finish_window(&u, t);
    assert(u.live_valid && u.live_mm == 1200U);
    assert(u.stat_cnt == 2U && u.st_mm.min == 1003U && u.st_mm.max == 1200U);
    assert(udiv16_round(u.st_mm.sum, u.stat_cnt) == 1102U);

    // 5. RX silence timeout (> 2000 ms) isolates fault & clears live_valid without hanging
    uint32_t t_silent = u.last_valid_ms + USONIC_TIMEOUT_MS + 1UL;
    ultrasonic_poll(&u, t_silent);
    assert(u.fault && !u.live_valid && u.win_mm.meta.cnt == 0U);
    ultrasonic_finish_window(&u, t_silent + 500UL);
    assert(u.fault && !u.live_valid);

    // 6. Auto-recovery once valid frames return + err_streak fault trigger
    t = t_silent + 1000UL;
    for (uint8_t i = 0U; i < USONIC_MIN_VALID; i++) {
        assert(feed_usonic_mm(&u, 1500U, t));
        t += 500UL;
    }
    assert(!u.fault);
    ultrasonic_finish_window(&u, t);
    assert(u.live_valid && u.live_mm == 1500U);

    for (uint8_t i = 0U; i < USONIC_MAX_ERR; i++) {
        assert(!feed_usonic_mm(&u, 10U, t));
        t += 100UL;
    }
    assert(u.fault && !u.live_valid);

    // 7. 24h stats reset at DAY_MS
    t += DAY_MS;
    for (uint8_t i = 0U; i < USONIC_MIN_VALID; i++) {
        assert(feed_usonic_mm(&u, 800U, t));
        t += 500UL;
    }
    ultrasonic_finish_window(&u, t);
    assert(u.live_valid && u.stat_cnt == 1U && u.st_mm.min == 800U && u.st_mm.max == 800U);

    // 8. 10,000-byte adversarial stream fuzz against ultrasonic_feed_byte()
    uint32_t seed = 0xA0277001UL;
    for (uint32_t i = 0U; i < 10000UL; i++) {
        seed = seed * 1664525UL + 1013904223UL;
        (void)ultrasonic_feed_byte(&u, (uint8_t)(seed >> 24), t + i);
    }
}

static void test_multi_rate_windows_and_sensors(void) {
    // 1. DS18B20 3-sample median-of-3 & 2-sample fallback
    win16_t w_ds;
    win16_init(&w_ds, DS18B20_WIN_CAP, DS18B20_MIN_VALID);
    bool spike = false;
    assert(win16_push(&w_ds, 7900U, MAX_JUMP_T, &spike));
    assert(win16_push(&w_ds, 8200U, MAX_JUMP_T, &spike));
    assert(win16_push(&w_ds, 7910U, MAX_JUMP_T, &spike));
    uint16_t ds_live = 0U;
    assert(win16_finish(&w_ds, &ds_live));
    assert(ds_live == 7910U);

    assert(win16_push(&w_ds, 7900U, MAX_JUMP_T, &spike));
    assert(win16_push(&w_ds, 7920U, MAX_JUMP_T, &spike));
    assert(win16_finish(&w_ds, &ds_live));
    assert(ds_live == 7910U);

    // 2. SHT40 & CPU temp 8-sample 25% IQR trimmed mean (drops 2 low + 2 high)
    win16_t w8;
    win16_init(&w8, SHT40_WIN_CAP, SHT40_MIN_VALID);
    uint16_t s8[8] = {7700U, 7710U, 7900U, 7902U, 7904U, 7906U, 8100U, 8110U};
    for (uint8_t i = 0U; i < 8U; i++) assert(win16_push(&w8, s8[i], SHT40_MAX_JUMP_T, &spike));
    uint16_t live8 = 0U;
    assert(win16_finish(&w8, &live8));
    assert(live8 == 7903U);

    // 3. BMP280 8-sample 25% IQR trimmed mean + monotonic ISA altitude derivation
    bmp280_ctx_t bmp;
    bmp280_init(&bmp, 1000UL);
    bmp.ready = true;
    for (uint8_t i = 0U; i < 2U; i++) {
        assert(win16_push(&bmp.win_t, 7850U, BMP280_MAX_JUMP_T, &spike));
        assert(win32_push(&bmp.win_p, 101200UL, BMP280_MAX_JUMP_P_PA, &spike));
    }
    for (uint8_t i = 0U; i < 4U; i++) {
        assert(win16_push(&bmp.win_t, 7935U, BMP280_MAX_JUMP_T, &spike));
        assert(win32_push(&bmp.win_p, 101325UL, BMP280_MAX_JUMP_P_PA, &spike));
    }
    for (uint8_t i = 0U; i < 2U; i++) {
        assert(win16_push(&bmp.win_t, 8010U, BMP280_MAX_JUMP_T, &spike));
        assert(win32_push(&bmp.win_p, 101440UL, BMP280_MAX_JUMP_P_PA, &spike));
    }
    bmp280_finish_window(&bmp, 5000UL);
    assert(bmp.live_valid);
    assert(bmp.live_t == 7935U);
    assert(bmp.live_p == 101325UL);
    assert(bmp.live_alt == pressure_pa_to_alt_dm(101325UL));

    // 4. INA3221 8-burst channel windowing & power math
    ina3221_ctx_t ina;
    ina3221_init(&ina, 1000UL);
    ina.ready = true;
    uint16_t sv_bias = (uint16_t)((uint16_t)4200 ^ 0x8000U);
    for (uint8_t i = 0U; i < 8U; i++) {
        assert(win16_push(&ina.ch[0].win_v, 5000U, MAX_JUMP_VBUS_MV, &spike));
        assert(win16_push(&ina.ch[0].win_sv_bias, sv_bias, MAX_JUMP_SH_10UV, &spike));
    }
    ina3221_finish_window(&ina);
    assert(ina.ch[0].live_valid);
    assert(ina.ch[0].live_v_mv == 5000U);
    assert(ina.ch[0].live_sv_10uv == 4200);
    assert(ina.ch[0].live_i_0p1ma == 4200L);
    assert(ina.ch[0].live_w_mw == 2100L);
}

static void test_sampler_math_and_windows(void) {
    for (uint32_t raw = 0; raw <= 65535UL; raw++) {
        uint16_t got_t = scale_sht40((uint16_t)raw, 17500U);
        uint16_t exp_t = (uint16_t)((17500ULL * raw + 32767ULL) / 65535ULL);
        assert(got_t == exp_t);

        uint16_t got_rh = scale_sht40((uint16_t)raw, 12500U);
        uint16_t exp_rh = (uint16_t)((12500ULL * raw + 32767ULL) / 65535ULL);
        assert(got_rh == exp_rh);
    }

    assert(ds18b20_raw_to_off(-880) == 0U);
    assert(ds18b20_raw_to_off(0) == 5500U);
    assert(ds18b20_raw_to_off(2000) == 18000U);

    for (uint32_t p = 70000UL; p <= 110000UL; p += 37UL) {
        double exact_m = 44330.0 * (1.0 - pow((double)p / 101325.0, 1.0 / 5.255));
        double got_m = ((double)pressure_pa_to_alt_dm(p) - (double)ALT_OFFSET_DM) / 10.0;
        assert(fabs(exact_m - got_m) < 0.35);
    }

    int16_t sv_samples[4] = {-15000, -102, -98, 12000};
    assert(midmean_i16(sv_samples, 4U) == -100);

    win16_t w;
    memset(&w, 0, sizeof(w));
    bool fault = false;
    assert(win16_push(&w, 5000U, 800U, &fault));
    assert(!win16_push(&w, 9000U, 800U, &fault));
    assert(!fault);
    assert(win16_push(&w, 5010U, 800U, &fault));
    assert(win16_push(&w, 5020U, 800U, &fault));
    uint16_t live = 0;
    assert(win16_finish(&w, &live));
    assert(live == 5010U);
}

static void test_crc_and_config(void) {
    uint8_t sht_vec[2] = {0xBE, 0xEF};
    assert(crc8_sensirion(sht_vec, 2U) == 0x92U);

    uint8_t ds_rom[7] = {0x28, 0xFF, 0x64, 0x1E, 0x82, 0x16, 0x03};
    uint8_t c1 = crc8_maxim(ds_rom, 7U);
    uint8_t full_rom[8] = {0x28, 0xFF, 0x64, 0x1E, 0x82, 0x16, 0x03, c1};
    assert(crc8_maxim(full_rom, 8U) == 0x00U);

    uint8_t rom[8];
    const uint8_t exp_water[8] = DS18B20_ROM_WATER;
    config_get_ds18b20_rom(DS_SLOT_WATER, rom);
    assert(memcmp(rom, exp_water, 8U) == 0);
    config_get_ds18b20_rom(DS18B20_STATIC_DEVS, rom);
    for (uint8_t i = 0U; i < 8U; i++) assert(rom[i] == 0U);
}

static void step_ds_polls(ds18b20_bus_t *ds, uint32_t *now, uint16_t steps, uint32_t dt_ms) {
    for (uint16_t k = 0U; k < steps; k++) {
        ds18b20_poll(ds, *now);
        *now += dt_ms;
    }
}

static void make_valid_rom(uint8_t b1, uint8_t b2, uint8_t out[8]) {
    out[0] = DS18B20_FAMILY;
    out[1] = b1;
    out[2] = b2;
    out[3] = 0x55U;
    out[4] = 0x00U;
    out[5] = 0x00U;
    out[6] = 0x00U;
    out[7] = crc8_maxim(out, 7U);
}

static int8_t find_dev_by_rom(const ds18b20_bus_t *ds, const uint8_t rom[8]) {
    for (uint8_t i = 0U; i < DS18B20_MAX_DEVS; i++) {
        if (ds->dev[i].enabled && memcmp(ds->dev[i].rom, rom, 8U) == 0) return (int8_t)i;
    }
    return -1;
}

static void test_ds18b20_hotswap_autoscale(void) {
    const uint8_t w_rom[8] = DS18B20_ROM_WATER;
    uint8_t ex1[8], ex2[8], ex3[8], ex4[8], ex5[8], ex6[8], bad_fam[8], bad_crc[8];
    make_valid_rom(0xA1U, 0x01U, ex1);
    make_valid_rom(0xB2U, 0x02U, ex2);
    make_valid_rom(0xC3U, 0x03U, ex3);
    make_valid_rom(0xD4U, 0x04U, ex4);
    make_valid_rom(0xE5U, 0x05U, ex5);
    make_valid_rom(0xF6U, 0x06U, ex6);
    memcpy(bad_fam, ex6, 8U);
    bad_fam[0] = 0x10U;
    bad_fam[7] = crc8_maxim(bad_fam, 7U);
    memcpy(bad_crc, ex6, 8U);
    bad_crc[7] ^= 0xFFU;

    // 1 hardcoded water + 5 auto-detected extra probes (mixed clone 0xFF/0x5F & original 0x7F)
    ds18b20_test_bus_clear(false);
    ds18b20_test_bus_add(w_rom, 427, 0x1FU, false);           // 26.69 C (reconfigs to 12-bit)
    ds18b20_test_bus_add(ex1, 459, 0xFFU, false);             // 28.69 C (clone vendor bits 0xFF)
    ds18b20_test_bus_add(ex2, 444, DS18B20_CFG_12BIT, false); // 27.75 C
    ds18b20_test_bus_add(bad_fam, 320, DS18B20_CFG_12BIT, false);
    ds18b20_test_bus_add(bad_crc, 320, DS18B20_CFG_12BIT, false);
    ds18b20_test_bus_add(ex3, 466, DS18B20_CFG_12BIT, false); // 29.13 C
    ds18b20_test_bus_add(ex4, 480, DS18B20_CFG_12BIT, false); // 30.00 C
    ds18b20_test_bus_add(ex5, 320, DS18B20_CFG_12BIT, false); // 20.00 C

    ds18b20_bus_t ds;
    uint32_t now = 1000UL;
    ds18b20_init(&ds, now);

    // Run 3 sample cycles (~4 s window) including initial 1-Wire SEARCH ROM + 12-bit config
    for (uint8_t s = 0U; s < 3U; s++) {
        step_ds_polls(&ds, &now, 750U, 1UL);   // config + SEARCH ROM + CONVERT_T start
        now += DS18B20_CONV_MS + 5UL;
        step_ds_polls(&ds, &now, 250U, 1UL);   // read all 6 scratchpads
        now += 600UL;
    }
    ds18b20_finish_window(&ds, now);

    bool w_ok = false;
    int16_t w_c100 = ds18b20_get_water_temp_c100(&ds, &w_ok);
    assert(w_ok && w_c100 >= 2668 && w_c100 <= 2670);
    int8_t s_ex1 = find_dev_by_rom(&ds, ex1);
    int8_t s_ex2 = find_dev_by_rom(&ds, ex2);
    int8_t s_ex3 = find_dev_by_rom(&ds, ex3);
    int8_t s_ex4 = find_dev_by_rom(&ds, ex4);
    int8_t s_ex5 = find_dev_by_rom(&ds, ex5);
    assert(s_ex1 >= (int8_t)DS18B20_STATIC_DEVS && ds.dev[s_ex1].live_valid && ds.dev[s_ex1].configured);
    assert(s_ex2 >= (int8_t)DS18B20_STATIC_DEVS && ds.dev[s_ex2].live_valid);
    assert(s_ex3 >= (int8_t)DS18B20_STATIC_DEVS && ds.dev[s_ex3].live_valid);
    assert(s_ex4 >= (int8_t)DS18B20_STATIC_DEVS && ds.dev[s_ex4].live_valid);
    assert(s_ex5 >= (int8_t)DS18B20_STATIC_DEVS && ds.dev[s_ex5].live_valid);
    assert(find_dev_by_rom(&ds, bad_fam) < 0 && find_dev_by_rom(&ds, bad_crc) < 0);

    // Verify dynamic [live, avg, min, max] adapts per sensor
    ds18b20_test_bus_clear(false);
    ds18b20_test_bus_add(w_rom, 427, DS18B20_CFG_12BIT, false);
    ds18b20_test_bus_add(ex1, 496, 0xFFU, false);             // 31.00 C (> 28.69 C)
    ds18b20_test_bus_add(ex2, 444, DS18B20_CFG_12BIT, false);
    ds18b20_test_bus_add(ex3, 466, DS18B20_CFG_12BIT, false);
    ds18b20_test_bus_add(ex4, 480, DS18B20_CFG_12BIT, false);
    ds18b20_test_bus_add(ex5, 320, DS18B20_CFG_12BIT, false);
    for (uint8_t s = 0U; s < 3U; s++) {
        step_ds_polls(&ds, &now, 750U, 1UL);
        now += DS18B20_CONV_MS + 5UL;
        step_ds_polls(&ds, &now, 250U, 1UL);
        now += 600UL;
    }
    ds18b20_finish_window(&ds, now);
    assert(ds.dev[s_ex1].stat_cnt == 2U);
    assert(ds.dev[s_ex1].st_t.min < ds.dev[s_ex1].st_t.max);

    // Short-to-GND glitch must NOT evict dynamic slots
    ds18b20_test_bus_set_short(true);
    for (uint8_t s = 0U; s < 4U; s++) {
        step_ds_polls(&ds, &now, 750U, 1UL);
        now += DS18B20_SAMPLE_MS + 10UL;
    }
    assert(ds.dev[s_ex1].enabled && ds.dev[s_ex2].enabled && ds.dev[s_ex5].enabled);
    assert(ds.bus_fault);

    // Hot-unplug water + ex2 cleanly; keep ex1, ex3, ex4, ex5 running
    ds18b20_test_bus_clear(false);
    ds18b20_test_bus_add(ex1, 496, 0xFFU, false);
    ds18b20_test_bus_add(ex3, 466, DS18B20_CFG_12BIT, false);
    ds18b20_test_bus_add(ex4, 480, DS18B20_CFG_12BIT, false);
    ds18b20_test_bus_add(ex5, 320, DS18B20_CFG_12BIT, false);
    for (uint8_t s = 0U; s < (DS18B20_SEARCH_EVERY * (DS18B20_UNPLUG_SCANS + 1U)); s++) {
        step_ds_polls(&ds, &now, 750U, 1UL);
        now += DS18B20_CONV_MS + 5UL;
        step_ds_polls(&ds, &now, 250U, 1UL);
        now += 600UL;
    }
    ds18b20_finish_window(&ds, now);
    (void)ds18b20_get_water_temp_c100(&ds, &w_ok);
    assert(!w_ok);
    assert(ds.dev[DS_SLOT_WATER].enabled && !ds.dev[DS_SLOT_WATER].present);
    assert(ds.dev[s_ex1].enabled && ds.dev[s_ex1].live_valid);
    assert(!ds.dev[s_ex2].enabled && ds.dev[s_ex2].stat_cnt == 0U);

    // Hot-plug brand-new ex6 + reconnect water -> ex6 claims freed slot with fresh stats
    ds18b20_test_bus_clear(false);
    ds18b20_test_bus_add(w_rom, 427, DS18B20_CFG_12BIT, false);
    ds18b20_test_bus_add(ex1, 496, 0xFFU, false);
    ds18b20_test_bus_add(ex3, 466, DS18B20_CFG_12BIT, false);
    ds18b20_test_bus_add(ex4, 480, DS18B20_CFG_12BIT, false);
    ds18b20_test_bus_add(ex5, 320, DS18B20_CFG_12BIT, false);
    ds18b20_test_bus_add(ex6, 240, DS18B20_CFG_12BIT, false); // 15.00 C
    for (uint8_t s = 0U; s < (DS18B20_SEARCH_EVERY + 3U); s++) {
        step_ds_polls(&ds, &now, 750U, 1UL);
        now += DS18B20_CONV_MS + 5UL;
        step_ds_polls(&ds, &now, 250U, 1UL);
        now += 600UL;
    }
    ds18b20_finish_window(&ds, now);
    (void)ds18b20_get_water_temp_c100(&ds, &w_ok);
    assert(w_ok);
    int8_t s_ex6 = find_dev_by_rom(&ds, ex6);
    assert(s_ex6 == s_ex2 && ds.dev[s_ex6].live_valid);
    assert(ds.dev[s_ex6].stat_cnt == 1U || ds.dev[s_ex6].stat_cnt == 2U);
    assert(ds.dev[s_ex6].st_t.min == ds.dev[s_ex6].st_t.max && ds.dev[s_ex6].live_t == 7000U);
}

static void test_led_states(void) {
    assert(led_eval_builtin(0UL, true, false, false, 0UL));
    assert(!led_eval_builtin(LED_FAULT_HALF_MS, true, false, false, 0UL));
    assert(led_eval_builtin(1000UL, false, true, false, 0UL));
    assert(led_eval_builtin(2000UL, false, false, false, 0UL));
    assert(!led_eval_builtin(2000UL + LED_DOUBLE_GAP_MS, false, false, false, 0UL));
    assert(led_eval_builtin(2000UL, false, false, true, 0UL));
    assert(!led_eval_builtin(2000UL + LED_PULSE_ON_MS + 10UL, false, false, true, 0UL));
    assert(led_eval_builtin(2000UL + LED_DOUBLE_GAP_MS, false, false, true, 0UL));
    assert(!led_eval_builtin(2000UL + LED_DOUBLE_GAP_MS + LED_PULSE_ON_MS + 10UL, false, false, true, 0UL));
    // Verify unsigned rollover past 2^31 (0x80000001UL) and 2^32 (0xFFFFFF00 -> 0x100)
    assert(!led_eval_builtin(0x80000001UL, false, false, false, 0x80000001UL - 500UL));
    led_init(0U, 0xFFFFFF80UL);
    led_notify_acq(0xFFFFFF80UL);
    led_poll(0xFFFFFFC0UL, false);
    assert(led_eval_builtin(0x00000020UL, false, false, true, 0x00000020UL));
}

static void test_uart_protocol_and_adversarial_fuzz(void) {
    uart_init();
    uint32_t epoch_base = 0UL;
    bool epoch_synced = false;
    uart_cmd_out_t cmd;

    const char *ep_cmd = "{\"ep\":1795292700}\n";
    uart_test_feed_rx(ep_cmd, strlen(ep_cmd));
    uart_poll_commands(5000UL, 100UL, &epoch_base, &epoch_synced, &cmd);
    assert(cmd.rx_event);
    assert(epoch_synced);
    assert(epoch_base == 1795292600UL);
    assert(!cmd.reboot_req);

    const char *rbt_cmd = "{\"cmd\":\"reboot\"}\n";
    uart_test_feed_rx(rbt_cmd, strlen(rbt_cmd));
    uart_poll_commands(6000UL, 101UL, &epoch_base, &epoch_synced, &cmd);
    assert(cmd.rx_event);
    assert(cmd.reboot_req);

    // Valid wrom commands (lowercase, uppercase, default) and invalid rejections
    const uint8_t exp_wrom[8] = DS18B20_ROM_WATER;
    char wrom_line[32];
    snprintf(wrom_line, sizeof(wrom_line),
             "{\"wrom\":\"%02x%02x%02x%02x%02x%02x%02x%02x\"}\n",
             exp_wrom[0], exp_wrom[1], exp_wrom[2], exp_wrom[3],
             exp_wrom[4], exp_wrom[5], exp_wrom[6], exp_wrom[7]);
    uart_test_feed_rx(wrom_line, strlen(wrom_line));
    uart_poll_commands(6100UL, 101UL, &epoch_base, &epoch_synced, &cmd);
    assert(cmd.rx_event && cmd.wrom_set && !cmd.wrom_reset);
    assert(memcmp(cmd.wrom, exp_wrom, 8U) == 0);

    snprintf(wrom_line, sizeof(wrom_line),
             "{\"wrom\":\"%02X%02X%02X%02X%02X%02X%02X%02X\"}\n",
             exp_wrom[0], exp_wrom[1], exp_wrom[2], exp_wrom[3],
             exp_wrom[4], exp_wrom[5], exp_wrom[6], exp_wrom[7]);
    uart_test_feed_rx(wrom_line, strlen(wrom_line));
    uart_poll_commands(6200UL, 101UL, &epoch_base, &epoch_synced, &cmd);
    assert(cmd.rx_event && cmd.wrom_set && memcmp(cmd.wrom, exp_wrom, 8U) == 0);

    const char *wrom_def = "{\"wrom\":\"default\"}\n";
    uart_test_feed_rx(wrom_def, strlen(wrom_def));
    uart_poll_commands(6300UL, 101UL, &epoch_base, &epoch_synced, &cmd);
    assert(cmd.rx_event && cmd.wrom_reset && !cmd.wrom_set);

    const char *bad_wroms[4] = {
        "{\"wrom\":\"28f3dd7800000032\"}\n",  // bad CRC8
        "{\"wrom\":\"10f3dd7800000033\"}\n",  // wrong family
        "{\"wrom\":\"28f3dd780000003\"}\n",   // short
        "{\"wrom\":\"28f3dd7800000033x\"}\n"  // trailing char
    };
    for (uint8_t i = 0U; i < 4U; i++) {
        uart_test_feed_rx(bad_wroms[i], strlen(bad_wroms[i]));
        uart_poll_commands(6400UL + i, 101UL, &epoch_base, &epoch_synced, &cmd);
        assert(!cmd.rx_event && !cmd.wrom_set && !cmd.wrom_reset);
    }

    // Regression: >32B boot noise without newline must never deadlock rx_buf
    const char *boot_noise = "ets Jan 8 2013,rst cause:2,boot mode:(3,6)\n";
    const char *raw_flood  = "ZZZZZZZZZZZZZZZZZZZZZZZZZZZZZZZZZZZZZZZZZZ";
    uart_test_feed_rx(raw_flood, strlen(raw_flood));
    uart_test_feed_rx(boot_noise, strlen(boot_noise));
    uart_poll_commands(7000UL, 102UL, &epoch_base, &epoch_synced, &cmd);
    assert(!cmd.rx_event);
    const char *ep_cmd2 = "{\"ep\":1795292800}\n";
    uart_test_feed_rx(ep_cmd2, strlen(ep_cmd2));
    uart_poll_commands(8000UL, 102UL, &epoch_base, &epoch_synced, &cmd);
    assert(cmd.rx_event);
    assert(epoch_base == 1795292698UL);

    // Emit full populated JSONL telemetry frame and verify structure & worst-case length
    sht40_ctx_t sht;
    bmp280_ctx_t bmp;
    ds18b20_bus_t ds;
    ina3221_ctx_t ina;
    probe_ctx_t prb;
    rain_ctx_t rain;
    ultrasonic_ctx_t usonic;
    stat16_t cpu_st = {80U, 85U, 82U};
    memset(&sht, 0, sizeof(sht));
    memset(&bmp, 0, sizeof(bmp));
    memset(&ds, 0, sizeof(ds));
    memset(&ina, 0, sizeof(ina));
    memset(&prb, 0, sizeof(prb));
    memset(&rain, 0, sizeof(rain));
    memset(&usonic, 0, sizeof(usonic));

    sht.live_valid = true; sht.stat_cnt = 1U; sht.live_t = 7935U; sht.live_rh = 5120U;
    sht.st_t = (stat16_t){7710U, 8040U, 7935U};
    sht.st_rh = (stat16_t){4800U, 5510U, 5120U};

    bmp.live_valid = true; bmp.stat_cnt = 1U; bmp.live_t = 7942U; bmp.live_p = 98742UL; bmp.live_alt = 12185UL;
    bmp.st_t = (stat16_t){7718U, 8048U, 7942U};
    bmp.st_p = (stat32_t){98580UL, 98890UL, 98742UL};
    bmp.st_alt = (stat32_t){12060UL, 12324UL, 12185UL};

    for (uint8_t i = 0U; i < DS18B20_MAX_DEVS; i++) {
        ds.dev[i].enabled = 1U; ds.dev[i].present = 1U; ds.dev[i].live_valid = 1U;
        ds.dev[i].stat_cnt = 1U; ds.dev[i].live_t = 7900U;
        ds.dev[i].st_t = (stat16_t){7810U, 7985U, 7900U};
        if (i >= DS18B20_STATIC_DEVS) {
            make_valid_rom((uint8_t)(0xA0U + i), i, ds.dev[i].rom);
        }
    }
    for (uint8_t i = 0U; i < INA3221_CHANNELS; i++) {
        ina.ch[i].live_valid = true; ina.ch[i].live_v_mv = 12104U;
        ina.ch[i].live_i_0p1ma = 4204L; ina.ch[i].live_w_mw = 5088L; ina.ch[i].live_sv_10uv = 4204;
    }
    for (uint8_t i = 0U; i < PROBE_LEVEL_COUNT; i++) {
        prb.ch[i].live_valid = 1U; prb.ch[i].live_adc = 300U;
        if (i < 3U) {
            prb.ch[i].r_valid = true;
            prb.ch[i].live_r_ohm = (uint16_t)(450U + i * 30U);
        }
    }

    rain.live_valid = true; rain.live_adc = 512U; rain.live_mv = 2502U;
    usonic.live_valid = true; usonic.stat_cnt = 1U; usonic.live_mm = 1250U;
    usonic.st_mm = (stat16_t){1200U, 1300U, 1250U};

    telemetry_view_t view = {
        .sht = &sht, .bmp = &bmp, .ds = &ds, .ina = &ina, .prb = &prb, .rain = &rain,
        .usonic_st = &usonic.st_mm, .usonic_live_mm = usonic.live_mm,
        .usonic_stat_cnt = usonic.stat_cnt, .usonic_valid = usonic.live_valid,
        .cpu_st = &cpu_st, .cpu_live_off = 82U, .cpu_stat_cnt = 1U, .cpu_valid = true,
        .uptime_s = 101UL, .epoch_s = 1795292701UL, .epoch_synced = true
    };
    bool tx_started = false;
    uart_emit_telemetry(&view, &tx_started);
    assert(tx_started);

    char tx_out[1088];
    size_t tx_len = uart_test_drain_tx(tx_out, sizeof(tx_out));
    assert(tx_len > 450U && tx_len <= 1020U);
    assert(tx_out[0] == '{' && tx_out[tx_len - 2U] == '}' && tx_out[tx_len - 1U] == '\n');
    int depth = 0;
    bool in_str = false;
    for (size_t i = 0U; i < tx_len - 1U; i++) {
        char ch = tx_out[i];
        if (ch == '"') {
            in_str = !in_str;
        } else if (!in_str) {
            if (ch == '{' || ch == '[') depth++;
            else if (ch == '}' || ch == ']') depth--;
            if (i + 2U < tx_len) assert(depth > 0);
        }
    }
    assert(depth == 0 && !in_str);
    assert(strncmp(tx_out, "{\"ep\":1795292701,", 17U) == 0);
    assert(strstr(tx_out, "\"ds18b20\":{\"water\":{\"t\":[24.00,") != NULL);
    assert(strstr(tx_out, "\"ambient1\":") == NULL);
    assert(strstr(tx_out, "\"ambient2\":") == NULL);
    assert(strstr(tx_out, "\"28a10155000000") != NULL);
    assert(strstr(tx_out, "\"28a50555000000") != NULL);
    assert(strstr(tx_out, "\"ina3221\":{\"24v\":{") != NULL);
    assert(strstr(tx_out, "\"5v\":{") != NULL);
    assert(strstr(tx_out, "\"3.3v\":{") != NULL);
    assert(strstr(tx_out, "\"r\":[450,480,510,null,null],\"ra\":[null,null,null,null],\"tds\":null") != NULL);
    assert(strstr(tx_out, "\"cpu\":[27,27,25,30]") != NULL);
    assert(strstr(tx_out, "\"rain\":{\"adc\":512,\"v\":2.502}") != NULL);
    assert(strstr(tx_out, "\"usonic\":{\"mm\":[1250,1250,1200,1300]}") != NULL);
    assert(strstr(tx_out, "\"health\":") == NULL);
    assert(strstr(tx_out, "\"wet\":") == NULL);
    assert(strstr(tx_out, "\"lvl\":") == NULL);
    assert(strstr(tx_out, "\"r1\":") == NULL);
    assert(strstr(tx_out, "\"do\":") == NULL);

    // Faulted ultrasonic emits null without affecting other sensors
    usonic.live_valid = false;
    usonic.fault = true;
    view.usonic_valid = usonic.live_valid;
    uart_emit_telemetry(&view, &tx_started);
    assert(tx_started);
    tx_len = uart_test_drain_tx(tx_out, sizeof(tx_out));
    assert(tx_len > 450U && tx_len <= 1020U);
    assert(strstr(tx_out, "\"usonic\":{\"mm\":null}") != NULL);
    assert(strstr(tx_out, "\"health\":") == NULL);

    // Regression: SHT40 heater must NOT trigger without a prior valid temperature sample
    sht40_init(&sht, 1000UL);
    sht.need_reinit = false;
    sht.high_rh_streak = HEAT_STREAK_REQ;
    sht.win_t.meta.has_prev = 0U;
    sht.win_t.meta.prev = 0U;
    sht40_poll(&sht, 2000UL);
    assert(!sht.has_heated);

    // Cross-address hot-swap recovery on BMP280 & INA3221 even after prior ready
    bmp.ready = true;
    bmp.addr = BMP280_ADDR_PRI;
    for (uint8_t k = 0U; k < BMP280_MAX_ERR; k++) bmp280_on_bus_timeout(&bmp);
    assert(bmp.addr == BMP280_ADDR_SEC);
    ina.ready = true;
    ina.addr_idx = 0U;
    for (uint8_t k = 0U; k < INA3221_MAX_ERR; k++) ina3221_on_bus_timeout(&ina);
    assert(ina.addr_idx == 1U);

    // 50,000-iteration adversarial UART RX fuzzing directly against uart_poll_commands()
    uint32_t seed = 0x12345678UL;
    char fuzz[RX_BUF_SIZE + 8U];
    for (uint32_t iter = 0; iter < 50000UL; iter++) {
        uint8_t n = (uint8_t)(seed % (sizeof(fuzz) - 1U));
        for (uint8_t i = 0; i < n; i++) {
            seed = seed * 1664525UL + 1013904223UL;
            fuzz[i] = (char)((seed >> 24) ? (seed >> 24) : '\n');
        }
        fuzz[n] = '\n';
        uart_test_feed_rx(fuzz, (size_t)n + 1U);
        uart_poll_commands(10000UL + iter, 200UL, &epoch_base, &epoch_synced, &cmd);
    }
}

static void step_twi_cycles(sht40_ctx_t *s, bmp280_ctx_t *b, ina3221_ctx_t *m,
                            uint32_t *now, uint16_t steps, uint32_t dt_ms) {
    for (uint16_t i = 0U; i < steps; i++) {
        if (s) sht40_poll(s, *now);
        if (b) bmp280_poll(b, *now);
        if (m) ina3221_poll(m, *now);
        *now += dt_ms;
    }
}

static void test_twi_sensors_e2e_and_ubsan(void) {
    // 1. Direct BMP280 compensation math under UBSan: Bosch datasheet vector + negative P4/P5
    bmp280_cal_t cal_neg = { 27504U, 26435, -1000, 36477U, -10685, 3024, -2855, -140, -7, 15500, -14600, 6000 };
    int32_t tf_neg = 0L;
    (void)bmp280_comp_t(&cal_neg, 519888L, &tf_neg);
    (void)bmp280_comp_p(&cal_neg, 415148L, tf_neg);
    assert(ina3221_shunt_to_curr_0p1ma(4200, 0U) == 0L);

    // 2. Full virtual I2C bus transaction suite for SHT40, BMP280, INA3221
    mock_twi_enabled = true;
    mock_twi_err = false;
    mock_bmp_addr = BMP280_ADDR_PRI;
    mock_bmp_bad_cal = false;
    mock_ina_addr = INA3221_ADDR_BASE;

    sht40_ctx_t sht;
    bmp280_ctx_t bmp;
    ina3221_ctx_t ina;
    uint32_t now = 1000UL;
    sht40_init(&sht, now);
    bmp280_init(&bmp, now);
    ina3221_init(&ina, now);

    // Run 8 sample windows (~5.0 s) across all three I2C state machines
    step_twi_cycles(&sht, &bmp, &ina, &now, 260U, 20UL);
    sht40_finish_window(&sht, now);
    bmp280_finish_window(&bmp, now);
    ina3221_finish_window(&ina);
    assert(sht.live_valid && !sht.fault);
    assert(bmp.ready && bmp.live_valid && bmp.live_t >= 7990U && bmp.live_t <= 8025U);
    assert(bmp.live_p >= 100645UL && bmp.live_p <= 100660UL);
    assert(ina.ready && ina.ch[0].live_valid && ina.ch[0].live_v_mv == 5000U);
    assert(ina.ch[0].live_i_0p1ma == (INA3221_INVERT_SHUNT ? -4200L : 4200L));

    // 3. Invalid all-0xFF/0x00 BMP280 calibration rejected cleanly & stays isolated
    bmp280_ctx_t bmp_bad;
    mock_bmp_bad_cal = true;
    bmp280_init(&bmp_bad, now);
    step_twi_cycles(NULL, &bmp_bad, NULL, &now, 40U, 20UL);
    assert(!bmp_bad.ready && bmp_bad.fault);
    mock_bmp_bad_cal = false;

    // 4. Verify transient spike tolerance (1-2 spikes ignored; 3rd triggers fault/err_streak)
    bool spike = false;
    for (uint8_t i = 0U; i < 2U; i++) {
        (void)win16_push(&bmp.win_t, 15000U, BMP280_MAX_JUMP_T, &spike);
        assert(!spike);
    }
    (void)win16_push(&bmp.win_t, 15000U, BMP280_MAX_JUMP_T, &spike);
    assert(spike);
    mock_twi_enabled = false;
}

static void test_report1_regressions_and_rollover(void) {
    uart_init();
    uint32_t epoch_base = 0UL;
    bool epoch_synced = false;
    uart_cmd_out_t cmd;

    // 1. Key-at-EOF must not read past NUL terminator (ASan check)
    const char *eof_keys[3] = { "{\"cmd\"\n", "{\"ep\"\n", "{\"cmd\"   \n" };
    for (uint8_t i = 0U; i < 3U; i++) {
        uart_test_feed_rx(eof_keys[i], strlen(eof_keys[i]));
        uart_poll_commands(1000UL, 10UL, &epoch_base, &epoch_synced, &cmd);
        assert(!cmd.rx_event && !cmd.reboot_req && !epoch_synced);
    }

    // 2. Reject 32-bit epoch overflow, 13-digit ms, trailing garbage, missing brace
    const char *bad_eps[4] = {
        "{\"ep\":6000000000}\n",
        "{\"ep\":1795292700999}\n",
        "{\"ep\":1795292700abc}\n",
        "{\"ep\":1795292700\n"
    };
    for (uint8_t i = 0U; i < 4U; i++) {
        uart_test_feed_rx(bad_eps[i], strlen(bad_eps[i]));
        uart_poll_commands(1500UL, 10UL, &epoch_base, &epoch_synced, &cmd);
        assert(!epoch_synced && !cmd.rx_event);
    }

    // 3. Back-to-back complete command + partial next command must NOT drop prefix
    const char *chunk1 = "{\"ep\":1795292700}\n{\"cmd\":\"re";
    const char *chunk2 = "boot\"}\n";
    uart_test_feed_rx(chunk1, strlen(chunk1));
    uart_poll_commands(2000UL, 50UL, &epoch_base, &epoch_synced, &cmd);
    assert(cmd.rx_event && epoch_synced && epoch_base == 1795292650UL && !cmd.reboot_req);
    uart_test_feed_rx(chunk2, strlen(chunk2));
    uart_poll_commands(2010UL, 50UL, &epoch_base, &epoch_synced, &cmd);
    assert(cmd.rx_event && cmd.reboot_req);

    // 4. Mid-line UART framing error drops corrupted partial prefix cleanly before next valid line
    const char *bad_prefix = "{\"cmd";
    const char *after_err  = "{\"ep\":1795292750}\n";
    uart_test_feed_rx(bad_prefix, strlen(bad_prefix));
    uart_test_feed_rx_err((uint8_t)'x');
    uart_test_feed_rx("\n", 1U);
    uart_test_feed_rx(after_err, strlen(after_err));
    uart_poll_commands(3000UL, 60UL, &epoch_base, &epoch_synced, &cmd);
    assert(cmd.rx_event && epoch_base == 1795292690UL);

    // 5. Pre-seeded TX buffer at exact TX_MIN_LINE_FREE keeps full worst-case 1019 B frame uncorrupted
    const uint16_t preseed = (uint16_t)(TX_BUF_SIZE - 1U - TX_MIN_LINE_FREE);
    uart_test_preseed_tx(preseed);
    sht40_ctx_t sht; bmp280_ctx_t bmp; ds18b20_bus_t ds;
    ina3221_ctx_t ina; probe_ctx_t prb; rain_ctx_t rain; ultrasonic_ctx_t usonic;
    memset(&sht, 0, sizeof(sht)); memset(&bmp, 0, sizeof(bmp)); memset(&ds, 0, sizeof(ds));
    memset(&ina, 0, sizeof(ina)); memset(&prb, 0, sizeof(prb)); memset(&rain, 0, sizeof(rain));
    memset(&usonic, 0, sizeof(usonic));
    sht.live_valid = 1U; sht.stat_cnt = 1U; sht.live_t = 1500U; sht.st_t = (stat16_t){1500U, 1500U, 1500U};
    sht.live_rh = 10000U; sht.st_rh = (stat16_t){10000U, 10000U, 10000U};
    bmp.live_valid = 1U; bmp.stat_cnt = 1U; bmp.live_t = 1500U; bmp.st_t = (stat16_t){1500U, 1500U, 1500U};
    bmp.live_p = 110000UL; bmp.st_p = (stat32_t){110000UL, 110000UL, 110000UL};
    bmp.live_alt = 19165UL; bmp.st_alt = (stat32_t){19165UL, 19165UL, 19165UL};
    for (uint8_t i = 0U; i < DS18B20_MAX_DEVS; i++) {
        ds.dev[i].enabled = 1U; ds.dev[i].present = 1U; ds.dev[i].live_valid = 1U;
        ds.dev[i].stat_cnt = 1U; ds.dev[i].live_t = 18000U;
        ds.dev[i].st_t = (stat16_t){18000U, 18000U, 18000U};
        ds.dev[i].rom[0] = DS18B20_FAMILY; ds.dev[i].rom[1] = (uint8_t)(0xB0U + i);
    }
    for (uint8_t ch = 0U; ch < INA3221_CHANNELS; ch++) {
        ina.ch[ch].live_valid = 1U; ina.ch[ch].live_v_mv = 32760U;
        ina.ch[ch].live_i_0p1ma = -16384L; ina.ch[ch].live_w_mw = -53674L; ina.ch[ch].live_sv_10uv = -16384;
    }
    for (uint8_t ch = 0U; ch < PROBE_LEVEL_COUNT; ch++) {
        prb.ch[ch].live_valid = 1U; prb.ch[ch].live_adc = 1023U;
        prb.ch[ch].r_valid = 1U; prb.ch[ch].live_r_ohm = 65000U;
        if (ch < PROBE_ADJ_COUNT) { prb.adj[ch].r_valid = 1U; prb.adj[ch].live_r_ohm = 65000U; }
    }
    rain.live_valid = 1U; rain.live_adc = 1023U; rain.live_mv = 5000U;
    usonic.live_valid = 1U; usonic.stat_cnt = 1U; usonic.live_mm = 4500U;
    usonic.st_mm = (stat16_t){4500U, 4500U, 4500U};
    stat16_t cpu_wc = {180U, 180U, 180U};
    telemetry_view_t view = {
        .sht = &sht, .bmp = &bmp, .ds = &ds, .ina = &ina, .prb = &prb, .rain = &rain,
        .usonic_st = &usonic.st_mm, .usonic_live_mm = usonic.live_mm,
        .usonic_stat_cnt = usonic.stat_cnt, .usonic_valid = usonic.live_valid,
        .cpu_st = &cpu_wc, .cpu_live_off = 180U, .cpu_stat_cnt = 1U,
        .cpu_valid = true, .uptime_s = REBOOT_UPTIME_S, .epoch_s = 1795292750UL, .epoch_synced = true
    };
    bool tx_started = false;
    uart_emit_telemetry(&view, &tx_started);
    assert(tx_started);
    char tx_out[1408];
    size_t drained = uart_test_drain_tx(tx_out, sizeof(tx_out));
    assert(drained > (preseed + 900U) && (drained - preseed) <= 1020U);
    assert(strstr(&tx_out[preseed], "\"28b5000000000000\"") != NULL);
    assert(strstr(&tx_out[preseed], "\"ra\":[65000,65000,65000,65000]") != NULL);
    assert(tx_out[0] == ' ' && tx_out[drained - 1U] == '\n');

    // 6. DS18B20 11-bit config drop recovery & 49.7-day UINT32_MAX rollover across modules
    ds18b20_test_reset_eeprom();
    ds18b20_test_bus_clear(false);
    const uint8_t w_rom[8] = DS18B20_ROM_WATER;
    ds18b20_test_bus_add(w_rom, 424, 0x5FU, false); // 11-bit mode
    uint32_t now = 0xFFFFFF00UL;
    ds18b20_bus_t ds_cfg;
    ds18b20_init(&ds_cfg, now);
    step_ds_polls(&ds_cfg, &now, 1500U, 1UL);
    now += DS18B20_CONV_MS + 5UL;
    step_ds_polls(&ds_cfg, &now, 250U, 1UL);
    now += 600UL;
    step_ds_polls(&ds_cfg, &now, 1500U, 1UL);
    now += DS18B20_CONV_MS + 5UL;
    step_ds_polls(&ds_cfg, &now, 250U, 1UL);
    assert(ds_cfg.dev[0].configured == 1U && ds_cfg.dev[0].present == 1U);
    assert(uart_has_link_fault(0x00010000UL));
}

static void test_ds18b20_water_eeprom_and_hotswap(void) {
    ds18b20_test_reset_eeprom();
    ds18b20_test_bus_clear(false);

    const uint8_t def_rom[8] = DS18B20_ROM_WATER;
    uint8_t alt_rom[8] = { 0x28U, 0xAAU, 0xBBU, 0xCCU, 0x11U, 0x22U, 0x33U, 0x00U };
    alt_rom[7] = crc8_maxim(alt_rom, 7U);

    ds18b20_test_bus_add(alt_rom, 440, 0x7FU, false); // 27.50 C (off = 2750 + 5500 = 8250)
    uint32_t now = 100UL;
    ds18b20_bus_t ds;
    ds18b20_init(&ds, now);
    assert(memcmp(ds.dev[0].rom, def_rom, 8U) == 0);

    // Discover alt_rom into dynamic slot before promoting it to water slot 0
    step_ds_polls(&ds, &now, 2500U, 1UL);
    assert(ds.dev[1].enabled == 1U && memcmp(ds.dev[1].rom, alt_rom, 8U) == 0);

    // Promote alt_rom to water slot 0: must clear duplicate dynamic slot 1
    assert(ds18b20_set_water_rom(&ds, alt_rom, now));
    assert(memcmp(ds.dev[0].rom, alt_rom, 8U) == 0);
    assert(ds.dev[1].enabled == 0U);

    // Verify new water probe configures 12-bit, converts, and reports exact live value cleanly
    for (uint8_t s = 0U; s < 3U; s++) {
        step_ds_polls(&ds, &now, 750U, 1UL);
        now += DS18B20_CONV_MS + 5UL;
        step_ds_polls(&ds, &now, 250U, 1UL);
        now += 600UL;
    }
    ds18b20_finish_window(&ds, now);
    assert(ds.dev[0].present == 1U && ds.dev[0].live_valid == 1U && ds.dev[0].live_t == 8250U);
    uint16_t prev_cnt = ds.dev[0].stat_cnt;

    // Idempotent update preserves live reading and daily stats
    assert(ds18b20_set_water_rom(&ds, alt_rom, now));
    assert(ds.dev[0].live_valid == 1U && ds.dev[0].stat_cnt == prev_cnt);

    // Reject corrupt CRC8 or wrong family without touching active ROM
    uint8_t bad_crc[8];
    memcpy(bad_crc, alt_rom, 8U);
    bad_crc[7] ^= 0x01U;
    assert(!ds18b20_set_water_rom(&ds, bad_crc, now));
    uint8_t bad_fam[8] = { 0x10U, 0xAAU, 0xBBU, 0xCCU, 0x11U, 0x22U, 0x33U, 0x00U };
    bad_fam[7] = crc8_maxim(bad_fam, 7U);
    assert(!ds18b20_set_water_rom(&ds, bad_fam, now));

    // Persistence across cold ds18b20_init
    ds18b20_bus_t ds2;
    ds18b20_init(&ds2, now + 100UL);
    assert(memcmp(ds2.dev[0].rom, alt_rom, 8U) == 0);

    // Corrupt EEPROM falls back safely to compiled DS18B20_ROM_WATER
    ds18b20_test_corrupt_eeprom();
    ds18b20_init(&ds2, now + 200UL);
    assert(memcmp(ds2.dev[0].rom, def_rom, 8U) == 0);

    // Save custom ROM again, then explicit reset restores compiled default in EEPROM & RAM
    assert(ds18b20_set_water_rom(&ds2, alt_rom, now + 300UL));
    assert(memcmp(ds2.dev[0].rom, alt_rom, 8U) == 0);
    ds18b20_reset_water_rom(&ds2, now + 400UL);
    assert(memcmp(ds2.dev[0].rom, def_rom, 8U) == 0);
    ds18b20_init(&ds2, now + 500UL);
    assert(memcmp(ds2.dev[0].rom, def_rom, 8U) == 0);
}

static void test_report2_regressions(void) {
    // 1. Back-to-back ep (18 B) + wrom (28 B) = 46 B fits cleanly in RX_BUF_SIZE=64U
    uart_init();
    uint32_t epoch_base = 0UL;
    bool epoch_synced = false;
    uart_cmd_out_t cmd;
    const char *burst = "{\"ep\":1795292700}\n{\"wrom\":\"28f3dd7800000033\"}\n";
    uart_test_feed_rx(burst, strlen(burst));
    uart_poll_commands(1000UL, 50UL, &epoch_base, &epoch_synced, &cmd);
    assert(cmd.rx_event && epoch_synced && epoch_base == 1795292650UL);
    assert(cmd.wrom_set && cmd.wrom[0] == 0x28U && cmd.wrom[7] == 0x33U);

    // 2. Reject trailing whitespace without closing brace
    const char *bad_ws = "{\"ep\":1795292700 \n";
    uart_test_feed_rx(bad_ws, strlen(bad_ws));
    uart_poll_commands(1100UL, 51UL, &epoch_base, &epoch_synced, &cmd);
    assert(!cmd.rx_event);

    // 3. Ultrasonic out-of-range mm resyncs on embedded 0xFF header
    ultrasonic_ctx_t u;
    ultrasonic_init(&u, 1000UL);
    assert(!ultrasonic_feed_byte(&u, 0xFFU, 1000UL));
    assert(!ultrasonic_feed_byte(&u, 0x00U, 1000UL));
    assert(!ultrasonic_feed_byte(&u, 0x01U, 1000UL)); // mm = 1 (< 20)
    assert(!ultrasonic_feed_byte(&u, 0x00U, 1000UL)); // checksum matches (0xFF+0+1 = 0x00)!
    // Next frame starts with 0xFF cleanly
    assert(feed_usonic_mm(&u, 500U, 1500UL));

    // 4. Reject all-zero DS18B20 scratchpad (0x00 x 9 must never produce 0.00 C)
    ds18b20_test_reset_eeprom();
    ds18b20_test_bus_clear(false);
    const uint8_t w_rom[8] = DS18B20_ROM_WATER;
    uint8_t clone_rom[8] = { 0x28U, 0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U, 0x00U };
    clone_rom[7] = crc8_maxim(clone_rom, 7U);
    ds18b20_test_bus_add(w_rom, 400, 0x7FU, false);
    ds18b20_test_bus_add(clone_rom, 432, 0x5FU, false);
    ds18b20_test_set_flags(w_rom, true, false);
    ds18b20_test_set_flags(clone_rom, false, true);
    uint32_t now = 1000UL;
    ds18b20_bus_t ds;
    ds18b20_init(&ds, now);
    for (uint8_t s = 0U; s < 4U; s++) {
        step_ds_polls(&ds, &now, 900U, 1UL);
        now += DS18B20_CONV_MS + 5UL;
        step_ds_polls(&ds, &now, 250U, 1UL);
        now += 600UL;
    }
    ds18b20_finish_window(&ds, now);
    assert(!ds.dev[0].live_valid && ds.dev[0].win_meta.cnt == 0U);
    int8_t clone_slot = find_dev_by_rom(&ds, clone_rom);
    assert(clone_slot >= (int8_t)DS18B20_STATIC_DEVS && ds.dev[clone_slot].configured == 1U);

    // 5. Mid-cycle water ROM swap to absent probe leaves only water null while clone keeps reporting
    uint8_t missing_rom[8] = { 0x28U, 0x99U, 0x88U, 0x77U, 0x66U, 0x55U, 0x44U, 0x00U };
    missing_rom[7] = crc8_maxim(missing_rom, 7U);
    step_ds_polls(&ds, &now, 100U, 1UL);
    assert(ds18b20_set_water_rom(&ds, missing_rom, now));
    for (uint8_t s = 0U; s < 3U; s++) {
        step_ds_polls(&ds, &now, 750U, 1UL);
        now += DS18B20_CONV_MS + 5UL;
        step_ds_polls(&ds, &now, 250U, 1UL);
        now += 600UL;
    }
    ds18b20_finish_window(&ds, now);
    assert(!ds.dev[0].live_valid);
    clone_slot = find_dev_by_rom(&ds, clone_rom);
    assert(clone_slot >= (int8_t)DS18B20_STATIC_DEVS && ds.dev[clone_slot].live_valid);

    // 6. bmp280_comp_t() adversarial dig_T1=1 must be UBSan-clean
    bmp280_cal_t cal_edge;
    memset(&cal_edge, 0, sizeof(cal_edge));
    cal_edge.dig_T1 = 1U; cal_edge.dig_T2 = 26435; cal_edge.dig_T3 = -1000;
    int32_t tf_edge = 0L;
    (void)bmp280_comp_t(&cal_edge, 0xFFFFFL, &tf_edge);

    // 7. SHT40 heater + 20 s cooldown + 60 s lockout E2E + UINT32_MAX rollover across modules
    mock_twi_enabled = true;
    mock_twi_err = false;
    mock_sht_cmd = SHT40_CMD_MEAS;
    mock_sht_wet = true;
    uint32_t t_roll = 0xFFFFFF00UL;
    sht40_ctx_t sht; bmp280_ctx_t bmp; ina3221_ctx_t ina; rain_ctx_t r; probe_ctx_t prb;
    sht40_init(&sht, t_roll); bmp280_init(&bmp, t_roll); ina3221_init(&ina, t_roll);
    rain_init(&r, t_roll); probe_init(&prb, t_roll);
    step_twi_cycles(&sht, &bmp, &ina, &t_roll, 400U, 20UL); // triggers SHT40 heater across rollover
    assert(sht.has_heated);
    mock_sht_wet = false;
    mock_sht_cmd = SHT40_CMD_MEAS;
    t_roll += HEAT_LOCKOUT_MS + 1000UL;
    step_twi_cycles(&sht, &bmp, &ina, &t_roll, 200U, 20UL);
    assert(!sht.has_heated && !sht.fault && !bmp.fault && !ina.fault);
    (void)rain_finish_window; (void)probe_poll(&prb, t_roll);
    mock_twi_enabled = false;
    ds18b20_test_reset_eeprom();
}

static void test_phase3_t02_bmp280_fuzz(void) {
    bmp280_cal_t cal = { 27504U, 26435, -1000, 36477U, -10685, 3024,
                         2855, 140, -7, 15500, -14600, 6000 };
    int32_t tf = 0L;
    int32_t t_c100 = bmp280_comp_t(&cal, 519888L, &tf);
    uint32_t p_pa = bmp280_comp_p(&cal, 415148L, tf);
    assert(t_c100 == 2508L && p_pa >= 100650UL && p_pa <= 100656UL);

    // Compare 32-bit comp_t/comp_p against double reference across [-40..85 C, ~300..1100 hPa]
    for (int32_t adc_t = 320000L; adc_t <= 700000L; adc_t += 3800L) {
        int32_t tf32 = 0L;
        int32_t t32 = bmp280_comp_t(&cal, adc_t, &tf32);
        double var1 = (((double)adc_t) / 16384.0 - ((double)cal.dig_T1) / 1024.0) * (double)cal.dig_T2;
        double var2 = ((((double)adc_t) / 131072.0 - ((double)cal.dig_T1) / 8192.0) *
                       (((double)adc_t) / 131072.0 - ((double)cal.dig_T1) / 8192.0)) * (double)cal.dig_T3;
        double tf_d = var1 + var2;
        int32_t t_ref = (int32_t)llround((tf_d / 5120.0) * 100.0);
        assert((t32 - t_ref) >= -1L && (t32 - t_ref) <= 1L);
        for (int32_t adc_p = 300000L; adc_p <= 620000L; adc_p += 32000L) {
            uint32_t p32 = bmp280_comp_p(&cal, adc_p, tf32);
            double dv1 = (tf_d / 2.0) - 64000.0;
            double dv2 = dv1 * dv1 * ((double)cal.dig_P6) / 32768.0 + dv1 * ((double)cal.dig_P5) * 2.0;
            dv2 = (dv2 / 4.0) + (((double)cal.dig_P4) * 65536.0);
            dv1 = (((double)cal.dig_P3) * dv1 * dv1 / 524288.0 + ((double)cal.dig_P2) * dv1) / 524288.0;
            dv1 = (1.0 + dv1 / 32768.0) * ((double)cal.dig_P1);
            if (dv1 > 0.0) {
                double dp = 1048576.0 - (double)adc_p;
                dp = (dp - (dv2 / 4096.0)) * 6250.0 / dv1;
                double d1 = ((double)cal.dig_P9) * dp * dp / 2147483648.0;
                double d2 = dp * ((double)cal.dig_P8) / 32768.0;
                dp = dp + (d1 + d2 + ((double)cal.dig_P7)) / 16.0;
                if (dp >= 30000.0 && dp <= 110000.0) {
                    assert(p32 > 0UL && abs_diff_u32(p32, (uint32_t)llround(dp)) <= 20UL);
                }
            }
        }
    }

    // 50,000-iteration adversarial extreme fuzzing under UBSan
    static const int16_t edge_s16[6] = { INT16_MIN, -30000, -1, 0, 1, INT16_MAX };
    static const uint16_t edge_u16[4] = { 0U, 1U, 30000U, 0xFFFFU };
    static const int32_t edge_adc[5] = { 0L, 1L, 0x80000L, 0xFFFFFL, INT32_MIN };
    static const int32_t edge_tf[6] = { INT32_MIN, -220000L, -1000L, 128000L, 460000L, INT32_MAX };
    uint32_t seed = 0xCAFEBABEUL;
    bmp280_cal_t fcal;
    for (uint32_t it = 0UL; it < 50000UL; it++) {
        seed = seed * 1664525UL + 1013904223UL;
        fcal.dig_T1 = edge_u16[seed & 3U];
        fcal.dig_P1 = edge_u16[(seed >> 2) & 3U];
        fcal.dig_T2 = (it & 1U) ? edge_s16[(seed >> 4) % 6U] : (int16_t)(seed >> 16);
        fcal.dig_T3 = edge_s16[(seed >> 8) % 6U];
        fcal.dig_P2 = edge_s16[(seed >> 11) % 6U];
        fcal.dig_P3 = edge_s16[(seed >> 14) % 6U];
        fcal.dig_P4 = edge_s16[(seed >> 17) % 6U];
        fcal.dig_P5 = edge_s16[(seed >> 20) % 6U];
        fcal.dig_P6 = edge_s16[(seed >> 23) % 6U];
        fcal.dig_P7 = edge_s16[(seed >> 25) % 6U];
        fcal.dig_P8 = edge_s16[(seed >> 27) % 6U];
        fcal.dig_P9 = edge_s16[(seed >> 29) % 6U];
        int32_t adc_t = (it & 3U) ? (int32_t)(seed & 0xFFFFFUL) : edge_adc[it % 5U];
        int32_t adc_p = (it & 3U) ? (int32_t)((seed >> 4) & 0xFFFFFUL) : edge_adc[(it + 2U) % 5U];
        int32_t tf_out = 0L;
        (void)bmp280_comp_t(&fcal, adc_t, &tf_out);
        (void)bmp280_comp_p(&fcal, adc_p, (it & 1U) ? tf_out : edge_tf[it % 6U]);
    }
}

static void test_phase3_t03_t04_t07_t09(void) {
    // T-03: SHT40 waits 1120 ms for heater & ALWAYS enters 20s SHT_COOL even on TWI NACK
    mock_twi_enabled = true;
    mock_twi_err = false;
    mock_sht_cmd = SHT40_CMD_MEAS;
    mock_sht_wet = true;
    sht40_ctx_t sht;
    uint32_t now = 1000UL;
    sht40_init(&sht, now);
    for (uint16_t s = 0U; s < 400U && !sht.has_heated; s++) {
        sht40_poll(&sht, now);
        now += 20UL;
    }
    sht40_poll(&sht, now); // Advance SHT_HEAT_TX -> SHT_HEAT_WAIT
    assert(sht.has_heated && sht.state == 7U); // SHT_HEAT_WAIT
    now = sht.t_heat + 1119UL;
    mock_sht_cmd = 0xAAU;
    sht40_poll(&sht, now);
    assert(sht.state == 7U); // Still waiting before 1120 ms
    now = sht.t_heat + 1120UL;
    mock_twi_err = true;
    sht40_poll(&sht, now);
    assert(sht.state == 8U); // SHT_HEAT_RX
    sht40_poll(&sht, now + 1UL);
    assert(sht.state == 9U && sht.need_reinit && sht.fault); // SHT_COOL enforced on error!
    mock_sht_cmd = 0xAAU;
    for (uint32_t dt = 0UL; dt < 19900UL; dt += 100UL) {
        sht40_poll(&sht, now + 1UL + dt);
    }
    assert(mock_sht_cmd == 0xAAU && sht.state == 9U); // Zero meas/reset during 20s cooldown
    mock_twi_err = false;
    sht40_poll(&sht, now + 20100UL); // Cool finishes -> back to IDLE
    sht40_poll(&sht, now + 20120UL); // Starts reinit soft reset
    assert(mock_sht_cmd == SHT40_CMD_RST);
    mock_twi_enabled = false;
    mock_sht_wet = false;

    // T-04: EEPROM A/B atomic rollback + 260-write seq wrap (255 -> 0 -> 1)
    ds18b20_test_reset_eeprom();
    uint8_t rom_a[8] = { 0x28U, 0x10U, 0x20U, 0x30U, 0x40U, 0x50U, 0x60U, 0U };
    uint8_t rom_b[8] = { 0x28U, 0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U, 0U };
    rom_a[7] = crc8_maxim(rom_a, 7U);
    rom_b[7] = crc8_maxim(rom_b, 7U);
    ds18b20_bus_t ds;
    ds18b20_init(&ds, 100UL);
    assert(ds18b20_set_water_rom(&ds, rom_a, 200UL));
    assert(ds18b20_set_water_rom(&ds, rom_b, 300UL));
    ds18b20_test_corrupt_latest_eeprom(); // Corrupted rom_b must fall back to rom_a!
    ds18b20_init(&ds, 400UL);
    assert(memcmp(ds.dev[0].rom, rom_a, 8U) == 0);
    for (uint16_t k = 0U; k < 260U; k++) {
        const uint8_t *nxt = (k & 1U) ? rom_a : rom_b;
        assert(ds18b20_set_water_rom(&ds, nxt, 1000UL + k));
    }
    ds18b20_init(&ds, 2000UL);
    assert(memcmp(ds.dev[0].rom, rom_a, 8U) == 0);
    ds18b20_test_corrupt_latest_eeprom();
    ds18b20_init(&ds, 2100UL);
    assert(memcmp(ds.dev[0].rom, rom_b, 8U) == 0);

    // T-07: DS18B20 3x slew-rate jumps (> 8 C) must trigger fault=1U on 3rd jump, then recover
    ds18b20_test_reset_eeprom();
    ds18b20_test_bus_clear(false);
    const uint8_t w_rom[8] = DS18B20_ROM_WATER;
    ds18b20_test_bus_add(w_rom, 320, DS18B20_CFG_12BIT, false);
    now = 1000UL;
    ds18b20_init(&ds, now);
    for (uint8_t k = 0U; k < 200U && ds.state != 3U; k++) ds18b20_poll(&ds, now++); // finish scan -> CONVERT_T
    now += DS18B20_CONV_MS + 5UL;
    for (uint8_t k = 0U; k < 60U && ds.state != 0U; k++) ds18b20_poll(&ds, now++);  // read sample #1
    assert(ds.dev[0].win_meta.has_prev && !ds.dev[0].fault);
    ds18b20_test_bus_clear(false);
    ds18b20_test_bus_add(w_rom, 800, DS18B20_CFG_12BIT, false); // +30.00 C jump (> 8 C)
    for (uint8_t j = 0U; j < 3U; j++) {
        now += DS18B20_SAMPLE_MS + 5UL;
        for (uint8_t k = 0U; k < 200U && ds.state != 3U; k++) ds18b20_poll(&ds, now++);
        now += DS18B20_CONV_MS + 5UL;
        for (uint8_t k = 0U; k < 60U && ds.state != 0U; k++) ds18b20_poll(&ds, now++);
    }
    assert(ds.dev[0].fault == 1U && ds.dev[0].err_streak == 1U);
    now += DS18B20_SAMPLE_MS + 5UL;
    for (uint8_t k = 0U; k < 200U && ds.state != 3U; k++) ds18b20_poll(&ds, now++);
    now += DS18B20_CONV_MS + 5UL;
    for (uint8_t k = 0U; k < 60U && ds.state != 0U; k++) ds18b20_poll(&ds, now++);
    assert(ds.dev[0].fault == 0U && ds.dev[0].win_meta.prev == 10500U);

    // T-09: INA3221 CVRF==0 wait at 114/115 ms + single-rail fault isolation + high-I power
    assert(ina3221_power_mw(32760U, -1638000L) == -5366088L);
    mock_twi_enabled = true;
    mock_ina_cvrf_zero_once = true;
    mock_ina_bad_ch1 = true;
    ina3221_ctx_t ina;
    now = 1000UL;
    ina3221_init(&ina, now);
    step_twi_cycles(NULL, NULL, &ina, &now, 45U, 10UL); // Init + 1 trig wait before 115ms check
    for (uint8_t k = 0U; k < 7U; k++) {
        step_twi_cycles(NULL, NULL, &ina, &now, 30U, 20UL);
    }
    ina3221_finish_window(&ina);
    assert(ina.ch[0].fault && !ina.ch[0].live_valid);
    assert(!ina.ch[1].fault && ina.ch[1].live_valid);
    assert(!ina.ch[2].fault && ina.ch[2].live_valid);
    mock_ina_bad_ch1 = false;
    mock_twi_enabled = false;
    ds18b20_test_reset_eeprom();
}

static void test_phase3_audit_regressions(void) {
    // T-06: midmean_i16 empty & ds18b20_raw_to_off extreme clamps
    int16_t dummy[1] = {0};
    assert(midmean_i16(dummy, 0U) == 0);
    assert(ds18b20_raw_to_off(INT16_MIN) == 0U);
    assert(ds18b20_raw_to_off(INT16_MAX) == DS_T_MAX_OFF);

    // T-01: Ultrasonic 0xFF 0x00 0x00 0xFF blind-zone frame must not desync next frame
    ultrasonic_ctx_t u;
    ultrasonic_init(&u, 1000UL);
    assert(!feed_usonic_mm(&u, 0U, 1000UL));
    assert(u.rx_pos == 0U && u.err_streak == 1U);
    assert(feed_usonic_mm(&u, 1200U, 1500UL));
    assert(u.err_streak == 0U && u.win_mm.meta.cnt == 1U && u.win_mm.buf[0] == 1200U);

    // T-08: Probe 150 Ohm -> dry (0 Ohm) -> 15000 Ohm immediate acceptance
    win16_meta_t p_meta;
    uint16_t p_buf[PROBE_WIN_CAP];
    win16_meta_init(&p_meta, p_buf, PROBE_WIN_CAP, PROBE_MIN_VALID);
    probe_test_feed_r(&p_meta, p_buf, 130U, 0U, 1023U, 893U); // ~150 Ohm
    assert(p_meta.cnt == 1U && p_meta.has_prev);
    probe_test_feed_r(&p_meta, p_buf, 1023U, 0U, 0U, 0U);     // dry -> r_ohm = 0 -> clears prev
    assert(!p_meta.has_prev);
    probe_test_feed_r(&p_meta, p_buf, 958U, 0U, 1023U, 65U);  // ~15075 Ohm
    assert(p_meta.cnt == 2U && p_buf[1] >= 14000U);

    // T-05: True worst-case JSONL serialization (-55.00 C, 101652 alt, -40 cpu, UINT32_MAX up)
    uart_init();
    uint32_t epoch_base = 0UL;
    bool epoch_synced = false;
    uart_cmd_out_t cmd;
    const char burst[] = "{\"ep\":1795292700}\n";
    uart_test_feed_rx(burst, strlen(burst));
    uart_poll_commands(1000UL, 50UL, &epoch_base, &epoch_synced, &cmd);
    assert(!uart_has_link_fault(60999UL));
    assert(uart_has_link_fault(61001UL));
    const uint16_t preseed = (uint16_t)(TX_BUF_SIZE - 1U - TX_MIN_LINE_FREE);
    uart_test_preseed_tx(preseed);
    sht40_ctx_t sht; bmp280_ctx_t bmp; ds18b20_bus_t ds;
    ina3221_ctx_t ina; probe_ctx_t prb; rain_ctx_t rain; ultrasonic_ctx_t usonic;
    memset(&sht, 0, sizeof(sht)); memset(&bmp, 0, sizeof(bmp)); memset(&ds, 0, sizeof(ds));
    memset(&ina, 0, sizeof(ina)); memset(&prb, 0, sizeof(prb)); memset(&rain, 0, sizeof(rain));
    memset(&usonic, 0, sizeof(usonic));
    sht.live_valid = 1U; sht.stat_cnt = 1U; sht.live_t = 1500U; sht.st_t = (stat16_t){1500U, 1500U, 1500U};
    sht.live_rh = 10000U; sht.st_rh = (stat16_t){10000U, 10000U, 10000U};
    bmp.live_valid = 1U; bmp.stat_cnt = 1U; bmp.live_t = 1500U; bmp.st_t = (stat16_t){1500U, 1500U, 1500U};
    bmp.live_p = 110000UL; bmp.st_p = (stat32_t){110000UL, 110000UL, 110000UL};
    bmp.live_alt = 101652UL; bmp.st_alt = (stat32_t){101652UL, 101652UL, 101652UL};
    for (uint8_t i = 0U; i < DS18B20_MAX_DEVS; i++) {
        ds.dev[i].enabled = 1U; ds.dev[i].present = 1U; ds.dev[i].live_valid = 1U;
        ds.dev[i].stat_cnt = 1U; ds.dev[i].live_t = 0U;
        ds.dev[i].st_t = (stat16_t){0U, 0U, 0U};
        ds.dev[i].rom[0] = DS18B20_FAMILY; ds.dev[i].rom[1] = (uint8_t)(0xB0U + i);
    }
    for (uint8_t ch = 0U; ch < INA3221_CHANNELS; ch++) {
        ina.ch[ch].live_valid = 1U; ina.ch[ch].live_v_mv = 32760U;
        ina.ch[ch].live_i_0p1ma = -16380L; ina.ch[ch].live_w_mw = -53660L; ina.ch[ch].live_sv_10uv = -16380;
    }
    for (uint8_t ch = 0U; ch < PROBE_LEVEL_COUNT; ch++) {
        prb.ch[ch].live_valid = 1U; prb.ch[ch].live_adc = 1023U;
        prb.ch[ch].r_valid = 1U; prb.ch[ch].live_r_ohm = 65000U;
        if (ch < PROBE_ADJ_COUNT) { prb.adj[ch].r_valid = 1U; prb.adj[ch].live_r_ohm = 65000U; }
    }
    rain.live_valid = 1U; rain.live_adc = 1023U; rain.live_mv = 5000U;
    usonic.live_valid = 1U; usonic.stat_cnt = 1U; usonic.live_mm = 4500U;
    usonic.st_mm = (stat16_t){4500U, 4500U, 4500U};
    stat16_t cpu_wc = {15U, 15U, 15U};
    telemetry_view_t view = {
        .sht = &sht, .bmp = &bmp, .ds = &ds, .ina = &ina, .prb = &prb, .rain = &rain,
        .usonic_st = &usonic.st_mm, .usonic_live_mm = usonic.live_mm,
        .usonic_stat_cnt = usonic.stat_cnt, .usonic_valid = usonic.live_valid,
        .cpu_st = &cpu_wc, .cpu_live_off = 15U, .cpu_stat_cnt = 1U,
        .cpu_valid = true, .uptime_s = UINT32_MAX, .epoch_s = 4294967295UL, .epoch_synced = true
    };
    bool tx_started = false;
    uart_emit_telemetry(&view, &tx_started);
    assert(tx_started);
    char tx_out[1408];
    size_t drained = uart_test_drain_tx(tx_out, sizeof(tx_out));
    size_t frame_len = drained - preseed;
    assert(frame_len > 950U && frame_len <= 1030U);
    assert(tx_out[drained - 2U] == '}' && tx_out[drained - 1U] == '\n');
    assert(strstr(&tx_out[preseed], "\"28b5000000000000\"") != NULL);

    // T-02 + T-03 + T-04 + T-07 + T-09
    test_phase3_t02_bmp280_fuzz();
    test_phase3_t03_t04_t07_t09();

    // P3-05 / P3-07 / P3-09: Stage-3 worst-case 497 B payload + default ROM CRC8 + boot-silence fault
    const uint8_t def_rom[8] = DS18B20_ROM_WATER;
    assert(crc8_maxim(def_rom, 7U) == def_rom[7]);

    uart_init();
    assert(!uart_has_link_fault(UART_RX_STALE_MS));
    assert(uart_has_link_fault(UART_RX_STALE_MS + 1UL));
    const char bad_rx[] = "{\"ep\":1795292700\n"; // Missing closing '}'
    uart_test_feed_rx(bad_rx, strlen(bad_rx));
    uart_poll_commands(1000UL, 50UL, &epoch_base, &epoch_synced, &cmd);
    assert(uart_has_link_fault(UART_RX_STALE_MS + 1000UL));

    // Pre-seed Stage-2 -> Stage-3 gate exact boundary (504 free bytes -> 7 used) with full 497 B tail
    uart_test_preseed_tx(TX_BUF_SIZE - 1U - 504U);
    uart_emit_telemetry(&view, &tx_started);
    assert(tx_started);
    size_t drained2 = uart_test_drain_tx(tx_out, sizeof(tx_out));
    assert(drained2 > 1000U && tx_out[drained2 - 2U] == '}' && tx_out[drained2 - 1U] == '\n');
}

static void test_report7_leonardo_fixes(void) {
    // LEO-01: Open P0 (D10/A0) and shorted Pk detection vs valid 0 Ohm & adjacent pairs
    assert(!probe_pair_rails_ok(1023U, 512U, 512U, 0U, false));   // Open P0 dry -> reject!
    assert(!probe_pair_rails_ok(1023U, 1023U, 0U, 0U, false));    // Open D10 wet -> reject!
    assert(!probe_pair_rails_ok(0U, 0U, 1023U, 0U, false));       // Pk shorted GND -> reject!
    assert(!probe_pair_rails_ok(1023U, 0U, 1023U, 1023U, false)); // Pk shorted 5V -> reject!
    assert(probe_pair_rails_ok(67U, 67U, 956U, 956U, false));     // Healthy 0 Ohm dead short -> pass
    assert(probe_pair_rails_ok(1023U, 0U, 1023U, 0U, false));     // Healthy open dry -> pass
    assert(probe_pair_rails_ok(511U, 511U, 512U, 512U, true));    // Healthy 0 Ohm adjacent pair -> pass

    // LEO-03: Real dry <-> wet step at ANY split across 8 sweeps yields valid (zero null dropout)
    for (uint8_t split = 0U; split <= PROBE_WIN_CAP; split++) {
        probe_ctx_t prb;
        probe_init(&prb, 1000UL);
        bool spike = false;
        for (uint8_t k = 0U; k < PROBE_WIN_CAP; k++) {
            uint16_t val = (k < split) ? 1023U : 200U;
            (void)win16_meta_push(&prb.ch[0].win_adc_meta, prb.ch[0].win_adc_buf,
                                  val, PROBE_MAX_JUMP_ADC, &spike);
        }
        probe_finish_window(&prb);
        assert(prb.ch[0].live_valid == 1U);
    }

    // LEO-03: Burst-start anchoring yields 8 sweeps per 4000 ms (500 ms interval, not 572 ms)
    probe_ctx_t prb_cad;
    probe_init(&prb_cad, 1000UL);
    uint32_t t = 1000UL;
    uint8_t sweeps = 0U;
    for (uint16_t ms = 0U; ms < 4000U; ms++) {
        if (probe_poll(&prb_cad, t + ms)) sweeps++;
    }
    assert(sweeps == 8U);

    // LEO-04: Atomic paired slew push preserves equal counts + accepts 600 mA shunt load step
    ina3221_ctx_t ina;
    ina3221_init(&ina, 1000UL);
    ina.ready = true;
    bool sp = false;
    uint16_t sv0 = (uint16_t)((uint16_t)1000 ^ 0x8000U);   // 100 mA
    uint16_t sv1 = (uint16_t)((uint16_t)7000 ^ 0x8000U);   // 700 mA (+600 mA step!)
    assert(win16_pair_push(&ina.ch[0].win_v, 24000U, MAX_JUMP_VBUS_MV,
                           &ina.ch[0].win_sv_bias, sv0, MAX_JUMP_SH_10UV, &sp));
    assert(win16_pair_push(&ina.ch[0].win_v, 24000U, MAX_JUMP_VBUS_MV,
                           &ina.ch[0].win_sv_bias, sv1, MAX_JUMP_SH_10UV, &sp));
    // Asymmetric Vbus jump must NOT increment win_sv_bias.cnt!
    assert(!win16_pair_push(&ina.ch[0].win_v, 28000U, MAX_JUMP_VBUS_MV,
                            &ina.ch[0].win_sv_bias, sv1, MAX_JUMP_SH_10UV, &sp));
    assert(ina.ch[0].win_v.meta.cnt == ina.ch[0].win_sv_bias.meta.cnt && ina.ch[0].win_v.meta.cnt == 2U);

    bmp280_ctx_t bmp;
    bmp280_init(&bmp, 1000UL);
    assert(win16_win32_pair_push(&bmp.win_t, 8000U, BMP280_MAX_JUMP_T,
                                 &bmp.win_p, 101325UL, BMP280_MAX_JUMP_P_PA, &sp));
    assert(!win16_win32_pair_push(&bmp.win_t, 8010U, BMP280_MAX_JUMP_T,
                                  &bmp.win_p, 102000UL, BMP280_MAX_JUMP_P_PA, &sp));
    assert(bmp.win_t.meta.cnt == 1U && bmp.win_p.cnt == 1U);

    // LEO-11: Probe r_ohm out-of-range (< 20 Ohm) clears stale has_prev cleanly
    win16_meta_t rmeta;
    uint16_t rbuf[PROBE_WIN_CAP];
    win16_meta_init(&rmeta, rbuf, PROBE_WIN_CAP, PROBE_MIN_VALID);
    probe_test_feed_r(&rmeta, rbuf, 958U, 0U, 1023U, 65U);    // ~15075 Ohm
    assert(rmeta.has_prev == 1U);
    probe_test_feed_r(&rmeta, rbuf, 13U, 3U, 1020U, 1010U);   // ~10 Ohm (< 20 min) -> clears prev!
    assert(rmeta.has_prev == 0U);

    // LEO-12 & LEO-05: Embedded NUL in RX rejected + snapshot isolates Stage-3 usonic value
    uart_init();
    const char nul_pkt[] = "{\"ep\":1795292700\0}\n";
    uart_test_feed_rx(nul_pkt, sizeof(nul_pkt) - 1U);
    uint32_t eb = 0UL; bool es = false; uart_cmd_out_t cmd;
    uart_poll_commands(1000UL, 10UL, &eb, &es, &cmd);
    assert(!cmd.rx_event && !es);
    // 49.7 d rollover after initial 60 s no-RX timeout stays faulted
    assert(uart_has_link_fault(UART_RX_STALE_MS + 1UL));
    assert(uart_has_link_fault(10UL));

    // Snapshot test: mutate live usonic struct AFTER uart_emit_telemetry -> Stage-3 still emits 1250 mm!
    sht40_ctx_t sht; ina3221_ctx_t ina2; rain_ctx_t rain; ultrasonic_ctx_t us; ds18b20_bus_t ds;
    memset(&sht, 0, sizeof(sht)); memset(&ina2, 0, sizeof(ina2)); memset(&rain, 0, sizeof(rain));
    memset(&us, 0, sizeof(us)); memset(&ds, 0, sizeof(ds));
    us.live_valid = true; us.stat_cnt = 1U; us.live_mm = 1250U;
    us.st_mm = (stat16_t){1250U, 1250U, 1250U};
    stat16_t cpu_s = {85U, 85U, 85U};
    telemetry_view_t v = {
        .sht = &sht, .bmp = &bmp, .ds = &ds, .ina = &ina2, .prb = &prb_cad, .rain = &rain,
        .usonic_st = &us.st_mm, .usonic_live_mm = us.live_mm,
        .usonic_stat_cnt = us.stat_cnt, .usonic_valid = us.live_valid,
        .cpu_st = &cpu_s, .cpu_live_off = 85U, .cpu_stat_cnt = 1U, .cpu_valid = true,
        .uptime_s = 50UL, .epoch_s = 1795292700UL, .epoch_synced = true
    };
    bool started = false;
    uart_emit_telemetry(&v, &started);
    assert(started);
    us.live_valid = false; // Simulate mid-TX fault mutation
    char tx_snap[1200];
    size_t slen = uart_test_drain_tx(tx_snap, sizeof(tx_snap));
    assert(slen > 100U && strstr(tx_snap, "\"usonic\":{\"mm\":[1250,") != NULL);

    // Rain MIN_VALID = 4 step recovery after jump settles without null
    rain_ctx_t rstep;
    rain_init(&rstep, 1000UL);
    for (uint8_t i = 0U; i < 8U; i++) {
        (void)win16_push(&rstep.win_adc, (i == 0U) ? 445U : 1023U, RAIN_MAX_JUMP_ADC, &sp);
    }
    rain_finish_window(&rstep);
    assert(rstep.live_valid && rstep.live_adc == 1023U);
}

static void test_lfinal_stat_cnt_rollover(void) {
    bool sp = false;
    sht40_ctx_t sht;
    sht40_init(&sht, 1000UL);
    sht.stat_cnt = UINT16_MAX;
    sht.st_t = (stat16_t){ 7500U, 8500U, 500000000UL };
    sht.st_rh = (stat16_t){ 4000U, 6000U, 300000000UL };
    for (uint8_t i = 0U; i < SHT40_MIN_VALID; i++) {
        assert(win16_pair_push(&sht.win_t, 8000U, SHT40_MAX_JUMP_T,
                               &sht.win_rh, 5000U, SHT40_MAX_JUMP_RH, &sp));
    }
    sht40_finish_window(&sht, 5000UL);
    assert(sht.live_valid);
    assert(sht.stat_cnt == 1U);
    assert(sht.st_t.sum == 8000UL);
    assert(sht.st_t.min == 8000U);
    assert(sht.st_rh.sum == 5000UL);

    bmp280_ctx_t bmp;
    bmp280_init(&bmp, 1000UL);
    bmp.ready = true;
    bmp.stat_cnt = UINT16_MAX;
    bmp.st_p = (stat32_t){ 90000UL, 110000UL, 2000000000UL };
    for (uint8_t i = 0U; i < BMP280_MIN_VALID; i++) {
        assert(win16_win32_pair_push(&bmp.win_t, 8000U, BMP280_MAX_JUMP_T,
                                     &bmp.win_p, 101325UL, BMP280_MAX_JUMP_P_PA, &sp));
    }
    bmp280_finish_window(&bmp, 5000UL);
    assert(bmp.live_valid);
    assert(bmp.stat_cnt == 1U);
    assert(bmp.st_p.sum == 101325UL);

    ds18b20_bus_t ds;
    ds18b20_init(&ds, 1000UL);
    ds.dev[0].enabled = 1U;
    ds.dev[0].present = 1U;
    ds.dev[0].stat_cnt = UINT16_MAX;
    ds.dev[0].st_t = (stat16_t){ 7500U, 8500U, 500000000UL };
    for (uint8_t i = 0U; i < DS18B20_MIN_VALID; i++) {
        assert(win16_meta_push(&ds.dev[0].win_meta, ds.dev[0].win_buf, 8000U, MAX_JUMP_T, &sp));
    }
    ds18b20_finish_window(&ds, 5000UL);
    assert(ds.dev[0].live_valid == 1U);
    assert(ds.dev[0].stat_cnt == 1U);
    assert(ds.dev[0].st_t.sum == 8000UL);

    ultrasonic_ctx_t us;
    ultrasonic_init(&us, 1000UL);
    us.stat_cnt = UINT16_MAX;
    us.st_mm = (stat16_t){ 1000U, 2000U, 90000000UL };
    for (uint8_t i = 0U; i < USONIC_MIN_VALID; i++) {
        assert(win16_push(&us.win_mm, 1200U, USONIC_MAX_JUMP_MM, &sp));
    }
    ultrasonic_finish_window(&us, 5000UL);
    assert(us.live_valid);
    assert(us.stat_cnt == 1U);
    assert(us.st_mm.sum == 1200UL);
}

static void test_lfinal_rain_and_uart(void) {
    // LFINAL-04: rain_poll() stays phase-anchored at 500 ms across 75 ms ADC contention
    rain_ctx_t r_cad;
    rain_init(&r_cad, 1000UL);
    for (uint16_t ms = 0U; ms < 4000U; ms++) {
        bool ext_busy = (ms % RAIN_SAMPLE_MS) < 75U;
        rain_poll(&r_cad, 1000UL + ms, ext_busy);
    }
    assert(r_cad.t_samp == 4500UL);
    rain_poll(&r_cad, 7000UL, false); // > 2*RAIN_SAMPLE_MS gap catches up cleanly to now
    assert(r_cad.t_samp == 7000UL);

    // LFINAL-06: post-RX stale latches across 49.7-day wrap until next valid RX
    uart_init();
    uint32_t eb = 0UL;
    bool es = false;
    uart_cmd_out_t cmd;
    const char ok_ep[] = "{\"ep\":1796200000}\n";
    uart_test_feed_rx(ok_ep, strlen(ok_ep));
    uart_poll_commands(1000UL, 10UL, &eb, &es, &cmd);
    assert(!uart_has_link_fault(1000UL + UART_RX_STALE_MS));
    assert(uart_has_link_fault(1000UL + UART_RX_STALE_MS + 1UL));
    assert(uart_has_link_fault(1005UL));
    uart_test_feed_rx(ok_ep, strlen(ok_ep));
    uart_poll_commands(1010UL, 20UL, &eb, &es, &cmd);
    assert(!uart_has_link_fault(1020UL));
}

static void test_lfinal_sht40_heat_wait_busy(void) {
    // LFINAL-05: SHT_HEAT_WAIT timeout due to busy TWI must enter 20 s SHT_COOL, never SHT_IDLE
    mock_twi_enabled = true;
    mock_twi_err = false;
    mock_twi_busy = false;
    mock_sht_cmd = SHT40_CMD_MEAS;
    mock_sht_wet = true;
    sht40_ctx_t sht;
    uint32_t now = 1000UL;
    sht40_init(&sht, now);
    for (uint16_t s = 0U; s < 400U && !sht.has_heated; s++) {
        sht40_poll(&sht, now);
        now += 20UL;
    }
    sht40_poll(&sht, now);
    assert(sht.has_heated);
    assert(sht.state == 7U); // SHT_HEAT_WAIT

    mock_twi_busy = true;
    sht40_poll(&sht, sht.t_heat + 1219UL);
    assert(sht.state == 7U);
    now = sht.t_heat + 1220UL;
    sht40_poll(&sht, now);
    assert(sht.state == 9U); // SHT_COOL enforced even without I2C slot
    assert(sht.fault);
    assert(sht.need_reinit);

    mock_twi_busy = false;
    mock_sht_cmd = 0xAAU;
    for (uint32_t dt = 0UL; dt < 19900UL; dt += 100UL) {
        sht40_poll(&sht, now + dt);
    }
    assert(mock_sht_cmd == 0xAAU);
    assert(sht.state == 9U);
    sht40_poll(&sht, now + 20100UL);
    sht40_poll(&sht, now + 20120UL);
    assert(mock_sht_cmd == SHT40_CMD_RST);

    mock_twi_enabled = false;
    mock_sht_wet = false;
}

static void test_report8_lfinal_fixes(void) {
    test_lfinal_stat_cnt_rollover();
    test_lfinal_rain_and_uart();
    test_lfinal_sht40_heat_wait_busy();
}

int main(void) {
    test_probes_raw();
    test_rain_sensor();
    test_ultrasonic_sensor();
    test_multi_rate_windows_and_sensors();
    test_sampler_math_and_windows();
    test_crc_and_config();
    test_ds18b20_hotswap_autoscale();
    test_ds18b20_water_eeprom_and_hotswap();
    test_report2_regressions();
    test_led_states();
    test_uart_protocol_and_adversarial_fuzz();
    test_twi_sensors_e2e_and_ubsan();
    test_report1_regressions_and_rollover();
    test_phase3_audit_regressions();
    test_report7_leonardo_fixes();
    test_report8_lfinal_fixes();
    printf("ALL FIRMWARE UNIT & ADVERSARIAL TESTS PASSED\n");
    return 0;
}
