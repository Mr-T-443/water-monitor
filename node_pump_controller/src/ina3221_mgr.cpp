#include "ina3221_mgr.h"
#include <string.h>

#ifndef UNIT_TEST_HOST
#include <Arduino.h>
#include <Wire.h>
#endif

#define INA_REG_CONFIG      0x00U
#define INA_REG_MASK_EN     0x0FU
#define INA_REG_MANUF_ID    0xFEU
#define INA_REG_DIE_ID      0xFFU

// 3 channels enabled, AVG=4 (001), VBUS CT=4.156ms (110), VSHUNT CT=4.156ms (110), triggered (011)
#define INA_CFG_TRIGGER     0x73B3U
#define INA_CVRF_BIT        0x0001U
#define INA_EXPECTED_MANUF  0x5449U
#define INA_EXPECTED_DIE    0x3220U
#define INA_BUS_MAX_MV      32760U

void ina3221_mgr_init(ina3221_mgr_t *ctx, uint32_t now_ms) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    ctx->state = INA_ST_PROBE;
    ctx->state_since_ms = now_ms;
    ctx->last_sample_ms = now_ms;
    ctx->backoff_ms = INA3221_RETRY_MIN_MS;
}

uint16_t ina3221_raw_bus_to_mv(uint16_t raw_reg) {
    // Bits [15:3] = bus voltage, 8 mV/LSB (sign bit 15 clamped for negative glitch)
    int16_t signed_raw = static_cast<int16_t>(raw_reg);
    if (signed_raw <= 0) return 0U;
    uint32_t mv = static_cast<uint32_t>(signed_raw >> 3) * 8UL;
    return (mv > INA_BUS_MAX_MV) ? INA_BUS_MAX_MV : static_cast<uint16_t>(mv);
}

int16_t ina3221_raw_shunt_to_0p01mv(int16_t raw_reg) {
    // Bits [15:3] = signed 2's complement shunt voltage, 40 uV/LSB = 4 x 0.01 mV
    int32_t steps = static_cast<int32_t>(raw_reg >> 3);
    int32_t val = steps * 4L;
#if INA3221_INVERT_SHUNT
    val = -val;
#endif
    if (val > 16380L) val = 16380L;
    if (val < -16384L) val = -16384L;
    return static_cast<int16_t>(val);
}

int32_t ina3221_calc_cur_0p1ma(int16_t shunt_0p01mv, uint16_t shunt_mohm) {
    if (shunt_mohm == 0U) return 0L;
    // I(0.1mA) = (shunt_0p01mv * 100) / shunt_mohm (rounded half away from zero)
    int32_t num = static_cast<int32_t>(shunt_0p01mv) * 100L;
    int32_t half = static_cast<int32_t>(shunt_mohm >> 1);
    return (num >= 0L) ? ((num + half) / static_cast<int32_t>(shunt_mohm))
                       : ((num - half) / static_cast<int32_t>(shunt_mohm));
}

int32_t ina3221_calc_pwr_mw(uint16_t bus_mv, int32_t cur_0p1ma) {
    // P(mW) = (bus_mv * cur_0p1ma) / 10000
    int64_t prod = static_cast<int64_t>(bus_mv) * static_cast<int64_t>(cur_0p1ma);
    if (prod >= 0LL) return static_cast<int32_t>((prod + 5000LL) / 10000LL);
    return -static_cast<int32_t>(((-prod) + 5000LL) / 10000LL);
}

static uint16_t trimmed_mean_u16(const uint16_t *win, uint8_t cnt) {
    uint16_t s[INA3221_WIN_CAP];
    for (uint8_t i = 0U; i < cnt; i++) s[i] = win[i];
    for (uint8_t i = 1U; i < cnt; i++) {
        uint16_t key = s[i];
        uint8_t j = i;
        while (j > 0U && s[j - 1U] > key) {
            s[j] = s[j - 1U];
            j--;
        }
        s[j] = key;
    }
    uint8_t trim = (cnt >= 4U) ? static_cast<uint8_t>(cnt >> 2) : 0U;
    uint32_t sum = 0UL;
    uint8_t kept = static_cast<uint8_t>(cnt - (trim * 2U));
    for (uint8_t i = trim; i < static_cast<uint8_t>(cnt - trim); i++) sum += s[i];
    return static_cast<uint16_t>((sum + (kept >> 1)) / kept);
}

static int16_t trimmed_mean_i16(const int16_t *win, uint8_t cnt) {
    int16_t s[INA3221_WIN_CAP];
    for (uint8_t i = 0U; i < cnt; i++) s[i] = win[i];
    for (uint8_t i = 1U; i < cnt; i++) {
        int16_t key = s[i];
        uint8_t j = i;
        while (j > 0U && s[j - 1U] > key) {
            s[j] = s[j - 1U];
            j--;
        }
        s[j] = key;
    }
    uint8_t trim = (cnt >= 4U) ? static_cast<uint8_t>(cnt >> 2) : 0U;
    int32_t sum = 0L;
    uint8_t kept = static_cast<uint8_t>(cnt - (trim * 2U));
    for (uint8_t i = trim; i < static_cast<uint8_t>(cnt - trim); i++) sum += s[i];
    return static_cast<int16_t>((sum >= 0L) ? ((sum + (kept >> 1)) / kept)
                                            : ((sum - (kept >> 1)) / kept));
}

bool ina3221_feed_raw_sample(ina3221_mgr_t *ctx, uint8_t ch,
                             uint16_t raw_bus, int16_t raw_shunt) {
    if (!ctx || ch >= INA3221_CH_COUNT) return false;
    ina_rail_t *r = &ctx->rail[ch];

    r->bus_win[r->win_idx]   = ina3221_raw_bus_to_mv(raw_bus);
    r->shunt_win[r->win_idx] = ina3221_raw_shunt_to_0p01mv(raw_shunt);
    r->win_idx = static_cast<uint8_t>((r->win_idx + 1U) % INA3221_WIN_CAP);
    if (r->win_cnt < INA3221_WIN_CAP) r->win_cnt++;

    r->bus_mv       = trimmed_mean_u16(r->bus_win, r->win_cnt);
    r->shunt_0p01mv = trimmed_mean_i16(r->shunt_win, r->win_cnt);
    r->cur_0p1ma    = ina3221_calc_cur_0p1ma(r->shunt_0p01mv, INA3221_SHUNT_MOHM);
    r->pwr_mw       = ina3221_calc_pwr_mw(r->bus_mv, r->cur_0p1ma);
    r->valid        = true;
    return true;
}

#ifndef UNIT_TEST_HOST
static const uint8_t kInaAddrs[4] = { 0x40U, 0x41U, 0x42U, 0x43U };

static void i2c_bus_recover(void) {
    pinMode(INA_I2C_SDA_PIN, INPUT_PULLUP);
    pinMode(INA_I2C_SCL_PIN, OUTPUT_OPEN_DRAIN);
    digitalWrite(INA_I2C_SCL_PIN, HIGH);
    for (uint8_t i = 0U; i < 9U; i++) {
        digitalWrite(INA_I2C_SCL_PIN, LOW);
        delayMicroseconds(5U);
        digitalWrite(INA_I2C_SCL_PIN, HIGH);
        delayMicroseconds(5U);
        if (digitalRead(INA_I2C_SDA_PIN) == HIGH) break;
    }
    // Issue explicit STOP condition (SDA LOW -> SCL HIGH -> SDA HIGH) before Wire.begin()
    pinMode(INA_I2C_SDA_PIN, OUTPUT_OPEN_DRAIN);
    digitalWrite(INA_I2C_SDA_PIN, LOW);
    delayMicroseconds(5U);
    digitalWrite(INA_I2C_SCL_PIN, HIGH);
    delayMicroseconds(5U);
    digitalWrite(INA_I2C_SDA_PIN, HIGH);
    delayMicroseconds(5U);
    Wire.begin(INA_I2C_SDA_PIN, INA_I2C_SCL_PIN);
    Wire.setClock(INA3221_I2C_HZ);
    Wire.setClockStretchLimit(1000U);
}

static bool i2c_write_u16(uint8_t addr, uint8_t reg, uint16_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(static_cast<uint8_t>(val >> 8));
    Wire.write(static_cast<uint8_t>(val & 0xFFU));
    return Wire.endTransmission(true) == 0U;
}

static bool i2c_read_u16(uint8_t addr, uint8_t reg, uint16_t *out) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(true) != 0U) return false;
    if (Wire.requestFrom(static_cast<int>(addr), 2) != 2) return false;
    uint16_t hi = static_cast<uint16_t>(Wire.read());
    uint16_t lo = static_cast<uint16_t>(Wire.read());
    *out = static_cast<uint16_t>((hi << 8) | lo);
    return true;
}

static void invalidate_all_rails(ina3221_mgr_t *ctx) {
    for (uint8_t i = 0U; i < INA3221_CH_COUNT; i++) {
        ctx->rail[i].valid = false;
        ctx->rail[i].win_cnt = 0U;
        ctx->rail[i].win_idx = 0U;
    }
}

static uint32_t next_ina_backoff(uint32_t cur) {
    if (cur < INA3221_RETRY_MIN_MS) return INA3221_RETRY_MIN_MS;
    if (cur >= (INA3221_RETRY_MAX_MS / 2UL)) return INA3221_RETRY_MAX_MS;
    return cur * 2UL;
}

static void handle_ina_error(ina3221_mgr_t *ctx, uint32_t now_ms) {
    ctx->err_total++;
    if (++ctx->err_streak < INA3221_MAX_ERRORS) {
        ctx->state = INA_ST_IDLE;
        return;
    }
    ctx->online = false;
    ctx->err_streak = 0U;
    invalidate_all_rails(ctx);
    i2c_bus_recover();
    ctx->state = INA_ST_FAULT;
    ctx->state_since_ms = now_ms;
    ctx->backoff_ms = next_ina_backoff(ctx->backoff_ms);
}

static bool probe_addr(uint8_t addr) {
    uint16_t manuf = 0U;
    uint16_t die = 0U;
    if (!i2c_read_u16(addr, INA_REG_MANUF_ID, &manuf)) return false;
    if (!i2c_read_u16(addr, INA_REG_DIE_ID, &die)) return false;
    return manuf == INA_EXPECTED_MANUF && die == INA_EXPECTED_DIE;
}

static void poll_ina_probe(ina3221_mgr_t *ctx, uint32_t now_ms) {
    uint8_t cand = kInaAddrs[ctx->addr_idx % 4U];
    ctx->addr_idx = static_cast<uint8_t>((ctx->addr_idx + 1U) % 4U);

    if (probe_addr(cand)) {
        ctx->addr = cand;
        ctx->online = true;
        ctx->err_streak = 0U;
        ctx->backoff_ms = INA3221_RETRY_MIN_MS;
        ctx->state = INA_ST_IDLE;
        ctx->last_sample_ms = now_ms - INA3221_SAMPLE_MS;
        return;
    }
    if (ctx->addr_idx == 0U) {
        ctx->online = false;
        ctx->state = INA_ST_FAULT;
        ctx->state_since_ms = now_ms;
        ctx->backoff_ms = next_ina_backoff(ctx->backoff_ms);
    }
}

static void poll_ina_wait_conv(ina3221_mgr_t *ctx, uint32_t now_ms) {
    if (elapsed_ms_safe(now_ms, ctx->state_since_ms) < INA3221_CONV_WAIT_MS) return;

    uint16_t mask_en = 0U;
    if (!i2c_read_u16(ctx->addr, INA_REG_MASK_EN, &mask_en) ||
        (mask_en & INA_CVRF_BIT) == 0U) {
        handle_ina_error(ctx, now_ms);
        return;
    }

    for (uint8_t ch = 0U; ch < INA3221_CH_COUNT; ch++) {
        uint16_t raw_shunt = 0U;
        uint16_t raw_bus = 0U;
        uint8_t reg_shunt = static_cast<uint8_t>(0x01U + ch * 2U);
        uint8_t reg_bus   = static_cast<uint8_t>(0x02U + ch * 2U);
        if (!i2c_read_u16(ctx->addr, reg_shunt, &raw_shunt) ||
            !i2c_read_u16(ctx->addr, reg_bus, &raw_bus)) {
            handle_ina_error(ctx, now_ms);
            return;
        }
        (void)ina3221_feed_raw_sample(ctx, ch, raw_bus, static_cast<int16_t>(raw_shunt));
    }

    ctx->err_streak = 0U;
    ctx->state = INA_ST_IDLE;
}

void ina3221_hw_init(ina3221_mgr_t *ctx, uint32_t now_ms) {
    ina3221_mgr_init(ctx, now_ms);
#if INA3221_ENABLED
    Wire.begin(INA_I2C_SDA_PIN, INA_I2C_SCL_PIN);
    Wire.setClock(INA3221_I2C_HZ);
    Wire.setClockStretchLimit(1000U);
#endif
}

void ina3221_mgr_poll(ina3221_mgr_t *ctx, uint32_t now_ms) {
#if INA3221_ENABLED
    if (!ctx) return;
    if (ctx->state == INA_ST_PROBE) {
        poll_ina_probe(ctx, now_ms);
        return;
    }
    if (ctx->state == INA_ST_IDLE) {
        if (elapsed_ms_safe(now_ms, ctx->last_sample_ms) < INA3221_SAMPLE_MS) return;
        ctx->last_sample_ms = now_ms;
        if (!i2c_write_u16(ctx->addr, INA_REG_CONFIG, INA_CFG_TRIGGER)) {
            handle_ina_error(ctx, now_ms);
            return;
        }
        ctx->state = INA_ST_WAIT_CONV;
        ctx->state_since_ms = now_ms;
        return;
    }
    if (ctx->state == INA_ST_WAIT_CONV) {
        poll_ina_wait_conv(ctx, now_ms);
        return;
    }
    if (elapsed_ms_safe(now_ms, ctx->state_since_ms) >= ctx->backoff_ms) {
        ctx->state = INA_ST_PROBE;
        ctx->state_since_ms = now_ms;
    }
#else
    (void)ctx;
    (void)now_ms;
#endif
}
#endif
