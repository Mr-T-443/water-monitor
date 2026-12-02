#include "tds_mgr.h"
#include "espnow_link.h"
#include "leo_uart.h"
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#ifndef UNIT_TEST_HOST
#include <Arduino.h>
#include <EEPROM.h>
#include <pgmspace.h>
#else
#define PSTR(s) (s)
#define snprintf_P snprintf
#endif

#define ESP_NV_MAGIC      0x574D4333UL  // "WMC3"
#define ESP_NV_EE_BYTES   64U

typedef struct {
    uint32_t magic;
    uint32_t tds_k25;
    uint16_t tds_alpha_pct10;
    uint16_t tds_r_lead_ohm;
    uint16_t wet_on_adc;
    uint16_t wet_off_adc;
    uint16_t ulvl_empty_mm;
    uint16_t ulvl_full_mm;
    uint8_t  has_custom_wrom;
    uint8_t  water_rom[8];
    uint8_t  has_pump_mac;
    uint8_t  pump_mac[6];
    uint16_t crc16;
} esp_nv_cfg_t;

static_assert(sizeof(esp_nv_cfg_t) <= ESP_NV_EE_BYTES, "esp_nv_cfg_t exceeds EEPROM sector");

#ifdef UNIT_TEST_HOST
static esp_nv_cfg_t sim_esp_ee;
void tds_mgr_test_reset_eeprom(void) { memset(&sim_esp_ee, 0xFF, sizeof(sim_esp_ee)); }
void tds_mgr_test_corrupt_eeprom(void) { sim_esp_ee.crc16 ^= 0x5A5AU; }
static void nv_read(esp_nv_cfg_t *out) { *out = sim_esp_ee; }
static void nv_write(const esp_nv_cfg_t *in) { sim_esp_ee = *in; }
#else
static bool g_ee_ready = false;
static void nv_ensure(void) {
    if (!g_ee_ready) {
        EEPROM.begin(ESP_NV_EE_BYTES);
        g_ee_ready = true;
    }
}
static void nv_read(esp_nv_cfg_t *out) {
    nv_ensure();
    EEPROM.get(0, *out);
}
static void nv_write(const esp_nv_cfg_t *in) {
    nv_ensure();
    EEPROM.put(0, *in);
    (void)EEPROM.commit();
}
#endif

/* ============================================================================
 * 1. CONFIG VALIDATION, DEFAULTS & CRC16 FLASH EEPROM PERSISTENCE
 * ========================================================================== */
static void load_default_cfg(esp_runtime_cfg_t *cfg) {
    cfg->tds_k25         = ESP_CFG_TDS_K25_DEFAULT;
    cfg->tds_alpha_pct10 = ESP_CFG_TDS_ALPHA_PCT10;
    cfg->tds_r_lead_ohm  = ESP_CFG_TDS_R_LEAD_OHM;
    cfg->wet_on_adc      = PROBE_WET_ON_ADC;
    cfg->wet_off_adc     = PROBE_WET_OFF_ADC;
    cfg->ulvl_empty_mm   = ESP_CFG_ULVL_EMPTY_MM;
    cfg->ulvl_full_mm    = ESP_CFG_ULVL_FULL_MM;
    cfg->has_custom_wrom = false;
    memset(cfg->water_rom, 0, sizeof(cfg->water_rom));
    cfg->has_pump_mac    = false;
    memset(cfg->pump_mac, 0, sizeof(cfg->pump_mac));
}

static bool ulvl_cfg_valid(uint16_t empty_mm, uint16_t full_mm) {
    if (empty_mm == 0U && full_mm == 0U) return true;
    return empty_mm > full_mm && empty_mm <= 4500U;
}

static bool tds_and_probe_cfg_valid(const esp_runtime_cfg_t *c) {
    if (c->tds_alpha_pct10 > 50U || c->tds_r_lead_ohm >= TDS_R_MAX_OHM) return false;
    return c->wet_on_adc > 0U && c->wet_on_adc < c->wet_off_adc && c->wet_off_adc <= 1023U;
}

static bool runtime_cfg_valid(const esp_runtime_cfg_t *c) {
    if (!c || !tds_and_probe_cfg_valid(c)) return false;
    if (c->has_custom_wrom && !leo_uart_ds18b20_rom_valid(c->water_rom)) return false;
    if (c->has_pump_mac && !espnow_mac_is_valid_unicast(c->pump_mac)) return false;
    return ulvl_cfg_valid(c->ulvl_empty_mm, c->ulvl_full_mm);
}

static uint16_t nv_cfg_crc(const esp_nv_cfg_t *nv) {
    return espnow_crc16(reinterpret_cast<const uint8_t *>(nv),
                        offsetof(esp_nv_cfg_t, crc16));
}

static void save_nv_cfg(const esp_runtime_cfg_t *cfg) {
    esp_nv_cfg_t nv;
    memset(&nv, 0, sizeof(nv));
    nv.magic           = ESP_NV_MAGIC;
    nv.tds_k25         = cfg->tds_k25;
    nv.tds_alpha_pct10 = cfg->tds_alpha_pct10;
    nv.tds_r_lead_ohm  = cfg->tds_r_lead_ohm;
    nv.wet_on_adc      = cfg->wet_on_adc;
    nv.wet_off_adc     = cfg->wet_off_adc;
    nv.ulvl_empty_mm   = cfg->ulvl_empty_mm;
    nv.ulvl_full_mm    = cfg->ulvl_full_mm;
    nv.has_custom_wrom = cfg->has_custom_wrom ? 1U : 0U;
    memcpy(nv.water_rom, cfg->water_rom, sizeof(nv.water_rom));
    nv.has_pump_mac    = cfg->has_pump_mac ? 1U : 0U;
    memcpy(nv.pump_mac, cfg->pump_mac, sizeof(nv.pump_mac));
    nv.crc16           = nv_cfg_crc(&nv);
    nv_write(&nv);
}

static bool load_nv_cfg(esp_runtime_cfg_t *out) {
    esp_nv_cfg_t nv;
    nv_read(&nv);
    if (nv.magic != ESP_NV_MAGIC || nv.crc16 != nv_cfg_crc(&nv)) return false;

    esp_runtime_cfg_t candidate{};
    candidate.tds_k25         = nv.tds_k25;
    candidate.tds_alpha_pct10 = nv.tds_alpha_pct10;
    candidate.tds_r_lead_ohm  = nv.tds_r_lead_ohm;
    candidate.wet_on_adc      = nv.wet_on_adc;
    candidate.wet_off_adc     = nv.wet_off_adc;
    candidate.ulvl_empty_mm   = nv.ulvl_empty_mm;
    candidate.ulvl_full_mm    = nv.ulvl_full_mm;
    candidate.has_custom_wrom = (nv.has_custom_wrom != 0U);
    memcpy(candidate.water_rom, nv.water_rom, sizeof(candidate.water_rom));
    candidate.has_pump_mac    = (nv.has_pump_mac != 0U);
    memcpy(candidate.pump_mac, nv.pump_mac, sizeof(candidate.pump_mac));
    if (!runtime_cfg_valid(&candidate)) return false;
    *out = candidate;
    return true;
}

bool tds_mgr_set_water_rom(tds_mgr_t *ctx, bool use_default, const uint8_t rom[8]) {
    if (!ctx) return false;
    if (!use_default && !leo_uart_ds18b20_rom_valid(rom)) return false;

    bool changed = use_default ? ctx->cfg.has_custom_wrom
                               : (!ctx->cfg.has_custom_wrom ||
                                  memcmp(ctx->cfg.water_rom, rom, 8U) != 0);
    ctx->cfg.has_custom_wrom = !use_default;
    if (use_default) memset(ctx->cfg.water_rom, 0, sizeof(ctx->cfg.water_rom));
    else memcpy(ctx->cfg.water_rom, rom, sizeof(ctx->cfg.water_rom));

    if (changed) {
        ctx->st_cnt = 0U;
        ctx->live_valid = false;
        save_nv_cfg(&ctx->cfg);
    }
    return true;
}

bool tds_mgr_set_pump_mac(tds_mgr_t *ctx, const uint8_t mac[6]) {
    if (!ctx || !espnow_mac_is_valid_unicast(mac)) return false;
    if (ctx->cfg.has_pump_mac && memcmp(ctx->cfg.pump_mac, mac, 6U) == 0) {
        return false; // Unchanged: avoid unnecessary flash erase
    }
    ctx->cfg.has_pump_mac = true;
    memcpy(ctx->cfg.pump_mac, mac, 6U);
    save_nv_cfg(&ctx->cfg);
    return true;
}

void tds_mgr_init(tds_mgr_t *ctx, uint32_t now_ms) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    ctx->stat_epoch_ms = now_ms;
    if (!load_nv_cfg(&ctx->cfg)) {
        load_default_cfg(&ctx->cfg);
    }
}

void tds_mgr_reset_defaults(tds_mgr_t *ctx) {
    if (!ctx) return;
    bool keep_mac = ctx->cfg.has_pump_mac;
    uint8_t saved_mac[6] = {0};
    if (keep_mac) memcpy(saved_mac, ctx->cfg.pump_mac, sizeof(saved_mac));
    load_default_cfg(&ctx->cfg);
    if (keep_mac) {
        ctx->cfg.has_pump_mac = true;
        memcpy(ctx->cfg.pump_mac, saved_mac, sizeof(saved_mac));
    }
    ctx->st_cnt = 0U;
    ctx->live_valid = false;
    save_nv_cfg(&ctx->cfg);
}

/* ============================================================================
 * 2. PURE 32-BIT FIXED-POINT TEMPERATURE-COMPENSATED TDS MATH
 * ========================================================================== */
static uint32_t temp_factor_5000(int16_t temp_c100, uint16_t alpha_pct10) {
    int32_t f = 5000L + ((int32_t)alpha_pct10 * ((int32_t)temp_c100 - 2500L)) / 20L;
    if (f < 1000L) return 1000UL;
    if (f > 15000L) return 15000UL;
    return (uint32_t)f;
}

static uint16_t effective_r_ohm(uint16_t r1_ohm, uint16_t r_lead_ohm) {
    if (r1_ohm <= r_lead_ohm) return 0U;
    uint16_t r_eff = (uint16_t)(r1_ohm - r_lead_ohm);
    if (r_eff < TDS_R_MIN_OHM || r_eff > TDS_R_MAX_OHM) return 0U;
    return r_eff;
}

uint32_t tds_calc_k25(uint16_t ppm, uint16_t r1_ohm, int16_t temp_c100,
                      uint16_t alpha_pct10, uint16_t r_lead_ohm) {
    uint16_t r_eff = effective_r_ohm(r1_ohm, r_lead_ohm);
    if (ppm == 0U || ppm > TDS_MAX_PPM || r_eff == 0U) return 0UL;
    if (temp_c100 < TDS_T_MIN_C100 || temp_c100 > TDS_T_MAX_C100) return 0UL;

    uint32_t f_cal = temp_factor_5000(temp_c100, alpha_pct10);
    uint32_t base = (uint32_t)ppm * (uint32_t)r_eff;
    return (base / 5000UL) * f_cal + ((base % 5000UL) * f_cal + 2500UL) / 5000UL;
}

uint16_t tds_calc_ppm(uint32_t k25, uint16_t r1_ohm, int16_t water_temp_c100,
                      uint16_t alpha_pct10, uint16_t r_lead_ohm) {
    uint16_t r_eff = effective_r_ohm(r1_ohm, r_lead_ohm);
    if (k25 == 0UL || r_eff == 0U) return 0U;
    if (water_temp_c100 < TDS_T_MIN_C100 || water_temp_c100 > TDS_T_MAX_C100) return 0U;

    uint32_t f_now = temp_factor_5000(water_temp_c100, alpha_pct10);
    uint32_t num = k25;
    uint32_t den = (uint32_t)r_eff * f_now;
    while (num > 850000UL && den > 1UL) {
        num >>= 1;
        den >>= 1;
    }

    uint32_t ppm = (den > 0UL) ? ((num * 5000UL + (den >> 1)) / den) : 0UL;
    if (ppm > TDS_MAX_PPM) ppm = TDS_MAX_PPM;
    return (uint16_t)ppm;
}

bool tds_mgr_calibrate(tds_mgr_t *ctx, uint16_t ppm, bool has_temp, int16_t temp_c100) {
    if (!ctx) return false;
    if (ppm == 0U) {
        ctx->cfg.tds_k25 = 0UL;
        ctx->st_cnt = 0U;
        ctx->live_valid = false;
        save_nv_cfg(&ctx->cfg);
        return true;
    }

    if (!ctx->last_r1_valid || (!has_temp && !ctx->last_water_valid)) return false;
    int16_t t_cal = has_temp ? temp_c100 : ctx->last_water_c100;
    uint32_t k25 = tds_calc_k25(ppm, ctx->last_r1_ohm, t_cal,
                                ctx->cfg.tds_alpha_pct10, ctx->cfg.tds_r_lead_ohm);
    if (k25 == 0UL) return false;

    ctx->cfg.tds_k25 = k25;
    ctx->st_cnt = 0U;
    ctx->live_valid = false;
    save_nv_cfg(&ctx->cfg);
    return true;
}

bool tds_mgr_apply_cfg(tds_mgr_t *ctx, const esp_runtime_cfg_t *next_cfg) {
    if (!ctx || !runtime_cfg_valid(next_cfg)) return false;
    bool reset_stats = (next_cfg->tds_k25 != ctx->cfg.tds_k25 ||
                        next_cfg->tds_alpha_pct10 != ctx->cfg.tds_alpha_pct10 ||
                        next_cfg->tds_r_lead_ohm != ctx->cfg.tds_r_lead_ohm);
    ctx->cfg = *next_cfg;
    if (reset_stats) {
        ctx->st_cnt = 0U;
        ctx->live_valid = false;
    }
    save_nv_cfg(&ctx->cfg);
    return true;
}

/* ============================================================================
 * 3. BOUNDED LEONARDO JSONL EXTRACTION, STATS & IN-PLACE SPLICE
 * ========================================================================== */
static const char *find_subseq(const char *hay, size_t hay_len,
                               const char *needle, size_t n_len) {
    if (!hay || !needle || n_len == 0U || hay_len < n_len) return nullptr;
    const char *p = hay;
    const char *end = hay + (hay_len - n_len) + 1U;
    while (p < end) {
        const char *hit = static_cast<const char *>(memchr(p, needle[0], (size_t)(end - p)));
        if (!hit) return nullptr;
        if (memcmp(hit, needle, n_len) == 0) return hit;
        p = hit + 1;
    }
    return nullptr;
}

static const char *skip_ws(const char *p, const char *end) {
    while (p < end && (*p == ' ' || *p == '\t')) p++;
    return p;
}

static bool is_digit_ch(char c) {
    return c >= '0' && c <= '9';
}

static bool has_array_delim(const char *p, const char *end) {
    p = skip_ws(p, end);
    return p < end && (*p == ',' || *p == ']');
}

static bool parse_u16_bounded(const char **pp, const char *end, uint16_t max_val,
                              uint16_t *out) {
    const char *p = *pp;
    if (p >= end || !is_digit_ch(*p)) return false;
    uint32_t acc = 0UL;
    uint8_t digits = 0U;
    while (p < end && is_digit_ch(*p)) {
        acc = acc * 10UL + (uint8_t)(*p++ - '0');
        if (++digits > 5U || acc > (uint32_t)max_val) return false;
    }
    *pp = p;
    *out = (uint16_t)acc;
    return true;
}

static bool extract_probe_r1(const char *prb, const char *end, uint16_t *r1_out) {
    const char *rk = find_subseq(prb, (size_t)(end - prb), "\"r\":[", 5U);
    if (!rk) return false;
    const char *p = skip_ws(rk + 5U, end);
    uint16_t val = 0U;
    if (!parse_u16_bounded(&p, end, 65535U, &val)) return false;
    if (!has_array_delim(p, end)) return false;
    *r1_out = val;
    return true;
}

static bool parse_temp_frac(const char **pp, const char *end, uint8_t *frac_out) {
    const char *p = *pp;
    uint8_t frac = 0U;
    if (p < end && *p == '.') {
        p++;
        if (p >= end || !is_digit_ch(*p)) return false;
        frac = (uint8_t)((*p++ - '0') * 10U);
        if (p < end && is_digit_ch(*p)) frac += (uint8_t)(*p++ - '0');
        while (p < end && is_digit_ch(*p)) p++;
    }
    *pp = p;
    *frac_out = frac;
    return true;
}

static bool parse_signed_temp_c100(const char *p, const char *end, int16_t *out) {
    bool neg = (p < end && *p == '-');
    if (neg) p++;
    uint16_t whole = 0U;
    uint8_t frac = 0U;
    if (!parse_u16_bounded(&p, end, 125U, &whole)) return false;
    if (!parse_temp_frac(&p, end, &frac)) return false;
    if (!has_array_delim(p, end)) return false;
    int32_t mag = (int32_t)whole * 100L + (int32_t)frac;
    *out = (int16_t)(neg ? -mag : mag);
    return true;
}

static bool extract_water_temp_c100(const char *jsonl, const char *end, int16_t *t_out) {
    const char *ds = find_subseq(jsonl, (size_t)(end - jsonl), "\"ds18b20\":", 10U);
    if (!ds) return false;
    const char *wt = find_subseq(ds, (size_t)(end - ds), "\"water\":", 8U);
    if (!wt) return false;
    const char *tk = find_subseq(wt, (size_t)(end - wt), "\"t\":[", 5U);
    if (!tk) return false;
    return parse_signed_temp_c100(skip_ws(tk + 5U, end), end, t_out);
}

static void record_tds_stat(tds_mgr_t *ctx, uint32_t now_ms, uint16_t ppm) {
    if ((uint32_t)(now_ms - ctx->stat_epoch_ms) >= TDS_STATS_DAY_MS) {
        ctx->st_cnt = 0U;
        ctx->stat_epoch_ms = now_ms;
    }
    if (ctx->st_cnt == 0U) {
        ctx->st_min = ctx->st_max = ppm;
        ctx->st_sum = ppm;
    } else {
        if (ppm < ctx->st_min) ctx->st_min = ppm;
        if (ppm > ctx->st_max) ctx->st_max = ppm;
        ctx->st_sum += ppm;
    }
    ctx->live_ppm = ppm;
    ctx->live_valid = true;
    ctx->st_cnt++;
}

static void splice_tds_into_probes(const char *prb, char *jsonl_buf, uint16_t *len_io,
                                   uint16_t buf_cap, uint16_t live, uint16_t avg,
                                   uint16_t st_min, uint16_t st_max) {
    uint16_t len = *len_io;
    const char *end = jsonl_buf + len;
    const char *tds_null = find_subseq(prb, (size_t)(end - prb), ",\"tds\":null", 11U);
    if (!tds_null) return;

    char rep[36];
    int rn = snprintf_P(rep, sizeof(rep), PSTR(",\"tds\":[%u,%u,%u,%u]"),
                        (unsigned)live, (unsigned)avg, (unsigned)st_min, (unsigned)st_max);
    if (rn <= 0 || (size_t)rn >= sizeof(rep)) return;
    if ((size_t)len - 11U + (size_t)rn >= (size_t)buf_cap) return;

    size_t tail_off = (size_t)(tds_null - jsonl_buf) + 11U;
    size_t tail_len = (size_t)len - tail_off;
    char *dst = jsonl_buf + (tds_null - jsonl_buf);
    memmove(dst + (size_t)rn, dst + 11U, tail_len + 1U);
    memcpy(dst, rep, (size_t)rn);
    *len_io = (uint16_t)((size_t)len - 11U + (size_t)rn);
}

static bool extract_frame_inputs(tds_mgr_t *ctx, const char *jsonl, const char *end,
                                 const char **prb_out, uint16_t *r1_out, int16_t *t_out) {
    const char *prb = find_subseq(jsonl, (size_t)(end - jsonl), "\"probes\":", 9U);
    *prb_out = prb;
    ctx->last_r1_valid = (prb != nullptr && extract_probe_r1(prb, end, r1_out));
    if (ctx->last_r1_valid) ctx->last_r1_ohm = *r1_out;

    ctx->last_water_valid = extract_water_temp_c100(jsonl, end, t_out);
    if (ctx->last_water_valid) ctx->last_water_c100 = *t_out;
    return ctx->last_r1_valid && ctx->last_water_valid;
}

void tds_mgr_process_frame(tds_mgr_t *ctx, uint32_t now_ms, char *jsonl_buf,
                           uint16_t *len_io, uint16_t buf_cap) {
    if (!ctx || !jsonl_buf || !len_io || *len_io < 20U) return;

    const char *end = jsonl_buf + *len_io;
    const char *prb = nullptr;
    uint16_t r1 = 0U;
    int16_t water_c100 = 0;
    if (!extract_frame_inputs(ctx, jsonl_buf, end, &prb, &r1, &water_c100)) {
        ctx->live_valid = false;
        return;
    }

    uint16_t ppm = tds_calc_ppm(ctx->cfg.tds_k25, r1, water_c100,
                                ctx->cfg.tds_alpha_pct10, ctx->cfg.tds_r_lead_ohm);
    if (ppm == 0U) {
        ctx->live_valid = false;
        return;
    }

    record_tds_stat(ctx, now_ms, ppm);
    uint16_t avg = (uint16_t)((ctx->st_sum + (uint32_t)(ctx->st_cnt >> 1)) / (uint32_t)ctx->st_cnt);
    splice_tds_into_probes(prb, jsonl_buf, len_io, buf_cap,
                           ppm, avg, ctx->st_min, ctx->st_max);
}
