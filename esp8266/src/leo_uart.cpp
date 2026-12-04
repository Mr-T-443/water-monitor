#include "leo_uart.h"
#include <stdio.h>
#include <string.h>

#ifndef UNIT_TEST_HOST
#include <Arduino.h>
#include <pgmspace.h>
#else
#define PROGMEM
#define PSTR(s) (s)
#define snprintf_P snprintf
#define strcmp_P strcmp
#define memcmp_P memcmp
#define memcpy_P memcpy
#define pgm_read_byte(addr) (*(const uint8_t *)(addr))
#endif

void leo_uart_state_init(leo_uart_t *ctx) {
    memset(ctx, 0, sizeof(*ctx));
}

static uint8_t ds_crc8_maxim(const uint8_t *data, size_t len) {
    uint8_t crc = 0U;
    for (size_t i = 0U; i < len; i++) {
        uint8_t in = data[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            uint8_t mix = (uint8_t)((crc ^ in) & 0x01U);
            crc >>= 1;
            if (mix) crc ^= 0x8CU;
            in >>= 1;
        }
    }
    return crc;
}

bool leo_uart_ds18b20_rom_valid(const uint8_t rom[8]) {
    return rom && rom[0] == 0x28U && ds_crc8_maxim(rom, 7U) == rom[7];
}

static bool hex_nibble(char ch, uint8_t *out) {
    if (ch >= '0' && ch <= '9') { *out = (uint8_t)(ch - '0'); return true; }
    if (ch >= 'a' && ch <= 'f') { *out = (uint8_t)(10 + (ch - 'a')); return true; }
    if (ch >= 'A' && ch <= 'F') { *out = (uint8_t)(10 + (ch - 'A')); return true; }
    return false;
}

static bool parse_hex_rom8(const char *s, uint8_t out[8]) {
    for (uint8_t i = 0U; i < 8U; i++) {
        uint8_t hi = 0U, lo = 0U;
        if (!hex_nibble(s[i * 2U], &hi) || !hex_nibble(s[i * 2U + 1U], &lo)) return false;
        out[i] = (uint8_t)((hi << 4) | lo);
    }
    return s[16] == '\0' && leo_uart_ds18b20_rom_valid(out);
}

bool leo_uart_parse_wrom_str(const char *s, bool *use_default_out, uint8_t rom_out[8]) {
    if (!s || !use_default_out || !rom_out) return false;
    if (strcmp_P(s, PSTR("default")) == 0) {
        *use_default_out = true;
        memset(rom_out, 0, 8U);
        return true;
    }
    uint8_t tmp[8];
    if (!parse_hex_rom8(s, tmp)) return false;
    *use_default_out = false;
    memcpy(rom_out, tmp, 8U);
    return true;
}

void leo_uart_request_reboot(leo_uart_t *ctx) {
    if (ctx) ctx->restart_pending = true;
}

void leo_uart_request_wrom(leo_uart_t *ctx, bool use_default, const uint8_t rom[8]) {
    if (!ctx) return;
    if (!use_default && !leo_uart_ds18b20_rom_valid(rom)) return;
    ctx->wrom_use_default = use_default;
    if (use_default) memset(ctx->wrom_bytes, 0, sizeof(ctx->wrom_bytes));
    else memcpy(ctx->wrom_bytes, rom, sizeof(ctx->wrom_bytes));
    ctx->wrom_pending = true;
}

bool leo_uart_has_pending_tx(const leo_uart_t *ctx) {
    return ctx && (ctx->restart_pending || ctx->wrom_pending);
}

bool leo_uart_consume_rx_pulse(leo_uart_t *ctx) {
    if (!ctx || !ctx->rx_pulse_pending) return false;
    ctx->rx_pulse_pending = false;
    return true;
}

static const char *skip_ws_bounded(const char *p, const char *end) {
    while (p < end && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) {
        p++;
    }
    return p;
}

const char *leo_find_subseq(const char *hay, size_t hay_len,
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

const char *leo_find_subseq_P(const char *hay, size_t hay_len,
                              const char *needle_p, size_t n_len) {
    if (!hay || !needle_p || n_len == 0U || hay_len < n_len) return nullptr;
    const char first = static_cast<char>(pgm_read_byte(needle_p));
    const char *p = hay;
    const char *end = hay + (hay_len - n_len) + 1U;
    while (p < end) {
        const char *hit = static_cast<const char *>(memchr(p, first, (size_t)(end - p)));
        if (!hit) return nullptr;
        if (memcmp_P(hit, needle_p, n_len) == 0) return hit;
        p = hit + 1;
    }
    return nullptr;
}

bool leo_parse_u16_bounded(const char **p, const char *end,
                           uint16_t max_val, uint16_t *out) {
    const char *cur = *p;
    if (cur >= end || *cur < '0' || *cur > '9') return false;
    uint32_t val = 0UL;
    uint8_t digits = 0U;
    while (cur < end && *cur >= '0' && *cur <= '9') {
        val = val * 10U + static_cast<uint32_t>(*cur++ - '0');
        if (++digits > 5U || val > static_cast<uint32_t>(max_val)) return false;
    }
    *p = cur;
    *out = (uint16_t)val;
    return true;
}

static bool parse_adc_token(const char **p, const char *end, int16_t *adc_out) {
    const char *cur = skip_ws_bounded(*p, end);
    if ((size_t)(end - cur) >= 4U && memcmp_P(cur, PSTR("null"), 4U) == 0) {
        *p = cur + 4;
        *adc_out = -1;
        return true;
    }
    uint16_t raw = 0U;
    if (!leo_parse_u16_bounded(&cur, end, 1023U, &raw)) return false;
    *p = cur;
    *adc_out = (int16_t)raw;
    return true;
}

static bool parse_adc_elem(const char **p, const char *end,
                           bool expect_comma, int16_t *adc_out) {
    if (!parse_adc_token(p, end, adc_out)) return false;
    const char *cur = skip_ws_bounded(*p, end);
    if (expect_comma) {
        if (cur >= end || *cur != ',') return false;
        cur++;
    }
    *p = cur;
    return true;
}

static bool parse_probes_adc_array(const char *p, const char *end,
                                   int16_t adc_out[PROBE_LEVEL_COUNT]) {
    p = skip_ws_bounded(p, end);
    if (p >= end || *p != '[') return false;
    p++;
    for (uint8_t i = 0U; i < PROBE_LEVEL_COUNT; i++) {
        if (!parse_adc_elem(&p, end, i < (PROBE_LEVEL_COUNT - 1U), &adc_out[i])) {
            return false;
        }
    }
    p = skip_ws_bounded(p, end);
    return p < end && *p == ']';
}

static const char *advance_json_str(const char *p, const char *end) {
    p++;
    while (p < end) {
        if (*p == '\\' && (p + 1) < end) { p += 2; continue; }
        if (*p == '"') return p + 1;
        p++;
    }
    return end;
}

bool leo_find_object_bounds(const char *after_colon, const char *end,
                            const char **obj_start, const char **obj_end) {
    const char *p = skip_ws_bounded(after_colon, end);
    if (p >= end || *p != '{') return false;
    const char *start = p++;
    int depth = 1;
    while (p < end && depth > 0) {
        if (*p == '"') { p = advance_json_str(p, end); continue; }
        if (*p == '{') depth++;
        else if (*p == '}') depth--;
        p++;
    }
    if (depth != 0) return false;
    *obj_start = start;
    *obj_end = p;
    return true;
}

static bool eval_probe_wet(bool prev_wet, int16_t adc,
                           uint16_t wet_on_adc, uint16_t wet_off_adc) {
    if (adc < 0) return false;
    if (prev_wet) return adc <= (int16_t)wet_off_adc;
    return adc < (int16_t)wet_on_adc;
}

static bool compute_schmitt_level(leo_uart_t *ctx,
                                  const int16_t adc[PROBE_LEVEL_COUNT],
                                  uint16_t wet_on_adc, uint16_t wet_off_adc,
                                  uint8_t *lvl_out) {
    if (wet_on_adc == 0U || wet_on_adc >= wet_off_adc || wet_off_adc > 1023U) return false;
    bool all_valid = true;
    for (uint8_t i = 0U; i < PROBE_LEVEL_COUNT; i++) {
        if (adc[i] < 0) {
            all_valid = false;
        } else {
            ctx->probe_wet[i] = eval_probe_wet(ctx->probe_wet[i], adc[i], wet_on_adc, wet_off_adc);
        }
    }
    if (!all_valid) return false;

    uint8_t contig = 0U;
    bool seen_dry = false;
    for (uint8_t i = 0U; i < PROBE_LEVEL_COUNT; i++) {
        if (ctx->probe_wet[i]) {
            if (seen_dry) return false;
            contig++;
        } else {
            seen_dry = true;
        }
    }
    *lvl_out = contig;
    return true;
}

static bool extract_probes_wlvl(leo_uart_t *ctx, const char *jsonl,
                                const char *end, uint16_t wet_on_adc,
                                uint16_t wet_off_adc, bool *has_wlvl, uint8_t *wlvl) {
    *has_wlvl = false;
    const char *prb = leo_find_subseq_P(jsonl, (size_t)(end - jsonl), PSTR("\"probes\":"), 9U);
    const char *prb_s = nullptr, *prb_e = nullptr;
    if (!prb || !leo_find_object_bounds(prb + 9U, end, &prb_s, &prb_e)) return false;
    const char *adc_key = leo_find_subseq_P(prb_s, (size_t)(prb_e - prb_s), PSTR("\"adc\":"), 6U);
    if (!adc_key) return false;

    int16_t adc[PROBE_LEVEL_COUNT];
    if (!parse_probes_adc_array(adc_key + 6U, prb_e, adc)) return false;
    *has_wlvl = compute_schmitt_level(ctx, adc, wet_on_adc, wet_off_adc, wlvl);
    return true;
}

static bool is_json_null(const char *p, const char *end) {
    return (size_t)(end - p) >= 4U && memcmp_P(p, PSTR("null"), 4U) == 0;
}

static bool parse_first_u16_array_elem(const char *p, const char *end, uint16_t *out) {
    if (p >= end || *p != '[') return false;
    p = skip_ws_bounded(p + 1, end);
    if (!leo_parse_u16_bounded(&p, end, 65535U, out)) return false;
    p = skip_ws_bounded(p, end);
    return (p < end) && (*p == ',' || *p == ']');
}

static bool extract_usonic_mm(const char *jsonl, const char *end,
                              bool *has_mm, uint16_t *mm_out) {
    *has_mm = false;
    const char *us = leo_find_subseq_P(jsonl, (size_t)(end - jsonl), PSTR("\"usonic\":"), 9U);
    const char *us_s = nullptr, *us_e = nullptr;
    if (!us || !leo_find_object_bounds(us + 9U, end, &us_s, &us_e)) return false;
    const char *mm_key = leo_find_subseq_P(us_s, (size_t)(us_e - us_s), PSTR("\"mm\":"), 5U);
    if (!mm_key) return false;

    const char *p = skip_ws_bounded(mm_key + 5U, us_e);
    if (is_json_null(p, us_e)) return true;
    uint16_t val = 0U;
    if (!parse_first_u16_array_elem(p, us_e, &val)) return false;
    *has_mm = true;
    *mm_out = val;
    return true;
}

static uint8_t compute_ulvl(uint16_t mm, uint16_t empty_mm, uint16_t full_mm) {
    if (mm <= full_mm) return 5U;
    if (mm >= empty_mm) return 0U;
    uint32_t span = (uint32_t)(empty_mm - full_mm);
    uint32_t fill = (uint32_t)(empty_mm - mm);
    return (uint8_t)((fill * 5UL + (span >> 1)) / span);
}

bool leo_uart_extract_watlvl(leo_uart_t *ctx, const char *jsonl, uint16_t len,
                             watlvl_sample_t *out, uint16_t wet_on_adc,
                             uint16_t wet_off_adc, uint16_t ulvl_empty_mm,
                             uint16_t ulvl_full_mm) {
    if (!ctx || !jsonl || !out || len < 12U) return false;
    memset(out, 0, sizeof(*out));
    const char *end = jsonl + len;
    bool got_prb = extract_probes_wlvl(ctx, jsonl, end, wet_on_adc, wet_off_adc,
                                       &out->has_wlvl, &out->wlvl);
    bool got_us  = extract_usonic_mm(jsonl, end, &out->has_mm, &out->mm);
    if (out->has_mm && ulvl_empty_mm > ulvl_full_mm && ulvl_full_mm > 0U) {
        out->has_ulvl = true;
        out->ulvl = compute_ulvl(out->mm, ulvl_empty_mm, ulvl_full_mm);
    }
    return got_prb || got_us;
}

static bool json_brace_step(char ch, int *depth, bool at_end) {
    if (ch == '{') {
        (*depth)++;
        return true;
    }
    if (ch == '}') {
        (*depth)--;
        return (*depth >= 0) && (*depth > 0 || at_end);
    }
    return true;
}

static bool is_valid_json_line(const char *line, uint16_t len) {
    if (len < 6U || line[0] != '{' || line[len - 1U] != '}') return false;
    const char *end = line + len;
    const char *p = line;
    int depth = 0;
    while (p < end) {
        if (*p == '"') { p = advance_json_str(p, end); continue; }
        if (!json_brace_step(*p, &depth, (p + 1) == end)) return false;
        p++;
    }
    return depth == 0 && leo_find_subseq_P(line, len, PSTR("\"ep\":"), 5U) != nullptr;
}

static bool commit_rx_line(leo_uart_t *ctx) {
    uint16_t len = ctx->rx_len;
    bool overflow = ctx->rx_overflow;
    ctx->rx_len = 0U;
    ctx->rx_overflow = false;

    if (len == 0U) return false;
    if (overflow || (size_t)len + 2U > LEO_LINE_BUF_CAP ||
        !is_valid_json_line(ctx->rx_line, len)) {
        ctx->frames_bad++;
        return false;
    }

    // Preserve exact JSONL line in-place including trailing newline
    ctx->rx_line[len] = '\n';
    ctx->rx_line[len + 1U] = '\0';
    ctx->last_frame_len = (uint16_t)(len + 1U);
    ctx->frames_ok++;
    ctx->rx_pulse_pending = true;
    ctx->leo_live_seen = true;
    return true;
}

static void expire_stale_partial_rx(leo_uart_t *ctx, uint32_t now_ms) {
    if ((ctx->rx_len > 0U || ctx->rx_overflow) &&
        elapsed_ms_safe(now_ms, ctx->last_rx_byte_ms) >= LEO_LINE_TIMEOUT_MS) {
        ctx->rx_len = 0U;
        ctx->rx_overflow = false;
        ctx->frames_bad++;
    }
}

bool leo_uart_feed_byte(leo_uart_t *ctx, char c, uint32_t now_ms) {
    if (c == '\r') return false;
    expire_stale_partial_rx(ctx, now_ms);
    ctx->last_rx_byte_ms = now_ms;
    if (c == '\n') return commit_rx_line(ctx);
    uint8_t uc = static_cast<uint8_t>(c);
    if ((uc < 0x20U && uc != 0x09U) || uc > 0x7EU) {
        ctx->rx_overflow = true;
        return false;
    }

    if (ctx->rx_len + 2U < LEO_LINE_BUF_CAP) {
        ctx->rx_line[ctx->rx_len++] = c;
    } else {
        ctx->rx_overflow = true;
    }
    return false;
}

static size_t try_format_reboot_cmd(leo_uart_t *ctx, char *out_buf, size_t out_cap) {
    static const char kCmdStr[] PROGMEM = "{\"cmd\":\"re" "boot\"}\n";
    if (!ctx->restart_pending || out_cap < sizeof(kCmdStr)) return 0U;
    memcpy_P(out_buf, kCmdStr, sizeof(kCmdStr));
    ctx->restart_pending = false;
    return sizeof(kCmdStr) - 1U;
}

static size_t try_format_epoch_cmd(leo_uart_t *ctx, uint32_t now_ms, bool epoch_valid,
                                   uint32_t epoch_s, char *out_buf, size_t out_cap) {
    if (!epoch_valid || epoch_s < MIN_VALID_EPOCH) return 0U;
    if (ctx->ep_ever_sent && elapsed_ms_safe(now_ms, ctx->last_ep_tx_ms) < LEO_EPOCH_SYNC_MS) {
        return 0U;
    }
    int n = snprintf_P(out_buf, out_cap, PSTR("{\"ep\":%lu}\n"), (unsigned long)epoch_s);
    if (n <= 0 || (size_t)n >= out_cap) return 0U;
    ctx->ep_ever_sent = true;
    ctx->last_ep_tx_ms = now_ms;
    return (size_t)n;
}

static size_t try_format_wrom_cmd(leo_uart_t *ctx, char *out_buf, size_t out_cap) {
    if (!ctx->wrom_pending) return 0U;
    int n = 0;
    if (ctx->wrom_use_default) {
        static const char kDef[] PROGMEM = "{\"wrom\":\"default\"}\n";
        if (out_cap < sizeof(kDef)) return 0U;
        memcpy_P(out_buf, kDef, sizeof(kDef));
        n = (int)(sizeof(kDef) - 1U);
    } else {
        const uint8_t *r = ctx->wrom_bytes;
        n = snprintf_P(out_buf, out_cap,
                       PSTR("{\"wrom\":\"%02x%02x%02x%02x%02x%02x%02x%02x\"}\n"),
                       r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7]);
    }
    if (n <= 0 || (size_t)n >= out_cap) return 0U;
    ctx->wrom_pending = false;
    return (size_t)n;
}

size_t leo_uart_next_tx(leo_uart_t *ctx, uint32_t now_ms, bool epoch_valid,
                        uint32_t epoch_s, bool ota_busy, char *out_buf, size_t out_cap) {
    if (!ctx || !out_buf || out_cap == 0U || ota_busy) return 0U;
    size_t len = try_format_wrom_cmd(ctx, out_buf, out_cap);
    if (len > 0U) return len;
    len = try_format_reboot_cmd(ctx, out_buf, out_cap);
    if (len > 0U) return len;
    return try_format_epoch_cmd(ctx, now_ms, epoch_valid, epoch_s, out_buf, out_cap);
}

#ifndef UNIT_TEST_HOST
void leo_uart_hw_init(leo_uart_t *ctx) {
    leo_uart_state_init(ctx);
    Serial.setDebugOutput(false);
    Serial.setRxBufferSize(LEO_UART_RX_HW_BUF);
    Serial.begin(LEO_UART_BAUD, SERIAL_8N1);
}

void leo_uart_poll(leo_uart_t *ctx, uint32_t now_ms, bool epoch_valid,
                   uint32_t epoch_s, bool ota_busy,
                   leo_rx_frame_cb_t on_frame, void *cb_arg) {
    uint16_t budget = LEO_UART_RX_BATCH_CAP;
    while (budget > 0U && Serial.available() > 0) {
        int raw = Serial.read();
        if (raw < 0) break;
        budget--;
        if (leo_uart_feed_byte(ctx, (char)raw, now_ms) && on_frame) {
            on_frame(ctx->rx_line, ctx->last_frame_len, (uint16_t)sizeof(ctx->rx_line), cb_arg);
            break; // Process at most 1 full frame per loop() tick for WDT/MQTT responsiveness
        }
    }

    if (Serial.availableForWrite() >= 32) {
        char tx_buf[32];
        size_t tx_len = leo_uart_next_tx(ctx, now_ms, epoch_valid, epoch_s, ota_busy,
                                         tx_buf, sizeof(tx_buf));
        if (tx_len > 0U) {
            Serial.write(reinterpret_cast<const uint8_t *>(tx_buf), tx_len);
        }
    }
}
#endif
