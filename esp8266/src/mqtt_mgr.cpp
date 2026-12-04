#include "mqtt_mgr.h"
#include "leo_uart.h"
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#ifndef UNIT_TEST_HOST
#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <espMqttClient.h>
#include <lwip/dns.h>
#include <lwip/ip_addr.h>
#include <pgmspace.h>
extern "C" {
#include <user_interface.h>
}
#else
#define PROGMEM
#define PSTR(s) (s)
#define snprintf_P snprintf
#define strncmp_P strncmp
#define strlen_P strlen
#define pgm_read_byte(addr) (*(const uint8_t *)(addr))
#define pgm_read_word(addr) (*(const uint16_t *)(addr))
#define pgm_read_ptr(addr)  (*(const void *const *)(addr))
#endif

static_assert((MQTT_LEO_OUTBOX_SLOTS & (MQTT_LEO_OUTBOX_SLOTS - 1U)) == 0U,
              "MQTT_LEO_OUTBOX_SLOTS must be power of 2");
static_assert((MQTT_WATLVL_OUTBOX_SLOTS & (MQTT_WATLVL_OUTBOX_SLOTS - 1U)) == 0U,
              "MQTT_WATLVL_OUTBOX_SLOTS must be power of 2");
static_assert((MQTT_ESP_OUTBOX_SLOTS & (MQTT_ESP_OUTBOX_SLOTS - 1U)) == 0U,
              "MQTT_ESP_OUTBOX_SLOTS must be power of 2");

static const char *const kBrokerHosts[MQTT_BROKER_COUNT] = {
    MQTT_BROKER_1,
    MQTT_BROKER_2,
    MQTT_BROKER_3
};

uint32_t mqtt_next_backoff_ms(uint32_t current_ms) {
    if (current_ms < MQTT_RECONNECT_MIN_MS) return MQTT_RECONNECT_MIN_MS;
    if (current_ms >= (MQTT_RECONNECT_MAX_MS / 2UL)) return MQTT_RECONNECT_MAX_MS;
    return current_ms * 2UL;
}

uint8_t mqtt_next_broker_idx(uint8_t current_idx) {
    return (uint8_t)((current_idx + 1U) % MQTT_BROKER_COUNT);
}

const char *mqtt_broker_host(uint8_t idx) {
    return kBrokerHosts[idx % MQTT_BROKER_COUNT];
}

static bool parse_ipv4_octet(const char **p, uint32_t *octet_out) {
    uint32_t val = 0U;
    uint8_t digits = 0U;
    while (**p >= '0' && **p <= '9') {
        val = val * 10U + static_cast<uint32_t>(**p - '0');
        if (val > 255U || ++digits > 3U) return false;
        (*p)++;
    }
    if (digits == 0U) return false;
    *octet_out = val;
    return true;
}

bool mqtt_parse_ipv4_literal(const char *str, uint32_t *ip_be_out) {
    if (!str || !*str) return false;
    uint32_t octets[4] = {0};
    const char *p = str;
    for (uint8_t part = 0U; part < 4U; part++) {
        if (!parse_ipv4_octet(&p, &octets[part])) return false;
        if (part < 3U && *p++ != '.') return false;
    }
    if (*p != '\0') return false;
    if (ip_be_out) {
        *ip_be_out = (octets[0]) | (octets[1] << 8) | (octets[2] << 16) | (octets[3] << 24);
    }
    return true;
}

static const char *skip_json_ws(const char *p) {
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    return p;
}

static const char *skip_json_string(const char *p, bool *closed_out) {
    p++;
    while (*p != '\0') {
        if (*p == '\\' && p[1] != '\0') {
            p += 2;
            continue;
        }
        if (*p == '"') {
            if (closed_out) *closed_out = true;
            return p + 1;
        }
        p++;
    }
    if (closed_out) *closed_out = false;
    return p;
}

static void step_json_depth(char ch, int *depth) {
    if (ch == '{' || ch == '[') (*depth)++;
    else if ((ch == '}' || ch == ']') && *depth > 0) (*depth)--;
}

static void update_expect_key(char ch, int depth, bool *expect_key) {
    if (depth != 1) return;
    if (ch == '{' || ch == ',') *expect_key = true;
    else if (ch == ':') *expect_key = false;
}

static const char *match_top_key_P(const char *p, int depth, bool expect_key,
                                   const char *key_p, size_t klen) {
    if (depth != 1 || !expect_key || strncmp_P(p, key_p, klen) != 0) return nullptr;
    const char *after = skip_json_ws(p + klen);
    return (*after == ':') ? skip_json_ws(after + 1U) : nullptr;
}

static const char *find_top_level_val_P(const char *json, const char *key_p) {
    const char *p = skip_json_ws(json);
    if (*p != '{') return nullptr;
    size_t klen = strlen_P(key_p);
    int depth = 0;
    bool expect_key = false;

    while (*p != '\0') {
        if (*p == '"') {
            const char *val = match_top_key_P(p, depth, expect_key, key_p, klen);
            if (val) return val;
            p = skip_json_string(p, nullptr);
            continue;
        }
        step_json_depth(*p, &depth);
        update_expect_key(*p, depth, &expect_key);
        p++;
    }
    return nullptr;
}

static bool has_json_delim(const char *p) {
    p = skip_json_ws(p);
    return *p == ',' || *p == '}';
}

static size_t trim_json_tail(const char *buf, size_t len) {
    while (len > 0U && (buf[len - 1U] == ' ' || buf[len - 1U] == '\t' ||
                        buf[len - 1U] == '\r' || buf[len - 1U] == '\n')) {
        len--;
    }
    return len;
}

static bool json_brace_balance_step(char ch, int *depth, bool at_end) {
    if (ch == '{' || ch == '[') {
        (*depth)++;
        return true;
    }
    if (ch == '}' || ch == ']') {
        if (*depth <= 0) return false;
        (*depth)--;
        return (*depth > 0) || (at_end && ch == '}');
    }
    return true;
}

static bool json_object_closed(const char *buf, size_t len) {
    if (memchr(buf, '\0', len) != nullptr) return false;
    const char *p = skip_json_ws(buf);
    const char *end = buf + trim_json_tail(buf, len);
    if (p + 1 >= end || *p != '{') return false;
    int depth = 0;
    while (p < end) {
        if (*p == '"') {
            bool closed = false;
            p = skip_json_string(p, &closed);
            if (!closed || p > end) return false;
            continue;
        }
        if (!json_brace_balance_step(*p, &depth, (p + 1) == end)) return false;
        p++;
    }
    return depth == 0;
}

static bool payload_has_exact_cmd_P(const uint8_t *data, size_t len,
                                    const char *cmd_quoted_p, size_t cmd_len) {
    if (!data || len < 14U || len > 128U) return false;
    char buf[129];
    memcpy(buf, data, len);
    buf[len] = '\0';
    if (!json_object_closed(buf, len)) return false;

    const char *val = find_top_level_val_P(buf, PSTR("\"cmd\""));
    return val && strncmp_P(val, cmd_quoted_p, cmd_len) == 0 && has_json_delim(val + cmd_len);
}

bool mqtt_payload_has_reboot_cmd(const uint8_t *data, size_t len) {
    return payload_has_exact_cmd_P(data, len, PSTR("\"re" "boot\""), 8U);
}

bool mqtt_payload_has_reboot_esp_cmd(const uint8_t *data, size_t len) {
    return payload_has_exact_cmd_P(data, len, PSTR("\"re" "boot_esp\""), 12U);
}

bool mqtt_payload_has_reboot_all_cmd(const uint8_t *data, size_t len) {
    return payload_has_exact_cmd_P(data, len, PSTR("\"re" "boot_all\""), 12U);
}

bool mqtt_payload_has_tds_reset_cmd(const uint8_t *data, size_t len) {
    return payload_has_exact_cmd_P(data, len, PSTR("\"tds_reset\""), 11U);
}

static bool parse_u16_digits(const char **p, uint16_t max_val, uint16_t *out) {
    const char *s = *p;
    if (!s || *s < '0' || *s > '9') return false;
    uint32_t acc = 0UL;
    uint8_t digits = 0U;
    while (*s >= '0' && *s <= '9') {
        acc = acc * 10U + static_cast<uint32_t>(*s++ - '0');
        if (++digits > 5U || acc > max_val) return false;
    }
    *p = s;
    *out = (uint16_t)acc;
    return true;
}

static bool parse_u16_val(const char *p, uint16_t max_val, uint16_t *out) {
    return parse_u16_digits(&p, max_val, out) && has_json_delim(p);
}

static bool parse_frac_digits(const char **p, uint16_t *frac_out) {
    if (**p != '.') return true;
    (*p)++;
    if (**p < '0' || **p > '9') return false;
    uint16_t frac = (uint16_t)((uint8_t)(*(*p)++ - '0') * 10U);
    if (**p >= '0' && **p <= '9') frac += (uint8_t)(*(*p)++ - '0');
    while (**p >= '0' && **p <= '9') (*p)++;
    *frac_out = frac;
    return true;
}

static bool parse_temp_c100_val(const char *p, int16_t *out_c100) {
    uint16_t whole = 0U;
    uint16_t frac = 0U;
    if (!parse_u16_digits(&p, 60U, &whole) || !parse_frac_digits(&p, &frac)) return false;
    uint32_t c100 = static_cast<uint32_t>(whole) * 100U + frac;
    if (!has_json_delim(p) || c100 > 6000UL) return false;
    *out_c100 = (int16_t)c100;
    return true;
}

static bool parse_opt_temp(const char *buf, bool *has_temp, int16_t *t_c100) {
    const char *t_val = find_top_level_val_P(buf, PSTR("\"t\""));
    if (!t_val) {
        *has_temp = false;
        *t_c100 = 0;
        return true;
    }
    *has_temp = true;
    return parse_temp_c100_val(t_val, t_c100);
}

static bool parse_tds_cal_fields(const char *buf, uint16_t *ppm_out,
                                 bool *has_temp_out, int16_t *temp_c100_out) {
    const char *cmd = find_top_level_val_P(buf, PSTR("\"cmd\""));
    if (!cmd || strncmp_P(cmd, PSTR("\"tds_cal\""), 9U) != 0 || !has_json_delim(cmd + 9U)) return false;
    return parse_u16_val(find_top_level_val_P(buf, PSTR("\"ppm\"")), 9999U, ppm_out) &&
           parse_opt_temp(buf, has_temp_out, temp_c100_out);
}

bool mqtt_parse_tds_cal_cmd(const uint8_t *data, size_t len, uint16_t *ppm_out,
                            bool *has_temp_out, int16_t *temp_c100_out) {
    if (!data || !ppm_out || len < 22U || len > 128U) return false;
    char buf[129];
    memcpy(buf, data, len);
    buf[len] = '\0';

    if (!json_object_closed(buf, len)) return false;
    bool has_t = false;
    int16_t t_c100 = 0;
    if (!parse_tds_cal_fields(buf, ppm_out, &has_t, &t_c100)) return false;
    if (has_temp_out) *has_temp_out = has_t;
    if (temp_c100_out) *temp_c100_out = t_c100;
    return true;
}

static bool extract_json_str(const char *p, char *out, size_t cap,
                             const char **after_out) {
    if (!p || *p != '"' || cap < 2U) return false;
    p++;
    size_t n = 0U;
    while (*p != '\0' && *p != '"') {
        if (*p == '\\' || n + 1U >= cap) return false;
        out[n++] = *p++;
    }
    if (*p != '"') return false;
    out[n] = '\0';
    if (after_out) *after_out = p + 1;
    return true;
}

static bool parse_wrom_fields(const char *buf, bool *use_default_out, uint8_t rom_out[8]) {
    const char *cmd = find_top_level_val_P(buf, PSTR("\"cmd\""));
    if (!cmd || strncmp_P(cmd, PSTR("\"wrom\""), 6U) != 0 || !has_json_delim(cmd + 6U)) return false;
    const char *rom_val = find_top_level_val_P(buf, PSTR("\"rom\""));
    char raw_rom[20];
    const char *after = NULL;
    if (!extract_json_str(rom_val, raw_rom, sizeof(raw_rom), &after)) return false;
    if (!has_json_delim(after)) return false;
    return leo_uart_parse_wrom_str(raw_rom, use_default_out, rom_out);
}

bool mqtt_parse_wrom_cmd(const uint8_t *data, size_t len,
                         bool *use_default_out, uint8_t rom_out[8]) {
    if (!data || !use_default_out || !rom_out || len < 22U || len > 128U) return false;
    char buf[129];
    memcpy(buf, data, len);
    buf[len] = '\0';
    if (!json_object_closed(buf, len)) return false;
    return parse_wrom_fields(buf, use_default_out, rom_out);
}

bool mqtt_parse_mac_payload(const uint8_t *data, size_t len, uint8_t mac_out[6]) {
    if (!data || !mac_out || len < 24U || len > 128U) return false;
    char buf[129];
    memcpy(buf, data, len);
    buf[len] = '\0';
    if (!json_object_closed(buf, len)) return false;

    const char *mac_val = find_top_level_val_P(buf, PSTR("\"mac\""));
    char raw_mac[20];
    const char *after = nullptr;
    if (!extract_json_str(mac_val, raw_mac, sizeof(raw_mac), &after)) return false;
    if (!has_json_delim(after)) return false;
    return espnow_parse_mac_str(raw_mac, mac_out);
}

static bool parse_u32_val(const char *p, uint32_t max_val, uint32_t *out) {
    if (!p || *p < '0' || *p > '9') return false;
    uint32_t acc = 0UL;
    uint8_t digits = 0U;
    while (*p >= '0' && *p <= '9') {
        uint8_t d = static_cast<uint8_t>(*p++ - '0');
        if (++digits > 10U || d > max_val || acc > (max_val - d) / 10U) return false;
        acc = acc * 10U + d;
    }
    if (!has_json_delim(p)) return false;
    *out = acc;
    return true;
}

static const char kCfgKeyAlpha[]  PROGMEM = "\"alpha\"";
static const char kCfgKeyRLead[]  PROGMEM = "\"r_lead\"";
static const char kCfgKeyWetOn[]  PROGMEM = "\"wet_on\"";
static const char kCfgKeyWetOff[] PROGMEM = "\"wet_off\"";
static const char kCfgKeyUEmpty[] PROGMEM = "\"u_empty\"";
static const char kCfgKeyUFull[]  PROGMEM = "\"u_full\"";

typedef struct {
    const char *key_p;
    uint16_t    max_val;
    uint8_t     bit;
    uint8_t     offset;
} cfg_u16_field_t;

static const cfg_u16_field_t K_CFG_FIELDS[] PROGMEM = {
    { kCfgKeyAlpha,  50U,   MQTT_CFG_ALPHA,   static_cast<uint8_t>(offsetof(mqtt_cfg_patch_t, alpha_pct10)) },
    { kCfgKeyRLead,  500U,  MQTT_CFG_R_LEAD,  static_cast<uint8_t>(offsetof(mqtt_cfg_patch_t, r_lead_ohm)) },
    { kCfgKeyWetOn,  1023U, MQTT_CFG_WET_ON,  static_cast<uint8_t>(offsetof(mqtt_cfg_patch_t, wet_on_adc)) },
    { kCfgKeyWetOff, 1023U, MQTT_CFG_WET_OFF, static_cast<uint8_t>(offsetof(mqtt_cfg_patch_t, wet_off_adc)) },
    { kCfgKeyUEmpty, 4500U, MQTT_CFG_U_EMPTY, static_cast<uint8_t>(offsetof(mqtt_cfg_patch_t, ulvl_empty_mm)) },
    { kCfgKeyUFull,  4500U, MQTT_CFG_U_FULL,  static_cast<uint8_t>(offsetof(mqtt_cfg_patch_t, ulvl_full_mm)) }
};

static bool parse_cfg_u16_entry(const char *buf, const cfg_u16_field_t *f,
                                mqtt_cfg_patch_t *patch) {
    const char *key_p = static_cast<const char *>(pgm_read_ptr(&f->key_p));
    const char *val = find_top_level_val_P(buf, key_p);
    if (!val) return true;
    uint16_t parsed = 0U;
    if (!parse_u16_val(val, pgm_read_word(&f->max_val), &parsed)) return false;
    memcpy(reinterpret_cast<uint8_t *>(patch) + pgm_read_byte(&f->offset), &parsed, sizeof(parsed));
    patch->mask |= pgm_read_byte(&f->bit);
    return true;
}

static bool parse_opt_k25(const char *buf, mqtt_cfg_patch_t *patch) {
    const char *k25_val = find_top_level_val_P(buf, PSTR("\"k25\""));
    if (!k25_val) return true;
    if (!parse_u32_val(k25_val, TDS_K25_MAX, &patch->k25)) return false;
    patch->mask |= MQTT_CFG_K25;
    return true;
}

static bool parse_cfg_fields(const char *buf, mqtt_cfg_patch_t *patch) {
    if (!parse_opt_k25(buf, patch)) return false;
    for (size_t i = 0U; i < sizeof(K_CFG_FIELDS) / sizeof(K_CFG_FIELDS[0]); i++) {
        if (!parse_cfg_u16_entry(buf, &K_CFG_FIELDS[i], patch)) return false;
    }
    return patch->mask != 0U;
}

bool mqtt_parse_cfg_cmd(const uint8_t *data, size_t len, mqtt_cfg_patch_t *patch_out) {
    if (!data || !patch_out || len < 13U || len > 192U) return false;
    char buf[193];
    memcpy(buf, data, len);
    buf[len] = '\0';
    if (!json_object_closed(buf, len)) return false;

    const char *cmd = find_top_level_val_P(buf, PSTR("\"cmd\""));
    if (!cmd || strncmp_P(cmd, PSTR("\"cfg\""), 5U) != 0 || !has_json_delim(cmd + 5U)) return false;

    mqtt_cfg_patch_t patch{};
    if (!parse_cfg_fields(buf, &patch)) return false;
    *patch_out = patch;
    return true;
}

static void fmt_opt_u16(char *dst, size_t cap, bool valid, uint16_t val) {
    if (cap < 6U) return;
    if (!valid) {
        memcpy(dst, "null", 5U);
        return;
    }
    char tmp[6];
    uint8_t n = 0U;
    do {
        tmp[n++] = static_cast<char>('0' + (val % 10U));
        val = static_cast<uint16_t>(val / 10U);
    } while (val != 0U);
    for (uint8_t i = 0U; i < n; i++) dst[i] = tmp[n - 1U - i];
    dst[n] = '\0';
}

size_t mqtt_format_watlvl_jsonl(char *out, size_t cap, const watlvl_sample_t *sample,
                                uint32_t seq, uint32_t epoch_s) {
    if (!out || cap == 0U || !sample) return 0U;
    if ((sample->has_wlvl && sample->wlvl > 5U) ||
        (sample->has_ulvl && sample->ulvl > 5U)) return 0U;

    char wlvl_str[8];
    char ulvl_str[8];
    char mm_str[8];
    fmt_opt_u16(wlvl_str, sizeof(wlvl_str), sample->has_wlvl, sample->wlvl);
    fmt_opt_u16(ulvl_str, sizeof(ulvl_str), sample->has_ulvl, sample->ulvl);
    fmt_opt_u16(mm_str, sizeof(mm_str), sample->has_mm, sample->mm);

    int n = snprintf_P(out, cap,
                       PSTR("{\"ep\":%lu,\"wlvl\":%s,\"ulvl\":%s,\"mm\":%s,\"seq\":%lu}\n"),
                       (unsigned long)epoch_s, wlvl_str, ulvl_str, mm_str, (unsigned long)seq);
    return (n > 0 && (size_t)n < cap) ? (size_t)n : 0U;
}

size_t mqtt_format_mac_jsonl(char *out, size_t cap, const uint8_t mac[6], uint32_t epoch_s) {
    if (!out || cap == 0U || !mac) return 0U;
    int n = snprintf_P(out, cap,
                       PSTR("{\"ep\":%lu,\"mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\","
                            "\"host\":\"%s.local\"}\n"),
                       (unsigned long)epoch_s,
                       mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
                       DEVICE_HOSTNAME);
    return (n > 0 && (size_t)n < cap) ? (size_t)n : 0U;
}

typedef struct {
    uint8_t  *head;
    uint8_t  *tail;
    uint8_t  *count;
    uint32_t *dropped;
    uint8_t   cap;
} outbox_ring_t;

static uint8_t outbox_alloc_slot(const outbox_ring_t *ring) {
    uint8_t mask = static_cast<uint8_t>(ring->cap - 1U);
    if (*ring->count >= ring->cap) {
        *ring->tail = static_cast<uint8_t>((*ring->tail + 1U) & mask);
        (*ring->count)--;
        (*ring->dropped)++;
    }
    uint8_t idx = *ring->head;
    *ring->head = static_cast<uint8_t>((idx + 1U) & mask);
    (*ring->count)++;
    return idx;
}

static uint8_t outbox_push_raw(const outbox_ring_t *ring, char *dst_base, size_t slot_stride,
                               uint16_t cap_bytes, const char *jsonl, uint16_t len) {
    if (!jsonl || len == 0U || len >= cap_bytes) return 0xFFU;
    uint8_t idx = outbox_alloc_slot(ring);
    char *slot_ptr = dst_base + (size_t)idx * slot_stride;
    memcpy(slot_ptr, jsonl, len);
    slot_ptr[len] = '\0';
    return idx;
}

static void outbox_pop_raw(uint8_t *tail, uint8_t *count, uint8_t cap) {
    if (*count == 0U) return;
    *tail = static_cast<uint8_t>((*tail + 1U) & (cap - 1U));
    (*count)--;
}

bool mqtt_leo_outbox_push(mqtt_leo_outbox_t *box, const char *jsonl, uint16_t len) {
    if (!box) return false;
    outbox_ring_t ring = {
        &box->head, &box->tail, &box->count, &box->dropped, MQTT_LEO_OUTBOX_SLOTS
    };
    uint8_t idx = outbox_push_raw(&ring, box->slots[0].payload, sizeof(box->slots[0]),
                                  MQTT_LEO_PAYLOAD_MAX, jsonl, len);
    if (idx == 0xFFU) return false;
    box->slots[idx].len = len;
    box->slots[idx].retries = 0U;
    return true;
}

mqtt_leo_slot_t *mqtt_leo_outbox_peek(mqtt_leo_outbox_t *box) {
    if (!box || box->count == 0U) return nullptr;
    return &box->slots[box->tail];
}

void mqtt_leo_outbox_pop(mqtt_leo_outbox_t *box) {
    if (box) outbox_pop_raw(&box->tail, &box->count, MQTT_LEO_OUTBOX_SLOTS);
}

bool mqtt_watlvl_outbox_push(mqtt_watlvl_outbox_t *box, const char *jsonl, uint16_t len) {
    if (!box) return false;
    outbox_ring_t ring = {
        &box->head, &box->tail, &box->count, &box->dropped, MQTT_WATLVL_OUTBOX_SLOTS
    };
    uint8_t idx = outbox_push_raw(&ring, box->slots[0].payload, sizeof(box->slots[0]),
                                  MQTT_WATLVL_PAYLOAD_MAX, jsonl, len);
    if (idx == 0xFFU) return false;
    box->slots[idx].len = len;
    box->slots[idx].retries = 0U;
    return true;
}

mqtt_watlvl_slot_t *mqtt_watlvl_outbox_peek(mqtt_watlvl_outbox_t *box) {
    if (!box || box->count == 0U) return nullptr;
    return &box->slots[box->tail];
}

void mqtt_watlvl_outbox_pop(mqtt_watlvl_outbox_t *box) {
    if (box) outbox_pop_raw(&box->tail, &box->count, MQTT_WATLVL_OUTBOX_SLOTS);
}

bool mqtt_esp_outbox_push(mqtt_esp_outbox_t *box, const char *jsonl, uint16_t len) {
    if (!box) return false;
    outbox_ring_t ring = {
        &box->head, &box->tail, &box->count, &box->dropped, MQTT_ESP_OUTBOX_SLOTS
    };
    uint8_t idx = outbox_push_raw(&ring, box->slots[0].payload, sizeof(box->slots[0]),
                                  MQTT_ESP_PAYLOAD_MAX, jsonl, len);
    if (idx == 0xFFU) return false;
    box->slots[idx].len = len;
    box->slots[idx].retries = 0U;
    return true;
}

mqtt_esp_slot_t *mqtt_esp_outbox_peek(mqtt_esp_outbox_t *box) {
    if (!box || box->count == 0U) return nullptr;
    return &box->slots[box->tail];
}

void mqtt_esp_outbox_pop(mqtt_esp_outbox_t *box) {
    if (box) outbox_pop_raw(&box->tail, &box->count, MQTT_ESP_OUTBOX_SLOTS);
}

void mqtt_mgr_init(mqtt_mgr_t *ctx) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    ctx->backoff_ms = MQTT_RECONNECT_MIN_MS;
}

bool mqtt_mgr_enqueue_leonardo(mqtt_mgr_t *ctx, const char *jsonl, uint16_t len) {
    if (!ctx) return false;
    return mqtt_leo_outbox_push(&ctx->leo_outbox, jsonl, len);
}

uint32_t mqtt_mgr_enqueue_watlvl(mqtt_mgr_t *ctx, const watlvl_sample_t *sample,
                                 uint32_t epoch_s) {
    if (!ctx || !sample || (sample->has_wlvl && sample->wlvl > 5U) ||
        (sample->has_ulvl && sample->ulvl > 5U)) return 0UL;
    ctx->watlvl_seq++;
    if (ctx->watlvl_seq == 0UL) ctx->watlvl_seq = 1UL;

    char buf[MQTT_WATLVL_PAYLOAD_MAX];
    size_t len = mqtt_format_watlvl_jsonl(buf, sizeof(buf), sample, ctx->watlvl_seq, epoch_s);
    if (len > 0U) {
        (void)mqtt_watlvl_outbox_push(&ctx->watlvl_outbox, buf, (uint16_t)len);
    }
    return ctx->watlvl_seq;
}

bool mqtt_mgr_enqueue_esp8266(mqtt_mgr_t *ctx, const char *jsonl, uint16_t len) {
    if (!ctx) return false;
    return mqtt_esp_outbox_push(&ctx->esp_outbox, jsonl, len);
}

bool mqtt_mgr_is_connected(const mqtt_mgr_t *ctx) {
    return ctx && (ctx->state == MQTT_ST_CONNECTED);
}

bool mqtt_mgr_consume_reboot_cmd(mqtt_mgr_t *ctx) {
    if (!ctx || !ctx->cmd_restart_pending) return false;
    ctx->cmd_restart_pending = false;
    return true;
}

bool mqtt_mgr_consume_reboot_esp_cmd(mqtt_mgr_t *ctx) {
    if (!ctx || !ctx->cmd_reboot_esp_pending) return false;
    ctx->cmd_reboot_esp_pending = false;
    return true;
}

bool mqtt_mgr_consume_reboot_all_cmd(mqtt_mgr_t *ctx) {
    if (!ctx || !ctx->cmd_reboot_all_pending) return false;
    ctx->cmd_reboot_all_pending = false;
    return true;
}

bool mqtt_mgr_consume_tds_cal_cmd(mqtt_mgr_t *ctx, uint16_t *ppm_out,
                                  bool *has_temp_out, int16_t *temp_c100_out) {
    if (!ctx || !ctx->cmd_tds_cal_pending) return false;
    ctx->cmd_tds_cal_pending = false;
    if (ppm_out) *ppm_out = ctx->cmd_tds_cal_ppm;
    if (has_temp_out) *has_temp_out = ctx->cmd_tds_cal_has_temp;
    if (temp_c100_out) *temp_c100_out = ctx->cmd_tds_cal_temp_c100;
    return true;
}

bool mqtt_mgr_consume_tds_reset_cmd(mqtt_mgr_t *ctx) {
    if (!ctx || !ctx->cmd_tds_reset_pending) return false;
    ctx->cmd_tds_reset_pending = false;
    return true;
}

bool mqtt_mgr_consume_cfg_cmd(mqtt_mgr_t *ctx, mqtt_cfg_patch_t *patch_out) {
    if (!ctx || !ctx->cmd_cfg_pending) return false;
    ctx->cmd_cfg_pending = false;
    if (patch_out) *patch_out = ctx->cmd_cfg_patch;
    return true;
}

bool mqtt_mgr_consume_wrom_cmd(mqtt_mgr_t *ctx, bool *use_default_out,
                               uint8_t rom_out[8]) {
    if (!ctx || !ctx->cmd_wrom_pending) return false;
    ctx->cmd_wrom_pending = false;
    if (use_default_out) *use_default_out = ctx->cmd_wrom_default;
    if (rom_out) memcpy(rom_out, ctx->cmd_wrom, 8U);
    return true;
}

bool mqtt_mgr_consume_peer_mac(mqtt_mgr_t *ctx, uint8_t mac_out[6]) {
    if (!ctx || !ctx->cmd_peer_mac_pending) return false;
    ctx->cmd_peer_mac_pending = false;
    if (mac_out) memcpy(mac_out, ctx->cmd_peer_mac, 6U);
    return true;
}

void esp_adc_filter_init(esp_adc_filter_t *f, uint32_t now_ms) {
    if (!f) return;
    memset(f, 0, sizeof(*f));
    f->last_sample_ms = now_ms;
}

uint16_t esp_adc_filter_push(esp_adc_filter_t *f, uint16_t raw_adc) {
    if (!f) return 0U;
    if (raw_adc > 1023U) raw_adc = 1023U;
    f->ring[f->idx] = raw_adc;
    f->idx = static_cast<uint8_t>((f->idx + 1U) % 5U);
    if (f->cnt < 5U) f->cnt++;

    uint16_t s[5];
    for (uint8_t i = 0U; i < f->cnt; i++) s[i] = f->ring[i];
    for (uint8_t i = 1U; i < f->cnt; i++) {
        uint16_t key = s[i];
        uint8_t j = i;
        while (j > 0U && s[j - 1U] > key) {
            s[j] = s[j - 1U];
            j--;
        }
        s[j] = key;
    }
    f->filtered = s[f->cnt >> 1];
    return f->filtered;
}

static void fmt_opt_0p1ms(char *dst, size_t cap, bool valid, uint16_t tenths) {
    if (cap < 5U) return;
    if (!valid || cap < 8U) {
        memcpy(dst, "null", 5U);
        return;
    }
    uint16_t whole = static_cast<uint16_t>(tenths / 10U);
    char tmp[6];
    uint8_t n = 0U;
    do {
        tmp[n++] = static_cast<char>('0' + (whole % 10U));
        whole = static_cast<uint16_t>(whole / 10U);
    } while (whole != 0U);
    size_t pos = 0U;
    for (uint8_t i = 0U; i < n; i++) dst[pos++] = tmp[n - 1U - i];
    dst[pos++] = '.';
    dst[pos++] = static_cast<char>('0' + (tenths % 10U));
    dst[pos] = '\0';
}

static const char kEspTelFmt[] PROGMEM =
    "{\"ep\":%lu,\"host\":\"%s.local\",\"ip\":\"%u.%u.%u.%u\",\"rssi\":%d,"
    "\"ch\":%u,\"gw_ms\":%s,\"up\":%lu,\"rbt\":%lu,\"adc\":%u,\"mem\":[%lu,%lu],"
    "\"frag\":%u,\"rst\":%u,\"el\":%u,\"en_rtt\":%s,\"en_ok\":%lu,\"en_fail\":%lu,"
    "\"leo_ok\":%lu,\"leo_bad\":%lu}\n";

static void resolve_esp_tel_ext(const espnow_tx_t *en, const esp_tel_ext_t *ext,
                                esp_tel_ext_t *out, uint32_t *en_ok_c, uint32_t *en_fl_c) {
    if (ext) {
        *out = *ext;
    } else {
        memset(out, 0, sizeof(*out));
        if (en) out->ch = en->active_channel;
    }
    *en_ok_c = en ? en->tx_ok : 0UL;
    *en_fl_c = en ? en->tx_fail : 0UL;
}

size_t mqtt_format_esp_telemetry_jsonl(char *out, size_t cap, uint32_t epoch_s,
                                       const uint8_t ip[4], int rssi, uint32_t uptime_s,
                                       uint32_t free_ram, unsigned el,
                                       const wifi_mgr_t *wifi, const espnow_tx_t *en,
                                       uint16_t adc_val, const esp_tel_ext_t *ext) {
    if (!out || cap == 0U || !ip) return 0U;
    uint32_t used_ram = (ESP_DRAM_TOTAL_BYTES > free_ram)
        ? (ESP_DRAM_TOTAL_BYTES - free_ram) : 0UL;
    uint32_t rem_rbt = (uptime_s < ESP_REBOOT_UPTIME_S)
        ? (ESP_REBOOT_UPTIME_S - uptime_s) : 0UL;
    if (adc_val > 1023U) adc_val = 1023U;
    uint16_t gw_rtt = 0U, en_rtt = 0U;
    bool gw_ok = wifi_mgr_gw_rtt_0p1ms(wifi, &gw_rtt);
    bool en_ok = espnow_tx_rtt_0p1ms(en, &en_rtt);
    char gw_s[10], en_rtt_s[10];
    fmt_opt_0p1ms(gw_s, sizeof(gw_s), gw_ok, gw_rtt);
    fmt_opt_0p1ms(en_rtt_s, sizeof(en_rtt_s), en_ok, en_rtt);
    esp_tel_ext_t e{};
    uint32_t en_ok_c = 0UL, en_fl_c = 0UL;
    resolve_esp_tel_ext(en, ext, &e, &en_ok_c, &en_fl_c);

    int n = snprintf_P(out, cap, kEspTelFmt,
                       (unsigned long)epoch_s,
                       DEVICE_HOSTNAME,
                       (unsigned)ip[0], (unsigned)ip[1], (unsigned)ip[2], (unsigned)ip[3],
                       rssi,
                       (unsigned)e.ch,
                       gw_s,
                       (unsigned long)uptime_s,
                       (unsigned long)rem_rbt,
                       (unsigned)adc_val,
                       (unsigned long)used_ram,
                       (unsigned long)free_ram,
                       (unsigned)e.frag, (unsigned)e.rst,
                       el,
                       en_rtt_s,
                       (unsigned long)en_ok_c, (unsigned long)en_fl_c,
                       (unsigned long)e.leo_ok, (unsigned long)e.leo_bad);
    return (n > 0 && static_cast<size_t>(n) < cap) ? static_cast<size_t>(n) : 0U;
}

#ifndef UNIT_TEST_HOST
class FastMqttClient : public espMqttClient {
  public:
    void setTcpTimeout(uint32_t ms) {
        _client.client.setTimeout(ms);
    }
};

static FastMqttClient     g_mqtt;
static mqtt_mgr_t        *g_mqtt_ctx = nullptr;
static bool               g_mqtt_configured = false;

static void mqtt_force_close_now(void) {
    if (!g_mqtt_configured) return;
    for (uint8_t i = 0U; i < 4U && !g_mqtt.disconnected(); i++) {
        g_mqtt.disconnect(true);
        g_mqtt.loop();
    }
}

static void mqtt_handle_failover(mqtt_mgr_t *ctx, uint32_t now_ms) {
    uint8_t next_idx = mqtt_next_broker_idx(ctx->broker_idx);
    ctx->broker_idx = next_idx;
    ctx->connect_failures++;
    ctx->dns_req_id++;
    ctx->state_since_ms = now_ms;
    ctx->sub_cmd_ok = false;
    ctx->sub_mac_ok = false;

    if (next_idx == 0U) {
        ctx->state = MQTT_ST_BACKOFF;
        ctx->backoff_ms = mqtt_next_backoff_ms(ctx->backoff_ms);
    } else {
        ctx->state = MQTT_ST_IDLE;
    }
    if (!g_mqtt.disconnected()) {
        g_mqtt.disconnect(true);
    }
}

static void on_mqtt_connect(bool session_present) {
    (void)session_present;
    if (!g_mqtt_ctx) return;
    g_mqtt_ctx->state = MQTT_ST_CONNECTED;
    g_mqtt_ctx->backoff_ms = MQTT_RECONNECT_MIN_MS;
    g_mqtt_ctx->status_sent_once = false;
    g_mqtt_ctx->mac_pub_pending = true;
    g_mqtt_ctx->sub_cmd_ok = (g_mqtt.subscribe(MQTT_TOPIC_CMD, 0) > 0U);
    g_mqtt_ctx->sub_mac_ok = (g_mqtt.subscribe(MQTT_TOPIC_PUMP_MAC, 0) > 0U);
}

static void on_mqtt_disconnect(espMqttClientTypes::DisconnectReason reason) {
    (void)reason;
    if (!g_mqtt_ctx) return;
    if (g_mqtt_ctx->state != MQTT_ST_IDLE && g_mqtt_ctx->state != MQTT_ST_BACKOFF) {
        mqtt_handle_failover(g_mqtt_ctx, millis());
    }
}

static bool cmd_token_eq_P(const char *val, const char *lit_p, size_t lit_len) {
    return strncmp_P(val, lit_p, lit_len) == 0 && has_json_delim(val + lit_len);
}

static void dispatch_tds_cal_cmd(mqtt_mgr_t *ctx, const char *buf) {
    uint16_t ppm = 0U;
    bool has_t = false;
    int16_t t_c100 = 0;
    if (!parse_u16_val(find_top_level_val_P(buf, PSTR("\"ppm\"")), 9999U, &ppm) ||
        !parse_opt_temp(buf, &has_t, &t_c100)) {
        return;
    }
    ctx->cmd_tds_cal_ppm = ppm;
    ctx->cmd_tds_cal_has_temp = has_t;
    ctx->cmd_tds_cal_temp_c100 = t_c100;
    ctx->cmd_tds_cal_pending = true;
}

static void dispatch_wrom_cmd(mqtt_mgr_t *ctx, const char *buf, size_t len) {
    bool wrom_def = false;
    uint8_t wrom_bytes[8] = {0};
    if (len < 22U || !parse_wrom_fields(buf, &wrom_def, wrom_bytes)) return;
    ctx->cmd_wrom_default = wrom_def;
    memcpy(ctx->cmd_wrom, wrom_bytes, 8U);
    ctx->cmd_wrom_pending = true;
}

static bool dispatch_reboot_cmds(mqtt_mgr_t *ctx, const char *cmd) {
    if (cmd_token_eq_P(cmd, PSTR("\"re" "boot\""), 8U)) { ctx->cmd_restart_pending = true; return true; }
    if (cmd_token_eq_P(cmd, PSTR("\"re" "boot_esp\""), 12U)) { ctx->cmd_reboot_esp_pending = true; return true; }
    if (cmd_token_eq_P(cmd, PSTR("\"re" "boot_all\""), 12U)) { ctx->cmd_reboot_all_pending = true; return true; }
    return false;
}

static void dispatch_cmd_json(mqtt_mgr_t *ctx, const char *buf, size_t len) {
    const char *cmd = find_top_level_val_P(buf, PSTR("\"cmd\""));
    if (!cmd) return;
    if (cmd_token_eq_P(cmd, PSTR("\"cfg\""), 5U)) {
        mqtt_cfg_patch_t patch{};
        if (len >= 13U && parse_cfg_fields(buf, &patch)) {
            ctx->cmd_cfg_patch = patch;
            ctx->cmd_cfg_pending = true;
        }
        return;
    }
    if (len > 128U) return;
    if (dispatch_reboot_cmds(ctx, cmd)) return;
    if (cmd_token_eq_P(cmd, PSTR("\"tds_reset\""), 11U)) ctx->cmd_tds_reset_pending = true;
    else if (cmd_token_eq_P(cmd, PSTR("\"tds_cal\""), 9U)) dispatch_tds_cal_cmd(ctx, buf);
    else if (cmd_token_eq_P(cmd, PSTR("\"wrom\""), 6U)) dispatch_wrom_cmd(ctx, buf, len);
}

static void handle_peer_mac_msg(mqtt_mgr_t *ctx, const uint8_t *payload, size_t len) {
    uint8_t mac[6] = {0};
    if (!mqtt_parse_mac_payload(payload, len, mac)) return;
    memcpy(ctx->cmd_peer_mac, mac, 6U);
    ctx->cmd_peer_mac_pending = true;
}

static void handle_cmd_msg(mqtt_mgr_t *ctx, bool retain,
                           const uint8_t *payload, size_t len) {
    if (retain || !payload || len < 13U || len > 192U) return;
    char buf[193];
    memcpy(buf, payload, len);
    buf[len] = '\0';
    if (!json_object_closed(buf, len)) return;
    dispatch_cmd_json(ctx, buf, len);
}

static void on_mqtt_message(const espMqttClientTypes::MessageProperties &props,
                            const char *topic, const uint8_t *payload,
                            size_t len, size_t index, size_t total) {
    if (!g_mqtt_ctx || !topic || index != 0U || len != total) return;
    if (strcmp(topic, MQTT_TOPIC_PUMP_MAC) == 0) {
        handle_peer_mac_msg(g_mqtt_ctx, payload, len);
    } else if (strcmp(topic, MQTT_TOPIC_CMD) == 0) {
        handle_cmd_msg(g_mqtt_ctx, props.retain, payload, len);
    }
}

static void on_dns_resolved(const char *name, const ip_addr_t *ipaddr, void *arg) {
    (void)name;
    mqtt_mgr_t *ctx = g_mqtt_ctx;
    if (!ctx || ctx->state != MQTT_ST_RESOLVING) return;
    if (reinterpret_cast<uintptr_t>(arg) != static_cast<uintptr_t>(ctx->dns_req_id)) return;
    if (ipaddr && !ip_addr_isany(ipaddr) && IP_IS_V4(ipaddr)) {
        ctx->resolved_ipv4 = ip4_addr_get_u32(ip_2_ip4(ipaddr));
        ctx->dns_ok = true;
    } else {
        ctx->dns_ok = false;
    }
    __asm__ __volatile__("" ::: "memory");
    ctx->dns_done = true;
}

static void mqtt_configure_once(mqtt_mgr_t *ctx) {
    if (g_mqtt_configured) return;
    g_mqtt_ctx = ctx;
    g_mqtt.setClientId(DEVICE_HOSTNAME);
    g_mqtt.setCredentials(MQTT_USER, MQTT_PASSWORD);
    g_mqtt.setKeepAlive(MQTT_KEEPALIVE_S);
    g_mqtt.setTimeout(5U);
    g_mqtt.setTcpTimeout(MQTT_TCP_CONNECT_MS);
    g_mqtt.setCleanSession(true);
    g_mqtt.setWill(MQTT_TOPIC_ESP8266, 1, true, MQTT_LWT_PAYLOAD);
    g_mqtt.onConnect(on_mqtt_connect);
    g_mqtt.onDisconnect(on_mqtt_disconnect);
    g_mqtt.onMessage(on_mqtt_message);
    g_mqtt_configured = true;
}

static void mqtt_begin_tcp_connect(mqtt_mgr_t *ctx, uint32_t now_ms, uint32_t ip_be) {
    g_mqtt.setTcpTimeout(MQTT_TCP_CONNECT_MS);
    g_mqtt.setServer(IPAddress(ip_be), MQTT_PORT);
    ctx->state = MQTT_ST_CONNECTING;
    ctx->state_since_ms = now_ms;
    if (!g_mqtt.connect()) {
        mqtt_handle_failover(ctx, now_ms);
    }
}

static void mqtt_start_broker_attempt(mqtt_mgr_t *ctx, uint32_t now_ms) {
    const char *host = mqtt_broker_host(ctx->broker_idx);
    uint32_t ip_be = 0U;
    if (mqtt_parse_ipv4_literal(host, &ip_be)) {
        mqtt_begin_tcp_connect(ctx, now_ms, ip_be);
        return;
    }

    ip_addr_t cached_ip;
    ip_addr_set_zero(&cached_ip);
    uint32_t req_id = ++ctx->dns_req_id;
    err_t err = dns_gethostbyname(host, &cached_ip, on_dns_resolved,
                                  reinterpret_cast<void *>(static_cast<uintptr_t>(req_id)));
    if (err == ERR_OK && IP_IS_V4(&cached_ip) && !ip_addr_isany(&cached_ip)) {
        mqtt_begin_tcp_connect(ctx, now_ms, ip4_addr_get_u32(ip_2_ip4(&cached_ip)));
        return;
    }
    if (err == ERR_INPROGRESS) {
        ctx->dns_done = false;
        ctx->dns_ok = false;
        ctx->state = MQTT_ST_RESOLVING;
        ctx->state_since_ms = now_ms;
        return;
    }
    mqtt_handle_failover(ctx, now_ms);
}

static bool esp_telemetry_due(const mqtt_mgr_t *ctx, uint32_t now_ms) {
    return !ctx->status_sent_once ||
           elapsed_ms_safe(now_ms, ctx->last_status_ms) >= MQTT_STATUS_INTERVAL_MS;
}

static void mqtt_queue_esp_telemetry(mqtt_mgr_t *ctx, uint32_t now_ms,
                                     const wifi_mgr_t *wifi,
                                     const espnow_tx_t *en,
                                     uint16_t adc_val,
                                     const leo_uart_t *leo) {
    if (!esp_telemetry_due(ctx, now_ms)) return;

    uint32_t epoch_s = 0U;
    uint32_t ep_val = wifi_mgr_get_epoch(&epoch_s) ? epoch_s : 0UL;
    uint32_t up_s = static_cast<uint32_t>(ctx->uptime_ms / 1000ULL);
    uint32_t free_ram = static_cast<uint32_t>(ESP.getFreeHeap());
    unsigned el = espnow_tx_link_up(en, now_ms) ? 1U : 0U;
    IPAddress ip_addr = WiFi.localIP();
    const uint8_t ip[4] = { ip_addr[0], ip_addr[1], ip_addr[2], ip_addr[3] };

    const rst_info *ri = system_get_rst_info();
    esp_tel_ext_t ext{};
    ext.ch      = static_cast<uint8_t>(WiFi.channel());
    ext.frag    = static_cast<uint8_t>(ESP.getHeapFragmentation());
    ext.rst     = ri ? static_cast<uint8_t>(ri->reason) : 0U;
    ext.leo_ok  = leo ? leo->frames_ok : 0UL;
    ext.leo_bad = leo ? leo->frames_bad : 0UL;

    char esp_stage[MQTT_ESP_PAYLOAD_MAX];
    size_t n = mqtt_format_esp_telemetry_jsonl(esp_stage, sizeof(esp_stage), ep_val, ip,
                                               (int)WiFi.RSSI(), up_s, free_ram,
                                               el, wifi, en, adc_val, &ext);
    if (n > 0U && mqtt_esp_outbox_push(&ctx->esp_outbox, esp_stage, static_cast<uint16_t>(n))) {
        ctx->status_sent_once = true;
        ctx->last_status_ms = now_ms;
    }
}

static bool publish_outbox_slot(mqtt_mgr_t *ctx, uint32_t now_ms,
                                const char *topic, bool retain,
                                const char *payload, uint16_t len,
                                uint8_t *retries, uint32_t *published,
                                uint32_t *errors) {
    uint16_t pkt_id = g_mqtt.publish(topic, 0, retain,
                                     reinterpret_cast<const uint8_t *>(payload), len);
    if (pkt_id > 0U) {
        ctx->last_pub_fail_ms = 0UL;
        (*published)++;
        return true;
    }
    ctx->last_pub_fail_ms = now_ms;
    if (++(*retries) >= MQTT_PUBLISH_MAX_RETRIES) {
        (*errors)++;
        return true;
    }
    return false;
}

static bool try_publish_mac(mqtt_mgr_t *ctx, uint32_t now_ms, const espnow_tx_t *en) {
    if (!ctx->mac_pub_pending || !en) return false;
    uint32_t ep = 0UL;
    (void)wifi_mgr_get_epoch(&ep);
    char buf[96];
    size_t len = mqtt_format_mac_jsonl(buf, sizeof(buf), en->self_mac, ep);
    if (len == 0U) return false;
    if (g_mqtt.publish(MQTT_TOPIC_MAC, 0, true,
                       reinterpret_cast<const uint8_t *>(buf), len) > 0U) {
        ctx->mac_pub_pending = false;
        ctx->last_pub_fail_ms = 0UL;
        return true;
    }
    ctx->last_pub_fail_ms = now_ms;
    return false;
}

static bool try_drain_leonardo_stream(mqtt_mgr_t *ctx, uint32_t now_ms) {
    mqtt_leo_slot_t *slot = mqtt_leo_outbox_peek(&ctx->leo_outbox);
    if (!slot) return false;
    if (publish_outbox_slot(ctx, now_ms, MQTT_TOPIC_LEONARDO, false, slot->payload, slot->len,
                            &slot->retries, &ctx->leo_outbox.published, &ctx->leo_outbox.errors)) {
        mqtt_leo_outbox_pop(&ctx->leo_outbox);
    }
    return true;
}

static bool try_drain_watlvl_stream(mqtt_mgr_t *ctx, uint32_t now_ms) {
    mqtt_watlvl_slot_t *slot = mqtt_watlvl_outbox_peek(&ctx->watlvl_outbox);
    if (!slot) return false;
    if (publish_outbox_slot(ctx, now_ms, MQTT_TOPIC_WATLVL, true, slot->payload, slot->len,
                            &slot->retries, &ctx->watlvl_outbox.published, &ctx->watlvl_outbox.errors)) {
        mqtt_watlvl_outbox_pop(&ctx->watlvl_outbox);
    }
    return true;
}

static bool try_drain_esp8266_stream(mqtt_mgr_t *ctx, uint32_t now_ms) {
    mqtt_esp_slot_t *slot = mqtt_esp_outbox_peek(&ctx->esp_outbox);
    if (!slot) return false;
    if (publish_outbox_slot(ctx, now_ms, MQTT_TOPIC_ESP8266, true, slot->payload, slot->len,
                            &slot->retries, &ctx->esp_outbox.published, &ctx->esp_outbox.errors)) {
        mqtt_esp_outbox_pop(&ctx->esp_outbox);
    }
    return true;
}

static bool drain_stream_by_idx(mqtt_mgr_t *ctx, uint32_t now_ms, uint8_t idx) {
    if (idx == 0U) return try_drain_watlvl_stream(ctx, now_ms);
    if (idx == 1U) return try_drain_leonardo_stream(ctx, now_ms);
    return try_drain_esp8266_stream(ctx, now_ms);
}

static void mqtt_drain_outboxes(mqtt_mgr_t *ctx, uint32_t now_ms, const espnow_tx_t *en) {
    if (!g_mqtt.connected() || g_mqtt.queueSize() > 0U) return;
    if (ctx->last_pub_fail_ms != 0UL &&
        elapsed_ms_safe(now_ms, ctx->last_pub_fail_ms) < MQTT_PUBLISH_RETRY_MS) {
        return;
    }
    if (try_publish_mac(ctx, now_ms, en)) return;
    for (uint8_t step = 0U; step < 3U; step++) {
        uint8_t idx = (uint8_t)((ctx->drain_rr + step) % 3U);
        if (drain_stream_by_idx(ctx, now_ms, idx)) {
            ctx->drain_rr = (uint8_t)((idx + 1U) % 3U);
            return;
        }
    }
}

static void poll_mqtt_resolving(mqtt_mgr_t *ctx, uint32_t now_ms) {
    if (ctx->dns_done) {
        if (ctx->dns_ok) mqtt_begin_tcp_connect(ctx, now_ms, ctx->resolved_ipv4);
        else mqtt_handle_failover(ctx, now_ms);
    } else if (elapsed_ms_safe(now_ms, ctx->state_since_ms) >= MQTT_DNS_TIMEOUT_MS) {
        mqtt_handle_failover(ctx, now_ms);
    }
}

static void poll_mqtt_connecting(mqtt_mgr_t *ctx, uint32_t now_ms) {
    if (g_mqtt.connected()) {
        on_mqtt_connect(false);
    } else if (elapsed_ms_safe(now_ms, ctx->state_since_ms) >= MQTT_CONNECT_TIMEOUT_MS) {
        mqtt_handle_failover(ctx, now_ms);
    }
}

static void poll_mqtt_subs(mqtt_mgr_t *ctx, uint32_t now_ms) {
    if ((ctx->sub_cmd_ok && ctx->sub_mac_ok) || g_mqtt.queueSize() > 0U) return;
    if (ctx->last_pub_fail_ms != 0UL &&
        elapsed_ms_safe(now_ms, ctx->last_pub_fail_ms) < MQTT_PUBLISH_RETRY_MS) {
        return;
    }
    if (!ctx->sub_cmd_ok) {
        ctx->sub_cmd_ok = (g_mqtt.subscribe(MQTT_TOPIC_CMD, 0) > 0U);
        if (!ctx->sub_cmd_ok) { ctx->last_pub_fail_ms = now_ms; return; }
    }
    if (!ctx->sub_mac_ok) {
        ctx->sub_mac_ok = (g_mqtt.subscribe(MQTT_TOPIC_PUMP_MAC, 0) > 0U);
        if (!ctx->sub_mac_ok) ctx->last_pub_fail_ms = now_ms;
    }
}

static void poll_mqtt_connected(mqtt_mgr_t *ctx, uint32_t now_ms, bool ota_busy,
                                const wifi_mgr_t *wifi, const espnow_tx_t *en,
                                uint16_t adc_val, const leo_uart_t *leo) {
    if (!g_mqtt.connected()) {
        mqtt_handle_failover(ctx, now_ms);
        return;
    }
    if (!ota_busy) {
        poll_mqtt_subs(ctx, now_ms);
        mqtt_queue_esp_telemetry(ctx, now_ms, wifi, en, adc_val, leo);
        mqtt_drain_outboxes(ctx, now_ms, en);
    }
}

static void poll_mqtt_state(mqtt_mgr_t *ctx, uint32_t now_ms, bool ota_busy,
                            const wifi_mgr_t *wifi, const espnow_tx_t *en,
                            uint16_t adc_val, const leo_uart_t *leo) {
    switch (ctx->state) {
        case MQTT_ST_IDLE:
            if (!ota_busy && g_mqtt.disconnected()) mqtt_start_broker_attempt(ctx, now_ms);
            break;
        case MQTT_ST_RESOLVING:
            poll_mqtt_resolving(ctx, now_ms);
            break;
        case MQTT_ST_CONNECTING:
            poll_mqtt_connecting(ctx, now_ms);
            break;
        case MQTT_ST_CONNECTED:
            poll_mqtt_connected(ctx, now_ms, ota_busy, wifi, en, adc_val, leo);
            break;
        case MQTT_ST_BACKOFF:
        default:
            if (!ota_busy && elapsed_ms_safe(now_ms, ctx->state_since_ms) >= ctx->backoff_ms) {
                ctx->state = MQTT_ST_IDLE;
            }
            break;
    }
}

void mqtt_mgr_poll(mqtt_mgr_t *ctx, uint32_t now_ms, uint64_t uptime_ms,
                   bool wifi_connected, bool ota_busy,
                   const wifi_mgr_t *wifi, const espnow_tx_t *en,
                   uint16_t adc_val, const leo_uart_t *leo) {
    (void)now_ms;
    if (!ctx) return;
    ctx->uptime_ms = uptime_ms;
    mqtt_configure_once(ctx);

    if (!wifi_connected) {
        if (ctx->state == MQTT_ST_RESOLVING) ctx->dns_req_id++;
        ctx->state = MQTT_ST_IDLE;
        ctx->broker_idx = 0U;
        ctx->backoff_ms = MQTT_RECONNECT_MIN_MS;
        ctx->last_pub_fail_ms = 0UL;
        ctx->sub_cmd_ok = false;
        ctx->sub_mac_ok = false;
        mqtt_force_close_now();
        return;
    }

    g_mqtt.loop();
    poll_mqtt_state(ctx, millis(), ota_busy, wifi, en, adc_val, leo);
}

void mqtt_mgr_shutdown(mqtt_mgr_t *ctx) {
    if (!ctx || !g_mqtt_configured) return;
    ctx->dns_req_id++;
    ctx->state = MQTT_ST_IDLE;
    ctx->sub_cmd_ok = false;
    ctx->sub_mac_ok = false;
    mqtt_force_close_now();
}
#endif
