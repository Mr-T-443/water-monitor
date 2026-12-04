#include "mqtt_mgr.h"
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
#endif

static_assert((MQTT_TEL_OUTBOX_SLOTS & (MQTT_TEL_OUTBOX_SLOTS - 1U)) == 0U,
              "MQTT_TEL_OUTBOX_SLOTS must be power of 2");
static_assert((MQTT_EVT_OUTBOX_SLOTS & (MQTT_EVT_OUTBOX_SLOTS - 1U)) == 0U,
              "MQTT_EVT_OUTBOX_SLOTS must be power of 2");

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
    return static_cast<uint8_t>((current_idx + 1U) % MQTT_BROKER_COUNT);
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

/* ============================================================================
 * 1. BOUNDED TOP-LEVEL JSONL PARSERS (/watlvl, /mac & /cmd)
 * ========================================================================== */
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

static const char *find_top_level_key_val_P(const char *json, const char *key_p) {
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

static bool parse_u32_at(const char *p, uint32_t *out) {
    if (!p || *p < '0' || *p > '9') return false;
    uint32_t acc = 0U;
    uint8_t digits = 0U;
    while (*p >= '0' && *p <= '9') {
        uint8_t d = static_cast<uint8_t>(*p++ - '0');
        if (++digits > 10U || acc > (UINT32_MAX - d) / 10U) return false;
        acc = acc * 10U + d;
    }
    if (!has_json_delim(p)) return false;
    *out = acc;
    return true;
}

static bool parse_u32_field_P(const char *json, const char *key_p, uint32_t *out) {
    return parse_u32_at(find_top_level_key_val_P(json, key_p), out);
}

static bool parse_opt_lvl_field_P(const char *json, const char *key_p,
                                  bool *has_out, uint8_t *lvl_out, bool *seen_out) {
    const char *p = find_top_level_key_val_P(json, key_p);
    if (!p) return true;
    if (seen_out) *seen_out = true;
    if (strncmp_P(p, PSTR("null"), 4U) == 0 && has_json_delim(p + 4U)) {
        *has_out = false;
        return true;
    }
    uint32_t v = 0UL;
    if (!parse_u32_at(p, &v) || v > 5UL) return false;
    *has_out = true;
    *lvl_out = static_cast<uint8_t>(v);
    return true;
}

static bool parse_watlvl_lvl_fields(const char *p, watlvl_rx_t *tmp) {
    bool seen_wlvl = false, seen_lvl = false, seen_ulvl = false;
    if (!parse_opt_lvl_field_P(p, PSTR("\"wlvl\""), &tmp->has_wlvl, &tmp->wlvl, &seen_wlvl)) return false;
    if (!seen_wlvl &&
        !parse_opt_lvl_field_P(p, PSTR("\"lvl\""), &tmp->has_wlvl, &tmp->wlvl, &seen_lvl)) {
        return false;
    }
    if (!parse_opt_lvl_field_P(p, PSTR("\"ulvl\""), &tmp->has_ulvl, &tmp->ulvl, &seen_ulvl)) return false;
    return seen_wlvl || seen_lvl || seen_ulvl;
}

bool mqtt_parse_watlvl_frame(const uint8_t *data, size_t len, watlvl_rx_t *out) {
    if (!data || !out || len < 7U || len > 160U) return false;
    char buf[161];
    memcpy(buf, data, len);
    buf[len] = '\0';

    if (!json_object_closed(buf, len)) return false;
    const char *p = skip_json_ws(buf);

    watlvl_rx_t tmp{};
    if (!parse_watlvl_lvl_fields(p, &tmp)) return false;

    (void)parse_u32_field_P(p, PSTR("\"seq\""), &tmp.seq);
    (void)parse_u32_field_P(p, PSTR("\"ep\""), &tmp.epoch_s);
    *out = tmp;
    return true;
}

bool mqtt_parse_watlvl_payload(const uint8_t *data, size_t len,
                               uint8_t *lvl_out, uint32_t *seq_out,
                               uint32_t *ep_out) {
    watlvl_rx_t rx{};
    if (!lvl_out || !mqtt_parse_watlvl_frame(data, len, &rx) || !rx.has_wlvl) return false;
    *lvl_out = rx.wlvl;
    if (seq_out) *seq_out = rx.seq;
    if (ep_out) *ep_out = rx.epoch_s;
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

bool mqtt_parse_mac_payload(const uint8_t *data, size_t len, uint8_t mac_out[6]) {
    if (!data || !mac_out || len < 24U || len > 128U) return false;
    char buf[129];
    memcpy(buf, data, len);
    buf[len] = '\0';
    if (!json_object_closed(buf, len)) return false;

    const char *mac_val = find_top_level_key_val_P(buf, PSTR("\"mac\""));
    char raw_mac[20];
    const char *after = nullptr;
    if (!extract_json_str(mac_val, raw_mac, sizeof(raw_mac), &after)) return false;
    if (!has_json_delim(after)) return false;
    return espnow_parse_mac_str(raw_mac, mac_out);
}

static bool match_exact_str_P(const char *p, const char *lit_p, size_t len) {
    return strncmp_P(p, lit_p, len) == 0 && has_json_delim(p + len);
}

// Mode selection is strictly hardware ADC switch; MQTT may start, stop, reboot, or request fill logs.
static pump_cmd_t match_cmd_token(const char *p) {
    if (!p) return PUMP_CMD_NONE;
    if (match_exact_str_P(p, PSTR("\"re" "boot\""), 8U)) return PUMP_CMD_REBOOT;
    if (match_exact_str_P(p, PSTR("\"pump_on\""), 9U) || match_exact_str_P(p, PSTR("\"start\""), 7U)) {
        return PUMP_CMD_START;
    }
    if (match_exact_str_P(p, PSTR("\"pump_off\""), 10U) || match_exact_str_P(p, PSTR("\"stop\""), 6U)) {
        return PUMP_CMD_STOP;
    }
    if (match_exact_str_P(p, PSTR("\"fill_history\""), 14U) ||
        match_exact_str_P(p, PSTR("\"get_fill_history\""), 18U)) {
        return PUMP_CMD_FILL_HISTORY;
    }
    return PUMP_CMD_NONE;
}

pump_cmd_t mqtt_parse_cmd_payload(const uint8_t *data, size_t len) {
    if (!data || len < 12U || len > 128U) return PUMP_CMD_NONE;
    char buf[129];
    memcpy(buf, data, len);
    buf[len] = '\0';
    if (!json_object_closed(buf, len)) return PUMP_CMD_NONE;
    return match_cmd_token(find_top_level_key_val_P(buf, PSTR("\"cmd\"")));
}

/* ============================================================================
 * 2. ZERO-FLOAT FIXED-POINT JSONL FORMATTERS (/telemetry, /events, /mac, /fill_history)
 * ========================================================================== */
static size_t append_u32_raw(char *dst, size_t cap, uint32_t v) {
    char tmp[10];
    uint8_t n = 0U;
    do {
        tmp[n++] = static_cast<char>('0' + (v % 10UL));
        v /= 10UL;
    } while (v != 0UL);
    if (static_cast<size_t>(n) >= cap) return 0U;
    for (uint8_t i = 0U; i < n; i++) dst[i] = tmp[n - 1U - i];
    return static_cast<size_t>(n);
}

static size_t append_fixed_dec(char *dst, size_t cap, int32_t val, uint32_t scale, uint8_t dec) {
    if (cap < static_cast<size_t>(dec) + 4U) return 0U;
    size_t pos = 0U;
    bool neg = (val < 0L);
    uint32_t mag = neg ? static_cast<uint32_t>(-static_cast<int64_t>(val))
                       : static_cast<uint32_t>(val);
    if (neg) dst[pos++] = '-';
    size_t wn = append_u32_raw(dst + pos, cap - pos, mag / scale);
    if (wn == 0U || pos + wn + 1U + dec >= cap) return 0U;
    pos += wn;
    dst[pos++] = '.';
    uint32_t frac = mag % scale;
    for (uint8_t i = dec; i > 0U; i--) {
        dst[pos + i - 1U] = static_cast<char>('0' + (frac % 10UL));
        frac /= 10UL;
    }
    pos += dec;
    dst[pos] = '\0';
    return pos;
}

static size_t format_ina_rail(char *dst, size_t cap, const char *name, const ina_rail_t *r) {
    if (!r || !r->valid) {
        int n = snprintf_P(dst, cap, PSTR("\"%s\":null"), name);
        return (n > 0 && static_cast<size_t>(n) < cap) ? static_cast<size_t>(n) : 0U;
    }
    char v_s[16], i_s[16], w_s[16], sv_s[16];
    (void)append_fixed_dec(v_s,  sizeof(v_s),  static_cast<int32_t>(r->bus_mv), 1000UL, 3U);
    (void)append_fixed_dec(i_s,  sizeof(i_s),  r->cur_0p1ma, 10UL, 1U);
    (void)append_fixed_dec(w_s,  sizeof(w_s),  r->pwr_mw, 1000UL, 3U);
    (void)append_fixed_dec(sv_s, sizeof(sv_s), static_cast<int32_t>(r->shunt_0p01mv), 100UL, 2U);

    int n = snprintf_P(dst, cap, PSTR("\"%s\":{\"v\":%s,\"i\":%s,\"w\":%s,\"sv\":%s}"),
                       name, v_s, i_s, w_s, sv_s);
    return (n > 0 && static_cast<size_t>(n) < cap) ? static_cast<size_t>(n) : 0U;
}

static size_t format_null_str(char *dst, size_t cap) {
    if (cap < 5U) return 0U;
    memcpy(dst, "null", 5U);
    return 4U;
}

static size_t format_ina_block(char *dst, size_t cap, const ina3221_mgr_t *ina) {
    static const char *const kRailKeys[INA3221_CH_COUNT] = { "24v", "5v", "3.3v" };
    if (!ina || !ina->online) return format_null_str(dst, cap);
    if (cap < 4U) return 0U;
    size_t pos = 0U;
    dst[pos++] = '{';
    for (uint8_t ch = 0U; ch < INA3221_CH_COUNT; ch++) {
        if (ch > 0U) dst[pos++] = ',';
        size_t w = format_ina_rail(dst + pos, cap - pos, kRailKeys[ch], &ina->rail[ch]);
        if (w == 0U || pos + w + 2U >= cap) return 0U;
        pos += w;
    }
    dst[pos++] = '}';
    dst[pos] = '\0';
    return pos;
}

static const char kTelHeadFmt[] PROGMEM =
    "{\"ep\":%lu,\"host\":\"%s.local\",\"ip\":\"%u.%u.%u.%u\","
    "\"mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\",\"rssi\":%ld,\"ch\":%u,\"gw_ms\":%s,\"up\":%lu,\"rbt\":%lu,"
    "\"mem\":[%lu,%lu],\"frag\":%u,\"rst\":%u,\"mode\":\"%s\",\"adc\":%u,\"lvl\":%s,\"stk\":[%u,%u],\"src\":\"%s\","
    "\"seq\":%lu,\"pump\":%u,\"ssr\":%u,\"rly\":%u,\"rseq\":\"%s\",\"reason\":\"%s\",\"run_s\":%lu,\"fault\":\"%s\","
    "\"flt_rem\":%lu,\"flt_cnt\":%lu,\"sched_day\":%lu,\"sched_mask\":%u,\"rec\":%u,"
    "\"espnow\":\"%s\",\"en_ack\":%u,\"en_rtt\":%s,\"en_ok\":%lu,\"en_fail\":%lu,"
    "\"en_ign\":%lu,\"en_bad\":%lu,\"mrx\":%lu,\"erx\":%lu,\"dup\":%lu,"
    "\"stale\":%lu,\"pok\":%lu,\"drop\":%lu,\"ina\":";

static void fmt_opt_0p1ms(char *dst, size_t cap, bool valid, uint16_t tenths) {
    if (!valid || append_fixed_dec(dst, cap, static_cast<int32_t>(tenths), 10UL, 1U) == 0U) {
        (void)format_null_str(dst, cap);
    }
}

typedef struct {
    char           lvl_str[8];
    char           gw_str[10];
    char           en_rtt_str[10];
    uint32_t       used_ram;
    uint32_t       rem_rbt;
    uint32_t       ep_out;
    uint16_t       adc_val;
    uint8_t        sched_mask;
    unsigned       en_ack;
    const uint8_t *mac;
} tel_fmt_vals_t;

static uint8_t resolve_sched_mask_tel(const pump_tel_snap_t *snap) {
    if (snap->epoch_valid && snap->epoch_s >= MIN_VALID_EPOCH &&
        pump_ctrl_local_day_id(snap->epoch_s, nullptr) > snap->pump->last_sched_day_id) {
        return 0U;
    }
    return snap->pump->sched_done_mask;
}

static void resolve_tel_fields(const pump_tel_snap_t *snap, tel_fmt_vals_t *v) {
    static const uint8_t kZeroMac[6] = {0};
    v->mac = snap->espnow ? snap->espnow->self_mac : kZeroMac;
    v->used_ram = (ESP_DRAM_TOTAL_BYTES > snap->free_heap)
        ? (ESP_DRAM_TOTAL_BYTES - snap->free_heap) : 0UL;
    v->rem_rbt = (snap->uptime_s < ESP_REBOOT_UPTIME_S)
        ? (ESP_REBOOT_UPTIME_S - snap->uptime_s) : 0UL;
    v->ep_out  = snap->epoch_valid ? snap->epoch_s : 0UL;
    v->adc_val = snap->input ? snap->input->adc_filtered : 0U;
    v->en_ack  = (snap->espnow && snap->espnow->hello_acked) ? 1U : 0U;
    v->sched_mask = resolve_sched_mask_tel(snap);

    uint16_t gw_rtt = 0U, en_rtt = 0U;
    bool gw_ok = wifi_mgr_gw_rtt_0p1ms(snap->wifi, &gw_rtt);
    bool en_ok = espnow_rx_rtt_0p1ms(snap->espnow, &en_rtt);
    fmt_opt_0p1ms(v->gw_str, sizeof(v->gw_str), gw_ok, gw_rtt);
    fmt_opt_0p1ms(v->en_rtt_str, sizeof(v->en_rtt_str), en_ok, en_rtt);

    if (snap->pump->lvl_valid) {
        snprintf_P(v->lvl_str, sizeof(v->lvl_str), PSTR("%u"), (unsigned)snap->pump->level);
    } else {
        (void)format_null_str(v->lvl_str, sizeof(v->lvl_str));
    }
}

static void resolve_pump_en_diag(const pump_tel_snap_t *snap, uint32_t *en_ok,
                                 uint32_t *en_fail, uint32_t *en_bad, uint8_t *ch) {
    if (snap->espnow) {
        *en_ok   = snap->espnow->hello_tx_ok;
        *en_fail = snap->espnow->tx_fail;
        *en_bad  = snap->espnow->rx_bad;
        *ch      = (snap->ch > 0U) ? snap->ch : snap->espnow->active_channel;
        return;
    }
    *en_ok = 0UL; *en_fail = 0UL; *en_bad = 0UL; *ch = snap->ch;
}

static size_t append_ina_tail(char *buf, size_t cap, size_t off, const ina3221_mgr_t *ina) {
    if (off + 3U >= cap) return 0U;
    size_t ina_len = format_ina_block(buf + off, cap - off - 2U, ina);
    if (ina_len == 0U) ina_len = format_null_str(buf + off, cap - off - 2U);
    if (ina_len == 0U) return 0U;
    off += ina_len;
    buf[off++] = '}';
    buf[off++] = '\n';
    buf[off] = '\0';
    return off;
}

size_t mqtt_format_telemetry_jsonl(char *buf, size_t cap, const mqtt_mgr_t *ctx,
                                   const pump_tel_snap_t *snap) {
    if (!buf || cap == 0U || !ctx || !snap || !snap->pump) return 0U;

    tel_fmt_vals_t v{};
    const pump_ctrl_t *p = snap->pump;
    resolve_tel_fields(snap, &v);

    uint32_t run_s   = pump_ctrl_current_run_s(p, snap->now_ms);
    uint32_t flt_rem = pump_ctrl_fault_rem_s(p, snap->now_ms, snap->epoch_valid, snap->epoch_s);
    uint32_t en_ok = 0UL, en_fail = 0UL, en_bad = 0UL;
    uint8_t ch = 0U;
    resolve_pump_en_diag(snap, &en_ok, &en_fail, &en_bad, &ch);

    int n = snprintf_P(buf, cap, kTelHeadFmt,
                       (unsigned long)v.ep_out,
                       DEVICE_HOSTNAME,
                       (unsigned)snap->ip[0], (unsigned)snap->ip[1],
                       (unsigned)snap->ip[2], (unsigned)snap->ip[3],
                       v.mac[0], v.mac[1], v.mac[2], v.mac[3], v.mac[4], v.mac[5],
                       (long)snap->rssi,
                       (unsigned)ch,
                       v.gw_str,
                       (unsigned long)snap->uptime_s,
                       (unsigned long)v.rem_rbt,
                       (unsigned long)v.used_ram,
                       (unsigned long)snap->free_heap,
                       (unsigned)snap->frag,
                       (unsigned)snap->rst,
                       op_mode_name(p->op_mode),
                       (unsigned)v.adc_val,
                       v.lvl_str,
                       (unsigned)p->wlvl_trk.on_streak, (unsigned)p->wlvl_trk.off_streak,
                       lvl_source_name(p->active_src),
                       (unsigned long)p->last_seq,
                       (unsigned)(p->pump_on),
                       (unsigned)(p->ssr_on),
                       (unsigned)(p->mech_relay_on),
                       relay_seq_name(p->relay_seq),
                       pump_run_reason_name(p->run_reason),
                       (unsigned long)run_s,
                       pump_fault_name(p->fault),
                       (unsigned long)flt_rem,
                       (unsigned long)p->fault_count,
                       (unsigned long)p->last_sched_day_id,
                       (unsigned)v.sched_mask,
                       (unsigned)(p->recovery_pending),
                       espnow_rx_state_name(snap->espnow),
                       v.en_ack,
                       v.en_rtt_str,
                       (unsigned long)en_ok,
                       (unsigned long)en_fail,
                       (unsigned long)p->espnow_ignored_mqtt,
                       (unsigned long)en_bad,
                       (unsigned long)p->mqtt_rx_ok,
                       (unsigned long)p->espnow_rx_ok,
                       (unsigned long)p->dup_drops,
                       (unsigned long)p->stale_drops,
                       (unsigned long)ctx->tel_outbox.published,
                       (unsigned long)ctx->tel_outbox.dropped);
    if (n <= 0) return 0U;
    return append_ina_tail(buf, cap, static_cast<size_t>(n), snap->ina);
}

static const char kEvtFmt[] PROGMEM =
    "{\"ep\":%lu,\"evt\":\"%s\",\"mode\":\"%s\",\"pump\":%u,"
    "\"lvl\":%s,\"fault\":\"%s\",\"run_s\":%lu}\n";

size_t mqtt_format_event_jsonl(char *buf, size_t cap, const pump_ctrl_t *pump,
                               pump_event_t evt, uint32_t epoch_s, uint32_t now_ms) {
    if (!buf || cap == 0U || !pump || evt == PUMP_EVT_NONE) return 0U;
    char lvl_str[8] = "null";
    if (pump->lvl_valid) snprintf_P(lvl_str, sizeof(lvl_str), PSTR("%u"), (unsigned)pump->level);
    uint32_t run_s = pump->pump_on ? pump_ctrl_current_run_s(pump, now_ms) : pump->last_run_s;

    int n = snprintf_P(buf, cap, kEvtFmt,
                       (unsigned long)epoch_s,
                       pump_event_name(evt),
                       op_mode_name(pump->op_mode),
                       pump->pump_on ? 1U : 0U,
                       lvl_str,
                       pump_fault_name(pump->fault),
                       (unsigned long)run_s);
    return (n > 0 && static_cast<size_t>(n) < cap) ? static_cast<size_t>(n) : 0U;
}

size_t mqtt_format_mac_jsonl(char *buf, size_t cap, const uint8_t mac[6], uint32_t epoch_s) {
    if (!buf || cap == 0U || !mac) return 0U;
    int n = snprintf_P(buf, cap,
                       PSTR("{\"ep\":%lu,\"mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\","
                            "\"host\":\"%s.local\"}\n"),
                       (unsigned long)epoch_s,
                       mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
                       DEVICE_HOSTNAME);
    return (n > 0 && static_cast<size_t>(n) < cap) ? static_cast<size_t>(n) : 0U;
}

static void format_active_fill_json(char *buf, size_t cap, const pump_ctrl_t *pump,
                                    uint32_t now_ms) {
    if (!pump->pump_on || !pump->fill_hist.track_active) {
        (void)format_null_str(buf, cap);
        return;
    }
    uint32_t el_s = elapsed_ms_safe(now_ms, pump->fill_hist.track_start_ms) / 1000UL;
    snprintf_P(buf, cap, PSTR("{\"st\":%lu,\"el\":%lu,\"rsn\":\"%s\"}"),
               (unsigned long)pump->fill_hist.track_start_epoch_s,
               (unsigned long)el_s,
               pump_run_reason_name(pump->fill_hist.track_reason));
}

static int format_single_fill_entry(char *dst, size_t rem, bool comma,
                                    const pump_fill_log_entry_t *e) {
    const char *prefix = comma ? "," : "";
    const char *rsn = pump_run_reason_name(static_cast<pump_run_reason_t>(e->run_reason));
    if ((e->flags & PUMP_FILL_FLAG_LOCKOUT) != 0U) {
        pump_fault_t flt = static_cast<pump_fault_t>(
            (e->flags & PUMP_FILL_FAULT_MASK) >> PUMP_FILL_FAULT_SHIFT);
        return snprintf_P(dst, rem,
                          PSTR("%s{\"tp\":\"lockout\",\"st\":%lu,\"en\":%lu,"
                               "\"dur\":%u,\"rsn\":\"%s\",\"flt\":\"%s\"}"),
                          prefix,
                          (unsigned long)e->start_epoch_s,
                          (unsigned long)e->end_epoch_s,
                          (unsigned)e->duration_s,
                          rsn,
                          pump_fault_name(flt));
    }
    return snprintf_P(dst, rem,
                      PSTR("%s{\"tp\":\"fill\",\"st\":%lu,\"en\":%lu,\"dur\":%u,\"rsn\":\"%s\"}"),
                      prefix,
                      (unsigned long)e->start_epoch_s,
                      (unsigned long)e->end_epoch_s,
                      (unsigned)e->duration_s,
                      rsn);
}

static size_t append_fill_log_entries(char *buf, size_t cap, size_t off,
                                      const pump_fill_hist_t *h, uint8_t n_logs) {
    uint8_t oldest = (h->count < PUMP_FILL_LOG_CAP) ? 0U : h->head_idx;
    for (uint8_t i = 0U; i < n_logs; i++) {
        uint8_t idx = static_cast<uint8_t>((static_cast<unsigned>(oldest) + i) & (PUMP_FILL_LOG_CAP - 1U));
        int m = format_single_fill_entry(buf + off, cap - off, (i > 0U), &h->entries[idx]);
        if (m <= 0 || off + static_cast<size_t>(m) + 4U >= cap) return 0U;
        off += static_cast<size_t>(m);
    }
    return off;
}

static uint32_t fill_hist_day_id(const pump_ctrl_t *pump, uint32_t ep_out) {
    if (pump->fill_hist.day_id != 0UL) return pump->fill_hist.day_id;
    return (ep_out > 0UL) ? pump_ctrl_local_day_id(ep_out, nullptr) : 0UL;
}

size_t mqtt_format_fill_history_jsonl(char *buf, size_t cap, const pump_ctrl_t *pump,
                                      bool epoch_valid, uint32_t epoch_s, uint32_t now_ms) {
    if (!buf || cap < 64U || !pump) return 0U;
    uint32_t ep_out = (epoch_valid && epoch_s >= MIN_VALID_EPOCH) ? epoch_s : 0UL;
    uint32_t day_id = fill_hist_day_id(pump, ep_out);

    char active_buf[72];
    format_active_fill_json(active_buf, sizeof(active_buf), pump, now_ms);

    uint8_t n_logs = (pump->fill_hist.count <= PUMP_FILL_LOG_CAP)
        ? pump->fill_hist.count : PUMP_FILL_LOG_CAP;

    int pos = snprintf_P(buf, cap,
                         PSTR("{\"ep\":%lu,\"day\":%lu,\"cnt\":%u,\"tot\":%u,\"lck\":%u,\"max\":%u,"
                              "\"active\":%s,\"logs\":["),
                         (unsigned long)ep_out, (unsigned long)day_id,
                         (unsigned)n_logs, (unsigned)pump->fill_hist.total_count,
                         (unsigned)pump->fill_hist.lockout_count,
                         (unsigned)PUMP_FILL_LOG_CAP, active_buf);
    if (pos <= 0 || static_cast<size_t>(pos) + 4U >= cap) return 0U;

    size_t off = append_fill_log_entries(buf, cap, static_cast<size_t>(pos), &pump->fill_hist, n_logs);
    if (off == 0U) return 0U;
    buf[off++] = ']';
    buf[off++] = '}';
    buf[off++] = '\n';
    buf[off] = '\0';
    return off;
}

/* ============================================================================
 * 3. ISOLATED STATIC JSONL OUTBOXES (/telemetry & /events)
 * ========================================================================== */
typedef struct {
    uint8_t  *head;
    uint8_t  *tail;
    uint8_t  *count;
    uint32_t *dropped;
    uint8_t   cap;
} outbox_ring_t;

static uint8_t outbox_push_raw(const outbox_ring_t *ring, char *dst_base, size_t slot_stride,
                               uint16_t cap_bytes, const char *jsonl, uint16_t len) {
    if (!jsonl || len == 0U || len >= cap_bytes) return 0xFFU;
    uint8_t mask = static_cast<uint8_t>(ring->cap - 1U);
    if (*ring->count >= ring->cap) {
        *ring->tail = static_cast<uint8_t>((*ring->tail + 1U) & mask);
        (*ring->count)--;
        (*ring->dropped)++;
    }
    uint8_t idx = *ring->head;
    *ring->head = static_cast<uint8_t>((idx + 1U) & mask);
    (*ring->count)++;
    char *slot_ptr = dst_base + static_cast<size_t>(idx) * slot_stride;
    memcpy(slot_ptr, jsonl, len);
    slot_ptr[len] = '\0';
    return idx;
}

static void outbox_pop_raw(uint8_t *tail, uint8_t *count, uint8_t cap) {
    if (*count == 0U) return;
    *tail = static_cast<uint8_t>((*tail + 1U) & (cap - 1U));
    (*count)--;
}

bool mqtt_tel_outbox_push(mqtt_tel_outbox_t *box, const char *jsonl, uint16_t len) {
    if (!box) return false;
    outbox_ring_t ring = {
        &box->head, &box->tail, &box->count, &box->dropped, MQTT_TEL_OUTBOX_SLOTS
    };
    uint8_t idx = outbox_push_raw(&ring, box->slots[0].payload, sizeof(box->slots[0]),
                                  MQTT_TEL_PAYLOAD_MAX, jsonl, len);
    if (idx == 0xFFU) return false;
    box->slots[idx].len = len;
    box->slots[idx].retries = 0U;
    return true;
}

mqtt_tel_slot_t *mqtt_tel_outbox_peek(mqtt_tel_outbox_t *box) {
    return (!box || box->count == 0U) ? nullptr : &box->slots[box->tail];
}

void mqtt_tel_outbox_pop(mqtt_tel_outbox_t *box) {
    if (box) outbox_pop_raw(&box->tail, &box->count, MQTT_TEL_OUTBOX_SLOTS);
}

bool mqtt_evt_outbox_push(mqtt_evt_outbox_t *box, const char *jsonl, uint16_t len) {
    if (!box) return false;
    outbox_ring_t ring = {
        &box->head, &box->tail, &box->count, &box->dropped, MQTT_EVT_OUTBOX_SLOTS
    };
    uint8_t idx = outbox_push_raw(&ring, box->slots[0].payload, sizeof(box->slots[0]),
                                  MQTT_EVT_PAYLOAD_MAX, jsonl, len);
    if (idx == 0xFFU) return false;
    box->slots[idx].len = len;
    box->slots[idx].retries = 0U;
    return true;
}

mqtt_evt_slot_t *mqtt_evt_outbox_peek(mqtt_evt_outbox_t *box) {
    return (!box || box->count == 0U) ? nullptr : &box->slots[box->tail];
}

void mqtt_evt_outbox_pop(mqtt_evt_outbox_t *box) {
    if (box) outbox_pop_raw(&box->tail, &box->count, MQTT_EVT_OUTBOX_SLOTS);
}

void mqtt_mgr_init(mqtt_mgr_t *ctx) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    ctx->backoff_ms = MQTT_RECONNECT_MIN_MS;
}

bool mqtt_mgr_enqueue_telemetry(mqtt_mgr_t *ctx, const char *jsonl, uint16_t len) {
    return ctx && mqtt_tel_outbox_push(&ctx->tel_outbox, jsonl, len);
}

bool mqtt_mgr_enqueue_event(mqtt_mgr_t *ctx, const pump_ctrl_t *pump,
                            pump_event_t evt, uint32_t epoch_s, uint32_t now_ms) {
    if (!ctx) return false;
    char buf[MQTT_EVT_PAYLOAD_MAX];
    size_t len = mqtt_format_event_jsonl(buf, sizeof(buf), pump, evt, epoch_s, now_ms);
    return len > 0U && mqtt_evt_outbox_push(&ctx->evt_outbox, buf, static_cast<uint16_t>(len));
}

void mqtt_mgr_request_fill_history(mqtt_mgr_t *ctx) {
    if (ctx) ctx->fill_hist_pub_pending = true;
}

bool mqtt_mgr_is_connected(const mqtt_mgr_t *ctx) {
    return ctx && (ctx->state == MQTT_ST_CONNECTED);
}

pump_cmd_t mqtt_mgr_consume_cmd(mqtt_mgr_t *ctx) {
    if (!ctx || ctx->pending_cmd == PUMP_CMD_NONE) return PUMP_CMD_NONE;
    pump_cmd_t cmd = ctx->pending_cmd;
    ctx->pending_cmd = PUMP_CMD_NONE;
    return cmd;
}

bool mqtt_mgr_consume_monitor_mac(mqtt_mgr_t *ctx, uint8_t mac_out[6]) {
    if (!ctx || !ctx->mon_mac_pending || !mac_out) return false;
    memcpy(mac_out, ctx->mon_mac, 6U);
    ctx->mon_mac_pending = false;
    return true;
}

/* ============================================================================
 * 4. NON-BLOCKING ESP8266 MQTT CLIENT, FAILOVER & STREAM DRAINING
 * ========================================================================== */
#ifndef UNIT_TEST_HOST
class FastMqttClient : public espMqttClient {
  public:
    void setTcpTimeout(uint32_t ms) {
        _client.client.setTimeout(ms);
    }
};

static FastMqttClient g_mqtt;
static mqtt_mgr_t    *g_mqtt_ctx = nullptr;
static pump_ctrl_t   *g_pump_ctx = nullptr;
static bool           g_mqtt_configured = false;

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
    ctx->sub_watlvl_ok = false;
    ctx->sub_cmd_ok = false;
    ctx->sub_mon_mac_ok = false;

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
    g_mqtt_ctx->fill_hist_pub_pending = true;
    g_mqtt_ctx->sub_watlvl_ok  = (g_mqtt.subscribe(MQTT_TOPIC_WATLVL, 0) > 0U);
    g_mqtt_ctx->sub_cmd_ok     = (g_mqtt.subscribe(MQTT_TOPIC_CMD, 0) > 0U);
    g_mqtt_ctx->sub_mon_mac_ok = (g_mqtt.subscribe(MQTT_TOPIC_MON_MAC, 0) > 0U);
}

static void on_mqtt_disconnect(espMqttClientTypes::DisconnectReason reason) {
    (void)reason;
    if (!g_mqtt_ctx) return;
    if (g_mqtt_ctx->state != MQTT_ST_IDLE && g_mqtt_ctx->state != MQTT_ST_BACKOFF) {
        mqtt_handle_failover(g_mqtt_ctx, millis());
    }
}

static void handle_watlvl_msg(const uint8_t *payload, size_t len) {
    if (!g_pump_ctx) return;
    watlvl_rx_t rx{};
    if (!mqtt_parse_watlvl_frame(payload, len, &rx)) return;

    uint32_t local_ep = 0UL;
    (void)wifi_mgr_get_epoch(&local_ep);
    (void)pump_ctrl_on_mqtt_frame(g_pump_ctx, millis(), local_ep, &rx);
}

static void handle_mon_mac_msg(mqtt_mgr_t *ctx, const uint8_t *payload, size_t len) {
    uint8_t mac[6] = {0};
    if (!mqtt_parse_mac_payload(payload, len, mac)) return;
    memcpy(ctx->mon_mac, mac, 6U);
    ctx->mon_mac_pending = true;
}

static void on_mqtt_message(const espMqttClientTypes::MessageProperties &props,
                            const char *topic, const uint8_t *payload,
                            size_t len, size_t index, size_t total) {
    if (!g_mqtt_ctx || !topic || index != 0U || len != total) return;
    if (strcmp(topic, MQTT_TOPIC_MON_MAC) == 0) {
        handle_mon_mac_msg(g_mqtt_ctx, payload, len);
        return;
    }
    if (props.retain) return; // Reject retained /watlvl and /cmd against stale boots & loops
    if (strcmp(topic, MQTT_TOPIC_WATLVL) == 0) {
        handle_watlvl_msg(payload, len);
    } else if (strcmp(topic, MQTT_TOPIC_CMD) == 0) {
        pump_cmd_t cmd = mqtt_parse_cmd_payload(payload, len);
        if (cmd != PUMP_CMD_NONE) g_mqtt_ctx->pending_cmd = cmd;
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

static void mqtt_configure_once(mqtt_mgr_t *ctx, pump_ctrl_t *pump) {
    if (g_mqtt_configured) return;
    g_mqtt_ctx = ctx;
    g_pump_ctx = pump;
    g_mqtt.setClientId(DEVICE_HOSTNAME);
    g_mqtt.setCredentials(MQTT_USER, MQTT_PASSWORD);
    g_mqtt.setKeepAlive(MQTT_KEEPALIVE_S);
    g_mqtt.setTimeout(5U);
    g_mqtt.setTcpTimeout(MQTT_TCP_CONNECT_MS);
    g_mqtt.setCleanSession(true);
    g_mqtt.setWill(MQTT_TOPIC_TELEMETRY, 1, true, MQTT_LWT_PAYLOAD);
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
    if (!g_mqtt.connect()) mqtt_handle_failover(ctx, now_ms);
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

static char s_tx_staging[MQTT_FILL_PAYLOAD_MAX];

static void mqtt_queue_telemetry(mqtt_mgr_t *ctx, uint32_t now_ms, const pump_ctrl_t *pump,
                                 const input_mgr_t *input, const ina3221_mgr_t *ina,
                                 const wifi_mgr_t *wifi, const espnow_rx_t *en) {
    bool due = !ctx->status_sent_once ||
               elapsed_ms_safe(now_ms, ctx->last_status_ms) >= MQTT_STATUS_INTERVAL_MS;
    if (!due) return;

    pump_tel_snap_t snap{};
    snap.pump        = pump;
    snap.input       = input;
    snap.ina         = ina;
    snap.espnow      = en;
    snap.wifi        = wifi;
    snap.now_ms      = now_ms;
    snap.epoch_valid = wifi_mgr_get_epoch(&snap.epoch_s);
    snap.uptime_s    = static_cast<uint32_t>(ctx->uptime_ms / 1000ULL);
    snap.free_heap   = static_cast<uint32_t>(ESP.getFreeHeap());
    snap.rssi        = static_cast<int32_t>(WiFi.RSSI());
    const rst_info *ri = system_get_rst_info();
    snap.ch          = static_cast<uint8_t>(WiFi.channel());
    snap.frag        = static_cast<uint8_t>(ESP.getHeapFragmentation());
    snap.rst         = ri ? static_cast<uint8_t>(ri->reason) : 0U;
    IPAddress ip     = WiFi.localIP();
    for (uint8_t i = 0U; i < 4U; i++) snap.ip[i] = ip[i];

    size_t len = mqtt_format_telemetry_jsonl(s_tx_staging, MQTT_TEL_PAYLOAD_MAX, ctx, &snap);
    if (len > 0U && mqtt_tel_outbox_push(&ctx->tel_outbox, s_tx_staging, static_cast<uint16_t>(len))) {
        ctx->status_sent_once = true;
        ctx->last_status_ms = now_ms;
    }
}

static bool try_publish_mac(mqtt_mgr_t *ctx, uint32_t now_ms, const espnow_rx_t *en) {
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

static bool try_publish_fill_history(mqtt_mgr_t *ctx, uint32_t now_ms, const pump_ctrl_t *pump) {
    if (!ctx->fill_hist_pub_pending || !pump) return false;
    uint32_t ep = 0UL;
    bool ep_ok = wifi_mgr_get_epoch(&ep);
    size_t len = mqtt_format_fill_history_jsonl(s_tx_staging, sizeof(s_tx_staging),
                                                pump, ep_ok, ep, now_ms);
    if (len == 0U) {
        ctx->fill_hist_pub_pending = false;
        return false;
    }
    if (g_mqtt.publish(MQTT_TOPIC_FILL_HISTORY, 0, true,
                       reinterpret_cast<const uint8_t *>(s_tx_staging), len) > 0U) {
        ctx->fill_hist_pub_pending = false;
        ctx->last_pub_fail_ms = 0UL;
        return true;
    }
    ctx->last_pub_fail_ms = now_ms;
    return false;
}

static bool publish_outbox_slot(mqtt_mgr_t *ctx, uint32_t now_ms,
                                const char *topic, bool retain,
                                const char *payload, uint16_t len,
                                uint8_t *retries, uint32_t *published,
                                uint32_t *errors) {
    uint16_t pid = g_mqtt.publish(topic, 0, retain,
                                  reinterpret_cast<const uint8_t *>(payload), len);
    if (pid > 0U) {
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

static bool try_drain_evt(mqtt_mgr_t *ctx, uint32_t now_ms) {
    mqtt_evt_slot_t *slot = mqtt_evt_outbox_peek(&ctx->evt_outbox);
    if (!slot) return false;
    if (publish_outbox_slot(ctx, now_ms, MQTT_TOPIC_EVENTS, false, slot->payload, slot->len,
                            &slot->retries, &ctx->evt_outbox.published, &ctx->evt_outbox.errors)) {
        mqtt_evt_outbox_pop(&ctx->evt_outbox);
    }
    return true;
}

static bool try_drain_tel(mqtt_mgr_t *ctx, uint32_t now_ms) {
    mqtt_tel_slot_t *slot = mqtt_tel_outbox_peek(&ctx->tel_outbox);
    if (!slot) return false;
    if (publish_outbox_slot(ctx, now_ms, MQTT_TOPIC_TELEMETRY, true, slot->payload, slot->len,
                            &slot->retries, &ctx->tel_outbox.published, &ctx->tel_outbox.errors)) {
        mqtt_tel_outbox_pop(&ctx->tel_outbox);
    }
    return true;
}

static void mqtt_drain_outboxes(mqtt_mgr_t *ctx, uint32_t now_ms,
                                const pump_ctrl_t *pump, const espnow_rx_t *en) {
    if (!g_mqtt.connected() || g_mqtt.queueSize() > 0U) return;
    if (ctx->last_pub_fail_ms != 0UL &&
        elapsed_ms_safe(now_ms, ctx->last_pub_fail_ms) < MQTT_PUBLISH_RETRY_MS) {
        return;
    }
    if (try_publish_mac(ctx, now_ms, en)) return;
    if (try_publish_fill_history(ctx, now_ms, pump)) return;
    if (ctx->drain_rr == 0U) {
        if (!try_drain_evt(ctx, now_ms)) (void)try_drain_tel(ctx, now_ms);
    } else {
        if (!try_drain_tel(ctx, now_ms)) (void)try_drain_evt(ctx, now_ms);
    }
    ctx->drain_rr ^= 1U;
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

static bool try_sub_topic(mqtt_mgr_t *ctx, uint32_t now_ms, bool *flag, const char *topic) {
    if (*flag) return true;
    *flag = (g_mqtt.subscribe(topic, 0) > 0U);
    if (!(*flag)) ctx->last_pub_fail_ms = now_ms;
    return *flag;
}

static void poll_mqtt_subs(mqtt_mgr_t *ctx, uint32_t now_ms) {
    if ((ctx->sub_watlvl_ok && ctx->sub_cmd_ok && ctx->sub_mon_mac_ok) ||
        g_mqtt.queueSize() > 0U) {
        return;
    }
    if (ctx->last_pub_fail_ms != 0UL &&
        elapsed_ms_safe(now_ms, ctx->last_pub_fail_ms) < MQTT_PUBLISH_RETRY_MS) {
        return;
    }
    if (!try_sub_topic(ctx, now_ms, &ctx->sub_watlvl_ok, MQTT_TOPIC_WATLVL)) return;
    if (!try_sub_topic(ctx, now_ms, &ctx->sub_cmd_ok, MQTT_TOPIC_CMD)) return;
    (void)try_sub_topic(ctx, now_ms, &ctx->sub_mon_mac_ok, MQTT_TOPIC_MON_MAC);
}

static void poll_mqtt_connected(mqtt_mgr_t *ctx, uint32_t now_ms, bool ota_busy,
                                const pump_ctrl_t *pump, const input_mgr_t *input,
                                const ina3221_mgr_t *ina, const wifi_mgr_t *wifi,
                                const espnow_rx_t *en) {
    if (!g_mqtt.connected()) {
        mqtt_handle_failover(ctx, now_ms);
        return;
    }
    if (!ota_busy) {
        poll_mqtt_subs(ctx, now_ms);
        mqtt_queue_telemetry(ctx, now_ms, pump, input, ina, wifi, en);
        mqtt_drain_outboxes(ctx, now_ms, pump, en);
    }
}

static void poll_mqtt_state(mqtt_mgr_t *ctx, uint32_t now_ms, bool ota_busy,
                            const pump_ctrl_t *pump, const input_mgr_t *input,
                            const ina3221_mgr_t *ina, const wifi_mgr_t *wifi,
                            const espnow_rx_t *en) {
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
            poll_mqtt_connected(ctx, now_ms, ota_busy, pump, input, ina, wifi, en);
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
                   bool wifi_connected, bool ota_busy, pump_ctrl_t *pump,
                   const input_mgr_t *input, const ina3221_mgr_t *ina,
                   const wifi_mgr_t *wifi, const espnow_rx_t *en) {
    (void)now_ms;
    if (!ctx) return;
    ctx->uptime_ms = uptime_ms;
    mqtt_configure_once(ctx, pump);

    if (!wifi_connected) {
        if (ctx->state == MQTT_ST_RESOLVING) ctx->dns_req_id++;
        ctx->state = MQTT_ST_IDLE;
        ctx->broker_idx = 0U;
        ctx->backoff_ms = MQTT_RECONNECT_MIN_MS;
        ctx->last_pub_fail_ms = 0UL;
        ctx->sub_watlvl_ok = false;
        ctx->sub_cmd_ok = false;
        ctx->sub_mon_mac_ok = false;
        mqtt_force_close_now();
        return;
    }

    g_mqtt.loop();
    poll_mqtt_state(ctx, millis(), ota_busy, pump, input, ina, wifi, en);
}

void mqtt_mgr_shutdown(mqtt_mgr_t *ctx) {
    if (!ctx || !g_mqtt_configured) return;
    ctx->dns_req_id++;
    ctx->state = MQTT_ST_IDLE;
    ctx->sub_watlvl_ok = false;
    ctx->sub_cmd_ok = false;
    ctx->sub_mon_mac_ok = false;
    mqtt_force_close_now();
}
#endif
