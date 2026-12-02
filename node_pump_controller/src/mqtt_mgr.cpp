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
#else
#define PROGMEM
#define PSTR(s) (s)
#define snprintf_P snprintf
#endif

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
        val = val * 10UL + (uint32_t)(**p - '0');
        if (val > 255UL || ++digits > 3U) return false;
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

static bool parse_u32_field(const char *json, const char *key, uint32_t *out) {
    const char *k = strstr(json, key);
    if (!k) return false;
    const char *p = skip_json_ws(k + strlen(key));
    if (*p != ':') return false;
    p = skip_json_ws(p + 1U);
    if (*p < '0' || *p > '9') return false;

    uint32_t acc = 0UL;
    uint8_t digits = 0U;
    while (*p >= '0' && *p <= '9') {
        uint8_t d = (uint8_t)(*p++ - '0');
        if (++digits > 10U || acc > (UINT32_MAX - d) / 10UL) return false;
        acc = acc * 10UL + d;
    }
    *out = acc;
    return true;
}

static bool parse_watlvl_number(const char *json, uint8_t *lvl_out) {
    uint32_t lvl = 0UL;
    if (!parse_u32_field(json, "\"wlvl\"", &lvl) &&
        !parse_u32_field(json, "\"lvl\"", &lvl)) {
        return false;
    }
    if (lvl > 5UL) return false;
    *lvl_out = (uint8_t)lvl;
    return true;
}

bool mqtt_parse_watlvl_payload(const uint8_t *data, size_t len,
                               uint8_t *lvl_out, uint32_t *seq_out,
                               uint32_t *ep_out) {
    if (!data || !lvl_out || len < 7U || len > 160U) return false;
    char buf[161];
    memcpy(buf, data, len);
    buf[len] = '\0';

    const char *p = skip_json_ws(buf);
    if (*p != '{' || !parse_watlvl_number(p, lvl_out)) return false;

    uint32_t seq = 0UL;
    uint32_t ep = 0UL;
    (void)parse_u32_field(p, "\"seq\"", &seq);
    (void)parse_u32_field(p, "\"ep\"", &ep);
    if (seq_out) *seq_out = seq;
    if (ep_out) *ep_out = ep;
    return true;
}

static const char *skip_json_string(const char *p) {
    p++;
    while (*p != '\0') {
        if (*p == '\\' && p[1] != '\0') {
            p += 2;
            continue;
        }
        if (*p == '"') return p + 1;
        p++;
    }
    return p;
}

static void step_json_depth(char ch, int *depth) {
    if (ch == '{' || ch == '[') (*depth)++;
    else if ((ch == '}' || ch == ']') && *depth > 0) (*depth)--;
}

static const char *match_top_key(const char *p, int depth, const char *key, size_t klen) {
    if (depth != 1 || strncmp(p, key, klen) != 0) return nullptr;
    const char *after = skip_json_ws(p + klen);
    return (*after == ':') ? skip_json_ws(after + 1U) : nullptr;
}

static const char *find_top_level_key_val(const char *json, const char *key) {
    const char *p = skip_json_ws(json);
    if (*p != '{') return nullptr;
    size_t klen = strlen(key);
    int depth = 0;

    while (*p != '\0') {
        if (*p == '"') {
            const char *val = match_top_key(p, depth, key, klen);
            if (val) return val;
            p = skip_json_string(p);
            continue;
        }
        step_json_depth(*p, &depth);
        p++;
    }
    return nullptr;
}

static pump_cmd_t match_cmd_token(const char *p) {
    if (!p) return PUMP_CMD_NONE;
    if (strncmp(p, "\"re" "boot\"", 8U) == 0) return PUMP_CMD_REBOOT;
    if (strncmp(p, "\"pump_on\"", 9U) == 0) return PUMP_CMD_PUMP_ON;
    if (strncmp(p, "\"pump_off\"", 10U) == 0) return PUMP_CMD_PUMP_OFF;
    if (strncmp(p, "\"pump_auto\"", 11U) == 0) return PUMP_CMD_AUTO;
    return PUMP_CMD_NONE;
}

pump_cmd_t mqtt_parse_cmd_payload(const uint8_t *data, size_t len) {
    if (!data || len < 12U || len > 128U) return PUMP_CMD_NONE;
    char buf[129];
    memcpy(buf, data, len);
    buf[len] = '\0';
    return match_cmd_token(find_top_level_key_val(buf, "\"cmd\""));
}

bool mqtt_tel_outbox_push(mqtt_tel_outbox_t *box, const char *jsonl, uint16_t len) {
    if (!box || !jsonl || len == 0U || len >= MQTT_TEL_PAYLOAD_MAX) return false;
    if (box->count >= MQTT_TEL_OUTBOX_SLOTS) {
        box->tail = (uint8_t)((box->tail + 1U) % MQTT_TEL_OUTBOX_SLOTS);
        box->count--;
        box->dropped++;
    }
    uint8_t idx = box->head;
    box->head = (uint8_t)((idx + 1U) % MQTT_TEL_OUTBOX_SLOTS);
    box->count++;
    mqtt_tel_slot_t *slot = &box->slots[idx];
    memcpy(slot->payload, jsonl, len);
    slot->payload[len] = '\0';
    slot->len = len;
    slot->retries = 0U;
    return true;
}

mqtt_tel_slot_t *mqtt_tel_outbox_peek(mqtt_tel_outbox_t *box) {
    if (!box || box->count == 0U) return nullptr;
    return &box->slots[box->tail];
}

void mqtt_tel_outbox_pop(mqtt_tel_outbox_t *box) {
    if (!box || box->count == 0U) return;
    box->tail = (uint8_t)((box->tail + 1U) % MQTT_TEL_OUTBOX_SLOTS);
    box->count--;
}

void mqtt_mgr_init(mqtt_mgr_t *ctx) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    ctx->backoff_ms = MQTT_RECONNECT_MIN_MS;
}

bool mqtt_mgr_enqueue_telemetry(mqtt_mgr_t *ctx, const char *jsonl, uint16_t len) {
    if (!ctx) return false;
    return mqtt_tel_outbox_push(&ctx->tel_outbox, jsonl, len);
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

#ifndef UNIT_TEST_HOST
class FastMqttClient : public espMqttClient {
  public:
    void setTcpTimeout(uint32_t ms) {
        _client.client.setTimeout(ms);
    }
};

static FastMqttClient   g_mqtt;
static mqtt_mgr_t      *g_mqtt_ctx = nullptr;
static level_arbiter_t *g_arb_ctx  = nullptr;
static bool             g_mqtt_configured = false;

static void mqtt_handle_failover(mqtt_mgr_t *ctx, uint32_t now_ms) {
    uint8_t next_idx = mqtt_next_broker_idx(ctx->broker_idx);
    ctx->broker_idx = next_idx;
    ctx->connect_failures++;
    ctx->state_since_ms = now_ms;

    if (next_idx == 0U) {
        ctx->state = MQTT_ST_BACKOFF;
        ctx->backoff_ms = mqtt_next_backoff_ms(ctx->backoff_ms);
    } else {
        ctx->state = MQTT_ST_IDLE;
    }
}

static void on_mqtt_connect(bool session_present) {
    (void)session_present;
    if (!g_mqtt_ctx) return;
    g_mqtt_ctx->state = MQTT_ST_CONNECTED;
    g_mqtt_ctx->backoff_ms = MQTT_RECONNECT_MIN_MS;
    g_mqtt_ctx->status_sent_once = false;
    g_mqtt.subscribe(MQTT_TOPIC_WATLVL, 0);
    g_mqtt.subscribe(MQTT_TOPIC_CMD, 0);
}

static void on_mqtt_disconnect(espMqttClientTypes::DisconnectReason reason) {
    (void)reason;
    if (!g_mqtt_ctx) return;
    if (g_mqtt_ctx->state != MQTT_ST_IDLE && g_mqtt_ctx->state != MQTT_ST_BACKOFF) {
        mqtt_handle_failover(g_mqtt_ctx, millis());
    }
}

static void handle_watlvl_msg(const uint8_t *payload, size_t len) {
    if (!g_arb_ctx) return;
    uint8_t lvl = 0U;
    uint32_t seq = 0UL;
    uint32_t msg_ep = 0UL;
    if (!mqtt_parse_watlvl_payload(payload, len, &lvl, &seq, &msg_ep)) return;

    uint32_t local_ep = 0UL;
    (void)wifi_mgr_get_epoch(&local_ep);
    (void)level_arbiter_on_mqtt(g_arb_ctx, millis(), local_ep, lvl, seq, msg_ep);
}

static void on_mqtt_message(const espMqttClientTypes::MessageProperties &props,
                            const char *topic, const uint8_t *payload,
                            size_t len, size_t index, size_t total) {
    (void)props;
    if (!g_mqtt_ctx || !topic || index != 0U || len != total) return;
    if (strcmp(topic, MQTT_TOPIC_WATLVL) == 0) {
        handle_watlvl_msg(payload, len);
    } else if (strcmp(topic, MQTT_TOPIC_CMD) == 0) {
        pump_cmd_t cmd = mqtt_parse_cmd_payload(payload, len);
        if (cmd != PUMP_CMD_NONE) g_mqtt_ctx->pending_cmd = cmd;
    }
}

static void on_dns_resolved(const char *name, const ip_addr_t *ipaddr, void *arg) {
    (void)name;
    mqtt_mgr_t *ctx = static_cast<mqtt_mgr_t *>(arg);
    if (!ctx || ctx->state != MQTT_ST_RESOLVING) return;
    ctx->dns_done = true;
    if (ipaddr && !ip_addr_isany(ipaddr) && IP_IS_V4(ipaddr)) {
        ctx->resolved_ipv4 = ip4_addr_get_u32(ip_2_ip4(ipaddr));
        ctx->dns_ok = true;
    } else {
        ctx->dns_ok = false;
    }
}

static void mqtt_configure_once(mqtt_mgr_t *ctx, level_arbiter_t *arb) {
    if (g_mqtt_configured) return;
    g_mqtt_ctx = ctx;
    g_arb_ctx  = arb;
    g_mqtt.setClientId(DEVICE_HOSTNAME);
    g_mqtt.setCredentials(MQTT_USER, MQTT_PASSWORD);
    g_mqtt.setKeepAlive(MQTT_KEEPALIVE_S);
    g_mqtt.setTimeout(1U);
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
    err_t err = dns_gethostbyname(host, &cached_ip, on_dns_resolved, ctx);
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

static bool tel_due(const mqtt_mgr_t *ctx, uint32_t now_ms) {
    return !ctx->status_sent_once ||
           (uint32_t)(now_ms - ctx->last_status_ms) >= MQTT_STATUS_INTERVAL_MS;
}

static const char kPumpTelFmt[] PROGMEM =
    "{\"ep\":%lu,\"host\":\"%s.local\",\"ip\":\"%u.%u.%u.%u\",\"rssi\":%d,"
    "\"up\":%lu,\"heap\":%lu,\"lvl\":%s,"
    "\"src\":\"%s\",\"seq\":%lu,\"pump\":%u,\"mode\":\"%s\","
    "\"espnow\":\"%s\",\"mqtt_rx\":%lu,\"en_rx\":%lu,"
    "\"dup\":%lu,\"stale\":%lu,\"pub_ok\":%lu,\"drop\":%lu}\n";

static size_t format_pump_telemetry(char *buf, size_t cap,
                                    const mqtt_mgr_t *ctx,
                                    const level_arbiter_t *arb,
                                    const espnow_rx_t *en) {
    level_arbiter_t empty_arb;
    if (!arb) {
        memset(&empty_arb, 0, sizeof(empty_arb));
        arb = &empty_arb;
    }
    uint32_t epoch_s = 0U;
    uint32_t ep_val = wifi_mgr_get_epoch(&epoch_s) ? epoch_s : 0UL;
    uint32_t up_s = (uint32_t)(ctx->uptime_ms / 1000ULL);
    IPAddress ip = WiFi.localIP();

    char lvl_str[8] = "null";
    if (arb->valid) {
        snprintf_P(lvl_str, sizeof(lvl_str), PSTR("%u"), (unsigned)arb->level);
    }

    int n = snprintf_P(buf, cap, kPumpTelFmt,
                       (unsigned long)ep_val,
                       DEVICE_HOSTNAME,
                       (unsigned)ip[0], (unsigned)ip[1], (unsigned)ip[2], (unsigned)ip[3],
                       (int)WiFi.RSSI(),
                       (unsigned long)up_s,
                       (unsigned long)ESP.getFreeHeap(),
                       lvl_str,
                       lvl_source_name(arb->active_src),
                       (unsigned long)arb->last_seq,
                       arb->pump_on ? 1U : 0U,
                       pump_mode_name(arb->pump_mode),
                       espnow_rx_state_name(en),
                       (unsigned long)arb->mqtt_rx_ok,
                       (unsigned long)arb->espnow_rx_ok,
                       (unsigned long)arb->dup_drops,
                       (unsigned long)arb->stale_drops,
                       (unsigned long)ctx->tel_outbox.published,
                       (unsigned long)ctx->tel_outbox.dropped);
    return (n > 0 && (size_t)n < cap) ? (size_t)n : 0U;
}

static void mqtt_queue_telemetry(mqtt_mgr_t *ctx, uint32_t now_ms,
                                 const level_arbiter_t *arb, const espnow_rx_t *en) {
    if (!tel_due(ctx, now_ms)) return;
    char buf[MQTT_TEL_PAYLOAD_MAX];
    size_t len = format_pump_telemetry(buf, sizeof(buf), ctx, arb, en);
    if (len > 0U && mqtt_tel_outbox_push(&ctx->tel_outbox, buf, (uint16_t)len)) {
        ctx->status_sent_once = true;
        ctx->last_status_ms = now_ms;
    }
}

static void mqtt_drain_outbox(mqtt_mgr_t *ctx) {
    if (!g_mqtt.connected() || g_mqtt.queueSize() > 0U) return;
    mqtt_tel_slot_t *slot = mqtt_tel_outbox_peek(&ctx->tel_outbox);
    if (!slot) return;
    uint16_t pkt_id = g_mqtt.publish(MQTT_TOPIC_TELEMETRY, 0, true,
                                     reinterpret_cast<const uint8_t *>(slot->payload),
                                     slot->len);
    if (pkt_id > 0U) {
        mqtt_tel_outbox_pop(&ctx->tel_outbox);
        ctx->tel_outbox.published++;
    } else if (++slot->retries >= MQTT_PUBLISH_MAX_RETRIES) {
        mqtt_tel_outbox_pop(&ctx->tel_outbox);
        ctx->tel_outbox.errors++;
    }
}

static void poll_mqtt_resolving(mqtt_mgr_t *ctx, uint32_t now_ms) {
    if (ctx->dns_done) {
        if (ctx->dns_ok) mqtt_begin_tcp_connect(ctx, now_ms, ctx->resolved_ipv4);
        else mqtt_handle_failover(ctx, now_ms);
    } else if ((uint32_t)(now_ms - ctx->state_since_ms) >= MQTT_DNS_TIMEOUT_MS) {
        mqtt_handle_failover(ctx, now_ms);
    }
}

static void poll_mqtt_connecting(mqtt_mgr_t *ctx, uint32_t now_ms) {
    if (g_mqtt.connected()) {
        ctx->state = MQTT_ST_CONNECTED;
    } else if ((uint32_t)(now_ms - ctx->state_since_ms) >= MQTT_CONNECT_TIMEOUT_MS) {
        mqtt_handle_failover(ctx, now_ms);
        g_mqtt.disconnect(true);
    }
}

static void poll_mqtt_connected(mqtt_mgr_t *ctx, uint32_t now_ms, bool ota_busy,
                                const level_arbiter_t *arb, const espnow_rx_t *en) {
    if (!g_mqtt.connected()) {
        mqtt_handle_failover(ctx, now_ms);
        return;
    }
    if (!ota_busy) {
        mqtt_queue_telemetry(ctx, now_ms, arb, en);
        mqtt_drain_outbox(ctx);
    }
}

static void poll_mqtt_state(mqtt_mgr_t *ctx, uint32_t now_ms, bool ota_busy,
                            const level_arbiter_t *arb, const espnow_rx_t *en) {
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
            poll_mqtt_connected(ctx, now_ms, ota_busy, arb, en);
            break;
        case MQTT_ST_BACKOFF:
        default:
            if (!ota_busy && (uint32_t)(now_ms - ctx->state_since_ms) >= ctx->backoff_ms) {
                ctx->state = MQTT_ST_IDLE;
            }
            break;
    }
}

void mqtt_mgr_poll(mqtt_mgr_t *ctx, uint32_t now_ms, bool wifi_connected,
                   bool ota_busy, level_arbiter_t *arb, const espnow_rx_t *en) {
    if (!ctx) return;
    ctx->uptime_ms += (uint32_t)(now_ms - ctx->last_poll_ms);
    ctx->last_poll_ms = now_ms;
    mqtt_configure_once(ctx, arb);

    if (!wifi_connected) {
        ctx->state = MQTT_ST_IDLE;
        if (!g_mqtt.disconnected()) g_mqtt.disconnect(true);
        return;
    }

    g_mqtt.loop();
    poll_mqtt_state(ctx, now_ms, ota_busy, arb, en);
}

void mqtt_mgr_shutdown(mqtt_mgr_t *ctx) {
    if (!ctx || !g_mqtt_configured) return;
    ctx->state = MQTT_ST_IDLE;
    if (!g_mqtt.disconnected()) {
        g_mqtt.disconnect(true);
    }
}
#endif
