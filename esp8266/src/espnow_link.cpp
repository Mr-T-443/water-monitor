#include "espnow_link.h"
#include <string.h>

#ifndef UNIT_TEST_HOST
#include <Arduino.h>
#include <ESP8266WiFi.h>
extern "C" {
#include <espnow.h>
#include <user_interface.h>
}
#endif

bool espnow_mac_is_configured(const uint8_t mac[6]) {
    if (!mac) return false;
    uint8_t acc = 0U;
    for (uint8_t i = 0U; i < 6U; i++) {
        acc |= mac[i];
    }
    return acc != 0U;
}

bool espnow_mac_is_valid_unicast(const uint8_t mac[6]) {
    if (!espnow_mac_is_configured(mac)) return false;
    if ((mac[0] & 0x01U) != 0U) return false; // Reject multicast / broadcast
    uint8_t all_ff = 0xFFU;
    for (uint8_t i = 0U; i < 6U; i++) {
        all_ff &= mac[i];
    }
    return all_ff != 0xFFU;
}

static bool hex_val(char ch, uint8_t *out) {
    if (ch >= '0' && ch <= '9') { *out = (uint8_t)(ch - '0'); return true; }
    if (ch >= 'a' && ch <= 'f') { *out = (uint8_t)(10 + (ch - 'a')); return true; }
    if (ch >= 'A' && ch <= 'F') { *out = (uint8_t)(10 + (ch - 'A')); return true; }
    return false;
}

static bool parse_mac_octet(const char **sp, bool expect_sep, uint8_t *out) {
    const char *s = *sp;
    uint8_t hi = 0U, lo = 0U;
    if (!hex_val(s[0], &hi) || !hex_val(s[1], &lo)) return false;
    *out = (uint8_t)((hi << 4) | lo);
    s += 2;
    if (expect_sep) {
        if (*s != ':' && *s != '-') return false;
        s++;
    }
    *sp = s;
    return true;
}

bool espnow_parse_mac_str(const char *s, uint8_t mac_out[6]) {
    if (!s || !mac_out) return false;
    uint8_t tmp[6] = {0};
    for (uint8_t i = 0U; i < 6U; i++) {
        if (!parse_mac_octet(&s, i < 5U, &tmp[i])) return false;
    }
    if (*s != '\0' || !espnow_mac_is_valid_unicast(tmp)) return false;
    memcpy(mac_out, tmp, sizeof(tmp));
    return true;
}

uint16_t espnow_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < len; i++) {
        crc = static_cast<uint16_t>(crc ^ (static_cast<uint16_t>(data[i]) << 8));
        for (uint8_t b = 0U; b < 8U; b++) {
            uint16_t shifted = static_cast<uint16_t>(crc << 1);
            crc = (crc & 0x8000U) ? static_cast<uint16_t>(shifted ^ 0x1021U) : shifted;
        }
    }
    return crc;
}

uint16_t espnow_us_to_0p1ms(uint32_t rtt_us) {
    if (rtt_us >= 6000000U) return 60000U;
    return static_cast<uint16_t>((rtt_us + 50U) / 100U);
}

void espnow_pack_watlvl(watlvl_espnow_pkt_t *pkt, uint32_t seq,
                        uint32_t epoch_s, uint8_t level, bool mqtt_ok,
                        bool has_wlvl, bool has_ulvl, uint8_t ulvl) {
    if (!pkt) return;
    uint8_t flags = mqtt_ok ? ESPNOW_FLAG_MQTT_OK : 0U;
    if (!has_wlvl) flags = static_cast<uint8_t>(flags | ESPNOW_FLAG_WLVL_NULL);
    if (has_ulvl) {
        uint8_t u = (ulvl <= 5U) ? ulvl : 5U;
        flags = static_cast<uint8_t>(flags | ESPNOW_FLAG_ULVL_OK |
                                     static_cast<uint8_t>(u << ESPNOW_ULVL_SHIFT));
    }
    pkt->magic   = ESPNOW_PKT_MAGIC;
    pkt->seq     = seq;
    pkt->epoch_s = epoch_s;
    pkt->level   = (has_wlvl && level <= 5U) ? level : (has_wlvl ? 5U : 0U);
    pkt->flags   = flags;
    pkt->crc16   = espnow_crc16(reinterpret_cast<const uint8_t *>(pkt),
                                sizeof(*pkt) - sizeof(pkt->crc16));
}

static bool validate_watlvl_pkt(const watlvl_espnow_pkt_t *tmp) {
    if (tmp->magic != ESPNOW_PKT_MAGIC) return false;
    bool has_wlvl = (tmp->flags & ESPNOW_FLAG_WLVL_NULL) == 0U;
    bool has_ulvl = (tmp->flags & ESPNOW_FLAG_ULVL_OK) != 0U;
    if (!has_wlvl && !has_ulvl) return false;
    if (has_wlvl && tmp->level > 5U) return false;
    uint8_t ulvl = static_cast<uint8_t>((tmp->flags & ESPNOW_ULVL_MASK) >> ESPNOW_ULVL_SHIFT);
    return !has_ulvl || ulvl <= 5U;
}

bool espnow_unpack_watlvl(const uint8_t *buf, size_t len,
                          watlvl_espnow_pkt_t *out) {
    if (!buf || !out || len != sizeof(watlvl_espnow_pkt_t)) return false;
    watlvl_espnow_pkt_t tmp;
    memcpy(&tmp, buf, sizeof(tmp));
    if (!validate_watlvl_pkt(&tmp)) return false;
    uint16_t calc = espnow_crc16(reinterpret_cast<const uint8_t *>(&tmp),
                                 sizeof(tmp) - sizeof(tmp.crc16));
    if (calc != tmp.crc16) return false;
    *out = tmp;
    return true;
}

void espnow_pack_hello(espnow_hello_pkt_t *pkt, uint8_t node_role,
                       uint8_t channel, const uint8_t mac[6]) {
    if (!pkt || !mac) return;
    pkt->magic     = ESPNOW_HELLO_MAGIC;
    pkt->node_role = node_role;
    pkt->channel   = channel;
    memcpy(pkt->mac, mac, 6U);
    pkt->reserved  = 0U;
    pkt->crc16     = espnow_crc16(reinterpret_cast<const uint8_t *>(pkt),
                                  sizeof(*pkt) - sizeof(pkt->crc16));
}

bool espnow_unpack_hello(const uint8_t *buf, size_t len,
                         espnow_hello_pkt_t *out) {
    if (!buf || !out || len != sizeof(espnow_hello_pkt_t)) return false;
    espnow_hello_pkt_t tmp;
    memcpy(&tmp, buf, sizeof(tmp));
    if (tmp.magic != ESPNOW_HELLO_MAGIC) return false;
    if (!espnow_mac_is_valid_unicast(tmp.mac)) return false;
    uint16_t calc = espnow_crc16(reinterpret_cast<const uint8_t *>(&tmp),
                                 sizeof(tmp) - sizeof(tmp.crc16));
    if (calc != tmp.crc16) return false;
    *out = tmp;
    return true;
}

void espnow_pack_diag(espnow_diag_pkt_t *pkt, uint8_t kind, uint8_t node_role,
                      uint32_t token, uint16_t peer_rtt_0p1ms) {
    if (!pkt) return;
    pkt->magic          = ESPNOW_DIAG_MAGIC;
    pkt->token          = token;
    pkt->kind           = kind;
    pkt->node_role      = node_role;
    pkt->peer_rtt_0p1ms = peer_rtt_0p1ms;
    pkt->reserved       = 0U;
    pkt->crc16          = espnow_crc16(reinterpret_cast<const uint8_t *>(pkt),
                                       sizeof(*pkt) - sizeof(pkt->crc16));
}

bool espnow_unpack_diag(const uint8_t *buf, size_t len, espnow_diag_pkt_t *out) {
    if (!buf || !out || len != sizeof(espnow_diag_pkt_t)) return false;
    espnow_diag_pkt_t tmp;
    memcpy(&tmp, buf, sizeof(tmp));
    if (tmp.magic != ESPNOW_DIAG_MAGIC) return false;
    if (tmp.kind != ESPNOW_DIAG_PING && tmp.kind != ESPNOW_DIAG_PONG) return false;
    uint16_t calc = espnow_crc16(reinterpret_cast<const uint8_t *>(&tmp),
                                 sizeof(tmp) - sizeof(tmp.crc16));
    if (calc != tmp.crc16) return false;
    *out = tmp;
    return true;
}

static void copy_mac_from_vol(uint8_t dst[6], const volatile uint8_t src[6]) {
    for (uint8_t i = 0U; i < 6U; i++) dst[i] = src[i];
}

#ifndef UNIT_TEST_HOST
static void copy_mac_to_vol(volatile uint8_t dst[6], const uint8_t src[6]) {
    for (uint8_t i = 0U; i < 6U; i++) dst[i] = src[i];
}
#endif

bool espnow_tx_link_up(const espnow_tx_t *ctx, uint32_t now_ms) {
    if (!ctx || !ctx->configured || !ctx->ready || !ctx->peer_added || !ctx->link_alive) {
        return false;
    }
    return elapsed_ms_safe(now_ms, ctx->last_ack_ms) <= ESPNOW_LINK_STALE_MS;
}

bool espnow_tx_rtt_0p1ms(const espnow_tx_t *ctx, uint16_t *rtt_out) {
    if (!ctx || !ctx->rtt_valid) return false;
    if (rtt_out) *rtt_out = ctx->rtt_0p1ms;
    return true;
}

void espnow_tx_record_ping_miss(espnow_tx_t *ctx) {
    if (!ctx) return;
    ctx->ping_inflight = false;
    if (ctx->ping_miss_streak < 255U) ctx->ping_miss_streak++;
    if (ctx->ping_miss_streak >= 3U) ctx->rtt_valid = false;
}

bool espnow_tx_consume_hello(espnow_tx_t *ctx, uint8_t mac_out[6]) {
    if (!ctx || !mac_out || !ctx->hello_pending) return false;
    __asm__ __volatile__("" ::: "memory");
    copy_mac_from_vol(mac_out, ctx->hello_mac);
    __asm__ __volatile__("" ::: "memory");
    ctx->hello_pending = false;
    return true;
}

#ifndef UNIT_TEST_HOST
static espnow_tx_t *g_espnow_ctx = nullptr;

static void record_espnow_tx_fail(espnow_tx_t *ctx) {
    ctx->tx_fail++;
    if (ctx->tx_fail_streak < 255U) ctx->tx_fail_streak++;
    if (ctx->tx_fail_streak >= ESPNOW_FAIL_STREAK_MAX) {
        ctx->link_alive = false;
    }
}

static void on_espnow_sent(uint8_t *mac, uint8_t status) {
    (void)mac;
    if (!g_espnow_ctx) return;
    if (status == 0U) {
        g_espnow_ctx->tx_ok++;
        g_espnow_ctx->tx_fail_streak = 0U;
        g_espnow_ctx->link_alive = true;
        g_espnow_ctx->last_ack_ms = millis();
    } else {
        record_espnow_tx_fail(g_espnow_ctx);
    }
}

static void handle_diag_rx(espnow_tx_t *ctx, const espnow_diag_pkt_t *diag) {
    if (diag->node_role != ESPNOW_ROLE_PUMP_ID) return;
    ctx->link_alive = true;
    ctx->tx_fail_streak = 0U;
    ctx->last_ack_ms = millis();
    if (diag->kind == ESPNOW_DIAG_PING) {
        if (!ctx->pong_pending) {
            ctx->pong_token = diag->token;
            __asm__ __volatile__("" ::: "memory");
            ctx->pong_pending = true;
        }
        return;
    }
    if (ctx->ping_inflight && diag->token == ctx->ping_seq) {
        ctx->rtt_0p1ms = espnow_us_to_0p1ms(static_cast<uint32_t>(micros() - ctx->ping_tx_us));
        ctx->rtt_valid = true;
        ctx->ping_inflight = false;
        ctx->ping_miss_streak = 0U;
        ctx->ping_rx_ok++;
    }
}

static void handle_hello_rx(espnow_tx_t *ctx, const uint8_t *mac,
                            const uint8_t *data, size_t len) {
    espnow_hello_pkt_t hello;
    if (!espnow_unpack_hello(data, len, &hello)) return;
    if (hello.node_role != ESPNOW_ROLE_PUMP_ID || memcmp(mac, hello.mac, 6U) != 0) return;
    ctx->hello_rx_ok++;
    if (!ctx->hello_pending) {
        copy_mac_to_vol(ctx->hello_mac, hello.mac);
        __asm__ __volatile__("" ::: "memory");
        ctx->hello_pending = true;
    }
}

static void on_espnow_recv(uint8_t *mac, uint8_t *data, uint8_t len) {
    if (!g_espnow_ctx || !mac || !data || !espnow_mac_is_valid_unicast(mac)) return;
    espnow_diag_pkt_t diag;
    if (espnow_unpack_diag(data, static_cast<size_t>(len), &diag)) {
        if (g_espnow_ctx->configured && memcmp(mac, g_espnow_ctx->peer_mac, 6U) == 0) {
            handle_diag_rx(g_espnow_ctx, &diag);
        }
        return;
    }
    handle_hello_rx(g_espnow_ctx, mac, data, static_cast<size_t>(len));
}

static bool tx_register_peer(espnow_tx_t *ctx) {
    if (!ctx->ready || !ctx->configured) return false;
    if (esp_now_is_peer_exist(ctx->peer_mac) > 0) {
        (void)esp_now_del_peer(ctx->peer_mac);
    }
    // channel=0 instructs NonOS SDK to always follow the active Wi-Fi radio channel
    ctx->peer_added = (esp_now_add_peer(ctx->peer_mac, ESP_NOW_ROLE_COMBO, 0U, nullptr, 0U) == 0);
    return ctx->peer_added;
}

bool espnow_tx_set_peer_mac(espnow_tx_t *ctx, const uint8_t mac[6]) {
#if ESPNOW_ENABLED
    if (!ctx || !espnow_mac_is_valid_unicast(mac)) return false;
    if (ctx->configured && ctx->peer_added && memcmp(ctx->peer_mac, mac, 6U) == 0) {
        return false;
    }
    if (ctx->ready && ctx->peer_added) {
        (void)esp_now_del_peer(ctx->peer_mac);
        ctx->peer_added = false;
    }
    memcpy(ctx->peer_mac, mac, 6U);
    ctx->configured = true;
    ctx->link_alive = false;
    ctx->tx_fail_streak = 0U;
    ctx->rtt_valid = false;
    ctx->ping_inflight = false;
    ctx->ping_miss_streak = 0U;
    ctx->pong_pending = false;
    ctx->watlvl_pending = false;
    (void)tx_register_peer(ctx);
    return true;
#else
    (void)ctx;
    (void)mac;
    return false;
#endif
}

void espnow_tx_init(espnow_tx_t *ctx, const uint8_t *persisted_mac) {
    static const uint8_t kDefaultPeer[6] = ESPNOW_PEER_MAC;
    memset(ctx, 0, sizeof(*ctx));
    ctx->last_tx_ms = millis() - ESPNOW_TX_PACE_MS;
    g_espnow_ctx = ctx;

#if ESPNOW_ENABLED
    (void)wifi_get_macaddr(STATION_IF, ctx->self_mac);
    uint8_t cur_ch = wifi_get_channel();
    ctx->active_channel = (cur_ch >= 1U && cur_ch <= 14U) ? cur_ch : static_cast<uint8_t>(ESPNOW_WIFI_CHANNEL);
    if (esp_now_init() != 0) return;

    // COMBO role allows TX of WLV1/WLVD frames and RX of WLVH/WLVD from pump controller
    esp_now_set_self_role(ESP_NOW_ROLE_COMBO);
    esp_now_register_send_cb(on_espnow_sent);
    esp_now_register_recv_cb(on_espnow_recv);
    ctx->ready = true;

    if (persisted_mac && espnow_mac_is_valid_unicast(persisted_mac)) {
        (void)espnow_tx_set_peer_mac(ctx, persisted_mac);
    } else if (espnow_mac_is_valid_unicast(kDefaultPeer)) {
        (void)espnow_tx_set_peer_mac(ctx, kDefaultPeer);
    }
#else
    (void)persisted_mac;
    (void)kDefaultPeer;
#endif
}

static uint8_t resolve_radio_channel(bool wifi_connected) {
#if ESPNOW_ENABLED
    if (!wifi_connected) return ESPNOW_WIFI_CHANNEL;
    uint8_t ch = (uint8_t)WiFi.channel();
    return (ch >= 1U && ch <= 14U) ? ch : (uint8_t)ESPNOW_WIFI_CHANNEL;
#else
    (void)wifi_connected;
    return ESPNOW_WIFI_CHANNEL;
#endif
}

void espnow_tx_sync_channel(espnow_tx_t *ctx, bool wifi_connected, bool wifi_scanning) {
#if ESPNOW_ENABLED
    if (!ctx || !ctx->ready || wifi_scanning) return;
    uint8_t target_ch = resolve_radio_channel(wifi_connected);
    if (!wifi_connected && wifi_get_channel() != target_ch) {
        wifi_set_channel(target_ch);
    }
    if (target_ch != ctx->active_channel) {
        ctx->active_channel = target_ch;
        if (ctx->configured) (void)tx_register_peer(ctx);
    }
#else
    (void)ctx;
    (void)wifi_connected;
    (void)wifi_scanning;
#endif
}

static bool tx_pace_ready(const espnow_tx_t *ctx, uint32_t now_ms) {
    return elapsed_ms_safe(now_ms, ctx->last_tx_ms) >= ESPNOW_TX_PACE_MS;
}

static bool send_diag_pkt(espnow_tx_t *ctx, uint8_t kind, uint32_t token, uint32_t now_ms) {
    uint16_t my_rtt = ctx->rtt_valid ? ctx->rtt_0p1ms : static_cast<uint16_t>(ESPNOW_RTT_INVALID);
    espnow_diag_pkt_t pkt;
    espnow_pack_diag(&pkt, kind, ESPNOW_ROLE_MON_ID, token, my_rtt);
    bool ok = esp_now_send(ctx->peer_mac, reinterpret_cast<uint8_t *>(&pkt),
                           static_cast<int>(sizeof(pkt))) == 0;
    if (ok) ctx->last_tx_ms = now_ms;
    else record_espnow_tx_fail(ctx);
    return ok;
}

static void step_diag_ping(espnow_tx_t *ctx, uint32_t now_ms) {
    if (ctx->ping_inflight) {
        if (elapsed_ms_safe(now_ms, ctx->ping_tx_ms) >= ESPNOW_PING_TIMEOUT_MS) {
            espnow_tx_record_ping_miss(ctx);
        }
        return;
    }
    if (!tx_pace_ready(ctx, now_ms)) return;
    if (elapsed_ms_safe(now_ms, ctx->last_ping_ms) >= ESPNOW_PING_INTERVAL_MS) {
        ctx->last_ping_ms = now_ms;
        if (++ctx->ping_seq == 0UL) ctx->ping_seq = 1UL;
        ctx->ping_tx_ms = now_ms;
        ctx->ping_tx_us = micros();
        __asm__ __volatile__("" ::: "memory");
        ctx->ping_inflight = true;
        if (!send_diag_pkt(ctx, ESPNOW_DIAG_PING, ctx->ping_seq, now_ms)) {
            espnow_tx_record_ping_miss(ctx);
        }
    }
}

static bool try_send_queued_watlvl(espnow_tx_t *ctx, uint32_t now_ms) {
    if (!ctx->watlvl_pending || !tx_pace_ready(ctx, now_ms)) return false;
    watlvl_espnow_pkt_t pkt = ctx->watlvl_pkt;
    ctx->watlvl_pending = false;
    ctx->last_tx_ms = now_ms;
    if (esp_now_send(ctx->peer_mac, reinterpret_cast<uint8_t *>(&pkt),
                     static_cast<int>(sizeof(pkt))) != 0) {
        record_espnow_tx_fail(ctx);
    }
    return true;
}

static bool try_send_queued_pong(espnow_tx_t *ctx, uint32_t now_ms) {
    if (!ctx->pong_pending || !tx_pace_ready(ctx, now_ms)) return false;
    __asm__ __volatile__("" ::: "memory");
    uint32_t tok = ctx->pong_token;
    __asm__ __volatile__("" ::: "memory");
    ctx->pong_pending = false;
    (void)send_diag_pkt(ctx, ESPNOW_DIAG_PONG, tok, now_ms);
    return true;
}

void espnow_tx_poll(espnow_tx_t *ctx, uint32_t now_ms, bool ota_busy, bool wifi_scanning) {
#if ESPNOW_ENABLED
    if (!ctx || !ctx->configured || !ctx->ready || !ctx->peer_added) return;
    if (ota_busy || wifi_scanning) return;
    if (try_send_queued_watlvl(ctx, now_ms)) return;
    if (try_send_queued_pong(ctx, now_ms)) return;
    step_diag_ping(ctx, now_ms);
#else
    (void)ctx; (void)now_ms; (void)ota_busy; (void)wifi_scanning;
#endif
}

bool espnow_tx_send_watlvl(espnow_tx_t *ctx, uint32_t seq, uint32_t epoch_s,
                           uint8_t level, bool mqtt_ok,
                           bool has_wlvl, bool has_ulvl, uint8_t ulvl) {
#if ESPNOW_ENABLED
    if (!ctx || !ctx->configured || !ctx->ready || !ctx->peer_added) return false;
    espnow_pack_watlvl(&ctx->watlvl_pkt, seq, epoch_s, level, mqtt_ok, has_wlvl, has_ulvl, ulvl);
    ctx->watlvl_pending = true;
    return true;
#else
    (void)ctx; (void)seq; (void)epoch_s; (void)level; (void)mqtt_ok;
    (void)has_wlvl; (void)has_ulvl; (void)ulvl;
    return false;
#endif
}
#endif
