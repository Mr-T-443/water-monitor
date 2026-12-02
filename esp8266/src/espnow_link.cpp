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
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0U; b < 8U; b++) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U)
                                  : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

void espnow_pack_watlvl(watlvl_espnow_pkt_t *pkt, uint32_t seq,
                        uint32_t epoch_s, uint8_t level, bool mqtt_ok) {
    if (!pkt) return;
    pkt->magic   = ESPNOW_PKT_MAGIC;
    pkt->seq     = seq;
    pkt->epoch_s = epoch_s;
    pkt->level   = (level <= 5U) ? level : 5U;
    pkt->flags   = mqtt_ok ? ESPNOW_FLAG_MQTT_OK : 0U;
    pkt->crc16   = espnow_crc16(reinterpret_cast<const uint8_t *>(pkt),
                                sizeof(*pkt) - sizeof(pkt->crc16));
}

bool espnow_unpack_watlvl(const uint8_t *buf, size_t len,
                          watlvl_espnow_pkt_t *out) {
    if (!buf || !out || len != sizeof(watlvl_espnow_pkt_t)) return false;
    watlvl_espnow_pkt_t tmp;
    memcpy(&tmp, buf, sizeof(tmp));
    if (tmp.magic != ESPNOW_PKT_MAGIC || tmp.level > 5U) return false;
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

bool espnow_tx_consume_hello(espnow_tx_t *ctx, uint8_t mac_out[6]) {
    if (!ctx || !mac_out || !ctx->hello_pending) return false;
    copy_mac_from_vol(mac_out, ctx->hello_mac);
    ctx->hello_pending = false;
    return true;
}

#ifndef UNIT_TEST_HOST
static espnow_tx_t *g_espnow_ctx = nullptr;

static void on_espnow_sent(uint8_t *mac, uint8_t status) {
    (void)mac;
    if (!g_espnow_ctx) return;
    if (status == 0U) {
        g_espnow_ctx->tx_ok++;
        g_espnow_ctx->link_alive = true;
        g_espnow_ctx->last_ack_ms = millis();
    } else {
        g_espnow_ctx->tx_fail++;
        g_espnow_ctx->link_alive = false;
    }
}

static void on_espnow_recv(uint8_t *mac, uint8_t *data, uint8_t len) {
    if (!g_espnow_ctx || !mac || !data) return;
    if (!espnow_mac_is_valid_unicast(mac)) return;
    espnow_hello_pkt_t hello;
    if (!espnow_unpack_hello(data, (size_t)len, &hello)) return;
    if (hello.node_role != ESPNOW_ROLE_PUMP_ID || memcmp(mac, hello.mac, 6U) != 0) return;
    g_espnow_ctx->hello_rx_ok++;
    if (!g_espnow_ctx->hello_pending) {
        copy_mac_to_vol(g_espnow_ctx->hello_mac, hello.mac);
        g_espnow_ctx->hello_channel = hello.channel;
        g_espnow_ctx->hello_pending = true;
    }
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
    if (ctx->ready) {
        ctx->peer_added = (esp_now_add_peer(ctx->peer_mac, ESP_NOW_ROLE_COMBO,
                                            ctx->active_channel, nullptr, 0U) == 0);
    }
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
    g_espnow_ctx = ctx;

#if ESPNOW_ENABLED
    (void)wifi_get_macaddr(STATION_IF, ctx->self_mac);
    wifi_set_channel(ESPNOW_WIFI_CHANNEL);
    ctx->active_channel = ESPNOW_WIFI_CHANNEL;
    if (esp_now_init() != 0) return;

    // COMBO role allows TX of WLV1 frames and RX of startup WLVH peer MAC beacons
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
        if (ctx->peer_added) (void)esp_now_set_peer_channel(ctx->peer_mac, target_ch);
    }
#else
    (void)ctx;
    (void)wifi_connected;
    (void)wifi_scanning;
#endif
}

bool espnow_tx_send_watlvl(espnow_tx_t *ctx, uint32_t seq, uint32_t epoch_s,
                           uint8_t level, bool mqtt_ok) {
#if ESPNOW_ENABLED
    if (!ctx || !ctx->configured || !ctx->ready || !ctx->peer_added) return false;
    watlvl_espnow_pkt_t pkt;
    espnow_pack_watlvl(&pkt, seq, epoch_s, level, mqtt_ok);
    return esp_now_send(ctx->peer_mac, reinterpret_cast<uint8_t *>(&pkt),
                        (int)sizeof(pkt)) == 0;
#else
    (void)ctx; (void)seq; (void)epoch_s; (void)level; (void)mqtt_ok;
    return false;
#endif
}
#endif
