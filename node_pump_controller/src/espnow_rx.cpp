#include "espnow_rx.h"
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

const char *espnow_rx_state_name(const espnow_rx_t *ctx) {
    if (!ctx || !ctx->configured) return "unconfigured";
    if (!ctx->ready || !ctx->peer_added) return "err";
    return "ok";
}

bool espnow_rx_consume(espnow_rx_t *ctx, watlvl_espnow_pkt_t *out) {
    if (!ctx || !out || !ctx->rx_pending) return false;
    memcpy(out, &ctx->rx_mailbox, sizeof(*out));
    ctx->rx_pending = false;
    return true;
}

#ifndef UNIT_TEST_HOST
static espnow_rx_t *g_espnow_rx = nullptr;

static void on_espnow_recv(uint8_t *mac, uint8_t *data, uint8_t len) {
    if (!g_espnow_rx || !g_espnow_rx->configured) return;
    if (!mac || memcmp(mac, g_espnow_rx->peer_mac, 6U) != 0) return;

    watlvl_espnow_pkt_t pkt;
    if (!espnow_unpack_watlvl(data, (size_t)len, &pkt)) {
        g_espnow_rx->rx_bad++;
        return;
    }
    if (!g_espnow_rx->rx_pending) {
        memcpy(&g_espnow_rx->rx_mailbox, &pkt, sizeof(pkt));
        g_espnow_rx->rx_pending = true;
    }
}

void espnow_rx_init(espnow_rx_t *ctx) {
    static const uint8_t kDefaultPeer[6] = ESPNOW_PEER_MAC;
    memset(ctx, 0, sizeof(*ctx));
    memcpy(ctx->peer_mac, kDefaultPeer, sizeof(ctx->peer_mac));
    ctx->configured = espnow_mac_is_configured(ctx->peer_mac);
    g_espnow_rx = ctx;

#if ESPNOW_ENABLED
    if (!ctx->configured) return;
    wifi_set_channel(ESPNOW_WIFI_CHANNEL);
    ctx->active_channel = ESPNOW_WIFI_CHANNEL;
    if (esp_now_init() != 0) return;
    esp_now_set_self_role(ESP_NOW_ROLE_SLAVE);
    esp_now_register_recv_cb(on_espnow_recv);
    ctx->ready = true;
    ctx->peer_added = (esp_now_add_peer(ctx->peer_mac, ESP_NOW_ROLE_CONTROLLER,
                                        ctx->active_channel, nullptr, 0U) == 0);
#endif
}

static uint8_t resolve_rx_channel(bool wifi_connected) {
#if ESPNOW_ENABLED
    if (!wifi_connected) return ESPNOW_WIFI_CHANNEL;
    uint8_t ch = (uint8_t)WiFi.channel();
    return (ch >= 1U && ch <= 14U) ? ch : (uint8_t)ESPNOW_WIFI_CHANNEL;
#else
    (void)wifi_connected;
    return ESPNOW_WIFI_CHANNEL;
#endif
}

void espnow_rx_sync_channel(espnow_rx_t *ctx, bool wifi_connected) {
#if ESPNOW_ENABLED
    if (!ctx || !ctx->configured || !ctx->ready) return;
    uint8_t target_ch = resolve_rx_channel(wifi_connected);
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
#endif
}
#endif
