#ifndef ESPNOW_LINK_H
#define ESPNOW_LINK_H

#include "config.h"

#define ESPNOW_PKT_MAGIC    0x574C5631UL    // "WLV1"
#define ESPNOW_FLAG_MQTT_OK 0x01U

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t seq;
    uint32_t epoch_s;
    uint8_t  level;
    uint8_t  flags;
    uint16_t crc16;
} watlvl_espnow_pkt_t;

typedef struct {
    uint8_t  peer_mac[6];
    uint8_t  active_channel;
    bool     configured;
    bool     ready;
    bool     peer_added;
    bool     link_alive;
    uint32_t last_ack_ms;
    uint32_t tx_ok;
    uint32_t tx_fail;
} espnow_tx_t;

bool     espnow_mac_is_configured(const uint8_t mac[6]);
uint16_t espnow_crc16(const uint8_t *data, size_t len);
void     espnow_pack_watlvl(watlvl_espnow_pkt_t *pkt, uint32_t seq,
                            uint32_t epoch_s, uint8_t level, bool mqtt_ok);
bool     espnow_unpack_watlvl(const uint8_t *buf, size_t len,
                              watlvl_espnow_pkt_t *out);
bool     espnow_tx_link_up(const espnow_tx_t *ctx, uint32_t now_ms);

#ifndef UNIT_TEST_HOST
void espnow_tx_init(espnow_tx_t *ctx);
void espnow_tx_sync_channel(espnow_tx_t *ctx, bool wifi_connected);
bool espnow_tx_send_watlvl(espnow_tx_t *ctx, uint32_t seq, uint32_t epoch_s,
                           uint8_t level, bool mqtt_ok);
#endif

#endif /* ESPNOW_LINK_H */
