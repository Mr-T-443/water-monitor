#ifndef ESPNOW_RX_H
#define ESPNOW_RX_H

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
    uint8_t             peer_mac[6];
    uint8_t             active_channel;
    bool                configured;
    bool                ready;
    bool                peer_added;
    volatile bool       rx_pending;
    watlvl_espnow_pkt_t rx_mailbox;
    uint32_t            rx_bad;
} espnow_rx_t;

bool        espnow_mac_is_configured(const uint8_t mac[6]);
uint16_t    espnow_crc16(const uint8_t *data, size_t len);
void        espnow_pack_watlvl(watlvl_espnow_pkt_t *pkt, uint32_t seq,
                               uint32_t epoch_s, uint8_t level, bool mqtt_ok);
bool        espnow_unpack_watlvl(const uint8_t *buf, size_t len,
                                 watlvl_espnow_pkt_t *out);
const char *espnow_rx_state_name(const espnow_rx_t *ctx);
bool        espnow_rx_consume(espnow_rx_t *ctx, watlvl_espnow_pkt_t *out);

#ifndef UNIT_TEST_HOST
void espnow_rx_init(espnow_rx_t *ctx);
void espnow_rx_sync_channel(espnow_rx_t *ctx, bool wifi_connected);
#endif

#endif /* ESPNOW_RX_H */
