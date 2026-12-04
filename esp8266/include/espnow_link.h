#ifndef ESPNOW_LINK_H
#define ESPNOW_LINK_H

#include "config.h"

#define ESPNOW_PKT_MAGIC     0x574C5631UL    // "WLV1" water-level telemetry packet
#define ESPNOW_HELLO_MAGIC   0x574C5648UL    // "WLVH" peer MAC registration beacon
#define ESPNOW_DIAG_MAGIC    0x574C5644UL    // "WLVD" diagnostic ping/pong packet
#define ESPNOW_DIAG_PING     1U
#define ESPNOW_DIAG_PONG     2U
#define ESPNOW_RTT_INVALID   0xFFFFU
#define ESPNOW_FLAG_MQTT_OK  0x01U
#define ESPNOW_FLAG_ULVL_OK  0x02U   // Bit 1: ultrasonic level valid in bits[5:3]
#define ESPNOW_FLAG_WLVL_NULL 0x04U  // Bit 2: probe level invalid/null (0 = level field valid)
#define ESPNOW_ULVL_SHIFT    3U
#define ESPNOW_ULVL_MASK     0x38U   // Bits[5:3]: ultrasonic level 0..5
#define ESPNOW_ROLE_PUMP_ID  1U
#define ESPNOW_ROLE_MON_ID   2U

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t seq;
    uint32_t epoch_s;
    uint8_t  level;
    uint8_t  flags;
    uint16_t crc16;
} watlvl_espnow_pkt_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint8_t  node_role;
    uint8_t  channel;
    uint8_t  mac[6];
    uint16_t reserved;
    uint16_t crc16;
} espnow_hello_pkt_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t token;
    uint8_t  kind;
    uint8_t  node_role;
    uint16_t peer_rtt_0p1ms;
    uint16_t reserved;
    uint16_t crc16;
} espnow_diag_pkt_t;

static_assert(sizeof(watlvl_espnow_pkt_t) == 16U, "watlvl_espnow_pkt_t must be 16 bytes");
static_assert(sizeof(espnow_hello_pkt_t) == 16U, "espnow_hello_pkt_t must be 16 bytes");
static_assert(sizeof(espnow_diag_pkt_t) == 16U, "espnow_diag_pkt_t must be 16 bytes");

typedef struct {
    uint8_t           self_mac[6];
    uint8_t           peer_mac[6];
    uint8_t           active_channel;
    bool              configured;
    bool              ready;
    bool              peer_added;
    volatile bool     link_alive;
    volatile uint32_t last_ack_ms;
    volatile uint32_t tx_ok;
    volatile uint32_t tx_fail;
    volatile uint8_t  tx_fail_streak;
    uint32_t          last_tx_ms;
    bool              watlvl_pending;
    watlvl_espnow_pkt_t watlvl_pkt;
    volatile bool     hello_pending;
    volatile uint8_t  hello_mac[6];
    volatile uint32_t hello_rx_ok;

    // Async ESP-NOW RTT diagnostics (0.1 ms units)
    uint32_t          last_ping_ms;
    uint32_t          ping_tx_ms;
    uint32_t          ping_tx_us;
    uint32_t          ping_seq;
    volatile uint8_t  ping_miss_streak;
    volatile bool     ping_inflight;
    volatile bool     rtt_valid;
    volatile uint16_t rtt_0p1ms;
    volatile bool     pong_pending;
    volatile uint32_t pong_token;
    volatile uint32_t ping_rx_ok;
} espnow_tx_t;

bool     espnow_mac_is_configured(const uint8_t mac[6]);
bool     espnow_mac_is_valid_unicast(const uint8_t mac[6]);
bool     espnow_parse_mac_str(const char *s, uint8_t mac_out[6]);
uint16_t espnow_crc16(const uint8_t *data, size_t len);
uint16_t espnow_us_to_0p1ms(uint32_t rtt_us);

void     espnow_pack_watlvl(watlvl_espnow_pkt_t *pkt, uint32_t seq,
                            uint32_t epoch_s, uint8_t level, bool mqtt_ok,
                            bool has_wlvl = true, bool has_ulvl = false, uint8_t ulvl = 0U);
bool     espnow_unpack_watlvl(const uint8_t *buf, size_t len,
                              watlvl_espnow_pkt_t *out);

void     espnow_pack_hello(espnow_hello_pkt_t *pkt, uint8_t node_role,
                           uint8_t channel, const uint8_t mac[6]);
bool     espnow_unpack_hello(const uint8_t *buf, size_t len,
                             espnow_hello_pkt_t *out);

void     espnow_pack_diag(espnow_diag_pkt_t *pkt, uint8_t kind, uint8_t node_role,
                          uint32_t token, uint16_t peer_rtt_0p1ms);
bool     espnow_unpack_diag(const uint8_t *buf, size_t len, espnow_diag_pkt_t *out);

bool     espnow_tx_link_up(const espnow_tx_t *ctx, uint32_t now_ms);
bool     espnow_tx_rtt_0p1ms(const espnow_tx_t *ctx, uint16_t *rtt_out);
void     espnow_tx_record_ping_miss(espnow_tx_t *ctx);
bool     espnow_tx_consume_hello(espnow_tx_t *ctx, uint8_t mac_out[6]);

#ifndef UNIT_TEST_HOST
void espnow_tx_init(espnow_tx_t *ctx, const uint8_t *persisted_mac);
bool espnow_tx_set_peer_mac(espnow_tx_t *ctx, const uint8_t mac[6]);
void espnow_tx_sync_channel(espnow_tx_t *ctx, bool wifi_connected, bool wifi_scanning);
void espnow_tx_poll(espnow_tx_t *ctx, uint32_t now_ms, bool ota_busy, bool wifi_scanning);
bool espnow_tx_send_watlvl(espnow_tx_t *ctx, uint32_t seq, uint32_t epoch_s,
                           uint8_t level, bool mqtt_ok,
                           bool has_wlvl = true, bool has_ulvl = false, uint8_t ulvl = 0U);
#endif

#endif /* ESPNOW_LINK_H */
