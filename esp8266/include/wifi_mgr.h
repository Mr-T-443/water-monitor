#ifndef WIFI_MGR_H
#define WIFI_MGR_H

#include "config.h"

typedef enum : uint8_t {
    WIFI_ST_DISCONNECTED = 0,
    WIFI_ST_CONNECTING   = 1,
    WIFI_ST_CONNECTED    = 2
} wifi_state_t;

typedef struct {
    wifi_state_t      state;
    uint32_t          state_since_ms;
    uint32_t          backoff_ms;
    volatile uint32_t last_ntp_sync_ms;
    uint32_t          last_ntp_try_ms;
    uint32_t          last_mdns_try_ms;
    volatile bool     ntp_synced;
    bool              mdns_active;

    // Async non-blocking ICMP gateway ping diagnostics (0.1 ms units)
    uint32_t          last_ping_ms;
    uint32_t          ping_tx_ms;
    uint32_t          ping_tx_us;
    uint16_t          ping_seq;
    volatile uint8_t  ping_miss_streak;
    volatile bool     ping_inflight;
    volatile bool     gw_ping_ok;
    volatile uint16_t gw_rtt_0p1ms;
    uint32_t          gw_ping_tx;
    volatile uint32_t gw_ping_rx;
} wifi_mgr_t;

uint32_t wifi_next_backoff_ms(uint32_t current_ms);
uint16_t wifi_us_to_0p1ms(uint32_t rtt_us);
bool     wifi_mgr_gw_rtt_0p1ms(const wifi_mgr_t *ctx, uint16_t *rtt_out);

void wifi_mgr_init(wifi_mgr_t *ctx, uint32_t now_ms);
void wifi_mgr_poll(wifi_mgr_t *ctx, uint32_t now_ms, bool ota_busy = false);
bool wifi_mgr_is_connected(const wifi_mgr_t *ctx);
bool wifi_mgr_is_connecting(const wifi_mgr_t *ctx);
bool wifi_mgr_get_epoch(uint32_t *epoch_out);

#endif /* WIFI_MGR_H */
