#ifndef WIFI_MGR_H
#define WIFI_MGR_H

#include "config.h"

typedef enum : uint8_t {
    WIFI_ST_DISCONNECTED = 0,
    WIFI_ST_CONNECTING   = 1,
    WIFI_ST_CONNECTED    = 2
} wifi_state_t;

typedef struct {
    wifi_state_t state;
    uint32_t     state_since_ms;
    uint32_t     backoff_ms;
    uint32_t     last_ntp_sync_ms;
    uint32_t     last_ntp_try_ms;
    uint32_t     last_mdns_try_ms;
    bool         ntp_synced;
    bool         mdns_active;
} wifi_mgr_t;

uint32_t wifi_next_backoff_ms(uint32_t current_ms);

void wifi_mgr_init(wifi_mgr_t *ctx, uint32_t now_ms);
void wifi_mgr_poll(wifi_mgr_t *ctx, uint32_t now_ms);
bool wifi_mgr_is_connected(const wifi_mgr_t *ctx);
bool wifi_mgr_is_connecting(const wifi_mgr_t *ctx);
bool wifi_mgr_get_epoch(uint32_t *epoch_out);

#endif /* WIFI_MGR_H */
