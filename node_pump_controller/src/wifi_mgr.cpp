#include "wifi_mgr.h"
#include <string.h>

#ifndef UNIT_TEST_HOST
#include <ESP8266WiFi.h>
#include <ESP8266mDNS.h>
#include <coredecls.h>
#include <lwip/apps/sntp.h>
#include <time.h>
#endif

#define WIFI_MDNS_RETRY_MS 5000UL

uint32_t wifi_next_backoff_ms(uint32_t current_ms) {
    if (current_ms < WIFI_RECONNECT_MIN_MS) return WIFI_RECONNECT_MIN_MS;
    if (current_ms >= (WIFI_RECONNECT_MAX_MS / 2UL)) return WIFI_RECONNECT_MAX_MS;
    return current_ms * 2UL;
}

bool wifi_mgr_is_connected(const wifi_mgr_t *ctx) {
    return ctx && (ctx->state == WIFI_ST_CONNECTED);
}

bool wifi_mgr_is_connecting(const wifi_mgr_t *ctx) {
    return ctx && (ctx->state == WIFI_ST_CONNECTING);
}

#ifndef UNIT_TEST_HOST
static wifi_mgr_t *g_wifi_ctx = nullptr;

extern "C" uint32_t sntp_update_delay_MS_rfc_not_less_than_15000(void) {
    return NTP_SYNC_INTERVAL_MS;
}

static void on_sntp_time_synced(bool from_sntp) {
    if (!from_sntp || !g_wifi_ctx) return;
    g_wifi_ctx->ntp_synced = true;
    g_wifi_ctx->last_ntp_sync_ms = millis();
}

static void ntp_configure_servers(void) {
    configTime(0, 0, NTP_SERVER_1, NTP_SERVER_2, NTP_SERVER_3);
    sntp_servermode_dhcp(0);
}

static void ntp_trigger_resync(wifi_mgr_t *ctx, uint32_t now_ms) {
    ctx->last_ntp_try_ms = now_ms;
    sntp_stop();
    sntp_servermode_dhcp(0);
    sntp_init();
}

static void wifi_begin_attempt(wifi_mgr_t *ctx, uint32_t now_ms) {
    WiFi.persistent(false);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    ctx->state = WIFI_ST_CONNECTING;
    ctx->state_since_ms = now_ms;
}

static void wifi_try_start_mdns(wifi_mgr_t *ctx, uint32_t now_ms) {
    ctx->last_mdns_try_ms = now_ms;
    ctx->mdns_active = MDNS.begin(DEVICE_HOSTNAME);
    if (ctx->mdns_active) {
        (void)MDNS.addService("arduino", "tcp", OTA_PORT);
    }
}

static void wifi_on_connected(wifi_mgr_t *ctx, uint32_t now_ms) {
    ctx->state = WIFI_ST_CONNECTED;
    ctx->state_since_ms = now_ms;
    ctx->backoff_ms = WIFI_RECONNECT_MIN_MS;
    if (!ctx->mdns_active) {
        wifi_try_start_mdns(ctx, now_ms);
    }
    ntp_trigger_resync(ctx, now_ms);
}

static void wifi_on_disconnected(wifi_mgr_t *ctx, uint32_t now_ms, bool advance_backoff) {
    WiFi.persistent(false);
    WiFi.disconnect(false);
    if (ctx->mdns_active) {
        MDNS.end();
        ctx->mdns_active = false;
    }
    ctx->state = WIFI_ST_DISCONNECTED;
    ctx->state_since_ms = now_ms;
    if (advance_backoff) {
        ctx->backoff_ms = wifi_next_backoff_ms(ctx->backoff_ms);
    }
}

void wifi_mgr_init(wifi_mgr_t *ctx, uint32_t now_ms) {
    memset(ctx, 0, sizeof(*ctx));
    ctx->backoff_ms = WIFI_RECONNECT_MIN_MS;
    g_wifi_ctx = ctx;

    // Never persist Wi-Fi credentials to flash (protects SDK parameter sector)
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(false);
    WiFi.setSleepMode(WIFI_NONE_SLEEP);
    WiFi.hostname(DEVICE_HOSTNAME);

    settimeofday_cb(on_sntp_time_synced);
    ntp_configure_servers();
    wifi_begin_attempt(ctx, now_ms);
}

static void wifi_poll_ntp(wifi_mgr_t *ctx, uint32_t now_ms) {
    if (!ctx->ntp_synced &&
        (uint32_t)(now_ms - ctx->last_ntp_try_ms) >= NTP_RETRY_UNSYNCED_MS) {
        ntp_trigger_resync(ctx, now_ms);
    }
}

static void wifi_poll_connected(wifi_mgr_t *ctx, uint32_t now_ms) {
    if (ctx->state != WIFI_ST_CONNECTED) {
        wifi_on_connected(ctx, now_ms);
        return;
    }
    if (ctx->mdns_active) {
        MDNS.update();
    } else if ((uint32_t)(now_ms - ctx->last_mdns_try_ms) >= WIFI_MDNS_RETRY_MS) {
        wifi_try_start_mdns(ctx, now_ms);
    }
    wifi_poll_ntp(ctx, now_ms);
}

void wifi_mgr_poll(wifi_mgr_t *ctx, uint32_t now_ms) {
    wl_status_t st = WiFi.status();
    if (st == WL_CONNECTED) {
        wifi_poll_connected(ctx, now_ms);
        return;
    }

    if (ctx->state == WIFI_ST_CONNECTED) {
        wifi_on_disconnected(ctx, now_ms, false);
        return;
    }

    if (ctx->state == WIFI_ST_CONNECTING) {
        bool fast_fail = (st == WL_CONNECT_FAILED || st == WL_NO_SSID_AVAIL);
        if (fast_fail || (uint32_t)(now_ms - ctx->state_since_ms) >= WIFI_CONNECT_TIMEOUT_MS) {
            wifi_on_disconnected(ctx, now_ms, true);
        }
        return;
    }

    if ((uint32_t)(now_ms - ctx->state_since_ms) >= ctx->backoff_ms) {
        wifi_begin_attempt(ctx, now_ms);
    }
}

bool wifi_mgr_get_epoch(uint32_t *epoch_out) {
    time_t now_s = time(nullptr);
    if (now_s < (time_t)MIN_VALID_EPOCH || now_s > (time_t)0xFFFFFFFFUL) {
        return false;
    }
    if (epoch_out) *epoch_out = (uint32_t)now_s;
    return true;
}
#endif
