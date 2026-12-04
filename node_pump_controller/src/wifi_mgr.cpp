#include "wifi_mgr.h"
#include <string.h>

#ifndef UNIT_TEST_HOST
#include <ESP8266WiFi.h>
#include <ESP8266mDNS.h>
#include <coredecls.h>
#include <lwip/apps/sntp.h>
#include <lwip/def.h>
#include <lwip/icmp.h>
#include <lwip/inet_chksum.h>
#include <lwip/ip_addr.h>
#include <lwip/pbuf.h>
#include <lwip/raw.h>
#include <time.h>
#endif

#define WIFI_MDNS_RETRY_MS 5000UL

uint32_t wifi_next_backoff_ms(uint32_t current_ms) {
    if (current_ms < WIFI_RECONNECT_MIN_MS) return WIFI_RECONNECT_MIN_MS;
    if (current_ms >= (WIFI_RECONNECT_MAX_MS / 2UL)) return WIFI_RECONNECT_MAX_MS;
    return current_ms * 2UL;
}

uint16_t wifi_us_to_0p1ms(uint32_t rtt_us) {
    if (rtt_us >= 6000000U) return 60000U;
    return static_cast<uint16_t>((rtt_us + 50U) / 100U);
}

bool wifi_mgr_gw_rtt_0p1ms(const wifi_mgr_t *ctx, uint16_t *rtt_out) {
    if (!ctx || !ctx->gw_ping_ok) return false;
    if (rtt_out) *rtt_out = ctx->gw_rtt_0p1ms;
    return true;
}

bool wifi_mgr_is_connected(const wifi_mgr_t *ctx) {
    return ctx && (ctx->state == WIFI_ST_CONNECTED);
}

bool wifi_mgr_is_connecting(const wifi_mgr_t *ctx) {
    return ctx && (ctx->state == WIFI_ST_CONNECTING);
}

#ifndef UNIT_TEST_HOST
static wifi_mgr_t     *g_wifi_ctx = nullptr;
static struct raw_pcb *g_ping_pcb = nullptr;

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

static bool is_gateway_ipv4(const ip_addr_t *addr) {
    if (!addr || !IP_IS_V4(addr)) return false;
    uint32_t gw_u32 = static_cast<uint32_t>(WiFi.gatewayIP());
    return (gw_u32 != 0UL) && (ip4_addr_get_u32(ip_2_ip4(addr)) == gw_u32);
}

static bool extract_icmp_echo_reply(struct pbuf *p, const ip_addr_t *addr,
                                    struct icmp_echo_hdr *out) {
    if (!p || p->tot_len < 28U || !is_gateway_ipv4(addr)) return false;

    uint8_t ver_ihl = 0U;
    if (pbuf_copy_partial(p, &ver_ihl, 1U, 0U) != 1U || (ver_ihl >> 4) != 4U) return false;
    uint16_t ihl = static_cast<uint16_t>((ver_ihl & 0x0FU) * 4U);
    if (ihl < 20U || p->tot_len < static_cast<uint16_t>(ihl + sizeof(*out))) return false;
    return pbuf_copy_partial(p, out, sizeof(*out), ihl) == sizeof(*out);
}

static u8_t on_icmp_recv(void *arg, struct raw_pcb *pcb, struct pbuf *p, const ip_addr_t *addr) {
    (void)pcb;
    wifi_mgr_t *ctx = static_cast<wifi_mgr_t *>(arg);
    if (!ctx || !ctx->ping_inflight) return 0U;

    struct icmp_echo_hdr iecho;
    if (!extract_icmp_echo_reply(p, addr, &iecho)) return 0U;
    if (iecho.type != ICMP_ER || iecho.id != lwip_htons(WIFI_PING_ICMP_ID) ||
        iecho.seqno != lwip_htons(ctx->ping_seq)) {
        return 0U;
    }

    ctx->gw_rtt_0p1ms = wifi_us_to_0p1ms(static_cast<uint32_t>(micros() - ctx->ping_tx_us));
    ctx->gw_ping_ok = true;
    ctx->ping_inflight = false;
    ctx->ping_miss_streak = 0U;
    ctx->gw_ping_rx++;
    pbuf_free(p);
    return 1U;
}

static void ping_close_pcb(wifi_mgr_t *ctx) {
    if (g_ping_pcb) {
        raw_remove(g_ping_pcb);
        g_ping_pcb = nullptr;
    }
    ctx->ping_inflight = false;
    ctx->gw_ping_ok = false;
    ctx->ping_miss_streak = 0U;
}

static bool ping_ensure_pcb(wifi_mgr_t *ctx) {
    if (g_ping_pcb) return true;
    g_ping_pcb = raw_new(IP_PROTO_ICMP);
    if (!g_ping_pcb) return false;
    raw_recv(g_ping_pcb, on_icmp_recv, ctx);
    raw_bind(g_ping_pcb, IP_ADDR_ANY);
    return true;
}

typedef struct {
    struct icmp_echo_hdr hdr;
    uint8_t              pad[4];
} icmp_echo_pkt_t;

static_assert(sizeof(icmp_echo_pkt_t) == sizeof(struct icmp_echo_hdr) + 4U,
              "ICMP ping packet must match header + 4-byte payload");

static void ping_send_gateway(wifi_mgr_t *ctx, uint32_t now_ms) {
    ctx->last_ping_ms = now_ms;
    uint32_t gw_u32 = static_cast<uint32_t>(WiFi.gatewayIP());
    if (gw_u32 == 0UL || !ping_ensure_pcb(ctx)) return;

    struct pbuf *p = pbuf_alloc(PBUF_IP, static_cast<uint16_t>(sizeof(icmp_echo_pkt_t)), PBUF_RAM);
    if (!p) return;

    icmp_echo_pkt_t pkt{};
    ICMPH_TYPE_SET(&pkt.hdr, ICMP_ECHO);
    ICMPH_CODE_SET(&pkt.hdr, 0U);
    pkt.hdr.id = lwip_htons(WIFI_PING_ICMP_ID);
    ctx->ping_seq++;
    if (ctx->ping_seq == 0U) ctx->ping_seq = 1U;
    pkt.hdr.seqno = lwip_htons(ctx->ping_seq);
    pkt.hdr.chksum = inet_chksum(&pkt, static_cast<uint16_t>(sizeof(pkt)));
    (void)pbuf_take(p, &pkt, static_cast<uint16_t>(sizeof(pkt)));

    ip_addr_t dst;
    ip_addr_set_zero(&dst);
    ip4_addr_set_u32(ip_2_ip4(&dst), gw_u32);

    ctx->ping_tx_ms = now_ms;
    ctx->ping_tx_us = micros();
    __asm__ __volatile__("" ::: "memory");
    ctx->ping_inflight = true;
    ctx->gw_ping_tx++;
    if (raw_sendto(g_ping_pcb, p, &dst) != ERR_OK) {
        ctx->ping_inflight = false;
        if (ctx->ping_miss_streak < 255U) ctx->ping_miss_streak++;
        if (ctx->ping_miss_streak >= 3U) ctx->gw_ping_ok = false;
    }
    pbuf_free(p);
}

static bool wifi_poll_ping(wifi_mgr_t *ctx, uint32_t now_ms, bool ota_busy) {
    if (ctx->ping_inflight) {
        if (elapsed_ms_safe(now_ms, ctx->ping_tx_ms) >= WIFI_PING_TIMEOUT_MS) {
            ctx->ping_inflight = false;
            if (ctx->ping_miss_streak < 255U) ctx->ping_miss_streak++;
            if (ctx->ping_miss_streak >= 3U) ctx->gw_ping_ok = false;
        }
    } else if (!ota_busy && elapsed_ms_safe(now_ms, ctx->last_ping_ms) >= WIFI_PING_INTERVAL_MS) {
        ping_send_gateway(ctx, now_ms);
    }
    return !ota_busy && ctx->gw_ping_rx > 0UL &&
           ctx->ping_miss_streak >= WIFI_PING_ZOMBIE_MISSES;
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
    ctx->last_ping_ms = now_ms - WIFI_PING_INTERVAL_MS;
    if (!ctx->mdns_active) {
        wifi_try_start_mdns(ctx, now_ms);
    }
    ntp_trigger_resync(ctx, now_ms);
}

static void wifi_on_disconnected(wifi_mgr_t *ctx, uint32_t now_ms, bool advance_backoff) {
    WiFi.persistent(false);
    WiFi.disconnect(false, false);
    sntp_stop();
    ping_close_pcb(ctx);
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
    WiFi.setOutputPower(20.5f);
    WiFi.hostname(DEVICE_HOSTNAME);

    settimeofday_cb(on_sntp_time_synced);
    ntp_configure_servers();
    wifi_begin_attempt(ctx, now_ms);
}

static void wifi_poll_ntp(wifi_mgr_t *ctx, uint32_t now_ms) {
    if (!ctx->ntp_synced &&
        elapsed_ms_safe(now_ms, ctx->last_ntp_try_ms) >= NTP_RETRY_UNSYNCED_MS) {
        ntp_trigger_resync(ctx, now_ms);
    }
}

static void wifi_poll_connected(wifi_mgr_t *ctx, uint32_t now_ms, bool ota_busy) {
    if (ctx->state != WIFI_ST_CONNECTED) {
        wifi_on_connected(ctx, now_ms);
        return;
    }
    if (ctx->mdns_active) {
        MDNS.update();
    } else if (elapsed_ms_safe(now_ms, ctx->last_mdns_try_ms) >= WIFI_MDNS_RETRY_MS) {
        wifi_try_start_mdns(ctx, now_ms);
    }
    wifi_poll_ntp(ctx, now_ms);
    if (wifi_poll_ping(ctx, now_ms, ota_busy)) {
        wifi_on_disconnected(ctx, now_ms, true);
    }
}

void wifi_mgr_poll(wifi_mgr_t *ctx, uint32_t now_ms, bool ota_busy) {
    wl_status_t st = WiFi.status();
    if (st == WL_CONNECTED) {
        wifi_poll_connected(ctx, now_ms, ota_busy);
        return;
    }

    if (ctx->state == WIFI_ST_CONNECTED) {
        wifi_on_disconnected(ctx, now_ms, false);
        return;
    }

    if (ctx->state == WIFI_ST_CONNECTING) {
        bool fast_fail = (st == WL_CONNECT_FAILED || st == WL_NO_SSID_AVAIL ||
                          st == WL_WRONG_PASSWORD);
        if (fast_fail || elapsed_ms_safe(now_ms, ctx->state_since_ms) >= WIFI_CONNECT_TIMEOUT_MS) {
            wifi_on_disconnected(ctx, now_ms, true);
        }
        return;
    }

    if (elapsed_ms_safe(now_ms, ctx->state_since_ms) >= ctx->backoff_ms) {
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
