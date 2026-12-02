#include <Arduino.h>
#include "config.h"
#include "espnow_rx.h"
#include "level_arbiter.h"
#include "mqtt_mgr.h"
#include "ota_mgr.h"
#include "status_led.h"
#include "wifi_mgr.h"

// Prevent NonOS SDK from erasing/rewriting the RF_CAL flash sector on periodic restarts
RF_MODE(RF_NO_CAL);

static wifi_mgr_t      g_wifi;
static ota_mgr_t       g_ota;
static espnow_rx_t     g_espnow;
static level_arbiter_t g_arbiter;
static mqtt_mgr_t      g_mqtt_mgr;
static status_led_t    g_led;

static uint64_t        g_uptime_ms = 0ULL;
static uint32_t        g_last_ms   = 0UL;

static bool should_auto_reboot(uint64_t uptime_ms, bool ota_busy, bool pump_on) {
    if (ota_busy || pump_on) return false;
    return (uptime_ms / 1000ULL) >= (uint64_t)ESP_REBOOT_UPTIME_S;
}

static void perform_safe_restart(void) {
    ESP.wdtFeed();
    pump_relay_hw_write(false);
    mqtt_mgr_shutdown(&g_mqtt_mgr);
    ESP.restart();
}

static void apply_remote_cmd(pump_cmd_t cmd, uint32_t now_ms) {
    switch (cmd) {
        case PUMP_CMD_REBOOT:
            perform_safe_restart();
            break;
        case PUMP_CMD_PUMP_ON:
            level_arbiter_set_mode(&g_arbiter, PUMP_MODE_MANUAL_ON, now_ms);
            break;
        case PUMP_CMD_PUMP_OFF:
            level_arbiter_set_mode(&g_arbiter, PUMP_MODE_MANUAL_OFF, now_ms);
            break;
        case PUMP_CMD_AUTO:
            level_arbiter_set_mode(&g_arbiter, PUMP_MODE_AUTO, now_ms);
            break;
        case PUMP_CMD_NONE:
        default:
            break;
    }
}

void setup(void) {
    // Zero Serial / USB dependencies: disable debug output and never start UART
    Serial.setDebugOutput(false);
    pump_relay_hw_init();

    uint32_t now_ms = millis();
    g_last_ms = now_ms;
    g_uptime_ms = 0ULL;

    status_led_init(&g_led);
    wifi_mgr_init(&g_wifi, now_ms);
    espnow_rx_init(&g_espnow);
    ota_mgr_init(&g_ota);
    level_arbiter_init(&g_arbiter, now_ms);
    mqtt_mgr_init(&g_mqtt_mgr);

    ESP.wdtEnable(ESP_WDT_TIMEOUT_MS);
}

void loop(void) {
    ESP.wdtFeed();

    uint32_t now_ms = millis();
    g_uptime_ms += (uint32_t)(now_ms - g_last_ms);
    g_last_ms = now_ms;

    wifi_mgr_poll(&g_wifi, now_ms);
    bool wifi_ok = wifi_mgr_is_connected(&g_wifi);
    espnow_rx_sync_channel(&g_espnow, wifi_ok);

    ota_mgr_poll(&g_ota, wifi_ok);
    bool ota_busy = ota_mgr_is_busy(&g_ota);

    watlvl_espnow_pkt_t en_pkt;
    if (espnow_rx_consume(&g_espnow, &en_pkt)) {
        uint32_t local_ep = 0UL;
        (void)wifi_mgr_get_epoch(&local_ep);
        (void)level_arbiter_on_espnow(&g_arbiter, now_ms, local_ep, &en_pkt);
    }

    mqtt_mgr_poll(&g_mqtt_mgr, now_ms, wifi_ok, ota_busy, &g_arbiter, &g_espnow);
    apply_remote_cmd(mqtt_mgr_consume_cmd(&g_mqtt_mgr), now_ms);

    bool mqtt_ok = wifi_ok && mqtt_mgr_is_connected(&g_mqtt_mgr);
    level_arbiter_poll(&g_arbiter, now_ms, mqtt_ok);
    pump_relay_hw_write(g_arbiter.pump_on);

    bool rx_pulse = level_arbiter_consume_rx_pulse(&g_arbiter);
    status_led_poll(&g_led, now_ms, wifi_ok, ota_busy, rx_pulse);

    if (should_auto_reboot(g_uptime_ms, ota_busy, g_arbiter.pump_on)) {
        perform_safe_restart();
    }
}
