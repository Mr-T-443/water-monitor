#include <Arduino.h>
#include "config.h"
#include "espnow_link.h"
#include "leo_uart.h"
#include "mqtt_mgr.h"
#include "ota_mgr.h"
#include "status_led.h"
#include "tds_mgr.h"
#include "wifi_mgr.h"

// Prevent NonOS SDK from erasing/rewriting the RF_CAL flash sector on periodic restarts
RF_MODE(RF_NO_CAL);

static wifi_mgr_t   g_wifi;
static ota_mgr_t    g_ota;
static leo_uart_t   g_uart;
static mqtt_mgr_t   g_mqtt_mgr;
static espnow_tx_t  g_espnow;
static status_led_t g_led;
static tds_mgr_t    g_tds;
static esp_adc_filter_t g_adc;

static uint64_t     g_uptime_ms      = 0ULL;
static uint32_t     g_last_ms        = 0UL;
static uint32_t     g_last_ep_ms     = 0UL;
static uint32_t     g_cached_ep_s    = 0UL;
static bool         g_cached_ep_ok   = false;
static bool         g_ep_poll_primed = false;
static bool         g_boot_wrom_done = false;
static bool         g_self_rbt_req   = false;
static bool         g_self_rbt_tx    = false;
static uint32_t     g_self_rbt_ms    = 0UL;

static void on_leo_rx_frame(char *jsonl, uint16_t len, uint16_t cap, void *arg) {
    (void)arg;
    uint16_t tx_len = len;
    if (jsonl && len > 0U) {
        tds_mgr_process_frame(&g_tds, millis(), jsonl, &tx_len, cap);
    }
    (void)mqtt_mgr_enqueue_leonardo(&g_mqtt_mgr, jsonl, tx_len);

    watlvl_sample_t sample;
    if (!leo_uart_extract_watlvl(&g_uart, jsonl, tx_len, &sample,
                                 g_tds.cfg.wet_on_adc, g_tds.cfg.wet_off_adc,
                                 g_tds.cfg.ulvl_empty_mm, g_tds.cfg.ulvl_full_mm)) {
        return;
    }

    uint32_t ep_val = g_cached_ep_ok ? g_cached_ep_s : 0UL;
    uint32_t seq = mqtt_mgr_enqueue_watlvl(&g_mqtt_mgr, &sample, ep_val);

    // Send on every valid wlvl frame for live link check (el) and seamless MQTT failover
    bool mqtt_online = wifi_mgr_is_connected(&g_wifi) && mqtt_mgr_is_connected(&g_mqtt_mgr);
    if ((sample.has_wlvl || sample.has_ulvl) && seq > 0UL) {
        (void)espnow_tx_send_watlvl(&g_espnow, seq, ep_val,
                                    sample.has_wlvl ? sample.wlvl : 0U, mqtt_online,
                                    sample.has_wlvl, sample.has_ulvl, sample.ulvl);
    }
}

static void apply_cfg_patch(const mqtt_cfg_patch_t *patch) {
    esp_runtime_cfg_t next = g_tds.cfg;
    if (patch->mask & MQTT_CFG_K25)     next.tds_k25         = patch->k25;
    if (patch->mask & MQTT_CFG_ALPHA)   next.tds_alpha_pct10 = patch->alpha_pct10;
    if (patch->mask & MQTT_CFG_R_LEAD)  next.tds_r_lead_ohm  = patch->r_lead_ohm;
    if (patch->mask & MQTT_CFG_WET_ON)  next.wet_on_adc      = patch->wet_on_adc;
    if (patch->mask & MQTT_CFG_WET_OFF) next.wet_off_adc     = patch->wet_off_adc;
    if (patch->mask & MQTT_CFG_U_EMPTY) next.ulvl_empty_mm   = patch->ulvl_empty_mm;
    if (patch->mask & MQTT_CFG_U_FULL)  next.ulvl_full_mm    = patch->ulvl_full_mm;
    (void)tds_mgr_apply_cfg(&g_tds, &next);
}

static void register_pump_peer_mac(const uint8_t mac[6]) {
    (void)espnow_tx_set_peer_mac(&g_espnow, mac);
    (void)tds_mgr_set_pump_mac(&g_tds, mac);
}

static void handle_reboot_commands(uint32_t now_ms) {
    if (mqtt_mgr_consume_reboot_cmd(&g_mqtt_mgr)) {
        leo_uart_request_reboot(&g_uart);
    }
    if (mqtt_mgr_consume_reboot_esp_cmd(&g_mqtt_mgr)) {
        g_self_rbt_req = true;
        g_self_rbt_tx = true;
        g_self_rbt_ms = now_ms;
    }
    if (mqtt_mgr_consume_reboot_all_cmd(&g_mqtt_mgr)) {
        leo_uart_request_reboot(&g_uart);
        g_self_rbt_req = true;
        g_self_rbt_tx = true;
        g_self_rbt_ms = now_ms;
    }
}

static void handle_mqtt_commands(uint32_t now_ms) {
    handle_reboot_commands(now_ms);

    uint16_t tds_ppm = 0U;
    bool tds_has_t = false;
    int16_t tds_t_c100 = 0;
    if (mqtt_mgr_consume_tds_cal_cmd(&g_mqtt_mgr, &tds_ppm, &tds_has_t, &tds_t_c100)) {
        (void)tds_mgr_calibrate(&g_tds, tds_ppm, tds_has_t, tds_t_c100);
    }
    if (mqtt_mgr_consume_tds_reset_cmd(&g_mqtt_mgr)) {
        bool had_custom_wrom = g_tds.cfg.has_custom_wrom;
        tds_mgr_reset_defaults(&g_tds);
        if (had_custom_wrom) {
            leo_uart_request_wrom(&g_uart, true, nullptr);
        }
        g_boot_wrom_done = true;
    }
    mqtt_cfg_patch_t patch{};
    if (mqtt_mgr_consume_cfg_cmd(&g_mqtt_mgr, &patch)) {
        apply_cfg_patch(&patch);
    }
    bool wrom_def = false;
    uint8_t wrom[8] = {0};
    if (mqtt_mgr_consume_wrom_cmd(&g_mqtt_mgr, &wrom_def, wrom)) {
        (void)tds_mgr_set_water_rom(&g_tds, wrom_def, wrom);
        leo_uart_request_wrom(&g_uart, wrom_def, wrom);
        g_boot_wrom_done = true;
    }
    uint8_t peer_mac[6] = {0};
    if (mqtt_mgr_consume_peer_mac(&g_mqtt_mgr, peer_mac)) {
        register_pump_peer_mac(peer_mac);
    }
    if (espnow_tx_consume_hello(&g_espnow, peer_mac)) {
        if (!g_tds.cfg.has_pump_mac) {
            register_pump_peer_mac(peer_mac);
        } else {
            (void)espnow_tx_set_peer_mac(&g_espnow, g_tds.cfg.pump_mac);
        }
    }
}

static void prime_esp_adc(uint32_t now_ms) {
    esp_adc_filter_init(&g_adc, now_ms);
    for (uint8_t i = 0U; i < 5U; i++) {
        (void)esp_adc_filter_push(&g_adc, static_cast<uint16_t>(analogRead(A0)));
        if (i < 4U) delay(2U);
    }
}

static void poll_esp_adc(uint32_t now_ms, bool ota_busy, bool wifi_scan) {
    if (ota_busy || wifi_scan || elapsed_ms_safe(now_ms, g_adc.last_sample_ms) < ESP_ADC_SAMPLE_MS) return;
    g_adc.last_sample_ms = now_ms;
    (void)esp_adc_filter_push(&g_adc, static_cast<uint16_t>(analogRead(A0)));
}

static bool should_self_reboot(uint32_t now_ms, bool ota_busy, bool uart_tx_busy) {
    if (!g_self_rbt_req || ota_busy) return false;
    if (g_self_rbt_tx) {
        if (uart_tx_busy) return false;
        g_self_rbt_tx = false;
        g_self_rbt_ms = now_ms;
        return false;
    }
    return elapsed_ms_safe(now_ms, g_self_rbt_ms) >= ESP_SELF_REBOOT_DELAY_MS;
}

static bool should_auto_reboot(uint64_t uptime_ms, bool ota_busy, bool uart_tx_busy) {
    if (ota_busy || uart_tx_busy) return false;
    return (uptime_ms / 1000ULL) >= (uint64_t)ESP_REBOOT_UPTIME_S;
}

static void on_ota_start_quiesce(void *arg) {
    (void)arg;
    ESP.wdtFeed();
    mqtt_mgr_shutdown(&g_mqtt_mgr);
    Serial.flush();
}

static void perform_safe_restart(void) {
    ESP.wdtFeed();
    mqtt_mgr_shutdown(&g_mqtt_mgr);
    Serial.flush();
    ESP.restart();
}

void setup(void) {
    // Disable all SDK/lwIP debug output on UART0 (connected directly to Leonardo)
    Serial.setDebugOutput(false);

    uint32_t now_ms = millis();
    g_last_ms = now_ms;
    g_uptime_ms = 0ULL;

    status_led_init(&g_led);
    tds_mgr_init(&g_tds, now_ms);
    leo_uart_hw_init(&g_uart);
    prime_esp_adc(now_ms); // Median-seed A0 before Wi-Fi RF starts
    // Initialize Wi-Fi STA before esp_now_init() so WiFi.mode() never resets ESP-NOW
    wifi_mgr_init(&g_wifi, now_ms);
    espnow_tx_init(&g_espnow,
                   g_tds.cfg.has_pump_mac ? g_tds.cfg.pump_mac : nullptr);
    ota_mgr_init(&g_ota);
    ota_mgr_set_hooks(&g_ota, on_ota_start_quiesce, nullptr);
    mqtt_mgr_init(&g_mqtt_mgr);

    ESP.wdtEnable(ESP_WDT_TIMEOUT_MS);
}

void loop(void) {
    ESP.wdtFeed();

    uint32_t now_ms = millis();
    g_uptime_ms += (uint32_t)(now_ms - g_last_ms);
    g_last_ms = now_ms;

    wifi_mgr_poll(&g_wifi, now_ms, ota_mgr_is_busy(&g_ota));
    bool wifi_ok = wifi_mgr_is_connected(&g_wifi);
    bool wifi_scan = wifi_mgr_is_connecting(&g_wifi);
    espnow_tx_sync_channel(&g_espnow, wifi_ok, wifi_scan);

    ota_mgr_poll(&g_ota, wifi_ok);
    bool ota_busy = ota_mgr_is_busy(&g_ota);
    poll_esp_adc(now_ms, ota_busy, wifi_scan);

    if (!g_ep_poll_primed || elapsed_ms_safe(now_ms, g_last_ep_ms) >= 500UL) {
        g_ep_poll_primed = true;
        g_last_ep_ms = now_ms;
        g_cached_ep_ok = wifi_mgr_get_epoch(&g_cached_ep_s);
    }
    if (!g_boot_wrom_done && g_uart.leo_live_seen) {
        g_boot_wrom_done = true;
        if (g_tds.cfg.has_custom_wrom) {
            leo_uart_request_wrom(&g_uart, false, g_tds.cfg.water_rom);
        }
    }
    leo_uart_poll(&g_uart, now_ms, g_cached_ep_ok, g_cached_ep_s, ota_busy,
                  on_leo_rx_frame, nullptr);
    espnow_tx_poll(&g_espnow, millis(), ota_busy, wifi_scan);

    mqtt_mgr_poll(&g_mqtt_mgr, now_ms, g_uptime_ms, wifi_ok, ota_busy,
                  &g_wifi, &g_espnow, g_adc.filtered, &g_uart);
    handle_mqtt_commands(now_ms);

    bool rx_pulse = leo_uart_consume_rx_pulse(&g_uart);
    status_led_poll(&g_led, now_ms, wifi_ok, ota_busy, rx_pulse);

    bool uart_tx_busy = leo_uart_has_pending_tx(&g_uart);
    if (should_self_reboot(now_ms, ota_busy, uart_tx_busy) ||
        should_auto_reboot(g_uptime_ms, ota_busy, uart_tx_busy)) {
        perform_safe_restart();
    }
}
