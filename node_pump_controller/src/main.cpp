#include <Arduino.h>
extern "C" {
#include <user_interface.h>
}
#include "buzzer.h"
#include "config.h"
#include "espnow_rx.h"
#include "ina3221_mgr.h"
#include "input_mgr.h"
#include "led_strip.h"
#include "mqtt_mgr.h"
#include "nv_store.h"
#include "ota_mgr.h"
#include "pump_ctrl.h"
#include "status_led.h"
#include "wifi_mgr.h"

// Prevent NonOS SDK from erasing/rewriting the RF_CAL flash sector on periodic restarts
RF_MODE(RF_NO_CAL);

static nv_store_t    g_nv;
static input_mgr_t   g_input;
static ina3221_mgr_t g_ina;
static buzzer_t      g_buzzer;
static led_strip_t   g_strip;
static status_led_t  g_led;
static wifi_mgr_t    g_wifi;
static ota_mgr_t     g_ota;
static espnow_rx_t   g_espnow;
static pump_ctrl_t   g_pump;
static mqtt_mgr_t    g_mqtt_mgr;

static uint64_t g_uptime_ms      = 0ULL;
static uint32_t g_last_ms        = 0UL;
static uint32_t g_last_ep_ms     = 0UL;
static uint32_t g_cached_ep_s    = 0UL;
static bool     g_cached_ep_ok   = false;
static bool     g_ep_poll_primed = false;
static bool     g_reboot_pending = false;

static bool should_auto_reboot(uint64_t uptime_ms, bool ota_busy, bool relays_active) {
    if (ota_busy || relays_active) return false;
    if (input_mgr_hold_kind(&g_input) != HOLD_NONE) return false;
    if (g_mqtt_mgr.evt_outbox.count > 0U || g_mqtt_mgr.fill_hist_pub_pending) return false;
    return (uptime_ms / 1000ULL) >= static_cast<uint64_t>(ESP_REBOOT_UPTIME_S);
}

static void perform_safe_restart(void) {
    ESP.wdtFeed();
    pump_hw_force_off();
    (void)nv_store_commit(&g_nv);
    mqtt_mgr_shutdown(&g_mqtt_mgr);
    ESP.restart();
}

static void on_ota_safety_stop(void *arg) {
    (void)arg;
    pump_hw_force_off();
    uint32_t now_ms = millis();
    uint32_t ep = g_cached_ep_ok ? g_cached_ep_s : 0UL;
    pump_ctrl_force_off(&g_pump, &g_nv, now_ms, ep);
    pump_hw_force_off();
    (void)nv_store_commit(&g_nv);
    mqtt_mgr_shutdown(&g_mqtt_mgr);
    buzzer_init(&g_buzzer, now_ms);
    buzzer_poll(&g_buzzer, now_ms, false);
}

static void on_ota_progress_ui(void *arg) {
    (void)arg;
    uint32_t now_ms = millis();
    led_view_t view{};
    view.ota_busy = true;
    led_strip_poll(&g_strip, &view, now_ms);
    status_led_poll(&g_led, now_ms, true, true, false);
}

static void feedback_action(bool ok, led_rgb_t ok_color, uint32_t now_ms) {
    if (ok) {
        buzzer_play(&g_buzzer, BUZ_PAT_ACTION_OK, now_ms);
        led_strip_flash(&g_strip, ok_color, 350UL, now_ms);
    } else {
        buzzer_play(&g_buzzer, BUZ_PAT_REJECT, now_ms);
        led_strip_flash(&g_strip, { 255U, 0U, 0U }, 350UL, now_ms);
    }
}

static void handle_local_inputs(uint32_t now_ms) {
    uint32_t ep = g_cached_ep_ok ? g_cached_ep_s : 0UL;
    if (input_mgr_consume_hold_tick(&g_input)) {
        buzzer_play(&g_buzzer, BUZ_PAT_HOLD_TICK, now_ms);
    }
    if (input_mgr_consume_mode_changed(&g_input)) {
        pump_ctrl_set_op_mode(&g_pump, &g_nv, g_input.mode, now_ms, ep);
        buzzer_play(&g_buzzer, BUZ_PAT_MODE_CHANGE, now_ms);
        led_rgb_t c = (g_input.mode == OP_MODE_MANUAL)
            ? led_rgb_t{ 255U, 150U, 0U } : led_rgb_t{ 0U, 180U, 255U };
        led_strip_flash(&g_strip, c, 350UL, now_ms);
    }

    input_btn_evt_t evt = input_mgr_consume_evt(&g_input);
    if (evt == INPUT_EVT_START && !g_reboot_pending) {
        bool ok = pump_ctrl_request_start(&g_pump, &g_nv, false, now_ms, ep);
        feedback_action(ok, { 0U, 255U, 60U }, now_ms);
    } else if (evt == INPUT_EVT_STOP) {
        bool ok = pump_ctrl_request_stop(&g_pump, &g_nv, now_ms, ep);
        feedback_action(ok, { 255U, 160U, 0U }, now_ms);
    } else if (evt == INPUT_EVT_FAULT_ACK) {
        bool ok = pump_ctrl_ack_fault(&g_pump, &g_nv, now_ms);
        feedback_action(ok, { 0U, 220U, 255U }, now_ms);
    }
}

static void handle_remote_cmd(pump_cmd_t cmd, uint32_t now_ms) {
    uint32_t ep = g_cached_ep_ok ? g_cached_ep_s : 0UL;
    if (cmd == PUMP_CMD_REBOOT) {
        // Non-blocking: cuts SSR immediately and waits for 3 s mech-relay cooldown before restart
        (void)pump_ctrl_request_stop(&g_pump, &g_nv, now_ms, ep);
        g_reboot_pending = true;
        return;
    }
    if (cmd == PUMP_CMD_FILL_HISTORY) {
        mqtt_mgr_request_fill_history(&g_mqtt_mgr);
        return;
    }
    if (cmd == PUMP_CMD_START && !g_reboot_pending) {
        bool ok = pump_ctrl_request_start(&g_pump, &g_nv, true, now_ms, ep);
        feedback_action(ok, { 0U, 255U, 60U }, now_ms);
    } else if (cmd == PUMP_CMD_STOP) {
        bool ok = pump_ctrl_request_stop(&g_pump, &g_nv, now_ms, ep);
        feedback_action(ok, { 255U, 160U, 0U }, now_ms);
    }
}

static void drain_pump_events(uint32_t now_ms) {
    uint32_t ep = g_cached_ep_ok ? g_cached_ep_s : 0UL;
    pump_event_t evt = pump_ctrl_pop_event(&g_pump);
    while (evt != PUMP_EVT_NONE) {
        if (evt == PUMP_EVT_FAULT_30M || evt == PUMP_EVT_FAULT_5M) {
            buzzer_play(&g_buzzer, BUZ_PAT_FAULT_ALARM, now_ms);
        }
        (void)mqtt_mgr_enqueue_event(&g_mqtt_mgr, &g_pump, evt, ep, now_ms);
        evt = pump_ctrl_pop_event(&g_pump);
    }
}

void setup(void) {
    // Standalone operation: zero Serial/USB dependency; force SSR & buzzer OFF first
    system_set_os_print(0);
    pump_ssr_hw_init();

    uint32_t now_ms = millis();
    g_last_ms = now_ms;
    g_uptime_ms = 0ULL;

    buzzer_hw_init(&g_buzzer, now_ms);
    nv_store_init(&g_nv);
    input_mgr_hw_init(&g_input, now_ms); // Median-seeded ADC mode before Wi-Fi RF starts
    pump_ctrl_init(&g_pump, &g_nv, g_input.mode, now_ms);

    led_strip_hw_init(&g_strip, now_ms);
    ina3221_hw_init(&g_ina, now_ms);
    status_led_init(&g_led);

    // Initialize Wi-Fi STA before esp_now_init() so WiFi.mode() never resets ESP-NOW
    wifi_mgr_init(&g_wifi, now_ms);
    espnow_rx_init(&g_espnow, now_ms,
                   g_nv.live.has_peer_mac ? g_nv.live.monitor_mac : nullptr);
    ota_mgr_init(&g_ota);
    ota_mgr_set_hooks(&g_ota, on_ota_safety_stop, on_ota_progress_ui, nullptr);
    mqtt_mgr_init(&g_mqtt_mgr);

    ESP.wdtEnable(ESP_WDT_TIMEOUT_MS);
}

static void poll_feedback_and_reboot(uint32_t now_ms, bool wifi_ok, bool ota_busy) {
    bool fault_active = (g_pump.fault != PUMP_FAULT_NONE);
    buzzer_poll(&g_buzzer, now_ms, fault_active);

    led_view_t view{};
    view.lvl_valid    = g_pump.lvl_valid;
    view.level        = g_pump.level;
    view.pump_on      = g_pump.pump_on || g_pump.ssr_on;
    view.fault_active = fault_active;
    view.ota_busy     = ota_busy;
    view.op_mode      = g_pump.op_mode;
    view.hold_kind    = input_mgr_hold_kind(&g_input);
    view.hold_pct     = g_input.hold_pct;
    led_strip_poll(&g_strip, &view, now_ms);

    bool rx_pulse = pump_ctrl_consume_rx_pulse(&g_pump);
    status_led_poll(&g_led, now_ms, wifi_ok, ota_busy, rx_pulse);

    bool relays_active = pump_ctrl_relays_active(&g_pump);
    if ((g_reboot_pending && !ota_busy && !relays_active) ||
        should_auto_reboot(g_uptime_ms, ota_busy, relays_active)) {
        perform_safe_restart();
    }
}

void loop(void) {
    ESP.wdtFeed();

    uint32_t now_ms = millis();
    g_uptime_ms += static_cast<uint32_t>(now_ms - g_last_ms);
    g_last_ms = now_ms;

    // 1. Local hardware inputs & independent INA3221 power monitor
    input_mgr_poll(&g_input, now_ms);
    handle_local_inputs(now_ms);
    ina3221_mgr_poll(&g_ina, now_ms);
    now_ms = millis();

    // 2. Connectivity layers (independent: failure never stalls local control)
    wifi_mgr_poll(&g_wifi, now_ms, ota_mgr_is_busy(&g_ota));
    bool wifi_ok = wifi_mgr_is_connected(&g_wifi);
    ota_mgr_poll(&g_ota, wifi_ok);
    bool ota_busy = ota_mgr_is_busy(&g_ota);
    espnow_rx_poll(&g_espnow, now_ms, wifi_ok, wifi_mgr_is_connecting(&g_wifi), ota_busy);

    if (!g_ep_poll_primed || elapsed_ms_safe(now_ms, g_last_ep_ms) >= 500UL) {
        g_ep_poll_primed = true;
        g_last_ep_ms = now_ms;
        g_cached_ep_ok = wifi_mgr_get_epoch(&g_cached_ep_s);
    }

    watlvl_espnow_pkt_t en_pkt;
    if (espnow_rx_consume(&g_espnow, &en_pkt)) {
        (void)pump_ctrl_on_espnow(&g_pump, millis(),
                                  g_cached_ep_ok ? g_cached_ep_s : 0UL, &en_pkt);
    }

    mqtt_mgr_poll(&g_mqtt_mgr, now_ms, g_uptime_ms, wifi_ok, ota_busy,
                  &g_pump, &g_input, &g_ina, &g_wifi, &g_espnow);
    now_ms = millis();
    uint8_t mon_mac[6] = {0};
    if (mqtt_mgr_consume_monitor_mac(&g_mqtt_mgr, mon_mac)) {
        if (nv_store_set_monitor_mac(&g_nv, mon_mac)) (void)nv_store_commit(&g_nv);
        (void)espnow_rx_set_peer_mac(&g_espnow, mon_mac);
    }
    handle_remote_cmd(mqtt_mgr_consume_cmd(&g_mqtt_mgr), now_ms);

    // 3. Deterministic safety, pump control & non-blocking dual-relay sequencing
    bool mqtt_ok = wifi_ok && mqtt_mgr_is_connected(&g_mqtt_mgr);
    if (g_reboot_pending) {
        pump_ctrl_step_relays(&g_pump, now_ms);
    } else {
        pump_ctrl_poll(&g_pump, &g_nv, now_ms, mqtt_ok, g_cached_ep_ok, g_cached_ep_s);
    }
    pump_hw_write(g_pump.ssr_on, g_pump.mech_relay_on);
    drain_pump_events(now_ms);
    if (pump_ctrl_consume_fill_hist_dirty(&g_pump)) {
        mqtt_mgr_request_fill_history(&g_mqtt_mgr);
    }

    // 4. Audible & visual feedback (isolated from pump control)
    poll_feedback_and_reboot(now_ms, wifi_ok, ota_busy);
}
