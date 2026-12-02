#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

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

// Helper: 2026-12-03 00:00:00 IST = 2026-12-02 18:30:00 UTC = 1796236200
static const uint32_t kDayStartUtc = 1796236200UL;

static void step_buttons(input_mgr_t *in, uint32_t *t_ms, bool s, bool p, uint32_t dur_ms) {
    uint32_t steps = dur_ms / INPUT_BTN_PERIOD_MS;
    for (uint32_t i = 0U; i < steps; i++) {
        *t_ms += INPUT_BTN_PERIOD_MS;
        input_mgr_feed_buttons(in, *t_ms, s, p);
    }
}

static void test_nv_store_dirty_and_crc(void) {
    nv_store_test_reset();
    nv_store_t nv;
    nv_store_init(&nv);
    assert(!nv.loaded_from_flash && !nv.dirty);
    assert(nv_store_commit(&nv) && nv_store_test_flash_writes() == 0UL);

    uint32_t day = pump_ctrl_local_day_id(kDayStartUtc + 7UL * 3600UL, nullptr);
    assert(nv_store_mark_sched_start(&nv, day));
    assert(nv_store_commit(&nv) && nv_store_test_flash_writes() == 1UL);
    assert(nv_store_commit(&nv) && nv_store_test_flash_writes() == 1UL); // Zero redundant wear

    const uint8_t mac[6] = { 0x68, 0xC6, 0x3A, 0xF2, 0x88, 0xEA };
    assert(nv_store_set_monitor_mac(&nv, mac));
    assert(nv_store_commit(&nv) && nv_store_test_flash_writes() == 2UL);

    nv_store_t nv2;
    nv_store_init(&nv2);
    assert(nv2.loaded_from_flash && nv2.live.run_in_progress == 1U &&
           nv2.live.run_day_id == day && memcmp(nv2.live.monitor_mac, mac, 6U) == 0);

    nv_store_test_corrupt();
    nv_store_t nv3;
    nv_store_init(&nv3);
    assert(!nv3.loaded_from_flash && nv3.live.run_in_progress == 0U);
}

static void test_input_adc_and_3s_buttons(void) {
    input_mgr_t in;
    uint32_t t = 0xFFFFFF00UL; // Exercise uint32_t rollover during 3 s button hold
    input_mgr_init(&in, t);

    // Boot prime in Automatic mode (LOW ADC), spike rejected by median-5
    input_mgr_feed_adc(&in, 40U);
    assert(in.mode == OP_MODE_AUTO && !input_mgr_consume_mode_changed(&in));
    input_mgr_feed_adc(&in, 1020U); // Single EMI spike
    input_mgr_feed_adc(&in, 45U);
    input_mgr_feed_adc(&in, 35U);
    assert(in.mode == OP_MODE_AUTO);

    // Mid-band deadzone (512) must not flip mode
    for (uint8_t i = 0U; i < 10U; i++) input_mgr_feed_adc(&in, 512U);
    assert(in.mode == OP_MODE_AUTO);

    // Slide to Manual (HIGH ADC >= 720) -> flips after filter + stability ticks
    for (uint8_t i = 0U; i < 12U; i++) input_mgr_feed_adc(&in, 980U);
    assert(in.mode == OP_MODE_MANUAL && input_mgr_consume_mode_changed(&in));

    // Short 1.5 s press must NOT fire START
    step_buttons(&in, &t, true, false, 1500UL);
    assert(input_mgr_hold_kind(&in) == HOLD_START);
    step_buttons(&in, &t, false, false, 100UL);
    assert(input_mgr_consume_evt(&in) == INPUT_EVT_NONE);

    // Full 3.0 s START hold across uint32_t rollover
    step_buttons(&in, &t, true, false, 3100UL);
    assert(input_mgr_consume_evt(&in) == INPUT_EVT_START);
    // Holding longer must not double-fire before release
    step_buttons(&in, &t, true, false, 3500UL);
    assert(input_mgr_consume_evt(&in) == INPUT_EVT_NONE);
    step_buttons(&in, &t, false, false, 100UL);

    // Full 3.0 s STOP hold
    step_buttons(&in, &t, false, true, 3100UL);
    assert(input_mgr_consume_evt(&in) == INPUT_EVT_STOP);
    step_buttons(&in, &t, false, false, 100UL);

    // Dual-button 3.0 s FAULT ACK
    step_buttons(&in, &t, true, true, 3100UL);
    assert(input_mgr_consume_evt(&in) == INPUT_EVT_FAULT_ACK);
}

static void test_ina3221_buzzer_and_led_colors(void) {
    ina3221_mgr_t ina;
    ina3221_mgr_init(&ina, 1000UL);
    ina.online = true;

    // 24.080 V (raw = 3010 << 3), +100.0 mA (+10.00 mV shunt = 250 << 3)
    for (uint8_t i = 0U; i < 6U; i++) {
        assert(ina3221_feed_raw_sample(&ina, 0U, static_cast<uint16_t>(3010U << 3),
                                       static_cast<int16_t>(250 << 3)));
    }
    // Inject one wild outlier spike; 25% IQR trimmed mean discards it
    assert(ina3221_feed_raw_sample(&ina, 0U, static_cast<uint16_t>(4000U << 3),
                                   static_cast<int16_t>(2000 << 3)));
    assert(ina.rail[0].valid && ina.rail[0].bus_mv == 24080U);
    assert(ina.rail[0].shunt_0p01mv == 1000 && ina.rail[0].cur_0p1ma == 1000L);
    assert(ina.rail[0].pwr_mw == 2408L);

    // Negative shunt test: -0.05 mV (-5 -> raw -1 << 3 = -4 -> -0.04 mV, -0.4 mA, -0.001 W)
    assert(ina3221_feed_raw_sample(&ina, 2U, static_cast<uint16_t>(418U << 3),
                                   static_cast<int16_t>(-(1 << 3))));
    assert(ina.rail[2].bus_mv == 3344U && ina.rail[2].shunt_0p01mv == -4);
    assert(ina.rail[2].cur_0p1ma == -4L && ina.rail[2].pwr_mw == -1L);

    // WS2812B color mapping: <=25% Red, 50% Yellow, 100% Green, smooth intermediate blends
    led_rgb_t c0   = led_strip_level_color(0U);
    led_rgb_t c25  = led_strip_level_color(250U);
    led_rgb_t c50  = led_strip_level_color(500U);
    led_rgb_t c75  = led_strip_level_color(750U);
    led_rgb_t c100 = led_strip_level_color(1000U);
    assert(c0.r == 255U && c0.g == 0U && c0.b == 0U);
    assert(c25.r == 255U && c25.g == 0U && c25.b == 0U);
    assert(c50.r == 255U && c50.g == 255U && c50.b == 0U);
    assert(c75.r >= 127U && c75.r <= 128U && c75.g == 255U && c75.b == 0U);
    assert(c100.r == 0U && c100.g == 255U && c100.b == 0U);

    // Buzzer priority & 30 s fault reminder
    buzzer_t buz;
    buzzer_init(&buz, 0UL);
    buzzer_play(&buz, BUZ_PAT_FAULT_ALARM, 100UL);
    buzzer_play(&buz, BUZ_PAT_HOLD_TICK, 150UL); // Lower priority ignored
    assert(buz.active_pat == BUZ_PAT_FAULT_ALARM && buzzer_step(&buz, 150UL, true));
    assert(!buzzer_step(&buz, 5000UL, true));
    assert(buzzer_step(&buz, 100UL + BUZZER_FAULT_REPEAT_MS + 10UL, true));
}

static void test_auto_schedule_recovery_and_arbiter(void) {
    nv_store_test_reset();
    nv_store_t nv;
    nv_store_init(&nv);

    pump_ctrl_t pc;
    pump_ctrl_init(&pc, &nv, OP_MODE_AUTO, 1000UL);
    assert(!pc.pump_on);

    // 06:59 IST: before 7 AM schedule, level 3 must NOT start pump
    uint32_t ep_0659 = kDayStartUtc + 6UL * 3600UL + 59UL * 60UL;
    assert(pump_ctrl_on_mqtt(&pc, 2000UL, ep_0659, 3U, 10UL, ep_0659));
    pump_ctrl_poll(&pc, &nv, 2000UL, true, true, ep_0659);
    assert(!pc.pump_on);

    // 07:00 IST: level 3 (<= 4) -> starts scheduled fill & persists run_in_progress
    uint32_t ep_0700 = kDayStartUtc + 7UL * 3600UL;
    assert(pump_ctrl_on_mqtt(&pc, 6000UL, ep_0700, 3U, 11UL, ep_0700));
    pump_ctrl_poll(&pc, &nv, 6000UL, true, true, ep_0700);
    assert(pc.pump_on && pc.run_reason == RUN_REASON_SCHEDULE);
    assert(nv.live.run_in_progress == 1U);

    // Simulate power loss mid-fill: reboot must NOT blindly restart until level verified
    nv_store_t nv_rbt;
    nv_store_init(&nv_rbt);
    pump_ctrl_t pc_rbt;
    pump_ctrl_init(&pc_rbt, &nv_rbt, OP_MODE_AUTO, 100UL);
    pump_ctrl_poll(&pc_rbt, &nv_rbt, 500UL, true, true, ep_0700 + 60UL);
    assert(!pc_rbt.pump_on && pc_rbt.recovery_pending);

    // Live level arrives via ESP-NOW backup (level 3 < 5) -> resumes filling
    watlvl_espnow_pkt_t pkt{};
    espnow_pack_watlvl(&pkt, 12UL, ep_0700 + 65UL, 3U, false);
    assert(pump_ctrl_on_espnow(&pc_rbt, 1000UL, ep_0700 + 65UL, &pkt));
    pump_ctrl_poll(&pc_rbt, &nv_rbt, 1000UL, false, true, ep_0700 + 65UL);
    assert(pc_rbt.pump_on && pc_rbt.run_reason == RUN_REASON_RECOVERY &&
           pc_rbt.active_src == LVL_SRC_ESPNOW);

    // MQTT recovers & reports level 5 (Full) -> stops pump & marks today's schedule done
    assert(pump_ctrl_on_mqtt(&pc_rbt, 5000UL, ep_0700 + 70UL, 5U, 13UL, ep_0700 + 70UL));
    pump_ctrl_poll(&pc_rbt, &nv_rbt, 5000UL, true, true, ep_0700 + 70UL);
    assert(!pc_rbt.pump_on && nv_rbt.live.run_in_progress == 0U &&
           pc_rbt.last_sched_day_id == pump_ctrl_local_day_id(ep_0700, nullptr));

    // Drops to level 2 later same day -> scheduled run already done, must NOT re-trigger
    assert(pump_ctrl_on_mqtt(&pc_rbt, 9000UL, ep_0700 + 3600UL, 2U, 14UL, ep_0700 + 3600UL));
    pump_ctrl_poll(&pc_rbt, &nv_rbt, 9000UL, true, true, ep_0700 + 3600UL);
    assert(!pc_rbt.pump_on);

    // Drops to level 0 (Empty) -> Auto level control starts pump; stops at level 5
    assert(pump_ctrl_on_mqtt(&pc_rbt, 13000UL, ep_0700 + 3604UL, 0U, 15UL, ep_0700 + 3604UL));
    pump_ctrl_poll(&pc_rbt, &nv_rbt, 13000UL, true, true, ep_0700 + 3604UL);
    assert(pc_rbt.pump_on && pc_rbt.run_reason == RUN_REASON_AUTO_LOW);

    // Next day 07:15 after power outage during 7 AM -> tank full (5) skips schedule
    uint32_t ep_next = ep_0700 + 86400UL + 900UL;
    assert(pump_ctrl_on_mqtt(&pc_rbt, 17000UL, ep_next, 5U, 16UL, ep_next));
    pump_ctrl_poll(&pc_rbt, &nv_rbt, 17000UL, true, true, ep_next);
    assert(!pc_rbt.pump_on &&
           pc_rbt.last_sched_day_id == pump_ctrl_local_day_id(ep_next, nullptr));
}

static void test_manual_mode_and_safety_protections(void) {
    nv_store_test_reset();
    nv_store_t nv;
    nv_store_init(&nv);

    pump_ctrl_t pc;
    pump_ctrl_init(&pc, &nv, OP_MODE_MANUAL, 1000UL);

    // Manual mode ignores level 0 and 7:00 AM schedule
    uint32_t ep = kDayStartUtc + 7UL * 3600UL;
    assert(pump_ctrl_on_mqtt(&pc, 2000UL, ep, 0U, 1UL, ep));
    pump_ctrl_poll(&pc, &nv, 2000UL, true, true, ep);
    assert(!pc.pump_on);

    // Explicit START via MQTT starts pump; ignores level 5 (no auto stop)
    assert(pump_ctrl_request_start(&pc, &nv, true, 3000UL));
    assert(pump_ctrl_on_mqtt(&pc, 6000UL, ep + 3UL, 5U, 2UL, ep + 3UL));
    pump_ctrl_poll(&pc, &nv, 6000UL, true, true, ep + 3UL);
    assert(pc.pump_on);

    // 30-minute safety cutoff triggers EVEN in Manual mode
    pump_ctrl_poll(&pc, &nv, 3000UL + PUMP_MAX_RUN_MS, true, true, ep + 1800UL);
    assert(!pc.pump_on && pc.fault == PUMP_FAULT_TIMEOUT_30M);

    // Cannot bypass fault via MQTT START or switching operating mode
    assert(!pump_ctrl_request_start(&pc, &nv, true, 3000UL + PUMP_MAX_RUN_MS + 1000UL));
    pump_ctrl_set_op_mode(&pc, &nv, OP_MODE_AUTO, 3000UL + PUMP_MAX_RUN_MS + 2000UL);
    assert(pc.fault == PUMP_FAULT_TIMEOUT_30M && !pc.pump_on);

    // Manual dual-button 3 s ACK clears fault
    assert(pump_ctrl_ack_fault(&pc, &nv, 3000UL + PUMP_MAX_RUN_MS + 3000UL));
    assert(pc.fault == PUMP_FAULT_NONE);

    // 5-minute >= 25% filling verification test (stays at level 1 = 20% < 25%)
    pump_ctrl_set_op_mode(&pc, &nv, OP_MODE_MANUAL, 2000000UL);
    assert(pump_ctrl_on_mqtt(&pc, 2000000UL, ep + 2000UL, 1U, 20UL, ep + 2000UL));
    assert(pump_ctrl_request_start(&pc, &nv, false, 2000100UL));
    pump_ctrl_poll(&pc, &nv, 2000100UL + PUMP_FILL_CHECK_MS - 1UL, true, true, ep + 2299UL);
    assert(pc.pump_on);
    pump_ctrl_poll(&pc, &nv, 2000100UL + PUMP_FILL_CHECK_MS, true, true, ep + 2300UL);
    assert(!pc.pump_on && pc.fault == PUMP_FAULT_NO_FILL_5M);

    // 3-hour automatic fault expiration
    pump_ctrl_poll(&pc, &nv, 2000100UL + PUMP_FILL_CHECK_MS + PUMP_FAULT_LOCKOUT_MS,
                   true, true, ep + 2300UL + (PUMP_FAULT_LOCKOUT_MS / 1000UL));
    assert(pc.fault == PUMP_FAULT_NONE);
}

static void test_mqtt_jsonl_and_cmd_security(void) {
    // Mode change commands MUST be rejected
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"pump_auto\"}"), 19U) == PUMP_CMD_NONE);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"manual\"}"), 16U) == PUMP_CMD_NONE);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"pump_on\"}"), 17U) == PUMP_CMD_START);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"start\"}"), 15U) == PUMP_CMD_START);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"pump_off\"}"), 18U) == PUMP_CMD_STOP);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"stop\"}"), 14U) == PUMP_CMD_STOP);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"re" "boot\"}"), 16U) == PUMP_CMD_REBOOT);

    // Telemetry JSONL formatting with signed negative INA3221 rail values
    mqtt_mgr_t mgr;
    mqtt_mgr_init(&mgr);
    nv_store_t nv;
    nv_store_init(&nv);
    pump_ctrl_t pc;
    pump_ctrl_init(&pc, &nv, OP_MODE_AUTO, 1000UL);
    input_mgr_t in;
    input_mgr_init(&in, 1000UL);
    input_mgr_feed_adc(&in, 50U);
    ina3221_mgr_t ina;
    ina3221_mgr_init(&ina, 1000UL);
    ina.online = true;
    ina3221_feed_raw_sample(&ina, 0U, static_cast<uint16_t>(3000U << 3), static_cast<int16_t>(100 << 3));
    ina3221_feed_raw_sample(&ina, 1U, static_cast<uint16_t>(625U << 3),  static_cast<int16_t>(-(2 << 3)));
    espnow_rx_t en{};
    en.self_mac[0] = 0xA4U; en.self_mac[5] = 0x78U;

    pump_tel_snap_t snap{};
    snap.pump = &pc; snap.input = &in; snap.ina = &ina; snap.espnow = &en;
    snap.now_ms = 5000UL; snap.epoch_valid = true; snap.epoch_s = 1796200000UL;
    snap.uptime_s = 120UL; snap.free_heap = 40000UL; snap.rssi = -58L;
    snap.ip[0] = 192U; snap.ip[1] = 168U; snap.ip[2] = 1U; snap.ip[3] = 25U;

    char buf[MQTT_TEL_PAYLOAD_MAX];
    size_t n = mqtt_format_telemetry_jsonl(buf, sizeof(buf), &mgr, &snap);
    assert(n > 100U && buf[n - 1U] == '\n');
    assert(strstr(buf, "\"mode\":\"auto\"") != nullptr);
    assert(strstr(buf, "\"24v\":{\"v\":24.000,\"i\":40.0,\"w\":0.960,\"sv\":4.00}") != nullptr);
    assert(strstr(buf, "\"5v\":{\"v\":5.000,\"i\":-0.8,\"w\":-0.004,\"sv\":-0.08}") != nullptr);
    assert(strstr(buf, "\"3.3v\":null") != nullptr);

    char mac_buf[96];
    size_t mn = mqtt_format_mac_jsonl(mac_buf, sizeof(mac_buf), en.self_mac, 1796200000UL);
    assert(mn > 20U && mac_buf[mn - 1U] == '\n' &&
           strstr(mac_buf, "\"mac\":\"a4:00:00:00:00:78\"") != nullptr);
}

static void test_adversarial_fuzz(void) {
    uint32_t seed = 0x51A7BEEFUL;
    uint8_t buf[180];
    input_mgr_t in;
    input_mgr_init(&in, 0UL);
    ina3221_mgr_t ina;
    ina3221_mgr_init(&ina, 0UL);

    for (uint32_t i = 0UL; i < 50000UL; i++) {
        seed = seed * 1664525UL + 1013904223UL;
        size_t n = static_cast<size_t>(seed % sizeof(buf));
        for (size_t j = 0U; j < n; j++) {
            seed = seed * 1664525UL + 1013904223UL;
            buf[j] = static_cast<uint8_t>(seed >> 24);
        }
        uint8_t lvl = 0U;
        uint32_t seq = 0UL, ep = 0UL;
        (void)mqtt_parse_watlvl_payload(buf, n, &lvl, &seq, &ep);
        (void)mqtt_parse_cmd_payload(buf, n);
        watlvl_espnow_pkt_t pkt;
        (void)espnow_unpack_watlvl(buf, n, &pkt);
        espnow_hello_pkt_t hpkt;
        (void)espnow_unpack_hello(buf, n, &hpkt);

        input_mgr_feed_adc(&in, static_cast<uint16_t>(seed & 0x7FFU));
        input_mgr_feed_buttons(&in, i * 10UL, (seed & 1U) != 0U, (seed & 2U) != 0U);
        (void)ina3221_feed_raw_sample(&ina, static_cast<uint8_t>(i % 3U),
                                      static_cast<uint16_t>(seed),
                                      static_cast<int16_t>(seed >> 16));
    }
}

int main(void) {
    test_nv_store_dirty_and_crc();
    test_input_adc_and_3s_buttons();
    test_ina3221_buzzer_and_led_colors();
    test_auto_schedule_recovery_and_arbiter();
    test_manual_mode_and_safety_protections();
    test_mqtt_jsonl_and_cmd_security();
    test_adversarial_fuzz();
    printf("ALL PUMP CONTROLLER UNIT & ADVERSARIAL TESTS PASSED\n");
    return 0;
}
