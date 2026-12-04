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

static void feed_mqtt_rep(pump_ctrl_t *pc, nv_store_t *nv, uint32_t *t_ms,
                          uint32_t *ep, uint32_t *seq, uint8_t lvl, uint8_t n) {
    for (uint8_t i = 0U; i < n; i++) {
        *t_ms += 4000UL; *ep += 4UL;
        assert(pump_ctrl_on_mqtt(pc, *t_ms, *ep, lvl, (*seq)++, *ep));
        pump_ctrl_poll(pc, nv, *t_ms, true, true, *ep);
    }
}

static void test_nv_store_dirty_and_crc(void) {
    nv_store_test_reset();
    nv_store_t nv;
    nv_store_init(&nv);
    assert(!nv.loaded_from_flash && !nv.dirty);
    assert(nv_store_commit(&nv) && nv_store_test_flash_writes() == 0UL);

    uint32_t day = pump_ctrl_local_day_id(kDayStartUtc + 7UL * 3600UL, nullptr);
    assert(!nv_store_mark_sched_start(&nv, day, 0U));    // Invalid zero mask rejected
    assert(!nv_store_mark_sched_start(&nv, day, 0x08U)); // Out-of-range bit rejected
    assert(nv_store_mark_sched_start(&nv, day, 0x01U));
    assert(nv_store_commit(&nv) && nv_store_test_flash_writes() == 1UL);
    assert(nv_store_commit(&nv) && nv_store_test_flash_writes() == 1UL); // Zero redundant wear

    const uint8_t mac[6] = { 0xA4, 0xCF, 0x12, 0x34, 0x56, 0x78 };
    assert(nv_store_set_monitor_mac(&nv, mac));
    assert(nv_store_commit(&nv) && nv_store_test_flash_writes() == 2UL);

    nv_store_t nv2;
    nv_store_init(&nv2);
    assert(nv2.loaded_from_flash && nv2.live.run_in_progress == 1U &&
           nv2.live.run_day_id == day && nv2.live.run_slot_mask == 0x01U &&
           memcmp(nv2.live.monitor_mac, mac, 6U) == 0);

    // Corrupting latest A/B slot cleanly rolls back to previous valid slot (run_in_progress=1)
    nv_store_test_corrupt();
    nv_store_t nv_rb;
    nv_store_init(&nv_rb);
    assert(nv_rb.loaded_from_flash && nv_rb.live.run_in_progress == 1U && !nv_rb.live.has_peer_mac);

    // Corrupting both A/B slots resets cleanly to safe zero defaults
    nv_store_test_corrupt_slot(0U);
    nv_store_test_corrupt_slot(1U);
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
    int16_t exp_s0 = INA3221_INVERT_SHUNT ? -1000 : 1000;
    int32_t exp_i0 = INA3221_INVERT_SHUNT ? -1000L : 1000L;
    int32_t exp_p0 = INA3221_INVERT_SHUNT ? -2408L : 2408L;
    assert(ina.rail[0].valid && ina.rail[0].bus_mv == 24080U);
    assert(ina.rail[0].shunt_0p01mv == exp_s0 && ina.rail[0].cur_0p1ma == exp_i0);
    assert(ina.rail[0].pwr_mw == exp_p0);

    // Negative raw shunt test: respects INA3221_INVERT_SHUNT sign inversion cleanly
    assert(ina3221_feed_raw_sample(&ina, 2U, static_cast<uint16_t>(418U << 3),
                                   static_cast<int16_t>(-(1 << 3))));
    int16_t exp_s2 = INA3221_INVERT_SHUNT ? 4 : -4;
    int32_t exp_i2 = INA3221_INVERT_SHUNT ? 4L : -4L;
    int32_t exp_p2 = INA3221_INVERT_SHUNT ? 1L : -1L;
    assert(ina.rail[2].bus_mv == 3344U && ina.rail[2].shunt_0p01mv == exp_s2);
    assert(ina.rail[2].cur_0p1ma == exp_i2 && ina.rail[2].pwr_mw == exp_p2);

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

    // MQTT recovers & reports 4 consecutive level 5 (Full) -> stops pump & marks 07:00 done
    uint32_t tr = 5000UL, epr = ep_0700 + 70UL, seqr = 13UL;
    feed_mqtt_rep(&pc_rbt, &nv_rbt, &tr, &epr, &seqr, 5U, PUMP_WLVL_OFF_CONSEC - 1U);
    assert(pc_rbt.pump_on); // 3 readings of 5 must NOT stop yet
    feed_mqtt_rep(&pc_rbt, &nv_rbt, &tr, &epr, &seqr, 5U, 1U);
    assert(!pc_rbt.pump_on && nv_rbt.live.run_in_progress == 0U &&
           pc_rbt.last_sched_day_id == pump_ctrl_local_day_id(ep_0700, nullptr) &&
           pc_rbt.sched_done_mask == 0x01U);

    // 08:00 IST: drops to level 2 -> 07:00 already done, 15:00 not due -> must NOT re-trigger
    assert(pump_ctrl_on_mqtt(&pc_rbt, 25000UL, ep_0700 + 3600UL, 2U, seqr++, ep_0700 + 3600UL));
    pump_ctrl_poll(&pc_rbt, &nv_rbt, 25000UL, true, true, ep_0700 + 3600UL);
    assert(!pc_rbt.pump_on);

    // 14:59 IST: still before 3:00 PM schedule -> must NOT start
    uint32_t ep_1459 = kDayStartUtc + 14UL * 3600UL + 59UL * 60UL;
    assert(pump_ctrl_on_mqtt(&pc_rbt, 29000UL, ep_1459, 3U, 140UL, ep_1459));
    pump_ctrl_poll(&pc_rbt, &nv_rbt, 29000UL, true, true, ep_1459);
    assert(!pc_rbt.pump_on);

    // 15:00 IST (3:00 PM): level 3 (<= 4) -> starts 2nd daily scheduled fill
    uint32_t ep_1500 = kDayStartUtc + 15UL * 3600UL;
    assert(pump_ctrl_on_mqtt(&pc_rbt, 33000UL, ep_1500, 3U, 141UL, ep_1500));
    pump_ctrl_poll(&pc_rbt, &nv_rbt, 33000UL, true, true, ep_1500);
    assert(pc_rbt.pump_on && pc_rbt.run_reason == RUN_REASON_SCHEDULE &&
           nv_rbt.live.run_slot_mask == 0x02U);
    tr = 34000UL; epr = ep_1500 + 5UL; seqr = 142UL;
    feed_mqtt_rep(&pc_rbt, &nv_rbt, &tr, &epr, &seqr, 5U, PUMP_WLVL_OFF_CONSEC);
    assert(!pc_rbt.pump_on && pc_rbt.sched_done_mask == 0x03U);

    // 18:00 IST: drops to level 2 -> 07:00 & 15:00 done, 21:00 not due -> must NOT start
    uint32_t ep_1800 = kDayStartUtc + 18UL * 3600UL;
    tr += 4000UL;
    assert(pump_ctrl_on_mqtt(&pc_rbt, tr, ep_1800, 2U, seqr++, ep_1800));
    pump_ctrl_poll(&pc_rbt, &nv_rbt, tr, true, true, ep_1800);
    assert(!pc_rbt.pump_on);

    // 21:00 IST (9:00 PM): level 4 (<= 4) -> starts 3rd daily scheduled fill
    uint32_t ep_2100 = kDayStartUtc + 21UL * 3600UL;
    tr += 4000UL;
    assert(pump_ctrl_on_mqtt(&pc_rbt, tr, ep_2100, 4U, seqr++, ep_2100));
    pump_ctrl_poll(&pc_rbt, &nv_rbt, tr, true, true, ep_2100);
    assert(pc_rbt.pump_on && pc_rbt.run_reason == RUN_REASON_SCHEDULE &&
           nv_rbt.live.run_slot_mask == 0x04U);
    epr = ep_2100 + 5UL;
    feed_mqtt_rep(&pc_rbt, &nv_rbt, &tr, &epr, &seqr, 5U, PUMP_WLVL_OFF_CONSEC);
    assert(!pc_rbt.pump_on && pc_rbt.sched_done_mask == 0x07U);

    // Drops to level 0: requires 2 consecutive 0s before Auto-Low starts
    tr += 10000UL; epr = ep_2100 + 300UL;
    feed_mqtt_rep(&pc_rbt, &nv_rbt, &tr, &epr, &seqr, 0U, 1U);
    assert(!pc_rbt.pump_on);
    feed_mqtt_rep(&pc_rbt, &nv_rbt, &tr, &epr, &seqr, 0U, 1U);
    assert(pc_rbt.pump_on && pc_rbt.run_reason == RUN_REASON_AUTO_LOW);

    // Next day 07:15 after power outage during 7 AM -> tank full (5) skips schedule
    uint32_t ep_next = ep_0700 + 86400UL + 900UL;
    tr += 10000UL; epr = ep_next;
    feed_mqtt_rep(&pc_rbt, &nv_rbt, &tr, &epr, &seqr, 5U, PUMP_WLVL_OFF_CONSEC);
    assert(!pc_rbt.pump_on &&
           pc_rbt.last_sched_day_id == pump_ctrl_local_day_id(ep_next, nullptr) &&
           pc_rbt.sched_done_mask == 0x01U);

    // Mid-day fresh boot at 16:00 IST: coalesces missed 07:00 + 15:00 into 1 run, keeps 21:00 armed
    nv_store_test_reset();
    nv_store_t nv_mid;
    nv_store_init(&nv_mid);
    pump_ctrl_t pc_mid;
    pump_ctrl_init(&pc_mid, &nv_mid, OP_MODE_AUTO, 1000UL);
    uint32_t ep_1600 = kDayStartUtc + 16UL * 3600UL;
    assert(pump_ctrl_on_mqtt(&pc_mid, 2000UL, ep_1600, 2U, 1UL, ep_1600));
    pump_ctrl_poll(&pc_mid, &nv_mid, 2000UL, true, true, ep_1600);
    assert(pc_mid.pump_on && pc_mid.run_reason == RUN_REASON_SCHEDULE &&
           nv_mid.live.run_slot_mask == 0x03U);
    tr = 6000UL; epr = ep_1600 + 4UL; seqr = 2UL;
    feed_mqtt_rep(&pc_mid, &nv_mid, &tr, &epr, &seqr, 5U, PUMP_WLVL_OFF_CONSEC);
    assert(!pc_mid.pump_on && pc_mid.sched_done_mask == 0x03U);
    tr += 4000UL;
    assert(pump_ctrl_on_mqtt(&pc_mid, tr, ep_2100, 3U, seqr++, ep_2100));
    pump_ctrl_poll(&pc_mid, &nv_mid, tr, true, true, ep_2100);
    assert(pc_mid.pump_on && pc_mid.run_reason == RUN_REASON_SCHEDULE &&
           nv_mid.live.run_slot_mask == 0x04U);

    // Verify schedule due-mask boundaries
    assert(pump_ctrl_sched_due_mask(0UL) == 0x00U);
    assert(pump_ctrl_sched_due_mask(7UL * 3600UL - 1UL) == 0x00U);
    assert(pump_ctrl_sched_due_mask(7UL * 3600UL) == 0x01U);
    assert(pump_ctrl_sched_due_mask(15UL * 3600UL - 1UL) == 0x01U);
    assert(pump_ctrl_sched_due_mask(15UL * 3600UL) == 0x03U);
    assert(pump_ctrl_sched_due_mask(21UL * 3600UL - 1UL) == 0x03U);
    assert(pump_ctrl_sched_due_mask(21UL * 3600UL) == 0x07U);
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

    // 5-minute universal +1 level verification test (starts at level 1, stays at 1 < target 2)
    pump_ctrl_set_op_mode(&pc, &nv, OP_MODE_MANUAL, 2000000UL, ep + 2000UL);
    assert(pump_ctrl_on_mqtt(&pc, 2000000UL, ep + 2000UL, 1U, 20UL, ep + 2000UL));
    assert(pump_ctrl_request_start(&pc, &nv, false, 2000100UL, ep + 2000UL));
    pump_ctrl_poll(&pc, &nv, 2000100UL + PUMP_FILL_CHECK_MS - 1UL, true, true, ep + 2299UL);
    assert(pc.pump_on);
    pump_ctrl_poll(&pc, &nv, 2000100UL + PUMP_FILL_CHECK_MS, true, true, ep + 2300UL);
    assert(!pc.pump_on && pc.fault == PUMP_FAULT_NO_FILL_5M);

    // 3-hour automatic fault expiration
    pump_ctrl_poll(&pc, &nv, 2000100UL + PUMP_FILL_CHECK_MS + PUMP_FAULT_LOCKOUT_MS,
                   true, true, ep + 2300UL + (PUMP_FAULT_LOCKOUT_MS / 1000UL));
    assert(pc.fault == PUMP_FAULT_NONE);

    // Manual start in AUTO mode via MQTT: allowed for levels 0..4, rejected at level 5 / no-link / fault
    nv_store_test_reset();
    nv_store_init(&nv);
    pump_ctrl_init(&pc, &nv, OP_MODE_AUTO, 1000UL);
    uint32_t ep_auto = kDayStartUtc + 3600UL; // 01:00 IST (outside schedule)
    assert(!pump_ctrl_can_manual_start(&pc)); // !lvl_valid -> rejected
    assert(!pump_ctrl_request_start(&pc, &nv, true, 1500UL, ep_auto));
    assert(pump_ctrl_on_mqtt(&pc, 2000UL, ep_auto, 5U, 1UL, ep_auto));
    assert(!pump_ctrl_can_manual_start(&pc)); // level 5 (full) -> rejected
    assert(!pump_ctrl_request_start(&pc, &nv, true, 2100UL, ep_auto));
    assert(pump_ctrl_on_mqtt(&pc, 3000UL, ep_auto + 1UL, 3U, 2UL, ep_auto + 1UL));
    assert(pump_ctrl_can_manual_start(&pc));  // level 3 in Auto -> allowed
    assert(pump_ctrl_request_start(&pc, &nv, true, 3100UL, ep_auto + 1UL));
    assert(pc.pump_on && pc.run_reason == RUN_REASON_MQTT && pc.fill_target_lvl == 4U);
    // Auto mode stops manual-started run automatically after 4 consecutive level 5s
    uint32_t ta = 7000UL, epa = ep_auto + 5UL, seqa = 3UL;
    feed_mqtt_rep(&pc, &nv, &ta, &epa, &seqa, 5U, PUMP_WLVL_OFF_CONSEC);
    assert(!pc.pump_on);
    // Auto mode manual start still enforces 5-min +1 level safety check
    ta += 4000UL; epa += 4UL;
    assert(pump_ctrl_on_mqtt(&pc, ta, epa, 2U, seqa++, epa));
    assert(pump_ctrl_request_start(&pc, &nv, true, ta + 100UL, epa));
    assert(pump_ctrl_on_mqtt(&pc, ta + 100UL + PUMP_FILL_CHECK_MS - 1000UL,
                             epa + 299UL, 2U, seqa++, epa + 299UL));
    pump_ctrl_poll(&pc, &nv, ta + 100UL + PUMP_FILL_CHECK_MS, true, true, epa + 300UL);
    assert(!pc.pump_on && pc.fault == PUMP_FAULT_NO_FILL_5M);
    assert(!pump_ctrl_can_manual_start(&pc));
}

static void test_mqtt_jsonl_and_cmd_security(void) {
    // Mode change commands & truncated JSON MUST be rejected
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"pump_auto\"}"), 19U) == PUMP_CMD_NONE);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"pump_on\","), 17U) == PUMP_CMD_NONE);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"re" "boot\","), 16U) == PUMP_CMD_NONE);
    const uint8_t nul_cmd[] = "{\"cmd\":\"pump_on\",\0}";
    assert(mqtt_parse_cmd_payload(nul_cmd, sizeof(nul_cmd) - 1U) == PUMP_CMD_NONE);
    watlvl_rx_t trunc_rx{};
    assert(!mqtt_parse_watlvl_frame(reinterpret_cast<const uint8_t *>("{\"wlvl\":0,"), 10U, &trunc_rx));
    uint8_t mac_tmp[6] = {0};
    assert(!mqtt_parse_mac_payload(reinterpret_cast<const uint8_t *>("{\"mac\":\"a4:cf:12:34:56:78\","), 27U, mac_tmp));
    assert(wifi_us_to_0p1ms(UINT32_MAX) == 60000U && wifi_us_to_0p1ms(UINT32_MAX - 10U) == 60000U);
    assert(espnow_us_to_0p1ms(UINT32_MAX) == 60000U && espnow_us_to_0p1ms(UINT32_MAX - 10U) == 60000U);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"manual\"}"), 16U) == PUMP_CMD_NONE);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"pump_on\"}"), 17U) == PUMP_CMD_START);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"start\"}"), 15U) == PUMP_CMD_START);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"pump_off\"}"), 18U) == PUMP_CMD_STOP);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"stop\"}"), 14U) == PUMP_CMD_STOP);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"re" "boot\"}"), 16U) == PUMP_CMD_REBOOT);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"fill_history\"}"), 22U) == PUMP_CMD_FILL_HISTORY);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"get_fill_history\"}"), 26U) == PUMP_CMD_FILL_HISTORY);

    // Telemetry JSONL formatting with signed INA3221 rail values (respecting INVERT_SHUNT)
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
    en.rtt_valid = true; en.rtt_0p1ms = 24U;
    wifi_mgr_t wm{};
    wm.gw_ping_ok = true; wm.gw_rtt_0p1ms = 17U;

    pump_tel_snap_t snap{};
    snap.pump = &pc; snap.input = &in; snap.ina = &ina; snap.espnow = &en; snap.wifi = &wm;
    snap.now_ms = 5000UL; snap.epoch_valid = true; snap.epoch_s = 1796200000UL;
    snap.uptime_s = 120UL; snap.free_heap = 40000UL; snap.rssi = -58L;
    snap.ip[0] = 192U; snap.ip[1] = 168U; snap.ip[2] = 1U; snap.ip[3] = 25U;
    snap.ch = 6U; snap.frag = 5U; snap.rst = 4U;
    en.hello_tx_ok = 12UL; en.tx_fail = 1UL; en.rx_bad = 0UL; pc.espnow_ignored_mqtt = 44UL;

    char buf[MQTT_TEL_PAYLOAD_MAX];
    size_t n = mqtt_format_telemetry_jsonl(buf, sizeof(buf), &mgr, &snap);
    assert(n > 100U && n < MQTT_TEL_PAYLOAD_MAX && buf[n - 1U] == '\n');
    assert(strstr(buf, "\"mode\":\"auto\"") != nullptr);
    assert(strstr(buf, "\"rbt\":604680") != nullptr);
    assert(strstr(buf, "\"sched_mask\":0") != nullptr);
    assert(strstr(buf, "\"ch\":6") != nullptr && strstr(buf, "\"frag\":5") != nullptr);
    assert(strstr(buf, "\"rst\":4") != nullptr && strstr(buf, "\"stk\":[0,0]") != nullptr);
    assert(strstr(buf, "\"en_ok\":12") != nullptr && strstr(buf, "\"en_fail\":1") != nullptr);
    assert(strstr(buf, "\"en_ign\":44") != nullptr && strstr(buf, "\"en_bad\":0") != nullptr);
    assert(strstr(buf, "\"ssr\":0,\"rly\":0,\"rseq\":\"off\"") != nullptr);
    assert(strstr(buf, "\"gw_ms\":1.7") != nullptr);
    assert(strstr(buf, "\"en_rtt\":2.4") != nullptr);
    assert(strstr(buf, INA3221_INVERT_SHUNT
        ? "\"24v\":{\"v\":24.000,\"i\":-40.0,\"w\":-0.960,\"sv\":-4.00}"
        : "\"24v\":{\"v\":24.000,\"i\":40.0,\"w\":0.960,\"sv\":4.00}") != nullptr);
    assert(strstr(buf, INA3221_INVERT_SHUNT
        ? "\"5v\":{\"v\":5.000,\"i\":0.8,\"w\":0.004,\"sv\":0.08}"
        : "\"5v\":{\"v\":5.000,\"i\":-0.8,\"w\":-0.004,\"sv\":-0.08}") != nullptr);
    assert(strstr(buf, "\"3.3v\":null") != nullptr);

    // Worst-case /telemetry length check with max width values + UINT32 counters
    pc.last_seq = UINT32_MAX; pc.fault_count = UINT32_MAX; pc.mqtt_rx_ok = UINT32_MAX;
    pc.espnow_rx_ok = UINT32_MAX; pc.dup_drops = UINT32_MAX; pc.stale_drops = UINT32_MAX;
    pc.last_sched_day_id = 99999UL;
    pc.sched_done_mask = 0x07U;
    snap.uptime_s = 605000UL; snap.rssi = -100L;
    wm.gw_rtt_0p1ms = 59999U; en.rtt_0p1ms = 59999U;
    for (uint8_t ch = 0U; ch < 3U; ch++) {
        ina.rail[ch].bus_mv = 32760U; ina.rail[ch].cur_0p1ma = -16380L;
        ina.rail[ch].pwr_mw = -536610L; ina.rail[ch].shunt_0p01mv = -16380;
        ina.rail[ch].valid = true;
    }
    size_t nmax = mqtt_format_telemetry_jsonl(buf, sizeof(buf), &mgr, &snap);
    assert(nmax > 250U && nmax < MQTT_TEL_PAYLOAD_MAX);
    assert(strstr(buf, "\"rbt\":0") != nullptr);
    assert(strstr(buf, "\"sched_mask\":7") != nullptr);

    char mac_buf[96];
    size_t mn = mqtt_format_mac_jsonl(mac_buf, sizeof(mac_buf), en.self_mac, 1796200000UL);
    assert(mn > 20U && mac_buf[mn - 1U] == '\n' &&
           strstr(mac_buf, "\"mac\":\"a4:00:00:00:00:78\"") != nullptr);
}

static void test_phase2_safety_and_universal_fill_regressions(void) {
    // P2-01: Async callback millis() ahead of loop now_ms must NOT trigger STOP_LINK_LOSS
    nv_store_test_reset();
    nv_store_t nv;
    nv_store_init(&nv);
    pump_ctrl_t pc;
    pump_ctrl_init(&pc, &nv, OP_MODE_AUTO, 1000UL);
    uint32_t ep = kDayStartUtc + 3600UL;
    uint32_t t0 = 6000UL, ep0 = ep, sq0 = 1UL;
    feed_mqtt_rep(&pc, &nv, &t0, &ep0, &sq0, 0U, PUMP_WLVL_ON_CONSEC);
    assert(pc.pump_on && pc.run_reason == RUN_REASON_AUTO_LOW);
    assert(nv_store_test_flash_writes() == 0UL); // Opt #1: Auto-Low performs 0 flash writes!
    assert(pump_ctrl_on_mqtt(&pc, t0 + 4UL, ep0 + 1UL, 0U, sq0++, ep0 + 1UL));
    pump_ctrl_poll(&pc, &nv, t0, true, true, ep0 + 1UL);
    assert(pc.lvl_valid && pc.pump_on);

    // P2-02: Local STOP / MQTT pump_off MUST stop Auto-Low at level == 0 until level rises > 0
    assert(pump_ctrl_request_stop(&pc, &nv, t0 + 2000UL, ep0 + 2UL));
    pump_ctrl_poll(&pc, &nv, t0 + 2000UL, true, true, ep0 + 2UL);
    assert(!pc.pump_on && pc.auto_low_inhibit);
    assert(nv_store_test_flash_writes() == 0UL);
    assert(pump_ctrl_on_mqtt(&pc, t0 + 6000UL, ep0 + 6UL, 0U, sq0++, ep0 + 6UL));
    pump_ctrl_poll(&pc, &nv, t0 + 6000UL, true, true, ep0 + 6UL);
    assert(!pc.pump_on); // Stays inhibited while remaining at level 0
    assert(pump_ctrl_on_mqtt(&pc, t0 + 10000UL, ep0 + 10UL, 1U, sq0++, ep0 + 10UL));
    pump_ctrl_poll(&pc, &nv, t0 + 10000UL, true, true, ep0 + 10UL);
    assert(!pc.pump_on && !pc.auto_low_inhibit); // Cleared after level > 0
    t0 += 10000UL; ep0 += 10UL;
    feed_mqtt_rep(&pc, &nv, &t0, &ep0, &sq0, 0U, PUMP_WLVL_ON_CONSEC);
    assert(pc.pump_on); // Auto-Low armed cleanly again

    // P2-03: Fault during 7:00 AM schedule marks today done -> no restart on ACK or 3 h expire
    nv_store_test_reset();
    nv_store_init(&nv);
    pump_ctrl_init(&pc, &nv, OP_MODE_AUTO, 1000UL);
    uint32_t ep7 = kDayStartUtc + 7UL * 3600UL;
    assert(pump_ctrl_on_mqtt(&pc, 5000UL, ep7, 2U, 10UL, ep7));
    pump_ctrl_poll(&pc, &nv, 5000UL, true, true, ep7);
    assert(pc.pump_on && pc.run_reason == RUN_REASON_SCHEDULE);
    assert(pump_ctrl_on_mqtt(&pc, 5000UL + PUMP_FILL_CHECK_MS - 1000UL, ep7 + 299UL, 2U, 11UL, ep7 + 299UL));
    pump_ctrl_poll(&pc, &nv, 5000UL + PUMP_FILL_CHECK_MS, true, true, ep7 + 300UL);
    assert(!pc.pump_on && pc.fault == PUMP_FAULT_NO_FILL_5M);
    assert(pc.last_sched_day_id == pump_ctrl_local_day_id(ep7, nullptr));
    assert(pc.sched_done_mask == 0x01U);
    assert(pump_ctrl_ack_fault(&pc, &nv, 6000UL + PUMP_FILL_CHECK_MS));
    pump_ctrl_poll(&pc, &nv, 7000UL + PUMP_FILL_CHECK_MS, true, true, ep7 + 305UL);
    assert(!pc.pump_on); // Does NOT immediately restart on ACK!
    // Later same day at 15:00 IST, 3:00 PM schedule still fires cleanly
    uint32_t ep15 = kDayStartUtc + 15UL * 3600UL;
    assert(pump_ctrl_on_mqtt(&pc, 8000UL + PUMP_FILL_CHECK_MS, ep15, 2U, 12UL, ep15));
    pump_ctrl_poll(&pc, &nv, 8000UL + PUMP_FILL_CHECK_MS, true, true, ep15);
    assert(pc.pump_on && pc.run_reason == RUN_REASON_SCHEDULE &&
           nv.live.run_slot_mask == 0x02U);

    // Universal +1 level 5-min failsafe tests across ALL levels:
    // Case A: start at level 0 -> must reach >= 1 (NOT level 2!) within 5 min
    nv_store_test_reset();
    nv_store_init(&nv);
    pump_ctrl_init(&pc, &nv, OP_MODE_AUTO, 1000UL);
    t0 = 2000UL; ep0 = ep; sq0 = 20UL;
    feed_mqtt_rep(&pc, &nv, &t0, &ep0, &sq0, 0U, PUMP_WLVL_ON_CONSEC);
    uint32_t pump_start_ms = t0;
    assert(pc.pump_on && pc.fill_target_lvl == 1U && !pc.fill_verified);
    assert(pump_ctrl_on_mqtt(&pc, 60000UL, ep + 58UL, 1U, sq0++, ep + 58UL));
    pump_ctrl_poll(&pc, &nv, 60000UL, true, true, ep + 58UL);
    assert(pc.pump_on && pc.fill_verified); // Reached level 1 -> passes 5-min failsafe!
    assert(pump_ctrl_on_mqtt(&pc, pump_start_ms + PUMP_FILL_CHECK_MS, ep + 308UL, 1U, sq0++, ep + 308UL));
    pump_ctrl_poll(&pc, &nv, pump_start_ms + PUMP_FILL_CHECK_MS + 10UL, true, true, ep + 313UL);
    assert(pc.pump_on && pc.fault == PUMP_FAULT_NONE);

    // Case B: start at level 3 (Manual / Schedule) -> must reach level 4 within 5 min!
    pump_ctrl_set_op_mode(&pc, &nv, OP_MODE_MANUAL, 400000UL, ep + 400UL);
    assert(pump_ctrl_on_mqtt(&pc, 401000UL, ep + 401UL, 3U, 23UL, ep + 401UL));
    assert(pump_ctrl_request_start(&pc, &nv, false, 401000UL, ep + 401UL));
    assert(pc.fill_target_lvl == 4U && !pc.fill_verified);
    // Keep at level 3 -> must fault & shut down at 5 min!
    assert(pump_ctrl_on_mqtt(&pc, 401000UL + PUMP_FILL_CHECK_MS - 1000UL, ep + 700UL, 3U, 24UL, ep + 700UL));
    pump_ctrl_poll(&pc, &nv, 401000UL + PUMP_FILL_CHECK_MS, true, true, ep + 701UL);
    assert(!pc.pump_on && pc.fault == PUMP_FAULT_NO_FILL_5M);
    assert(pump_ctrl_ack_fault(&pc, &nv, 401000UL + PUMP_FILL_CHECK_MS + 100UL));
    // Restart at level 3, reach level 4 in 2 min -> passes 5-min check!
    assert(pump_ctrl_on_mqtt(&pc, 710000UL, ep + 710UL, 3U, 25UL, ep + 710UL));
    assert(pump_ctrl_request_start(&pc, &nv, true, 710000UL, ep + 710UL));
    assert(pump_ctrl_on_mqtt(&pc, 830000UL, ep + 830UL, 4U, 26UL, ep + 830UL));
    assert(pump_ctrl_on_mqtt(&pc, 710000UL + PUMP_FILL_CHECK_MS, ep + 1010UL, 4U, 27UL, ep + 1010UL));
    pump_ctrl_poll(&pc, &nv, 710000UL + PUMP_FILL_CHECK_MS + 50UL, true, true, ep + 1010UL);
    assert(pc.pump_on && pc.fill_verified && pc.fault == PUMP_FAULT_NONE);

    // P2-09: Recovery cleared across Manual mode
    nv_store_test_reset();
    nv_store_init(&nv);
    assert(nv_store_mark_sched_start(&nv, pump_ctrl_local_day_id(ep7, nullptr)));
    assert(nv_store_commit(&nv));
    pump_ctrl_init(&pc, &nv, OP_MODE_MANUAL, 100UL);
    assert(!pc.recovery_pending && nv.live.run_in_progress == 0U);
    pump_ctrl_set_op_mode(&pc, &nv, OP_MODE_AUTO, 200UL, ep7 + 3600UL);
    assert(pump_ctrl_on_mqtt(&pc, 300UL, ep7 + 3600UL, 4U, 30UL, ep7 + 3600UL));
    pump_ctrl_poll(&pc, &nv, 300UL, true, true, ep7 + 3600UL);
    assert(!pc.pump_on);

    // P2-10 & P2-17: Malformed /watlvl JSON rejection & ESP-NOW seq=1 reboot acceptance
    uint8_t lvl_out = 0U; uint32_t seq_out = 0UL, ep_out = 0UL;
    assert(!mqtt_parse_watlvl_payload(reinterpret_cast<const uint8_t *>("{\"wlvl\":3abc}"), 13U, &lvl_out, &seq_out, &ep_out));
    assert(!mqtt_parse_watlvl_payload(reinterpret_cast<const uint8_t *>("{\"wlvl\":2.5}"), 12U, &lvl_out, &seq_out, &ep_out));
    assert(!mqtt_parse_watlvl_payload(reinterpret_cast<const uint8_t *>("{\"wlvl\":null}"), 13U, &lvl_out, &seq_out, &ep_out));
    assert(!mqtt_parse_watlvl_payload(reinterpret_cast<const uint8_t *>("{\"note\":\"\\\"wlvl\\\":0\"}"), 21U, &lvl_out, &seq_out, &ep_out));
    assert(!mqtt_parse_watlvl_payload(reinterpret_cast<const uint8_t *>("{\"a\":{\"wlvl\":0}}"), 16U, &lvl_out, &seq_out, &ep_out));
    watlvl_espnow_pkt_t epkt{};
    pc.last_rx_ms = 1000UL; pc.last_seq = 50UL; pc.active_src = LVL_SRC_ESPNOW;
    espnow_pack_watlvl(&epkt, 1UL, ep, 2U, false);
    assert(pump_ctrl_on_espnow(&pc, 3000UL, ep, &epkt)); // Diff 49 >= 8 -> accepted!

    // Same-seq promotion: if ESP-NOW beats MQTT on boot for seq=21, MQTT seq=21 still promotes!
    uint32_t d0 = pc.dup_drops;
    espnow_pack_watlvl(&epkt, 21UL, ep + 10UL, 3U, false);
    assert(pump_ctrl_on_espnow(&pc, 6000UL, ep + 10UL, &epkt));
    assert(pc.active_src == LVL_SRC_ESPNOW && pc.dup_drops == d0);
    assert(pump_ctrl_on_mqtt(&pc, 6020UL, ep + 10UL, 3U, 21UL, ep + 10UL));
    assert(pc.active_src == LVL_SRC_MQTT && pc.mqtt_rx_ok >= 1UL && pc.dup_drops == d0);
    // Duplicate MQTT seq=21 while already on MQTT still drops cleanly as dup:
    assert(!pump_ctrl_on_mqtt(&pc, 6040UL, ep + 10UL, 3U, 21UL, ep + 10UL));
    assert(pc.dup_drops == d0 + 1UL);
    // Subsequent ESP-NOW seq=22 is ignored while MQTT is healthy:
    espnow_pack_watlvl(&epkt, 22UL, ep + 14UL, 3U, false);
    assert(!pump_ctrl_on_espnow(&pc, 10000UL, ep + 14UL, &epkt));
    assert(pump_ctrl_on_mqtt(&pc, 10015UL, ep + 14UL, 3U, 22UL, ep + 14UL));
    assert(pc.active_src == LVL_SRC_MQTT && pc.last_seq == 22UL);

    // P2-15: WS2812B flash_active across 2^31 ms rollover
    led_strip_t strip;
    led_strip_init(&strip, 0UL);
    led_view_t view{};
    view.lvl_valid = true; view.level = 5U;
    led_strip_render(&strip, &view, 0x80000100UL);
    assert(strip.pixels[7].g > 0U && !strip.flash_active);
}

static void test_daily_fill_history_and_midnight_reset(void) {
    nv_store_test_reset();
    nv_store_t nv;
    nv_store_init(&nv);
    pump_ctrl_t pc;
    pump_ctrl_init(&pc, &nv, OP_MODE_AUTO, 1000UL);

    uint32_t ep = kDayStartUtc + 3600UL; // 01:00 IST
    // 1. Auto-Low start at 2x level 0 -> fills to 4x level 5
    uint32_t tf = 2000UL, epf = ep, sqf = 1UL;
    feed_mqtt_rep(&pc, &nv, &tf, &epf, &sqf, 0U, PUMP_WLVL_ON_CONSEC);
    assert(pc.pump_on && pc.fill_hist.track_active);
    assert(pump_ctrl_on_mqtt(&pc, 242000UL, ep + 240UL, 3U, sqf++, ep + 240UL));
    pump_ctrl_poll(&pc, &nv, 242000UL, true, true, ep + 240UL);
    assert(pc.pump_on && pc.fill_hist.track_active);
    tf = 478000UL; epf = ep + 476UL;
    feed_mqtt_rep(&pc, &nv, &tf, &epf, &sqf, 5U, PUMP_WLVL_OFF_CONSEC);
    assert(!pc.pump_on && !pc.fill_hist.track_active);
    assert(pump_ctrl_consume_fill_hist_dirty(&pc));
    assert(pc.fill_hist.count == 1U && pc.fill_hist.total_count == 1U);

    pump_fill_log_entry_t logs[PUMP_FILL_LOG_CAP]{};
    assert(pump_ctrl_get_fill_logs(&pc, logs, PUMP_FILL_LOG_CAP) == 1U);
    assert(logs[0].start_epoch_s == (ep + 8UL) && logs[0].end_epoch_s == epf &&
           logs[0].run_reason == RUN_REASON_AUTO_LOW);

    // 2. Manual start at level 0 -> hits 4x level 5, continues running -> logs once!
    pump_ctrl_set_op_mode(&pc, &nv, OP_MODE_MANUAL, 500000UL, ep + 498UL);
    assert(pump_ctrl_on_mqtt(&pc, 501000UL, ep + 499UL, 0U, sqf++, ep + 499UL));
    assert(pump_ctrl_request_start(&pc, &nv, false, 502000UL, ep + 500UL));
    tf = 1098000UL; epf = ep + 1096UL; sqf = 30UL;
    feed_mqtt_rep(&pc, &nv, &tf, &epf, &sqf, 5U, PUMP_WLVL_OFF_CONSEC);
    assert(pc.pump_on && pc.fill_hist.count == 2U && !pc.fill_hist.track_active);
    pump_ctrl_poll(&pc, &nv, tf + 4000UL, true, true, epf + 4UL);
    assert(pc.fill_hist.count == 2U); // Staying ON past level 5 never double-logs!
    assert(pump_ctrl_request_stop(&pc, &nv, tf + 8000UL, epf + 8UL));

    // 3. Partial run (0 -> 3 -> user stop) & non-0 start (1 -> 5) MUST NOT log
    tf += 9000UL; epf += 9UL;
    assert(pump_ctrl_on_mqtt(&pc, tf, epf, 0U, sqf++, epf));
    assert(pump_ctrl_request_start(&pc, &nv, true, tf + 1000UL, epf + 1UL));
    assert(pump_ctrl_on_mqtt(&pc, tf + 80000UL, epf + 80UL, 3U, sqf++, epf + 80UL));
    assert(pump_ctrl_request_stop(&pc, &nv, tf + 81000UL, epf + 81UL));
    assert(pc.fill_hist.count == 2U);
    assert(pump_ctrl_on_mqtt(&pc, tf + 90000UL, epf + 90UL, 1U, sqf++, epf + 90UL));
    assert(pump_ctrl_request_start(&pc, &nv, true, tf + 91000UL, epf + 91UL));
    tf += 91000UL; epf += 91UL;
    feed_mqtt_rep(&pc, &nv, &tf, &epf, &sqf, 5U, PUMP_WLVL_OFF_CONSEC);
    assert(pc.fill_hist.count == 2U);
    assert(pump_ctrl_request_stop(&pc, &nv, tf + 1000UL, epf + 1UL));

    // 4. Fill starting at 23:55 IST and completing at 00:05 IST resets old logs at 12 AM IST
    uint32_t ep_2355 = kDayStartUtc + 86100UL;
    uint32_t ep_0005 = kDayStartUtc + 86700UL;
    pump_ctrl_set_op_mode(&pc, &nv, OP_MODE_AUTO, 1500000UL, ep_2355);
    tf = 1497000UL; epf = static_cast<uint32_t>(ep_2355 - 4U); sqf = 40UL;
    feed_mqtt_rep(&pc, &nv, &tf, &epf, &sqf, 0U, PUMP_WLVL_ON_CONSEC);
    assert(pc.pump_on);
    tf = 2097000UL; epf = static_cast<uint32_t>(ep_0005 - 4U); sqf = 50UL;
    feed_mqtt_rep(&pc, &nv, &tf, &epf, &sqf, 5U, PUMP_WLVL_OFF_CONSEC);
    assert(pc.fill_hist.day_id == pump_ctrl_local_day_id(ep_0005, nullptr));
    assert(pc.fill_hist.count == 1U && pc.fill_hist.total_count == 1U);
    assert(pump_ctrl_get_fill_logs(&pc, logs, PUMP_FILL_LOG_CAP) == 1U);
    assert(logs[0].duration_s == 612U && logs[0].start_epoch_s == ep_2355 &&
           logs[0].end_epoch_s == epf);

    // 5. Fill ring capacity (18 completions -> 16 stored, fits MQTT_FILL_PAYLOAD_MAX cleanly)
    uint32_t t_ms = 2200000UL;
    uint32_t t_ep = ep_0005 + 100UL;
    uint32_t seq = 20UL;
    for (uint8_t k = 0U; k < 17U; k++) {
        t_ms += 10000UL; t_ep += 10UL;
        feed_mqtt_rep(&pc, &nv, &t_ms, &t_ep, &seq, 0U, PUMP_WLVL_ON_CONSEC);
        t_ms += 60000UL; t_ep += 60UL;
        feed_mqtt_rep(&pc, &nv, &t_ms, &t_ep, &seq, 5U, PUMP_WLVL_OFF_CONSEC);
    }
    assert(pc.fill_hist.count == PUMP_FILL_LOG_CAP && pc.fill_hist.total_count == 18U);
    char fbuf[MQTT_FILL_PAYLOAD_MAX];
    size_t fn = mqtt_format_fill_history_jsonl(fbuf, sizeof(fbuf), &pc, true, t_ep, t_ms);
    assert(fn > 100U && fn < MQTT_FILL_PAYLOAD_MAX && fbuf[fn - 1U] == '\n');
    assert(strstr(fbuf, "\"cnt\":16,\"tot\":18,\"lck\":0,\"max\":16") != nullptr);

    // 6. Lockout events recorded alongside fills, reset at midnight, and 16 worst-case lockouts fit buffer
    nv_store_test_reset();
    nv_store_init(&nv);
    pump_ctrl_init(&pc, &nv, OP_MODE_AUTO, 1000UL);
    uint32_t ep7 = kDayStartUtc + 7UL * 3600UL;
    assert(pump_ctrl_on_mqtt(&pc, 5000UL, ep7, 2U, 100UL, ep7));
    pump_ctrl_poll(&pc, &nv, 5000UL, true, true, ep7);
    assert(pump_ctrl_on_mqtt(&pc, 5000UL + PUMP_FILL_CHECK_MS - 1000UL, ep7 + 299UL, 2U, 101UL, ep7 + 299UL));
    pump_ctrl_poll(&pc, &nv, 5000UL + PUMP_FILL_CHECK_MS, true, true, ep7 + 300UL);
    assert(pc.fault == PUMP_FAULT_NO_FILL_5M && pc.fill_hist.lockout_count == 1U &&
           pc.fill_hist.total_count == 0U && pc.fill_hist.count == 1U);
    assert(pump_ctrl_consume_fill_hist_dirty(&pc));
    fn = mqtt_format_fill_history_jsonl(fbuf, sizeof(fbuf), &pc, true, ep7 + 300UL, 5000UL + PUMP_FILL_CHECK_MS);
    assert(fn > 80U && fn < MQTT_FILL_PAYLOAD_MAX);
    assert(strstr(fbuf, "\"tp\":\"lockout\"") != nullptr && strstr(fbuf, "\"flt\":\"no_fill_5m\"") != nullptr &&
           strstr(fbuf, "\"rsn\":\"schedule\"") != nullptr && strstr(fbuf, "\"lck\":1") != nullptr);

    // Midnight rollover resets lockout_count too
    uint32_t ep_next_day = kDayStartUtc + 86400UL + 60UL;
    pump_ctrl_poll(&pc, &nv, 5000UL + PUMP_FILL_CHECK_MS + 1000UL, true, true, ep_next_day);
    assert(pc.fill_hist.count == 0U && pc.fill_hist.lockout_count == 0U && pc.fill_hist.total_count == 0U);
    assert(pc.fill_hist.day_id == pump_ctrl_local_day_id(ep_next_day, nullptr));

    // Late NTP sync backfills active.st and marks fill_hist dirty once
    nv_store_test_reset();
    nv_store_init(&nv);
    pump_ctrl_init(&pc, &nv, OP_MODE_AUTO, 1000UL);
    assert(pump_ctrl_on_mqtt(&pc, 2000UL, 0UL, 0U, 102UL, 0UL));
    assert(pump_ctrl_on_mqtt(&pc, 6000UL, 0UL, 0U, 103UL, 0UL));
    pump_ctrl_poll(&pc, &nv, 6000UL, true, false, 0UL);
    assert(pc.pump_on && pc.fill_hist.track_active && pc.fill_hist.track_start_epoch_s == 0UL);
    (void)pump_ctrl_consume_fill_hist_dirty(&pc);
    assert(pump_ctrl_on_mqtt(&pc, 16000UL, ep7 + 10UL, 0U, 104UL, ep7 + 10UL));
    pump_ctrl_poll(&pc, &nv, 16000UL, true, true, ep7 + 10UL);
    assert(pc.fill_hist.track_start_epoch_s == ep7 && pump_ctrl_consume_fill_hist_dirty(&pc));

    // 16 worst-case lockout entries fit cleanly inside MQTT_FILL_PAYLOAD_MAX
    for (uint8_t k = 0U; k < PUMP_FILL_LOG_CAP; k++) {
        pump_fill_log_entry_t le{};
        le.start_epoch_s = static_cast<uint32_t>(ep_next_day + static_cast<uint32_t>(k) * 2000U);
        le.end_epoch_s   = le.start_epoch_s + 1800UL;
        le.duration_s    = 1800U;
        le.run_reason    = RUN_REASON_SCHEDULE;
        le.flags = PUMP_FILL_FLAG_VALID | PUMP_FILL_FLAG_EPOCH_SYNC | PUMP_FILL_FLAG_LOCKOUT |
                   static_cast<uint8_t>(PUMP_FAULT_TIMEOUT_30M << PUMP_FILL_FAULT_SHIFT);
        pc.fill_hist.entries[k] = le;
    }
    pc.fill_hist.count = PUMP_FILL_LOG_CAP;
    pc.fill_hist.lockout_count = PUMP_FILL_LOG_CAP;
    fn = mqtt_format_fill_history_jsonl(fbuf, sizeof(fbuf), &pc, true, ep_next_day + 40000UL, 500000UL);
    assert(fn > 1000U && fn < MQTT_FILL_PAYLOAD_MAX && fbuf[fn - 1U] == '\n');

    // A2-04: Starting and aborting a 0->5 fill sets fill_hist.dirty so active banner pushes live
    nv_store_test_reset();
    nv_store_init(&nv);
    pump_ctrl_init(&pc, &nv, OP_MODE_MANUAL, 1000UL);
    assert(pump_ctrl_on_mqtt(&pc, 2000UL, ep7, 0U, 200UL, ep7));
    assert(!pump_ctrl_consume_fill_hist_dirty(&pc));
    assert(pump_ctrl_request_start(&pc, &nv, true, 2100UL, ep7 + 1UL));
    assert(pc.fill_hist.track_active && pump_ctrl_consume_fill_hist_dirty(&pc));
    assert(pump_ctrl_request_stop(&pc, &nv, 3000UL, ep7 + 2UL));
    assert(!pc.fill_hist.track_active && pump_ctrl_consume_fill_hist_dirty(&pc));

    // Report7 checklist: NTP-unsynced lockout clears EPOCH_SYNC and emits st:0, en:0, flt
    nv_store_test_reset();
    nv_store_init(&nv);
    pump_ctrl_init(&pc, &nv, OP_MODE_AUTO, 1000UL);
    assert(pump_ctrl_on_mqtt(&pc, 2000UL, 0UL, 0U, 201UL, 0UL));
    assert(pump_ctrl_on_mqtt(&pc, 6000UL, 0UL, 0U, 202UL, 0UL));
    pump_ctrl_poll(&pc, &nv, 6000UL, true, false, 0UL);
    assert(pump_ctrl_on_mqtt(&pc, 6000UL + PUMP_FILL_CHECK_MS - 1000UL, 0UL, 0U, 203UL, 0UL));
    pump_ctrl_poll(&pc, &nv, 6000UL + PUMP_FILL_CHECK_MS, true, false, 0UL);
    assert(pc.fill_hist.lockout_count == 1U && pc.fill_hist.count == 1U);
    assert((pc.fill_hist.entries[0].flags & PUMP_FILL_FLAG_EPOCH_SYNC) == 0U);
    fn = mqtt_format_fill_history_jsonl(fbuf, sizeof(fbuf), &pc, false, 0UL, 6000UL + PUMP_FILL_CHECK_MS);
    assert(fn > 50U && strstr(fbuf, "\"st\":0,\"en\":0,\"dur\":300") != nullptr &&
           strstr(fbuf, "\"flt\":\"no_fill_5m\"") != nullptr);

    // A2-02: Tight buffer boundary (n_logs == 0) must return 0 cleanly without 4 B overrun under ASan
    nv_store_test_reset();
    nv_store_init(&nv);
    pump_ctrl_init(&pc, &nv, OP_MODE_AUTO, 1000UL);
    for (size_t cap = 64U; cap <= 80U; cap++) {
        char tiny[84];
        memset(tiny, 'Z', sizeof(tiny));
        size_t wn = mqtt_format_fill_history_jsonl(tiny, cap, &pc, true, ep7, 5000UL);
        if (wn > 0U) {
            assert(wn < cap && tiny[wn] == '\0' && tiny[cap] == 'Z');
        }
    }

    // Async Wi-Fi ping & WLVD diagnostic packet tests + A2-01 hello_acked clear on 3x misses
    assert(wifi_us_to_0p1ms(1350UL) == 14U && espnow_us_to_0p1ms(2860UL) == 29U);
    espnow_diag_pkt_t dp{}, dp_out{};
    espnow_pack_diag(&dp, ESPNOW_DIAG_PONG, ESPNOW_ROLE_PUMP_ID, 99UL, 29U);
    assert(espnow_unpack_diag(reinterpret_cast<const uint8_t *>(&dp), sizeof(dp), &dp_out));
    assert(dp_out.kind == ESPNOW_DIAG_PONG && dp_out.token == 99UL &&
           dp_out.peer_rtt_0p1ms == 29U);

    espnow_rx_t rx_miss{};
    rx_miss.hello_acked = true;
    rx_miss.rtt_valid = true;
    rx_miss.rtt_0p1ms = 24U;
    espnow_rx_record_ping_miss(&rx_miss);
    espnow_rx_record_ping_miss(&rx_miss);
    assert(rx_miss.hello_acked && rx_miss.rtt_valid && rx_miss.ping_miss_streak == 2U);
    espnow_rx_record_ping_miss(&rx_miss);
    assert(!rx_miss.hello_acked && !rx_miss.rtt_valid && rx_miss.ping_miss_streak == 3U);
}

static void test_consecutive_debouncing_mqtt_espnow_and_ulvl(void) {
    nv_store_test_reset();
    nv_store_t nv;
    nv_store_init(&nv);
    pump_ctrl_t pc;
    pump_ctrl_init(&pc, &nv, OP_MODE_AUTO, 1000UL);
    uint32_t ep = kDayStartUtc + 3600UL; // 01:00 IST

    // 1. Single glitch 0 -> 1 -> 0 must NOT start pump
    assert(pump_ctrl_on_mqtt(&pc, 2000UL, ep, 0U, 1UL, ep));
    pump_ctrl_poll(&pc, &nv, 2000UL, true, true, ep);
    assert(!pc.pump_on && pc.wlvl_trk.on_streak == 1U);
    assert(pump_ctrl_on_mqtt(&pc, 6000UL, ep + 4UL, 1U, 2UL, ep + 4UL));
    assert(pc.wlvl_trk.on_streak == 0U);
    assert(pump_ctrl_on_mqtt(&pc, 10000UL, ep + 8UL, 0U, 3UL, ep + 8UL));
    pump_ctrl_poll(&pc, &nv, 10000UL, true, true, ep + 8UL);
    assert(!pc.pump_on && pc.wlvl_trk.on_streak == 1U);

    // 2. Null wlvl frame resets streak; ulvl tracks independently without interfering
    watlvl_rx_t rx_null{};
    const char *j_null = "{\"ep\":1796239812,\"wlvl\":null,\"ulvl\":0,\"mm\":1200,\"seq\":4}";
    assert(mqtt_parse_watlvl_frame(reinterpret_cast<const uint8_t *>(j_null), strlen(j_null), &rx_null));
    assert(!rx_null.has_wlvl && rx_null.has_ulvl && rx_null.ulvl == 0U && rx_null.seq == 4UL);
    assert(!pump_ctrl_on_mqtt_frame(&pc, 14000UL, ep + 12UL, &rx_null));
    assert(pc.wlvl_trk.on_streak == 0U && pc.ulvl_trk.on_streak == 1U);

    // 3. Same-seq promotion (ESP-NOW seq=5 arrives before MQTT seq=5): MUST NOT double-count!
    watlvl_espnow_pkt_t epkt{};
    espnow_pack_watlvl(&epkt, 5UL, ep + 16UL, 0U, false, true, true, 0U);
    assert(pump_ctrl_on_espnow(&pc, 30000UL, ep + 16UL, &epkt));
    assert(pc.wlvl_trk.on_streak == 1U && pc.ulvl_trk.on_streak == 2U);
    watlvl_rx_t rx5 = { true, 0U, true, 0U, 5UL, static_cast<uint32_t>(ep + 16UL) };
    assert(pump_ctrl_on_mqtt_frame(&pc, 30050UL, ep + 16UL, &rx5)); // Promotes to MQTT only
    pump_ctrl_poll(&pc, &nv, 30050UL, true, true, ep + 16UL);
    assert(pc.active_src == LVL_SRC_MQTT && pc.wlvl_trk.on_streak == 1U && !pc.pump_on);

    // 4. Failover from MQTT (seq=5) to ESP-NOW (seq=6) completes 2 consecutive 0s -> Auto ON
    espnow_pack_watlvl(&epkt, 6UL, ep + 30UL, 0U, false, true, true, 0U);
    assert(pump_ctrl_on_espnow(&pc, 44000UL, ep + 30UL, &epkt));
    pump_ctrl_poll(&pc, &nv, 44000UL, false, true, ep + 30UL);
    assert(pc.pump_on && pc.run_reason == RUN_REASON_AUTO_LOW && pc.wlvl_trk.on_streak == 2U);

    // 5. Auto OFF requires 4 consecutive 5s across ESP-NOW/MQTT; 5,5,5,4 resets streak
    espnow_pack_watlvl(&epkt, 7UL, ep + 34UL, 5U, false, true, true, 5U);
    assert(pump_ctrl_on_espnow(&pc, 48000UL, ep + 34UL, &epkt));
    espnow_pack_watlvl(&epkt, 8UL, ep + 38UL, 5U, false, true, true, 5U);
    assert(pump_ctrl_on_espnow(&pc, 52000UL, ep + 38UL, &epkt));
    espnow_pack_watlvl(&epkt, 9UL, ep + 42UL, 5U, false, true, true, 5U);
    assert(pump_ctrl_on_espnow(&pc, 56000UL, ep + 42UL, &epkt));
    pump_ctrl_poll(&pc, &nv, 56000UL, false, true, ep + 42UL);
    assert(pc.pump_on && pc.wlvl_trk.off_streak == 3U);
    assert(pump_ctrl_on_mqtt(&pc, 60000UL, ep + 46UL, 4U, 10UL, ep + 46UL));
    assert(pc.wlvl_trk.off_streak == 0U && pc.pump_on);

    uint32_t t = 60000UL, e = ep + 46UL, sq = 11UL;
    feed_mqtt_rep(&pc, &nv, &t, &e, &sq, 5U, PUMP_WLVL_OFF_CONSEC - 1U);
    assert(pc.pump_on);
    feed_mqtt_rep(&pc, &nv, &t, &e, &sq, 5U, 1U);
    assert(!pc.pump_on && pc.wlvl_trk.off_streak == PUMP_WLVL_OFF_CONSEC);

    // 6. After > 20 s hold timeout resets trackers, delayed < 30 s MQTT with same seq re-seeds cleanly
    t += WATLVL_HOLD_TIMEOUT_MS + 1000UL;
    e += (WATLVL_HOLD_TIMEOUT_MS / 1000UL) + 1UL;
    pump_ctrl_poll(&pc, &nv, t, false, true, e);
    assert(!pc.lvl_valid && !pc.wlvl_trk.valid && !pc.ulvl_trk.valid);
    espnow_pack_watlvl(&epkt, sq, e, 2U, false, true, true, 2U);
    assert(pump_ctrl_on_espnow(&pc, t, e, &epkt));
    assert(pc.lvl_valid && pc.wlvl_trk.valid && pc.active_src == LVL_SRC_ESPNOW);
    t += WATLVL_HOLD_TIMEOUT_MS + 1000UL;
    e += (WATLVL_HOLD_TIMEOUT_MS / 1000UL) + 1UL;
    pump_ctrl_poll(&pc, &nv, t, false, true, e);
    assert(!pc.lvl_valid && !pc.wlvl_trk.valid && !pc.ulvl_trk.valid);
    watlvl_rx_t rx_reseed = { true, 2U, true, 2U, sq, e };
    assert(pump_ctrl_on_mqtt_frame(&pc, t + 50UL, e, &rx_reseed));
    assert(pc.lvl_valid && pc.wlvl_trk.valid && pc.active_src == LVL_SRC_MQTT);
}

static void test_dual_relay_sequencer(void) {
    nv_store_test_reset();
    nv_store_t nv;
    nv_store_init(&nv);
    pump_ctrl_t pc;
    // Start near uint32_t rollover to verify unsigned wraparound across 2 s / 3 s delays
    uint32_t t = 0xFFFFFA00UL;
    uint32_t ep = kDayStartUtc + 3600UL;
    pump_ctrl_init(&pc, &nv, OP_MODE_MANUAL, t);
    assert(pc.relay_seq == RELAY_SEQ_OFF && !pc.mech_relay_on && !pc.ssr_on);
    assert(!pump_ctrl_relays_active(&pc));

    // 1. Pump ON: Mech Relay closes immediately, SSR waits full 2000 ms across uint32_t rollover
    assert(pump_ctrl_on_mqtt(&pc, t, ep, 1U, 1UL, ep));
    assert(pump_ctrl_request_start(&pc, &nv, true, t, ep));
    pump_ctrl_poll(&pc, &nv, t, true, true, ep);
    assert(pc.relay_seq == RELAY_SEQ_STARTING && pc.mech_relay_on && !pc.ssr_on);
    assert(pump_ctrl_relays_active(&pc));

    pump_ctrl_poll(&pc, &nv, t + PUMP_RELAY_ON_DELAY_MS - 1UL, true, true, ep + 1UL);
    assert(pc.relay_seq == RELAY_SEQ_STARTING && pc.mech_relay_on && !pc.ssr_on);

    pump_ctrl_poll(&pc, &nv, t + PUMP_RELAY_ON_DELAY_MS, true, true, ep + 2UL);
    assert(pc.relay_seq == RELAY_SEQ_ON && pc.mech_relay_on && pc.ssr_on);

    // 2. Pump OFF: SSR opens immediately, Mech Relay waits full 3000 ms
    uint32_t t_off = t + PUMP_RELAY_ON_DELAY_MS + 5000UL;
    assert(pump_ctrl_request_stop(&pc, &nv, t_off, ep + 7UL));
    pump_ctrl_poll(&pc, &nv, t_off, true, true, ep + 7UL);
    assert(pc.relay_seq == RELAY_SEQ_STOPPING && !pc.ssr_on && pc.mech_relay_on);
    assert(pump_ctrl_relays_active(&pc));

    pump_ctrl_poll(&pc, &nv, t_off + PUMP_RELAY_OFF_DELAY_MS - 1UL, true, true, ep + 9UL);
    assert(pc.relay_seq == RELAY_SEQ_STOPPING && !pc.ssr_on && pc.mech_relay_on);

    pump_ctrl_poll(&pc, &nv, t_off + PUMP_RELAY_OFF_DELAY_MS, true, true, ep + 10UL);
    assert(pc.relay_seq == RELAY_SEQ_OFF && !pc.ssr_on && !pc.mech_relay_on);
    assert(!pump_ctrl_relays_active(&pc));

    // 3. Interrupted STARTING -> STOP immediately opens mech relay (SSR never conducted)
    uint32_t t3 = t_off + 10000UL;
    assert(pump_ctrl_request_start(&pc, &nv, true, t3, ep + 20UL));
    pump_ctrl_poll(&pc, &nv, t3, true, true, ep + 20UL);
    assert(pc.relay_seq == RELAY_SEQ_STARTING && pc.mech_relay_on && !pc.ssr_on);
    assert(pump_ctrl_request_stop(&pc, &nv, t3 + 500UL, ep + 20UL));
    pump_ctrl_poll(&pc, &nv, t3 + 500UL, true, true, ep + 20UL);
    assert(pc.relay_seq == RELAY_SEQ_OFF && !pc.mech_relay_on && !pc.ssr_on);

    // 4. Interrupted STOPPING -> START keeps mech relay closed without chatter, waits fresh 2 s
    uint32_t t4 = t3 + 2000UL;
    assert(pump_ctrl_request_start(&pc, &nv, true, t4, ep + 22UL));
    pump_ctrl_poll(&pc, &nv, t4, true, true, ep + 22UL);
    pump_ctrl_poll(&pc, &nv, t4 + PUMP_RELAY_ON_DELAY_MS, true, true, ep + 24UL);
    assert(pc.relay_seq == RELAY_SEQ_ON);
    assert(pump_ctrl_request_stop(&pc, &nv, t4 + 4000UL, ep + 26UL));
    pump_ctrl_poll(&pc, &nv, t4 + 4000UL, true, true, ep + 26UL);
    assert(pc.relay_seq == RELAY_SEQ_STOPPING);
    assert(pump_ctrl_request_start(&pc, &nv, true, t4 + 5000UL, ep + 27UL));
    pump_ctrl_poll(&pc, &nv, t4 + 5000UL, true, true, ep + 27UL);
    assert(pc.relay_seq == RELAY_SEQ_STARTING && pc.mech_relay_on && !pc.ssr_on);
    pump_ctrl_poll(&pc, &nv, t4 + 5000UL + PUMP_RELAY_ON_DELAY_MS, true, true, ep + 29UL);
    assert(pc.relay_seq == RELAY_SEQ_ON && pc.mech_relay_on && pc.ssr_on);

    // 5. Safety fault during ON must still complete STOPPING -> OFF even while locked out!
    uint32_t t_flt = t4 + 5000UL + PUMP_MAX_RUN_MS;
    pump_ctrl_poll(&pc, &nv, t_flt, true, true, ep + 1830UL);
    assert(pc.fault == PUMP_FAULT_TIMEOUT_30M && pc.relay_seq == RELAY_SEQ_STOPPING &&
           !pc.ssr_on && pc.mech_relay_on);
    pump_ctrl_poll(&pc, &nv, t_flt + PUMP_RELAY_OFF_DELAY_MS, true, true, ep + 1833UL);
    assert(pc.fault == PUMP_FAULT_TIMEOUT_30M && pc.relay_seq == RELAY_SEQ_OFF &&
           !pc.ssr_on && !pc.mech_relay_on);

    // 6. OTA force-off clears both outputs immediately
    assert(pump_ctrl_ack_fault(&pc, &nv, t_flt + 4000UL));
    assert(pump_ctrl_request_start(&pc, &nv, true, t_flt + 5000UL, ep + 1835UL));
    pump_ctrl_poll(&pc, &nv, t_flt + 5000UL, true, true, ep + 1835UL);
    pump_ctrl_poll(&pc, &nv, t_flt + 5000UL + PUMP_RELAY_ON_DELAY_MS, true, true, ep + 1837UL);
    assert(pc.relay_seq == RELAY_SEQ_ON);
    pump_ctrl_force_off(&pc, &nv, t_flt + 8000UL, ep + 1838UL);
    assert(!pc.pump_on && pc.relay_seq == RELAY_SEQ_OFF && !pc.ssr_on && !pc.mech_relay_on);

    // 7. Phase 2 deep audit regressions:
    // 7a. Fault ACK resets on_streak so Auto-Low requires 2 fresh 0s instead of instant surprise start
    nv_store_test_reset();
    nv_store_init(&nv);
    pump_ctrl_init(&pc, &nv, OP_MODE_AUTO, 1000UL);
    uint32_t tf = 2000UL, ef = ep, sqf = 1UL;
    feed_mqtt_rep(&pc, &nv, &tf, &ef, &sqf, 0U, PUMP_WLVL_ON_CONSEC);
    assert(pc.pump_on);
    assert(pump_ctrl_on_mqtt(&pc, tf + PUMP_FILL_CHECK_MS - 1000UL, ef + 299UL, 0U, sqf++, ef + 299UL));
    pump_ctrl_poll(&pc, &nv, tf + PUMP_FILL_CHECK_MS, true, true, ef + 300UL);
    assert(pc.fault == PUMP_FAULT_NO_FILL_5M && pc.wlvl_trk.on_streak >= 2U);
    assert(pump_ctrl_ack_fault(&pc, &nv, tf + PUMP_FILL_CHECK_MS + 100UL));
    assert(pc.wlvl_trk.on_streak == 0U);
    pump_ctrl_poll(&pc, &nv, tf + PUMP_FILL_CHECK_MS + 200UL, true, true, ef + 301UL);
    assert(!pc.pump_on); // Must NOT instantly fire before 2 fresh readings

    // 7b. Unsynced fault backfills fault_until_epoch when NTP syncs (survives power cycle)
    nv_store_test_reset();
    nv_store_init(&nv);
    pump_ctrl_init(&pc, &nv, OP_MODE_AUTO, 1000UL);
    assert(pump_ctrl_on_mqtt(&pc, 2000UL, 0UL, 0U, 1UL, 0UL));
    assert(pump_ctrl_on_mqtt(&pc, 6000UL, 0UL, 0U, 2UL, 0UL));
    pump_ctrl_poll(&pc, &nv, 6000UL, true, false, 0UL);
    assert(pump_ctrl_on_mqtt(&pc, 6000UL + PUMP_FILL_CHECK_MS - 1000UL, 0UL, 0U, 3UL, 0UL));
    pump_ctrl_poll(&pc, &nv, 6000UL + PUMP_FILL_CHECK_MS, true, false, 0UL);
    assert(pc.fault == PUMP_FAULT_NO_FILL_5M && pc.fault_until_epoch == 0UL);
    pump_ctrl_poll(&pc, &nv, 6000UL + PUMP_FILL_CHECK_MS + 60000UL, true, true, ep + 60UL);
    assert(pc.fault_until_epoch == (ep + 60UL + (PUMP_FAULT_LOCKOUT_MS / 1000UL) - 60UL));
    assert(nv.live.fault_until_epoch == pc.fault_until_epoch);

    // 7c. Freshly rebooted ESP-07 sending seq=1 after last_seq=5 with newer epoch accepted
    nv_store_test_reset();
    nv_store_init(&nv);
    pump_ctrl_init(&pc, &nv, OP_MODE_AUTO, 1000UL);
    assert(pump_ctrl_on_mqtt(&pc, 2000UL, ep, 3U, 5UL, ep));
    assert(!pump_ctrl_on_mqtt(&pc, 3000UL, ep + 1UL, 3U, 1UL, ep));      // Same epoch -> dup dropped
    assert(pump_ctrl_on_mqtt(&pc, 8000UL, ep + 6UL, 2U, 1UL, ep + 6UL)); // Newer epoch -> accepted!
    assert(pc.level == 2U && pc.last_seq == 1UL);

    // 7d. nv_store rejects day_id == 0; eval_daily_schedule rejects invalid epoch < MIN_VALID_EPOCH
    assert(!nv_store_mark_sched_start(&nv, 0UL, 0x01U));
    assert(!nv_store_mark_sched_done(&nv, 0UL, 0x01U));
    pump_ctrl_poll(&pc, &nv, 9000UL, true, true, 50000UL);
    assert(!pc.pump_on);

    // 7e. INA3221 negative 2's complement shunt extraction & status_led rollover safety
    assert(ina3221_raw_shunt_to_0p01mv(static_cast<int16_t>(0xFFF8U)) == (INA3221_INVERT_SHUNT ? 4 : -4));
    assert(ina3221_raw_shunt_to_0p01mv(static_cast<int16_t>(0x8000U)) == (INA3221_INVERT_SHUNT ? 16380 : -16384));
    status_led_t sled{};
    assert(status_led_eval(&sled, 0xFFFFFFF0UL, true, false, true));
    assert(status_led_eval(&sled, 0x00000010UL, true, false, false));
    assert(!status_led_eval(&sled, 0x00000030UL, true, false, false));

    // 7f. Link-loss during scheduled fill re-arms recovery_pending (zero orphaned flash state across midnight)
    nv_store_test_reset();
    nv_store_init(&nv);
    pump_ctrl_init(&pc, &nv, OP_MODE_AUTO, 1000UL);
    uint32_t ep_21 = kDayStartUtc + 21UL * 3600UL;
    assert(pump_ctrl_on_mqtt(&pc, 2000UL, ep_21, 2U, 1UL, ep_21));
    pump_ctrl_poll(&pc, &nv, 2000UL, true, true, ep_21);
    assert(pc.pump_on && pc.run_reason == RUN_REASON_SCHEDULE && nv.live.run_in_progress == 1U);
    // Link silent > 20 s -> STOP_LINK_LOSS re-arms recovery_pending with preserved slot mask
    pump_ctrl_poll(&pc, &nv, 2000UL + WATLVL_HOLD_TIMEOUT_MS + 1000UL, false, true, ep_21 + 21UL);
    assert(!pc.pump_on && pc.recovery_pending && pc.active_sched_mask == 0x07U);
    // Link returns next morning at 00:05 IST with tank already full (4x lvl=5) -> clears NV cleanly
    uint32_t ep_m = kDayStartUtc + 86700UL;
    uint32_t tm = 30000UL, sqm = 10UL;
    feed_mqtt_rep(&pc, &nv, &tm, &ep_m, &sqm, 5U, PUMP_WLVL_OFF_CONSEC);
    assert(!pc.pump_on && !pc.recovery_pending && nv.live.run_in_progress == 0U);

    // 8. Deep-audit regressions:
    // 8a. ON -> STOPPING -> STARTING -> STOP enforces remaining 3 s cooldown (zero hot mech-relay break)
    nv_store_test_reset();
    nv_store_init(&nv);
    pump_ctrl_init(&pc, &nv, OP_MODE_MANUAL, 1000UL);
    assert(pump_ctrl_request_start(&pc, &nv, true, 1000UL, ep_m));
    pump_ctrl_poll(&pc, &nv, 1000UL, true, true, ep_m);
    pump_ctrl_poll(&pc, &nv, 1000UL + PUMP_RELAY_ON_DELAY_MS, true, true, ep_m + 2U);
    assert(pc.relay_seq == RELAY_SEQ_ON && pc.ssr_on && pc.mech_relay_on);
    uint32_t t_s0 = 5000UL;
    assert(pump_ctrl_request_stop(&pc, &nv, t_s0, ep_m + 4U));
    pump_ctrl_poll(&pc, &nv, t_s0, true, true, ep_m + 4U);
    assert(pc.relay_seq == RELAY_SEQ_STOPPING && !pc.ssr_on && pc.mech_relay_on);
    assert(pump_ctrl_request_start(&pc, &nv, true, t_s0 + 5UL, ep_m + 4U));
    pump_ctrl_poll(&pc, &nv, t_s0 + 5UL, true, true, ep_m + 4U);
    assert(pc.relay_seq == RELAY_SEQ_STARTING && !pc.ssr_on && pc.mech_relay_on);
    assert(pump_ctrl_request_stop(&pc, &nv, t_s0 + 10UL, ep_m + 4U));
    pump_ctrl_poll(&pc, &nv, t_s0 + 10UL, true, true, ep_m + 4U);
    assert(pc.relay_seq == RELAY_SEQ_STOPPING && !pc.ssr_on && pc.mech_relay_on);
    pump_ctrl_poll(&pc, &nv, t_s0 + PUMP_RELAY_OFF_DELAY_MS - 1UL, true, true, ep_m + 7U);
    assert(pc.relay_seq == RELAY_SEQ_STOPPING && pc.mech_relay_on);
    pump_ctrl_poll(&pc, &nv, t_s0 + PUMP_RELAY_OFF_DELAY_MS, true, true, ep_m + 7U);
    assert(pc.relay_seq == RELAY_SEQ_OFF && !pc.mech_relay_on && !pc.ssr_on);

    // 8b. UINT32_MAX epoch wraparound immunity in is_msg_stale & is_rebooted_sender
    nv_store_test_reset();
    nv_store_init(&nv);
    pump_ctrl_init(&pc, &nv, OP_MODE_AUTO, 1000UL);
    assert(pump_ctrl_on_mqtt(&pc, 2000UL, 0UL, 2U, 10UL, 0xFFFFFFFFU));
    assert(!pump_ctrl_on_mqtt(&pc, 6000UL, 0UL, 3U, 9UL, ep_m));
    assert(pc.dup_drops == 1U);

    // 8c. Backward 1-day SNTP jitter across midnight IST preserves fill history
    nv_store_test_reset();
    nv_store_init(&nv);
    pump_ctrl_init(&pc, &nv, OP_MODE_AUTO, 1000UL);
    uint32_t ep_mid = kDayStartUtc + 86401U;
    tm = 2000UL; sqm = 1UL;
    feed_mqtt_rep(&pc, &nv, &tm, &ep_mid, &sqm, 0U, PUMP_WLVL_ON_CONSEC);
    assert(pc.pump_on);
    tm += 10000UL; ep_mid += 10U;
    feed_mqtt_rep(&pc, &nv, &tm, &ep_mid, &sqm, 5U, PUMP_WLVL_OFF_CONSEC);
    assert(pc.fill_hist.count == 1U && pc.fill_hist.total_count == 1U);
    pump_ctrl_poll(&pc, &nv, tm + 1000UL, true, true, kDayStartUtc + 86398U);
    assert(pc.fill_hist.count == 1U && pc.fill_hist.total_count == 1U);

    // 8d. Adversarial JSON smuggling, unbalanced braces & key/value confusion on /cmd & /watlvl
    const char *pc_s1 = "{\"cmd\":\"pump_on\"} junk {}";
    const char *pc_s2 = "{\"a\":1}}{\"cmd\":\"pump_on\"}";
    const char *pc_s3 = "{\"cmd\":\"pump_on\",\"x\":\"unclosed}";
    const char *pc_s4 = "{\"note\":\"cmd\":\"pump_on\"}";
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>(pc_s1), strlen(pc_s1)) == PUMP_CMD_NONE);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>(pc_s2), strlen(pc_s2)) == PUMP_CMD_NONE);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>(pc_s3), strlen(pc_s3)) == PUMP_CMD_NONE);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>(pc_s4), strlen(pc_s4)) == PUMP_CMD_NONE);
    watlvl_rx_t wrx{};
    const char *w_s1 = "{\"note\":\"wlvl\":0,\"seq\":1}";
    const char *w_s2 = "{\"wlvl\":0,\"seq\":1} trailing {}";
    assert(!mqtt_parse_watlvl_frame(reinterpret_cast<const uint8_t *>(w_s1), strlen(w_s1), &wrx));
    assert(!mqtt_parse_watlvl_frame(reinterpret_cast<const uint8_t *>(w_s2), strlen(w_s2), &wrx));

    // 8e. pump_ctrl_local_day_id fast 32-bit path & Y2106 64-bit fallback
    uint32_t sod = 0U;
    uint32_t d_hi = pump_ctrl_local_day_id(0xFFFFFFFFU, &sod);
    assert(d_hi == static_cast<uint32_t>((0xFFFFFFFFULL + static_cast<uint64_t>(SCHEDULE_TZ_OFFSET_S)) / 86400ULL));
    assert(sod == static_cast<uint32_t>((0xFFFFFFFFULL + static_cast<uint64_t>(SCHEDULE_TZ_OFFSET_S)) % 86400ULL));
}

static void test_adversarial_fuzz(void) {
    uint32_t seed = 0x51A7BEEFUL;
    uint8_t buf[180];
    input_mgr_t in;
    input_mgr_init(&in, 0UL);
    ina3221_mgr_t ina;
    ina3221_mgr_init(&ina, 0UL);

    for (uint32_t i = 0UL; i < 50000UL; i++) {
        seed = static_cast<uint32_t>(seed * 1664525U + 1013904223U);
        size_t n = static_cast<size_t>(seed % sizeof(buf));
        for (size_t j = 0U; j < n; j++) {
            seed = static_cast<uint32_t>(seed * 1664525U + 1013904223U);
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
    test_phase2_safety_and_universal_fill_regressions();
    test_daily_fill_history_and_midnight_reset();
    test_consecutive_debouncing_mqtt_espnow_and_ulvl();
    test_dual_relay_sequencer();
    test_adversarial_fuzz();
    printf("ALL PUMP CONTROLLER UNIT & ADVERSARIAL TESTS PASSED\n");
    return 0;
}
