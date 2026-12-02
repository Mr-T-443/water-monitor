#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "espnow_rx.h"
#include "level_arbiter.h"
#include "mqtt_mgr.h"
#include "ota_mgr.h"
#include "status_led.h"
#include "wifi_mgr.h"

static void test_mqtt_parsers_and_outbox(void) {
    assert(strcmp(DEVICE_HOSTNAME, "node_pump_controller") == 0);
    assert(strcmp(MQTT_TOPIC_WATLVL, "water_monitor/node_water_monitor/watlvl") == 0);
    assert(strcmp(MQTT_TOPIC_TELEMETRY, "water_monitor/node_pump_controller/telemetry") == 0);
    assert(strcmp(MQTT_TOPIC_CMD, "water_monitor/node_pump_controller/cmd") == 0);

    const uint8_t zero_mac[6] = { 0U, 0U, 0U, 0U, 0U, 0U };
    assert(!espnow_mac_is_configured(zero_mac));
    const uint8_t peer_mac[6] = ESPNOW_PEER_MAC;
    assert(espnow_mac_is_configured(peer_mac));

    uint8_t lvl = 99U;
    uint32_t seq = 0UL;
    uint32_t ep = 0UL;
    const char *msg = "{\"ep\":1795292700,\"wlvl\":4,\"ulvl\":null,\"mm\":350}\n";
    assert(mqtt_parse_watlvl_payload(reinterpret_cast<const uint8_t *>(msg),
                                     strlen(msg), &lvl, &seq, &ep));
    assert(lvl == 4U && seq == 0UL && ep == 1795292700UL);

    const char *msg_null = "{\"ep\":1795292704,\"wlvl\":null,\"ulvl\":null,\"mm\":350}\n";
    assert(!mqtt_parse_watlvl_payload(reinterpret_cast<const uint8_t *>(msg_null),
                                      strlen(msg_null), &lvl, &seq, &ep));

    const char *msg_seq = "{\"lvl\":4,\"seq\":77,\"ep\":1795292700}\n";
    assert(mqtt_parse_watlvl_payload(reinterpret_cast<const uint8_t *>(msg_seq),
                                     strlen(msg_seq), &lvl, &seq, &ep));
    assert(lvl == 4U && seq == 77UL && ep == 1795292700UL);

    const char *bad_lvl = "{\"lvl\":6,\"seq\":78}\n";
    assert(!mqtt_parse_watlvl_payload(reinterpret_cast<const uint8_t *>(bad_lvl),
                                      strlen(bad_lvl), &lvl, &seq, &ep));

    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"pump_on\"}"), 17U) == PUMP_CMD_PUMP_ON);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"pump_off\"}"), 18U) == PUMP_CMD_PUMP_OFF);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"pump_auto\"}"), 19U) == PUMP_CMD_AUTO);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"re" "boot\"}"), 16U) == PUMP_CMD_REBOOT);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"cmd\":\"bad\"}"), 13U) == PUMP_CMD_NONE);
    assert(mqtt_parse_cmd_payload(reinterpret_cast<const uint8_t *>("{\"note\":\"{\\\"cmd\\\":\\\"pump_on\\\"}\"}"), 31U) == PUMP_CMD_NONE);

    mqtt_mgr_t mgr;
    mqtt_mgr_init(&mgr);
    assert(mqtt_mgr_enqueue_telemetry(&mgr, "{\"up\":1}\n", 9U));
    assert(mqtt_mgr_enqueue_telemetry(&mgr, "{\"up\":2}\n", 9U));
    assert(mqtt_mgr_enqueue_telemetry(&mgr, "{\"up\":3}\n", 9U));
    assert(mgr.tel_outbox.count == MQTT_TEL_OUTBOX_SLOTS);
    assert(mgr.tel_outbox.dropped == 1U);
    const mqtt_tel_slot_t *head = mqtt_tel_outbox_peek(&mgr.tel_outbox);
    assert(head != nullptr && strcmp(head->payload, "{\"up\":2}\n") == 0);
}

static void test_priority_switching_dedup_and_pump_fsm(void) {
    level_arbiter_t arb;
    level_arbiter_init(&arb, 1000UL);
    assert(!arb.valid);
    assert(!arb.pump_on);
    assert(arb.active_src == LVL_SRC_NONE);

    // 1. MQTT primary update (level 1 = 20% -> auto pump ON)
    uint32_t ep = 1795292700UL;
    assert(level_arbiter_on_mqtt(&arb, 2000UL, ep, 1U, 10UL, ep));
    level_arbiter_poll(&arb, 2000UL, true);
    assert(arb.valid && arb.level == 1U && arb.active_src == LVL_SRC_MQTT);
    assert(arb.pump_on);

    // 2. Duplicate MQTT seq rejected
    assert(!level_arbiter_on_mqtt(&arb, 3000UL, ep, 4U, 10UL, ep));
    assert(arb.dup_drops == 1U);
    assert(arb.level == 1U);

    // 3. Stale retained MQTT packet (> 30 s old) rejected
    assert(!level_arbiter_on_mqtt(&arb, 3500UL, ep + 100UL, 5U, 11UL, ep));
    assert(arb.stale_drops == 1U);
    assert(arb.level == 1U);

    // 4. ESP-NOW ignored while MQTT is healthy
    watlvl_espnow_pkt_t pkt;
    espnow_pack_watlvl(&pkt, 11UL, ep, 3U, false);
    assert(!level_arbiter_on_espnow(&arb, 4000UL, ep, &pkt));
    assert(arb.espnow_ignored_mqtt == 1U);
    assert(arb.active_src == LVL_SRC_MQTT);

    // 5. MQTT disconnects / times out (> 12 s) -> ESP-NOW fallback activates
    level_arbiter_poll(&arb, 15000UL, false);
    assert(arb.active_src == LVL_SRC_NONE);
    espnow_pack_watlvl(&pkt, 12UL, ep + 13UL, 3U, false);
    assert(level_arbiter_on_espnow(&arb, 15100UL, ep + 13UL, &pkt));
    level_arbiter_poll(&arb, 15100UL, false);
    assert(arb.valid && arb.level == 3U && arb.active_src == LVL_SRC_ESPNOW);
    assert(arb.pump_on); // Hysteresis holds pump ON until level >= 5

    // 6. Duplicate ESP-NOW seq rejected
    assert(!level_arbiter_on_espnow(&arb, 16000UL, ep + 14UL, &pkt));
    assert(arb.dup_drops == 2U);

    // 7. MQTT recovers -> immediately takes back priority & stops pump at level 5 (Full)
    assert(level_arbiter_on_mqtt(&arb, 17000UL, ep + 15UL, 5U, 13UL, ep + 15UL));
    level_arbiter_poll(&arb, 17000UL, true);
    assert(arb.active_src == LVL_SRC_MQTT);
    assert(arb.level == 5U);
    assert(!arb.pump_on);

    // 8. Total comms loss (> 20 s) -> fail-closed safe state
    level_arbiter_set_mode(&arb, PUMP_MODE_MANUAL_ON, 18000UL);
    level_arbiter_poll(&arb, 18000UL, true);
    assert(!arb.pump_on); // Blocked because tank is full (level 5)
    level_arbiter_poll(&arb, 40000UL, false);
    assert(!arb.valid);
    assert(arb.active_src == LVL_SRC_NONE);
}

static void test_adversarial_fuzz(void) {
    uint32_t seed = 0x51A7BEEFUL;
    uint8_t buf[180];
    for (uint32_t i = 0; i < 50000UL; i++) {
        seed = seed * 1664525UL + 1013904223UL;
        size_t n = (size_t)(seed % sizeof(buf));
        for (size_t j = 0; j < n; j++) {
            seed = seed * 1664525UL + 1013904223UL;
            buf[j] = (uint8_t)(seed >> 24);
        }
        uint8_t lvl = 0U;
        uint32_t seq = 0UL;
        uint32_t ep = 0UL;
        (void)mqtt_parse_watlvl_payload(buf, n, &lvl, &seq, &ep);
        (void)mqtt_parse_cmd_payload(buf, n);
        watlvl_espnow_pkt_t pkt;
        (void)espnow_unpack_watlvl(buf, n, &pkt);
    }
}

int main(void) {
    test_mqtt_parsers_and_outbox();
    test_priority_switching_dedup_and_pump_fsm();
    test_adversarial_fuzz();
    printf("ALL PUMP CONTROLLER UNIT & ADVERSARIAL TESTS PASSED\n");
    return 0;
}
