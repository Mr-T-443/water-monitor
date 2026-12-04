#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "espnow_link.h"
#include "leo_uart.h"
#include "mqtt_mgr.h"
#include "ota_mgr.h"
#include "status_led.h"
#include "tds_mgr.h"
#include "wifi_mgr.h"

static void feed_str(leo_uart_t *ctx, const char *s, uint32_t now_ms) {
    while (*s) {
        (void)leo_uart_feed_byte(ctx, *s++, now_ms);
    }
}

static bool eval_esp_reboot(uint64_t uptime_ms, bool ota_busy, bool uart_tx_busy) {
    if (ota_busy || uart_tx_busy) return false;
    return (uptime_ms / 1000ULL) >= (uint64_t)ESP_REBOOT_UPTIME_S;
}

static void test_wifi_backoff_and_intervals(void) {
    assert(wifi_next_backoff_ms(0UL) == WIFI_RECONNECT_MIN_MS);
    assert(wifi_next_backoff_ms(WIFI_RECONNECT_MIN_MS) == 2000UL);
    assert(wifi_next_backoff_ms(15000UL) == WIFI_RECONNECT_MAX_MS);
    assert(wifi_next_backoff_ms(WIFI_RECONNECT_MAX_MS) == WIFI_RECONNECT_MAX_MS);
    assert(wifi_next_backoff_ms(UINT32_MAX) == WIFI_RECONNECT_MAX_MS);
    assert(NTP_SYNC_INTERVAL_MS == 3600000UL);
    assert(NTP_RETRY_UNSYNCED_MS == 60000UL);
    assert(MQTT_STATUS_INTERVAL_MS == 4000UL);
    assert(ESP_REBOOT_UPTIME_S == 604800UL);

    uint64_t seven_days_ms = (uint64_t)ESP_REBOOT_UPTIME_S * 1000ULL;
    assert(!eval_esp_reboot(seven_days_ms - 1ULL, false, false));
    assert(eval_esp_reboot(seven_days_ms, false, false));
    assert(!eval_esp_reboot(seven_days_ms + 5000ULL, true, false));
    assert(!eval_esp_reboot(seven_days_ms + 5000ULL, false, true));
}

static void test_watlvl_extraction_and_espnow_packet(void) {
    leo_uart_t ctx;
    leo_uart_state_init(&ctx);

    watlvl_sample_t s;
    const char *f0 = "{\"ep\":1,\"probes\":{\"adc\":[1020,1021,1022,1022,1023]},\"usonic\":{\"mm\":null}}\n";
    const char *f3 = "{\"ep\":2,\"probes\":{\"adc\":[300,305,310,1021,1022]},\"usonic\":{\"mm\":[412,410,405,418]}}\n";
    const char *f_hyst = "{\"ep\":3,\"probes\":{\"adc\":[300,305,850,1021,1022]},\"usonic\":{\"mm\":[390,400,385,410]}}\n";
    const char *f_anom = "{\"ep\":4,\"probes\":{\"adc\":[300,950,310,320,1022]},\"usonic\":{\"mm\":[380,382,375,390]}}\n";
    const char *f_heal = "{\"ep\":5,\"probes\":{\"adc\":[300,310,315,320,1022]},\"usonic\":{\"mm\":null}}\n";
    const char *f5 = "{\"ep\":6,\"probes\":{\"adc\":[280,285,290,295,300]},\"usonic\":{\"mm\":[120,121,119,122]}}\n";
    const char *fnull = "{\"ep\":7,\"probes\":{\"adc\":[null,null,null,null,null]},\"usonic\":{\"mm\":null}}\n";
    const char *f_bad = "{\"ep\":8,\"probes\":{\"adc\":[300,1024,310,320,330]}}\n";

    assert(leo_uart_extract_watlvl(&ctx, f0, (uint16_t)strlen(f0), &s) && s.has_wlvl && s.wlvl == 0U && !s.has_mm);
    assert(leo_uart_extract_watlvl(&ctx, f3, (uint16_t)strlen(f3), &s) && s.has_wlvl && s.wlvl == 3U && s.has_mm && s.mm == 412U);
    // Schmitt hysteresis: P3 at 850 (between 820 and 880) remains wet -> wlvl still 3
    assert(leo_uart_extract_watlvl(&ctx, f_hyst, (uint16_t)strlen(f_hyst), &s) && s.has_wlvl && s.wlvl == 3U && s.has_mm && s.mm == 390U);
    // Impossible wet-above-dry anomaly (P2 dry while P3/P4 wet): wlvl -> null while mm stays valid
    assert(leo_uart_extract_watlvl(&ctx, f_anom, (uint16_t)strlen(f_anom), &s) && !s.has_wlvl && s.has_mm && s.mm == 380U);
    // Self-heals immediately once probes become contiguous again
    assert(leo_uart_extract_watlvl(&ctx, f_heal, (uint16_t)strlen(f_heal), &s) && s.has_wlvl && s.wlvl == 4U && !s.has_mm);
    assert(leo_uart_extract_watlvl(&ctx, f5, (uint16_t)strlen(f5), &s) && s.has_wlvl && s.wlvl == 5U && s.has_mm && s.mm == 120U);
    assert(leo_uart_extract_watlvl(&ctx, fnull, (uint16_t)strlen(fnull), &s) && !s.has_wlvl && !s.has_mm);
    assert(!leo_uart_extract_watlvl(&ctx, f_bad, (uint16_t)strlen(f_bad), &s));

    // ESP-NOW link verification state helper
    espnow_tx_t en;
    memset(&en, 0, sizeof(en));
    assert(!espnow_tx_link_up(&en, 5000UL));
    en.configured = true; en.ready = true; en.peer_added = true;
    en.link_alive = true; en.last_ack_ms = 4000UL;
    assert(espnow_tx_link_up(&en, 5000UL));
    assert(!espnow_tx_link_up(&en, 4000UL + ESPNOW_LINK_STALE_MS + 1UL));

    // Default ESP-NOW peer MAC must be blank (all zeros)
    const uint8_t default_mac[6] = ESPNOW_PEER_MAC;
    assert(!espnow_mac_is_configured(default_mac));
    const uint8_t valid_mac[6] = {0xAA, 0xBB, 0xCC, 0x11, 0x22, 0x33};
    assert(espnow_mac_is_configured(valid_mac));

    // Pack and unpack 16-byte ESP-NOW fallback frame with CRC-16
    watlvl_espnow_pkt_t pkt;
    espnow_pack_watlvl(&pkt, 42UL, 1795292700UL, 4U, false);
    assert(sizeof(pkt) == 16U);

    watlvl_espnow_pkt_t decoded;
    memset(&decoded, 0, sizeof(decoded));
    assert(espnow_unpack_watlvl(reinterpret_cast<const uint8_t *>(&pkt), sizeof(pkt), &decoded));
    assert(decoded.seq == 42UL);
    assert(decoded.epoch_s == 1795292700UL);
    assert(decoded.level == 4U);
    assert(decoded.flags == 0U);

    // Corrupt single byte -> CRC check must fail
    uint8_t raw[sizeof(pkt)];
    memcpy(raw, &pkt, sizeof(pkt));
    raw[8] ^= 0x01U;
    assert(!espnow_unpack_watlvl(raw, sizeof(raw), &decoded));

    // Additive ulvl + nullable wlvl ESP-NOW packet encoding & validation
    watlvl_espnow_pkt_t u_pkt{};
    espnow_pack_watlvl(&u_pkt, 77UL, 1796200000UL, 0U, true, false, true, 4U);
    assert((u_pkt.flags & ESPNOW_FLAG_WLVL_NULL) != 0U &&
           (u_pkt.flags & ESPNOW_FLAG_ULVL_OK) != 0U &&
           (u_pkt.flags & ESPNOW_FLAG_MQTT_OK) != 0U);
    assert(espnow_unpack_watlvl(reinterpret_cast<const uint8_t *>(&u_pkt), sizeof(u_pkt), &decoded));
    assert(((decoded.flags & ESPNOW_ULVL_MASK) >> ESPNOW_ULVL_SHIFT) == 4U);

    // Reject packet when both WLVL_NULL is set AND ULVL_OK is unset
    watlvl_espnow_pkt_t bad_empty = u_pkt;
    bad_empty.flags = static_cast<uint8_t>(ESPNOW_FLAG_WLVL_NULL);
    bad_empty.crc16 = espnow_crc16(reinterpret_cast<const uint8_t *>(&bad_empty),
                                   sizeof(bad_empty) - sizeof(bad_empty.crc16));
    assert(!espnow_unpack_watlvl(reinterpret_cast<const uint8_t *>(&bad_empty), sizeof(bad_empty), &decoded));

    // Reject packet when ULVL value in flags bits [5:3] > 5
    watlvl_espnow_pkt_t bad_ulvl = u_pkt;
    bad_ulvl.flags = static_cast<uint8_t>(ESPNOW_FLAG_WLVL_NULL | ESPNOW_FLAG_ULVL_OK | (6U << ESPNOW_ULVL_SHIFT));
    bad_ulvl.crc16 = espnow_crc16(reinterpret_cast<const uint8_t *>(&bad_ulvl),
                                  sizeof(bad_ulvl) - sizeof(bad_ulvl.crc16));
    assert(!espnow_unpack_watlvl(reinterpret_cast<const uint8_t *>(&bad_ulvl), sizeof(bad_ulvl), &decoded));
}

static void test_mqtt_failover_and_isolated_outboxes(void) {
    assert(strcmp(DEVICE_HOSTNAME, "node_water_monitor") == 0);
    assert(strcmp(MQTT_TOPIC_LEONARDO, "water_monitor/node_water_monitor/leonardo") == 0);
    assert(strcmp(MQTT_TOPIC_WATLVL, "water_monitor/node_water_monitor/watlvl") == 0);
    assert(strcmp(MQTT_TOPIC_ESP8266, "water_monitor/node_water_monitor/esp8266") == 0);
    assert(strcmp(mqtt_broker_host(0U), MQTT_BROKER_1) == 0);
    assert(strcmp(mqtt_broker_host(1U), MQTT_BROKER_2) == 0);
    assert(strcmp(mqtt_broker_host(2U), MQTT_BROKER_3) == 0);
    assert(mqtt_next_broker_idx(0U) == 1U);
    assert(mqtt_next_broker_idx(1U) == 2U);
    assert(mqtt_next_broker_idx(2U) == 0U);

    assert(mqtt_next_backoff_ms(0UL) == MQTT_RECONNECT_MIN_MS);
    assert(mqtt_next_backoff_ms(MQTT_RECONNECT_MIN_MS) == 2000UL);
    assert(mqtt_next_backoff_ms(MQTT_RECONNECT_MAX_MS) == MQTT_RECONNECT_MAX_MS);

    uint32_t ip_be = 0U;
    assert(mqtt_parse_ipv4_literal("192.168.1.1", &ip_be));
    assert(ip_be == 0x0101A8C0UL);
    assert(!mqtt_parse_ipv4_literal("mqtt.lan", &ip_be));
    assert(!mqtt_parse_ipv4_literal("192.168.1.999", &ip_be));
    assert(!mqtt_parse_ipv4_literal("192.168.1", &ip_be));

    const uint8_t rbt_msg[] = "{\"cmd\":\"re" "boot\"}";
    const uint8_t rbt_ws[]  = " { \"cmd\" : \"re" "boot\" } ";
    const uint8_t rbt_trap[] = "{\"note\":\"{\\\"cmd\\\":\\\"re" "boot\\\"}\"}";
    assert(mqtt_payload_has_reboot_cmd(rbt_msg, sizeof(rbt_msg) - 1U));
    assert(mqtt_payload_has_reboot_cmd(rbt_ws, sizeof(rbt_ws) - 1U));
    assert(!mqtt_payload_has_reboot_cmd(rbt_trap, sizeof(rbt_trap) - 1U));
    assert(!mqtt_payload_has_reboot_cmd((const uint8_t *)"{\"cmd\":\"noop\"}", 14U));
    assert(!mqtt_payload_has_reboot_cmd((const uint8_t *)"{\"note\":\"re" "boot\"}", 17U));
    assert(!mqtt_payload_has_reboot_cmd((const uint8_t *)"{\"re" "boot\":true}", 15U));

    const uint8_t rbt_esp[] = "{\"cmd\":\"re" "boot_esp\"}";
    const uint8_t rbt_all[] = " { \"cmd\" : \"re" "boot_all\" } ";
    assert(mqtt_payload_has_reboot_esp_cmd(rbt_esp, sizeof(rbt_esp) - 1U));
    assert(!mqtt_payload_has_reboot_esp_cmd(rbt_msg, sizeof(rbt_msg) - 1U));
    assert(!mqtt_payload_has_reboot_esp_cmd(rbt_all, sizeof(rbt_all) - 1U));
    assert(mqtt_payload_has_reboot_all_cmd(rbt_all, sizeof(rbt_all) - 1U));
    assert(!mqtt_payload_has_reboot_all_cmd(rbt_msg, sizeof(rbt_msg) - 1U));
    assert(!mqtt_payload_has_reboot_all_cmd(rbt_esp, sizeof(rbt_esp) - 1U));

    uint16_t cal_ppm = 0U;
    bool cal_has_t = false;
    int16_t cal_t = 0;
    const char *tds1 = "{\"cmd\":\"tds_cal\",\"ppm\":420,\"t\":26.75}";
    assert(mqtt_parse_tds_cal_cmd(reinterpret_cast<const uint8_t *>(tds1),
                                  strlen(tds1), &cal_ppm, &cal_has_t, &cal_t));
    assert(cal_ppm == 420U && cal_has_t && cal_t == 2675);
    const char *tds2 = "{\"cmd\":\"tds_cal\",\"ppm\":510}";
    assert(mqtt_parse_tds_cal_cmd(reinterpret_cast<const uint8_t *>(tds2),
                                  strlen(tds2), &cal_ppm, &cal_has_t, &cal_t));
    assert(cal_ppm == 510U && !cal_has_t);
    const char *tds_clr = "{\"cmd\":\"tds_cal\",\"ppm\":0}";
    assert(mqtt_parse_tds_cal_cmd(reinterpret_cast<const uint8_t *>(tds_clr),
                                  strlen(tds_clr), &cal_ppm, &cal_has_t, &cal_t));
    assert(cal_ppm == 0U && !cal_has_t);
    const char *tds_bad = "{\"cmd\":\"tds_cal\",\"ppm\":420,\"t\":75.0}";
    assert(!mqtt_parse_tds_cal_cmd(reinterpret_cast<const uint8_t *>(tds_bad),
                                   strlen(tds_bad), &cal_ppm, &cal_has_t, &cal_t));

    // Verify independent JSONL outbox isolation across Leonardo, /watlvl, and ESP8266 streams
    mqtt_mgr_t mgr;
    mqtt_mgr_init(&mgr);
    watlvl_sample_t wl_sample = { true, 3U, false, 0U, true, 412U };
    assert(mqtt_mgr_enqueue_watlvl(&mgr, &wl_sample, 1795292700UL) == 1UL);
    assert(mgr.watlvl_outbox.count == 1U);
    const mqtt_watlvl_slot_t *wl_head = mqtt_watlvl_outbox_peek(&mgr.watlvl_outbox);
    assert(wl_head != nullptr &&
           strcmp(wl_head->payload, "{\"ep\":1795292700,\"wlvl\":3,\"ulvl\":null,\"mm\":412,\"seq\":1}\n") == 0);
    watlvl_sample_t wl_anom = { false, 0U, false, 0U, false, 0U };
    assert(mqtt_mgr_enqueue_watlvl(&mgr, &wl_anom, 1795292704UL) == 2UL);
    mqtt_watlvl_outbox_pop(&mgr.watlvl_outbox);
    wl_head = mqtt_watlvl_outbox_peek(&mgr.watlvl_outbox);
    assert(wl_head != nullptr &&
           strcmp(wl_head->payload, "{\"ep\":1795292704,\"wlvl\":null,\"ulvl\":null,\"mm\":null,\"seq\":2}\n") == 0);

    const char *esp_sample =
        "{\"ep\":1795292700,\"host\":\"node_water_monitor.local\",\"ip\":\"192.168.1.42\",\"rssi\":-54,"
        "\"up\":3604,\"mem\":[39808,42112],\"el\":1}\n";
    assert(mqtt_mgr_enqueue_esp8266(&mgr, esp_sample, (uint16_t)strlen(esp_sample)));

    char msg[32];
    for (uint8_t i = 0; i < MQTT_LEO_OUTBOX_SLOTS + 2U; i++) {
        int n = snprintf(msg, sizeof(msg), "{\"seq\":%u}\n", (unsigned int)i);
        assert(mqtt_mgr_enqueue_leonardo(&mgr, msg, (uint16_t)n));
    }
    assert(mgr.leo_outbox.count == MQTT_LEO_OUTBOX_SLOTS);
    assert(mgr.leo_outbox.dropped == 2U);
    assert(mgr.watlvl_outbox.count == 1U);
    assert(mgr.watlvl_outbox.dropped == 0U);
    assert(mgr.esp_outbox.count == 1U);
    assert(mgr.esp_outbox.dropped == 0U);

    const mqtt_leo_slot_t *leo_head = mqtt_leo_outbox_peek(&mgr.leo_outbox);
    assert(leo_head != nullptr && strcmp(leo_head->payload, "{\"seq\":2}\n") == 0);
    mqtt_leo_outbox_pop(&mgr.leo_outbox);
    leo_head = mqtt_leo_outbox_peek(&mgr.leo_outbox);
    assert(leo_head != nullptr && strcmp(leo_head->payload, "{\"seq\":3}\n") == 0);

    const mqtt_esp_slot_t *esp_head = mqtt_esp_outbox_peek(&mgr.esp_outbox);
    assert(esp_head != nullptr && strcmp(esp_head->payload, esp_sample) == 0);
}

static void test_leo_uart_rx_and_tx(void) {
    leo_uart_t ctx;
    leo_uart_state_init(&ctx);

    feed_str(&ctx, "\r\n ets Jan  8 2013,rst cause:2\r\n", 1000UL);
    assert(ctx.frames_ok == 0U);
    assert(ctx.frames_bad == 1U);

    assert(!leo_uart_feed_byte(&ctx, '{', 2000UL));
    assert(!leo_uart_feed_byte(&ctx, '\0', 2000UL));
    assert(!leo_uart_feed_byte(&ctx, '}', 2000UL));
    assert(!leo_uart_feed_byte(&ctx, '\n', 2000UL));
    assert(ctx.frames_ok == 0U);
    assert(ctx.frames_bad == 2U);

    const char *sample =
        "{\"ep\":1795292700,\"sht40\":{\"t\":[24.35,23.80,22.10,25.40],\"rh\":[51.20,50.95,48.00,55.10]},"
        "\"bmp280\":{\"t\":[24.42,23.90,22.18,25.48],\"p\":[987.42,987.00,985.80,988.90],\"alt\":[218.5,220.0,206.0,232.4]},"
        "\"ds18b20\":{\"water\":{\"t\":[26.69,26.69,26.69,26.69]},\"28729046000000b6\":{\"t\":[28.69,28.69,28.69,28.69]},"
        "\"288d4ac0000000d3\":{\"t\":[27.75,27.72,27.69,27.75]},\"28a3035500000011\":{\"t\":[29.13,29.13,29.13,29.13]},"
        "\"28a4045500000022\":{\"t\":[30.00,30.00,30.00,30.00]},\"28a5055500000033\":{\"t\":[20.00,20.00,20.00,20.00]}},"
        "\"ina3221\":{\"24v\":{\"v\":24.104,\"i\":420.4,\"w\":10.130,\"sv\":42.04},"
        "\"5v\":{\"v\":4.984,\"i\":80.0,\"w\":0.398,\"sv\":8.00},\"3.3v\":{\"v\":3.344,\"i\":77.0,\"w\":0.257,\"sv\":7.70}},"
        "\"probes\":{\"adc\":[300,300,300,1023,1023],\"v\":[1.466,1.466,1.466,5.000,5.000],\"r\":[450,480,510,null,null],\"tds\":null},"
        "\"rain\":{\"adc\":512,\"v\":2.502},\"usonic\":{\"mm\":[1250,1250,1200,1300]},\"cpu\":[27,27,25,30],\"up\":12,\"rbt\":604788,\"mem\":[2277,283]}\n";
    size_t slen = strlen(sample);
    for (size_t i = 0; i + 1U < slen; i++) {
        assert(!leo_uart_feed_byte(&ctx, sample[i], 5000UL));
    }
    assert(leo_uart_feed_byte(&ctx, sample[slen - 1U], 5000UL));
    assert(ctx.frames_ok == 1U);
    assert(ctx.last_frame_len == slen);
    assert(strcmp(ctx.rx_line, sample) == 0);

    char tx[32];
    uint32_t t0 = 0xFFFFFFF0UL;
    assert(leo_uart_next_tx(&ctx, t0, true, 1795292700UL, false, tx, sizeof(tx)) > 0U);
    assert(strcmp(tx, "{\"ep\":1795292700}\n") == 0);
    assert(leo_uart_next_tx(&ctx, t0 + 2000UL, true, 1795292702UL, false, tx, sizeof(tx)) == 0U);

    leo_uart_request_reboot(&ctx);
    assert(leo_uart_has_pending_tx(&ctx));
    assert(leo_uart_next_tx(&ctx, t0 + 2500UL, true, 1795292702UL, true, tx, sizeof(tx)) == 0U);
    assert(leo_uart_next_tx(&ctx, t0 + 2600UL, true, 1795292702UL, false, tx, sizeof(tx)) > 0U);
    assert(!leo_uart_has_pending_tx(&ctx));
    assert(strcmp(tx, "{\"cmd\":\"re" "boot\"}\n") == 0);
}

static void test_status_led_and_fuzz(void) {
    status_led_t led;
    memset(&led, 0, sizeof(led));
    assert(status_led_eval(&led, STATUS_LED_WIFI_WAIT_MS, false, false, false));
    assert(!status_led_eval(&led, 5000UL, true, false, false));
    assert(status_led_eval(&led, 5010UL, true, false, true));
    assert(!status_led_eval(&led, 6000UL, true, true, false));
    assert(status_led_eval(&led, 6100UL, true, true, false));

    leo_uart_t ctx;
    leo_uart_state_init(&ctx);
    uint32_t seed = 0x9E3779B9UL;
    uint8_t fuzz_buf[64];
    for (uint32_t i = 0; i < 50000UL; i++) {
        seed = seed * 1664525U + 1013904223U;
        char c = (char)(seed >> 24);
        if ((seed & 0xFFU) == 0U) c = '\n';
        (void)leo_uart_feed_byte(&ctx, c, i);
        assert(ctx.rx_len < LEO_LINE_BUF_CAP);

        fuzz_buf[i % sizeof(fuzz_buf)] = (uint8_t)(seed >> 16);
        watlvl_sample_t fuzz_s;
        (void)leo_uart_extract_watlvl(&ctx, reinterpret_cast<const char *>(fuzz_buf),
                                      (uint16_t)(i % sizeof(fuzz_buf)), &fuzz_s);
        watlvl_espnow_pkt_t pkt;
        (void)espnow_unpack_watlvl(fuzz_buf, sizeof(pkt), &pkt);

        mqtt_cfg_patch_t fuzz_patch;
        (void)mqtt_parse_cfg_cmd(fuzz_buf, (size_t)(i % sizeof(fuzz_buf)), &fuzz_patch);
    }
}

static void test_tds_mgr_calc_and_persistence(void) {
    tds_mgr_test_reset_eeprom();
    tds_mgr_t mgr;
    tds_mgr_init(&mgr, 1000UL);
    assert(mgr.cfg.tds_k25 == ESP_CFG_TDS_K25_DEFAULT);
    assert(mgr.cfg.tds_alpha_pct10 == ESP_CFG_TDS_ALPHA_PCT10);
    assert(mgr.cfg.wet_on_adc == PROBE_WET_ON_ADC);
    assert(mgr.cfg.wet_off_adc == PROBE_WET_OFF_ADC);

    // Real 2L jug live values: 137..138 Ohm @ 25.81 C -> mean ~1615 ppm (1590/1640 meters)
    char line[MQTT_LEO_PAYLOAD_MAX];
    const char *raw_137 =
        "{\"ep\":1,\"ds18b20\":{\"water\":{\"t\":[25.81,25.81,25.81,25.81]}},"
        "\"probes\":{\"adc\":[112,76,111,112,77],\"v\":[0.5,0.4,0.5,0.5,0.4],"
        "\"r\":[137,87,95,115,92],\"ra\":[87,95,115,92],\"tds\":null}}\n";
    uint16_t len = (uint16_t)strlen(raw_137);
    memcpy(line, raw_137, len + 1U);
    tds_mgr_process_frame(&mgr, 2000UL, line, &len, (uint16_t)sizeof(line));
    assert(mgr.live_valid && mgr.live_ppm == 1621U);
    assert(strstr(line, "\"tds\":[1621,1621,1621,1621]") != nullptr);

    const char *raw_138 =
        "{\"ep\":2,\"ds18b20\":{\"water\":{\"t\":[25.81,25.81,25.81,25.81]}},"
        "\"probes\":{\"adc\":[112,76,111,112,77],\"v\":[0.5,0.4,0.5,0.5,0.4],"
        "\"r\":[138,87,95,115,92],\"tds\":null}}\n";
    len = (uint16_t)strlen(raw_138);
    memcpy(line, raw_138, len + 1U);
    tds_mgr_process_frame(&mgr, 4000UL, line, &len, (uint16_t)sizeof(line));
    assert(mgr.live_valid && mgr.live_ppm == 1609U);
    assert(strstr(line, "\"tds\":[1609,1615,1609,1621]") != nullptr);

    // Temperature compensation invariance (+10 C warm -> R drops ~1/1.2)
    uint16_t warm_ppm = tds_calc_ppm(mgr.cfg.tds_k25, 115U, 3581,
                                     mgr.cfg.tds_alpha_pct10, mgr.cfg.tds_r_lead_ohm);
    assert(warm_ppm >= 1605U && warm_ppm <= 1625U);

    // Missing water temperature or out-of-range R keeps tds as null honestly
    const char *raw_no_t =
        "{\"ep\":3,\"ds18b20\":{\"water\":{\"t\":null}},"
        "\"probes\":{\"adc\":[112,76,111,112,77],\"v\":[0.5,0.4,0.5,0.5,0.4],"
        "\"r\":[138,87,95,115,92],\"tds\":null}}\n";
    len = (uint16_t)strlen(raw_no_t);
    memcpy(line, raw_no_t, len + 1U);
    tds_mgr_process_frame(&mgr, 6000UL, line, &len, (uint16_t)sizeof(line));
    assert(strstr(line, "\"tds\":null") != nullptr);

    // 24h rollover resets min/max/avg epoch
    len = (uint16_t)strlen(raw_138);
    memcpy(line, raw_138, len + 1U);
    tds_mgr_process_frame(&mgr, TDS_STATS_DAY_MS + 2000UL, line, &len, (uint16_t)sizeof(line));
    assert(mgr.st_cnt == 1U && mgr.st_min == 1609U && mgr.st_max == 1609U);

    // Live MQTT-style recalibration persists across re-init; single-slot corrupt rolls back A/B
    assert(tds_mgr_calibrate(&mgr, 1000U, true, 2500));
    uint32_t saved_k25 = mgr.cfg.tds_k25;
    tds_mgr_t mgr2;
    tds_mgr_init(&mgr2, 100UL);
    assert(mgr2.cfg.tds_k25 == saved_k25);
    assert(tds_mgr_calibrate(&mgr2, 0U, false, 0));
    assert(mgr2.cfg.tds_k25 == 0UL);
    tds_mgr_test_corrupt_eeprom(); // Corrupts Slot 1 -> cleanly recovers Slot 0 (saved_k25)!
    tds_mgr_init(&mgr2, 200UL);
    assert(mgr2.cfg.tds_k25 == saved_k25);
    tds_mgr_test_corrupt_slot(0U);
    tds_mgr_test_corrupt_slot(1U);
    tds_mgr_init(&mgr2, 300UL);
    assert(mgr2.cfg.tds_k25 == ESP_CFG_TDS_K25_DEFAULT);
    tds_mgr_reset_defaults(&mgr2);
    assert(mgr2.cfg.tds_k25 == ESP_CFG_TDS_K25_DEFAULT);
}

static void test_runtime_cfg_and_ulvl(void) {
    tds_mgr_test_reset_eeprom();
    tds_mgr_t mgr;
    tds_mgr_init(&mgr, 100UL);

    const char *cfg_json =
        "{\"cmd\":\"cfg\",\"wet_on\":750,\"wet_off\":850,"
        "\"u_empty\":1200,\"u_full\":200,\"r_lead\":12,\"alpha\":21}";
    mqtt_cfg_patch_t patch{};
    assert(mqtt_parse_cfg_cmd(reinterpret_cast<const uint8_t *>(cfg_json),
                              strlen(cfg_json), &patch));
    assert(patch.wet_on_adc == 750U && patch.wet_off_adc == 850U);
    assert(patch.ulvl_empty_mm == 1200U && patch.ulvl_full_mm == 200U);
    assert(patch.r_lead_ohm == 12U && patch.alpha_pct10 == 21U);

    esp_runtime_cfg_t next = mgr.cfg;
    next.wet_on_adc = patch.wet_on_adc;
    next.wet_off_adc = patch.wet_off_adc;
    next.ulvl_empty_mm = patch.ulvl_empty_mm;
    next.ulvl_full_mm = patch.ulvl_full_mm;
    next.tds_r_lead_ohm = patch.r_lead_ohm;
    next.tds_alpha_pct10 = patch.alpha_pct10;
    assert(tds_mgr_apply_cfg(&mgr, &next));

    // Reject inverted thresholds
    esp_runtime_cfg_t bad = next;
    bad.wet_on_adc = 900U;
    bad.wet_off_adc = 800U;
    assert(!tds_mgr_apply_cfg(&mgr, &bad));

    const char *rst_json = "{\"cmd\":\"tds_reset\"}";
    assert(mqtt_payload_has_tds_reset_cmd(
        reinterpret_cast<const uint8_t *>(rst_json), strlen(rst_json)));

    // Dynamic wet_on/wet_off and ultrasonic ulvl 0..5 formatting
    leo_uart_t leo;
    leo_uart_state_init(&leo);
    watlvl_sample_t ws{};
    const char *f = "{\"ep\":9,\"probes\":{\"adc\":[700,860,900,900,900]},\"usonic\":{\"mm\":[700,700,700,700]}}\n";
    assert(leo_uart_extract_watlvl(&leo, f, (uint16_t)strlen(f), &ws,
                                   next.wet_on_adc, next.wet_off_adc,
                                   next.ulvl_empty_mm, next.ulvl_full_mm));
    assert(ws.has_wlvl && ws.wlvl == 1U);
    assert(ws.has_ulvl && ws.ulvl == 3U);

    char out[MQTT_WATLVL_PAYLOAD_MAX];
    size_t n = mqtt_format_watlvl_jsonl(out, sizeof(out), &ws, 7UL, 1795292700UL);
    assert(n > 0U && strcmp(out, "{\"ep\":1795292700,\"wlvl\":1,\"ulvl\":3,\"mm\":700,\"seq\":7}\n") == 0);
}

static uint8_t ds_test_crc8(const uint8_t *data, size_t len) {
    uint8_t crc = 0U;
    for (size_t i = 0U; i < len; i++) {
        uint8_t inbyte = data[i];
        for (uint8_t j = 0U; j < 8U; j++) {
            uint8_t mix = (uint8_t)((crc ^ inbyte) & 0x01U);
            crc >>= 1U;
            if (mix) crc ^= 0x8CU;
            inbyte >>= 1U;
        }
    }
    return crc;
}

static void test_wrom_mqtt_uart_and_eeprom(void) {
    uint8_t rom[8] = { 0x28U, 0xAAU, 0xBBU, 0xCCU, 0x11U, 0x22U, 0x33U, 0x00U };
    rom[7] = ds_test_crc8(rom, 7U);

    char cmd_hex[80];
    snprintf(cmd_hex, sizeof(cmd_hex),
             "{\"cmd\":\"wrom\",\"rom\":\"%02x%02x%02x%02x%02x%02x%02x%02x\"}",
             rom[0], rom[1], rom[2], rom[3], rom[4], rom[5], rom[6], rom[7]);
    bool use_def = true;
    uint8_t parsed[8] = {0};
    assert(mqtt_parse_wrom_cmd(reinterpret_cast<const uint8_t *>(cmd_hex),
                               strlen(cmd_hex), &use_def, parsed));
    assert(!use_def && memcmp(parsed, rom, 8U) == 0);

    snprintf(cmd_hex, sizeof(cmd_hex),
             "{ \"cmd\" : \"wrom\" , \"rom\" : \"%02X%02X%02X%02X%02X%02X%02X%02X\" }",
             rom[0], rom[1], rom[2], rom[3], rom[4], rom[5], rom[6], rom[7]);
    assert(mqtt_parse_wrom_cmd(reinterpret_cast<const uint8_t *>(cmd_hex),
                               strlen(cmd_hex), &use_def, parsed));
    assert(!use_def && memcmp(parsed, rom, 8U) == 0);

    const char *cmd_def = "{\"cmd\":\"wrom\",\"rom\":\"default\"}";
    assert(mqtt_parse_wrom_cmd(reinterpret_cast<const uint8_t *>(cmd_def),
                               strlen(cmd_def), &use_def, parsed));
    assert(use_def);

    const char *bad_cmds[5] = {
        "{\"cmd\":\"wrom\",\"rom\":\"28aabbcc11223300\"}", // bad CRC8
        "{\"cmd\":\"wrom\",\"rom\":\"10f3dd7800000033\"}", // wrong family
        "{\"cmd\":\"wrom\",\"rom\":\"28f3dd780000003\"}",  // short
        "{\"cmd\":\"wrom\",\"rom\":\"DEFAULT\"}",          // wrong case keyword
        "{\"cmd\":\"other\",\"rom\":\"default\"}"          // wrong cmd
    };
    for (uint8_t i = 0U; i < 5U; i++) {
        assert(!mqtt_parse_wrom_cmd(reinterpret_cast<const uint8_t *>(bad_cmds[i]),
                                    strlen(bad_cmds[i]), &use_def, parsed));
    }

    // UART TX formatting & OTA gating
    leo_uart_t leo;
    leo_uart_state_init(&leo);
    leo_uart_request_wrom(&leo, false, rom);
    assert(leo_uart_has_pending_tx(&leo));
    char tx[32];
    assert(leo_uart_next_tx(&leo, 1000UL, false, 0UL, true, tx, sizeof(tx)) == 0U);
    size_t tx_n = leo_uart_next_tx(&leo, 1100UL, false, 0UL, false, tx, sizeof(tx));
    assert(tx_n == 28U && !leo_uart_has_pending_tx(&leo));
    char expected[32];
    snprintf(expected, sizeof(expected),
             "{\"wrom\":\"%02x%02x%02x%02x%02x%02x%02x%02x\"}\n",
             rom[0], rom[1], rom[2], rom[3], rom[4], rom[5], rom[6], rom[7]);
    assert(strcmp(tx, expected) == 0);

    leo_uart_request_wrom(&leo, true, nullptr);
    tx_n = leo_uart_next_tx(&leo, 1200UL, false, 0UL, false, tx, sizeof(tx));
    assert(tx_n == 19U && strcmp(tx, "{\"wrom\":\"default\"}\n") == 0);

    // P1-09 regression: when both wrom and reboot are pending, wrom transmits first
    leo_uart_request_reboot(&leo);
    leo_uart_request_wrom(&leo, false, rom);
    tx_n = leo_uart_next_tx(&leo, 1300UL, false, 0UL, false, tx, sizeof(tx));
    assert(tx_n == 28U && strcmp(tx, expected) == 0);
    tx_n = leo_uart_next_tx(&leo, 1400UL, false, 0UL, false, tx, sizeof(tx));
    assert(strcmp(tx, "{\"cmd\":\"reboot\"}\n") == 0);

    // Flash EEPROM persistence & idempotency
    tds_mgr_test_reset_eeprom();
    tds_mgr_t mgr;
    tds_mgr_init(&mgr, 100UL);
    assert(!mgr.cfg.has_custom_wrom);

    uint8_t bad_rom[8];
    memcpy(bad_rom, rom, 8U);
    bad_rom[7] ^= 0xFFU;
    assert(!tds_mgr_set_water_rom(&mgr, false, bad_rom));
    assert(!mgr.cfg.has_custom_wrom);

    assert(tds_mgr_set_water_rom(&mgr, false, rom));
    assert(tds_mgr_set_water_rom(&mgr, false, rom)); // idempotent
    tds_mgr_t mgr2;
    tds_mgr_init(&mgr2, 200UL);
    assert(mgr2.cfg.has_custom_wrom && memcmp(mgr2.cfg.water_rom, rom, 8U) == 0);

    tds_mgr_test_corrupt_eeprom();
    tds_mgr_init(&mgr2, 300UL);
    assert(!mgr2.cfg.has_custom_wrom);

    assert(tds_mgr_set_water_rom(&mgr2, false, rom));
    assert(tds_mgr_set_water_rom(&mgr2, true, nullptr));
    tds_mgr_init(&mgr2, 400UL);
    assert(!mgr2.cfg.has_custom_wrom);
}

static void test_espnow_mac_discovery_and_persistence(void) {
    uint8_t mac[6] = {0};
    assert(espnow_parse_mac_str("a4:cf:12:34:56:78", mac));
    assert(mac[0] == 0xA4U && mac[5] == 0x78U);
    assert(espnow_parse_mac_str("A4-CF-12-34-56-78", mac));
    assert(!espnow_parse_mac_str("00:00:00:00:00:00", mac));
    assert(!espnow_parse_mac_str("ff:ff:ff:ff:ff:ff", mac));
    assert(!espnow_parse_mac_str("01:00:5e:00:00:fb", mac)); // Multicast bit rejected
    assert(!espnow_parse_mac_str("a4:cf:12:34:56", mac));

    const char *mqtt_mac = "{\"mac\":\"a4:cf:12:34:56:78\",\"ep\":1796200000}\n";
    assert(mqtt_parse_mac_payload(reinterpret_cast<const uint8_t *>(mqtt_mac),
                                  strlen(mqtt_mac), mac));
    assert(mac[0] == 0xA4U && mac[1] == 0xCFU && mac[5] == 0x78U);
    const char *bad_mac = "{\"mac\":\"ff:ff:ff:ff:ff:ff\"}\n";
    assert(!mqtt_parse_mac_payload(reinterpret_cast<const uint8_t *>(bad_mac),
                                   strlen(bad_mac), mac));

    espnow_hello_pkt_t hello{};
    espnow_pack_hello(&hello, ESPNOW_ROLE_PUMP_ID, 6U, mac);
    espnow_hello_pkt_t out{};
    assert(espnow_unpack_hello(reinterpret_cast<const uint8_t *>(&hello), sizeof(hello), &out));
    assert(out.node_role == ESPNOW_ROLE_PUMP_ID && out.channel == 6U &&
           memcmp(out.mac, mac, 6U) == 0);
    uint8_t raw[sizeof(hello)];
    memcpy(raw, &hello, sizeof(hello));
    raw[9] ^= 0x80U;
    assert(!espnow_unpack_hello(raw, sizeof(raw), &out));

    tds_mgr_test_reset_eeprom();
    tds_mgr_t mgr;
    tds_mgr_init(&mgr, 100UL);
    assert(!mgr.cfg.has_pump_mac);
    assert(tds_mgr_set_pump_mac(&mgr, mac));
    assert(!tds_mgr_set_pump_mac(&mgr, mac)); // Idempotent: skips redundant flash write

    tds_mgr_t mgr2;
    tds_mgr_init(&mgr2, 200UL);
    assert(mgr2.cfg.has_pump_mac && memcmp(mgr2.cfg.pump_mac, mac, 6U) == 0);
    tds_mgr_reset_defaults(&mgr2);
    assert(mgr2.cfg.has_pump_mac && memcmp(mgr2.cfg.pump_mac, mac, 6U) == 0);
}

static void test_phase1_and_phase3_audit_regressions(void) {
    // P1-02: null water DS18B20 MUST keep tds:null and not steal neighbor probe temp
    tds_mgr_test_reset_eeprom();
    tds_mgr_t mgr;
    tds_mgr_init(&mgr, 100UL);
    char line[MQTT_LEO_PAYLOAD_MAX];
    const char *stolen_temp_frame =
        "{\"ep\":10,\"ds18b20\":{\"water\":{\"t\":null},"
        "\"28729046000000b6\":{\"t\":[28.69,28.69,28.69,28.69]}},"
        "\"probes\":{\"adc\":[112,76,111,112,77],\"v\":[0.5,0.4,0.5,0.5,0.4],"
        "\"r\":[137,87,95,115,92],\"tds\":null}}\n";
    uint16_t flen = static_cast<uint16_t>(strlen(stolen_temp_frame));
    memcpy(line, stolen_temp_frame, flen + 1U);
    tds_mgr_process_frame(&mgr, 1000UL, line, &flen, static_cast<uint16_t>(sizeof(line)));
    assert(!mgr.live_valid && strstr(line, "\"tds\":null") != nullptr);

    // P1-03: Partial-null probes invalidate wlvl rather than holding stale wet/dry latch
    leo_uart_t leo;
    leo_uart_state_init(&leo);
    watlvl_sample_t ws{};
    const char *wet_all = "{\"ep\":1,\"probes\":{\"adc\":[300,300,300,300,1023]}}\n";
    assert(leo_uart_extract_watlvl(&leo, wet_all, static_cast<uint16_t>(strlen(wet_all)), &ws) &&
           ws.has_wlvl && ws.wlvl == 4U);
    const char *p1_null = "{\"ep\":2,\"probes\":{\"adc\":[null,1020,1020,1020,1020]}}\n";
    assert(leo_uart_extract_watlvl(&leo, p1_null, static_cast<uint16_t>(strlen(p1_null)), &ws) &&
           !ws.has_wlvl);
    const char *p5_null = "{\"ep\":3,\"probes\":{\"adc\":[300,300,300,300,null]}}\n";
    assert(leo_uart_extract_watlvl(&leo, p5_null, static_cast<uint16_t>(strlen(p5_null)), &ws) &&
           !ws.has_wlvl);

    // P1-04 & P1-18: Async timestamp skew & rollover + status_led + watlvl_seq wraparound
    espnow_tx_t en{};
    en.configured = true; en.ready = true; en.peer_added = true;
    en.link_alive = true; en.last_ack_ms = 10005UL;
    assert(espnow_tx_link_up(&en, 10000UL));
    en.last_ack_ms = 0xFFFFFFF0UL;
    assert(espnow_tx_link_up(&en, 0x00000010UL));

    status_led_t led{};
    assert(status_led_eval(&led, 0xFFFFFFF0UL, true, false, true));
    assert(status_led_eval(&led, 0x00000010UL, true, false, false));
    assert(!status_led_eval(&led, 0x00000040UL, true, false, false));

    mqtt_mgr_t mm;
    mqtt_mgr_init(&mm);
    mm.watlvl_seq = UINT32_MAX;
    ws = { true, 2U, false, 0U, false, 0U };
    assert(mqtt_mgr_enqueue_watlvl(&mm, &ws, 1796200000UL) == 1UL);

    // P1-06: Central memcmp flash no-op guard across cfg, calibrate(0), reset_defaults
    tds_mgr_test_reset_eeprom();
    tds_mgr_init(&mgr, 100UL);
    esp_runtime_cfg_t cfg = mgr.cfg;
    cfg.wet_on_adc = 760U;
    assert(tds_mgr_apply_cfg(&mgr, &cfg));
    uint32_t w0 = tds_mgr_test_flash_writes();
    assert(tds_mgr_apply_cfg(&mgr, &cfg) && tds_mgr_test_flash_writes() == w0);
    assert(tds_mgr_calibrate(&mgr, 0U, false, 0));
    uint32_t w1 = tds_mgr_test_flash_writes();
    assert(tds_mgr_calibrate(&mgr, 0U, false, 0) && tds_mgr_test_flash_writes() == w1);
    tds_mgr_reset_defaults(&mgr);
    uint32_t w2 = tds_mgr_test_flash_writes();
    tds_mgr_reset_defaults(&mgr);
    assert(tds_mgr_test_flash_writes() == w2);

    // P1-08 & P1-09: 64-bit tds_calc_ppm overflow safety & st_cnt=65535 rollover
    assert(tds_calc_ppm(850000UL, 15000U, 6000, 20U, 0U) == 33U);
    assert(tds_calc_ppm(50000000UL, 40U, -1000, 50U, 0U) == TDS_MAX_PPM);
    assert(tds_calc_ppm(449955000UL, 15000U, 8500, 50U, 0U) == TDS_MAX_PPM);
    mgr.st_cnt = UINT16_MAX;
    mgr.st_sum = 1000000UL;
    const char *good_tds =
        "{\"ep\":11,\"ds18b20\":{\"water\":{\"t\":[25.00,25.00,25.00,25.00]}},"
        "\"probes\":{\"adc\":[112,76,111,112,77],\"v\":[0.5,0.4,0.5,0.5,0.4],"
        "\"r\":[137,87,95,115,92],\"tds\":null}}\n";
    flen = static_cast<uint16_t>(strlen(good_tds));
    memcpy(line, good_tds, flen + 1U);
    tds_mgr_process_frame(&mgr, 2000UL, line, &flen, static_cast<uint16_t>(sizeof(line)));
    assert(mgr.st_cnt == 1U && mgr.live_valid);

    // P1-13, P1-16, P1-18: ULVL validation, JSON delimiter & concatenated frame rejection
    esp_runtime_cfg_t bad_u = mgr.cfg;
    bad_u.ulvl_empty_mm = 1200U; bad_u.ulvl_full_mm = 0U;
    assert(!tds_mgr_apply_cfg(&mgr, &bad_u));
    bad_u.ulvl_empty_mm = 4501U; bad_u.ulvl_full_mm = 100U;
    assert(!tds_mgr_apply_cfg(&mgr, &bad_u));

    assert(!mqtt_payload_has_reboot_cmd(reinterpret_cast<const uint8_t *>("{\"cmd\":\"re" "boot\"x}"), 17U));
    assert(!mqtt_payload_has_tds_reset_cmd(reinterpret_cast<const uint8_t *>("{\"cmd\":\"tds_reset\"1}"), 20U));
    mqtt_cfg_patch_t patch{};
    const char *bad_cfg = "{\"cmd\":\"cfg\"x,\"wet_on\":700}";
    assert(!mqtt_parse_cfg_cmd(reinterpret_cast<const uint8_t *>(bad_cfg), strlen(bad_cfg), &patch));
    uint16_t p_cal = 0U;
    const char *bad_cal = "{\"cmd\":\"tds_cal\"x,\"ppm\":500}";
    assert(!mqtt_parse_tds_cal_cmd(reinterpret_cast<const uint8_t *>(bad_cal), strlen(bad_cal),
                                   &p_cal, nullptr, nullptr));

    leo_uart_state_init(&leo);
    const char *concat = "{\"ep\":1}{\"ep\":2}\n";
    feed_str(&leo, concat, 100UL);
    assert(leo.frames_ok == 0U && leo.frames_bad == 1U);

    // Async Wi-Fi gateway ping & ESP-NOW WLVD diagnostic packet tests
    assert(wifi_us_to_0p1ms(0UL) == 0U);
    assert(wifi_us_to_0p1ms(1450UL) == 15U);
    assert(wifi_us_to_0p1ms(99999999UL) == 60000U);
    assert(espnow_us_to_0p1ms(2340UL) == 23U);

    wifi_mgr_t wm{};
    uint16_t rtt = 0U;
    assert(!wifi_mgr_gw_rtt_0p1ms(&wm, &rtt));
    wm.gw_ping_ok = true;
    wm.gw_rtt_0p1ms = 18U;
    assert(wifi_mgr_gw_rtt_0p1ms(&wm, &rtt) && rtt == 18U);

    espnow_tx_t tx{};
    assert(!espnow_tx_rtt_0p1ms(&tx, &rtt));
    tx.rtt_valid = true;
    tx.rtt_0p1ms = 26U;
    assert(espnow_tx_rtt_0p1ms(&tx, &rtt) && rtt == 26U);
    espnow_tx_record_ping_miss(&tx);
    espnow_tx_record_ping_miss(&tx);
    assert(tx.rtt_valid && tx.ping_miss_streak == 2U);
    espnow_tx_record_ping_miss(&tx);
    assert(!tx.rtt_valid && tx.ping_miss_streak == 3U);
    tx.rtt_valid = true;
    tx.rtt_0p1ms = 26U;
    tx.ping_miss_streak = 0U;

    espnow_diag_pkt_t diag{}, diag_out{};
    espnow_pack_diag(&diag, ESPNOW_DIAG_PING, ESPNOW_ROLE_MON_ID, 77UL, 24U);
    assert(sizeof(diag) == 16U);
    assert(espnow_unpack_diag(reinterpret_cast<const uint8_t *>(&diag), sizeof(diag), &diag_out));
    assert(diag_out.kind == ESPNOW_DIAG_PING && diag_out.node_role == ESPNOW_ROLE_MON_ID &&
           diag_out.token == 77UL && diag_out.peer_rtt_0p1ms == 24U);

    uint8_t diag_raw[sizeof(diag)];
    memcpy(diag_raw, &diag, sizeof(diag));
    diag_raw[10] ^= 0x01U;
    assert(!espnow_unpack_diag(diag_raw, sizeof(diag_raw), &diag_out));

    // ESP-07 median-5 ADC filter: rejects single spike and clamps > 1023
    esp_adc_filter_t af;
    esp_adc_filter_init(&af, 100UL);
    assert(esp_adc_filter_push(&af, 400U) == 400U);
    assert(esp_adc_filter_push(&af, 410U) == 410U);
    assert(esp_adc_filter_push(&af, 2000U) == 410U); // Clamped to 1023, median still 410
    assert(esp_adc_filter_push(&af, 405U) == 410U);
    assert(esp_adc_filter_push(&af, 402U) == 405U);

    const uint8_t ip[4] = {192U, 168U, 1U, 14U};
    char tel_buf[MQTT_ESP_PAYLOAD_MAX];
    esp_tel_ext_t ext = { 6U, 4U, 4U, 120UL, 2UL };
    tx.tx_ok = 88UL; tx.tx_fail = 3UL;
    size_t tn = mqtt_format_esp_telemetry_jsonl(tel_buf, sizeof(tel_buf), 1796200000UL,
                                                ip, -62, 1507UL, 42800UL, 1U, &wm, &tx, 405U, &ext);
    assert(tn > 0U && tn < MQTT_ESP_PAYLOAD_MAX && tel_buf[tn - 1U] == '\n');
    assert(strstr(tel_buf, "\"gw_ms\":1.8") != nullptr);
    assert(strstr(tel_buf, "\"en_rtt\":2.6") != nullptr);
    assert(strstr(tel_buf, "\"rbt\":603293") != nullptr);
    assert(strstr(tel_buf, "\"adc\":405") != nullptr);
    assert(strstr(tel_buf, "\"ch\":6") != nullptr && strstr(tel_buf, "\"frag\":4") != nullptr);
    assert(strstr(tel_buf, "\"rst\":4") != nullptr && strstr(tel_buf, "\"en_ok\":88") != nullptr);
    assert(strstr(tel_buf, "\"en_fail\":3") != nullptr && strstr(tel_buf, "\"leo_ok\":120") != nullptr);
    assert(strstr(tel_buf, "\"leo_bad\":2") != nullptr);

    wm.gw_ping_ok = false;
    tx.rtt_valid = false;
    tn = mqtt_format_esp_telemetry_jsonl(tel_buf, sizeof(tel_buf), 1796200000UL,
                                         ip, -62, 1507UL, 42800UL, 0U, &wm, &tx, 0U);
    assert(tn > 0U && strstr(tel_buf, "\"gw_ms\":null") != nullptr &&
           strstr(tel_buf, "\"en_rtt\":null") != nullptr &&
           strstr(tel_buf, "\"adc\":0") != nullptr);

    wm.gw_ping_ok = true; wm.gw_rtt_0p1ms = 60000U;
    tx.rtt_valid = true;  tx.rtt_0p1ms = 60000U;
    tn = mqtt_format_esp_telemetry_jsonl(tel_buf, sizeof(tel_buf), UINT32_MAX,
                                         ip, -100, UINT32_MAX, ESP_DRAM_TOTAL_BYTES, 1U, &wm, &tx, 4096U);
    assert(tn > 0U && tn < MQTT_ESP_PAYLOAD_MAX &&
           strstr(tel_buf, "\"rbt\":0") != nullptr && strstr(tel_buf, "\"adc\":1023") != nullptr);

    // Phase 1 deep audit regressions:
    // 1. RTT uint32_t overflow saturation (UINT32_MAX - 10 must saturate to 60000, not wrap to 0)
    assert(wifi_us_to_0p1ms(UINT32_MAX) == 60000U);
    assert(wifi_us_to_0p1ms(UINT32_MAX - 10U) == 60000U);
    assert(espnow_us_to_0p1ms(UINT32_MAX) == 60000U);
    assert(espnow_us_to_0p1ms(UINT32_MAX - 10U) == 60000U);

    // 2. Truncated JSON commands without closing brace must be rejected
    assert(!mqtt_payload_has_reboot_cmd(reinterpret_cast<const uint8_t *>("{\"cmd\":\"re" "boot\","), 16U));
    assert(!mqtt_parse_cfg_cmd(reinterpret_cast<const uint8_t *>("{\"cmd\":\"cfg\",\"k25\":0,"), 22U, &patch));
    assert(!mqtt_parse_tds_cal_cmd(reinterpret_cast<const uint8_t *>("{\"cmd\":\"tds_cal\",\"ppm\":500,"), 28U, &p_cal, nullptr, nullptr));
    const uint8_t nul_cmd[] = "{\"cmd\":\"re" "boot\",\0}";
    assert(!mqtt_payload_has_reboot_cmd(nul_cmd, sizeof(nul_cmd) - 1U));

    // 3. UART non-printable control & high-bit noise bytes rejected
    leo_uart_state_init(&leo);
    const char noisy[] = "{\"ep\":1234567890,\x07\"up\":1}\n";
    feed_str(&leo, noisy, 100UL);
    assert(leo.frames_ok == 0U && leo.frames_bad == 1U);

    // 4. Inverted wet_on >= wet_off rejected cleanly; tds_mgr guards *len_io >= buf_cap
    watlvl_sample_t inv_ws{};
    const char *f_ok = "{\"ep\":9,\"probes\":{\"adc\":[500,500,500,500,500]}}\n";
    assert(leo_uart_extract_watlvl(&leo, f_ok, static_cast<uint16_t>(strlen(f_ok)), &inv_ws, 900U, 800U) && !inv_ws.has_wlvl);
    uint16_t tight_len = 24U;
    char tight_buf[24];
    memset(tight_buf, 'A', sizeof(tight_buf));
    tds_mgr_process_frame(&mgr, 3000UL, tight_buf, &tight_len, static_cast<uint16_t>(sizeof(tight_buf)));
    assert(tight_len == 24U);

    // 5. Extract probe r1 with whitespace after colon
    const char *ws_r = "{\"ep\":12,\"ds18b20\":{\"water\":{\"t\":[25.00,25.00,25.00,25.00]}},"
                       "\"probes\":{\"adc\":[112,76,111,112,77],\"r\": [137,87,95,115,92],\"tds\":null}}\n";
    flen = static_cast<uint16_t>(strlen(ws_r));
    memcpy(line, ws_r, flen + 1U);
    tds_mgr_process_frame(&mgr, 4000UL, line, &flen, static_cast<uint16_t>(sizeof(line)));
    assert(mgr.live_valid && strstr(line, "\"tds\":[") != nullptr);

    // 6. Adversarial JSON smuggling, unbalanced braces, unclosed string & key/value confusion
    const char *smug1 = "{\"cmd\":\"re" "boot\"} junk {}";
    const char *smug2 = "{\"a\":1}}{\"cmd\":\"re" "boot\"}";
    const char *smug3 = "{\"cmd\":\"re" "boot\",\"x\":\"unclosed}";
    const char *smug4 = "{\"note\":\"cmd\":\"re" "boot\"}";
    assert(!mqtt_payload_has_reboot_cmd(reinterpret_cast<const uint8_t *>(smug1), strlen(smug1)));
    assert(!mqtt_payload_has_reboot_cmd(reinterpret_cast<const uint8_t *>(smug2), strlen(smug2)));
    assert(!mqtt_payload_has_reboot_cmd(reinterpret_cast<const uint8_t *>(smug3), strlen(smug3)));
    assert(!mqtt_payload_has_reboot_cmd(reinterpret_cast<const uint8_t *>(smug4), strlen(smug4)));
    const char *smug_cfg = "{\"note\":\"cmd\":\"cfg\",\"k25\":0}";
    assert(!mqtt_parse_cfg_cmd(reinterpret_cast<const uint8_t *>(smug_cfg), strlen(smug_cfg), &patch));

    // 7. Partial UART frame timeout flushes stale prefix so next fresh frame parses cleanly
    leo_uart_state_init(&leo);
    feed_str(&leo, "{\"ep\":1700000000,\"sht40\":", 1000UL);
    assert(leo.rx_len > 0U && leo.frames_ok == 0U && leo.frames_bad == 0U);
    feed_str(&leo, "{\"ep\":1700000004,\"up\":4}\n", 1000UL + LEO_LINE_TIMEOUT_MS + 500UL);
    assert(leo.frames_bad == 1U && leo.frames_ok == 1U);
    assert(strcmp(leo.rx_line, "{\"ep\":1700000004,\"up\":4}\n") == 0);

    // 8. Status LED blink uses wrap/jitter-safe elapsed_ms_safe()
    status_led_t sled{};
    sled.last_toggle_ms = 5000UL;
    sled.led_on = false;
    assert(!status_led_eval(&sled, 4990UL, false, false, false));
}

int main(void) {
    test_wifi_backoff_and_intervals();
    test_watlvl_extraction_and_espnow_packet();
    test_mqtt_failover_and_isolated_outboxes();
    test_leo_uart_rx_and_tx();
    test_status_led_and_fuzz();
    test_tds_mgr_calc_and_persistence();
    test_runtime_cfg_and_ulvl();
    test_wrom_mqtt_uart_and_eeprom();
    test_espnow_mac_discovery_and_persistence();
    test_phase1_and_phase3_audit_regressions();
    printf("ALL ESP8266 UNIT & ADVERSARIAL TESTS PASSED\n");
    return 0;
}
