#ifndef ESP8266_CONFIG_H
#define ESP8266_CONFIG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if !defined(UNIT_TEST_HOST) && defined(__has_include)
#if __has_include("secrets.h")
#include "secrets.h"
#endif
#endif

/* ============================================================================
 * 1. WI-FI & MDNS CONFIGURATION
 *    - Override in esp8266/include/secrets.h (gitignored) or edit below.
 *    - Advertises <DEVICE_HOSTNAME>.local via mDNS on the local network.
 * ========================================================================== */
#ifndef WIFI_SSID
#ifdef UNIT_TEST_HOST
#define WIFI_SSID               "test_ssid"
#else
#error "WIFI_SSID must be defined (set in .env)"
#endif
#endif
#ifndef WIFI_PASSWORD
#ifdef UNIT_TEST_HOST
#define WIFI_PASSWORD           "test_pass"
#else
#error "WIFI_PASSWORD must be defined (set in .env)"
#endif
#endif

#ifndef DEVICE_HOSTNAME
#ifdef UNIT_TEST_HOST
#define DEVICE_HOSTNAME         "node_water_monitor"
#else
#error "DEVICE_HOSTNAME must be defined (set ESP8266_HOSTNAME in .env)"
#endif
#endif

#define WIFI_CONNECT_TIMEOUT_MS 15000UL     // Max wait per association attempt
#define WIFI_RECONNECT_MIN_MS   1000UL      // Initial reconnect backoff
#define WIFI_RECONNECT_MAX_MS   30000UL     // Capped reconnect backoff (30 s)
#define WIFI_PING_INTERVAL_MS   12000UL     // Async ICMP ping cadence to Wi-Fi gateway
#define WIFI_PING_TIMEOUT_MS    2000UL      // Async ICMP reply timeout
#define WIFI_PING_ZOMBIE_MISSES 10U         // Consecutive GW ping misses (after prior RX) -> Wi-Fi recovery
#define WIFI_PING_ICMP_ID       0x574DU     // "WM" ICMP Echo ID for node_water_monitor

/* ============================================================================
 * 2. SECURE OVER-THE-AIR (OTA) FIRMWARE UPDATE CONFIGURATION
 *    - Password-protected ArduinoOTA on port 8266.
 *    - Set OTA_PASSWORD_IS_HASH to 1 if OTA_PASSWORD is a 32-char MD5 hex hash.
 * ========================================================================== */
#ifndef OTA_PASSWORD
#ifdef UNIT_TEST_HOST
#define OTA_PASSWORD            "test_ota_pass"
#else
#error "OTA_PASSWORD must be defined (set in .env)"
#endif
#endif

#define OTA_PASSWORD_IS_HASH    0
#ifndef OTA_PORT
#ifdef UNIT_TEST_HOST
#define OTA_PORT                8266U
#else
#error "OTA_PORT must be defined (set in .env)"
#endif
#endif
#define OTA_MIN_PASSWORD_LEN    8U

#ifdef __cplusplus
static_assert(sizeof(OTA_PASSWORD) > OTA_MIN_PASSWORD_LEN,
              "OTA_PASSWORD must be at least 8 characters long");
#endif

/* ============================================================================
 * 3. SNTP TIME SYNCHRONIZATION (HOURLY WITH ORDERED SERVER FAILOVER)
 *    - Queried in strict priority order:
 *      1. time.cloudflare.com
 *      2. time.google.com
 *      3. 192.168.1.1 (mqtt.local OpenWrt router)
 * ========================================================================== */
#define NTP_SERVER_1            "time.cloudflare.com"
#define NTP_SERVER_2            "time.google.com"
#ifndef NTP_SERVER_3
#ifdef UNIT_TEST_HOST
#define NTP_SERVER_3            "192.168.1.1"
#else
#error "NTP_SERVER_3 must be defined (set in .env)"
#endif
#endif
#define NTP_SYNC_INTERVAL_MS    3600000UL   // Hourly SNTP synchronization (1 hour)
#define NTP_RETRY_UNSYNCED_MS   60000UL     // Retry SNTP every 60 s while unsynced
#define MIN_VALID_EPOCH         1700000000UL

/* ============================================================================
 * 4. NON-BLOCKING JSONL MQTT CONFIGURATION & FAILOVER BROKERS
 *    - Failover order: mqtt.lan -> mqtt.local -> 192.168.1.1
 *    - Independent JSONL streams with isolated static ring outboxes:
 *      1. MQTT_TOPIC_LEONARDO : Raw JSONL sensor telemetry from Leonardo (4 s)
 *      2. MQTT_TOPIC_WATLVL   : Compact water level 0..5 JSONL (4 s, retained)
 *      3. MQTT_TOPIC_ESP8266  : Compact JSONL system telemetry from ESP-07 (4 s)
 * ========================================================================== */
#define MQTT_BROKER_COUNT        3U
#ifndef MQTT_BROKER_1
#ifdef UNIT_TEST_HOST
#define MQTT_BROKER_1            "mqtt.lan"
#else
#error "MQTT_BROKER_1 must be defined (set in .env)"
#endif
#endif
#ifndef MQTT_BROKER_2
#ifdef UNIT_TEST_HOST
#define MQTT_BROKER_2            "mqtt.local"
#else
#error "MQTT_BROKER_2 must be defined (set in .env)"
#endif
#endif
#ifndef MQTT_BROKER_3
#ifdef UNIT_TEST_HOST
#define MQTT_BROKER_3            "192.168.1.1"
#else
#error "MQTT_BROKER_3 must be defined (set in .env)"
#endif
#endif
#ifndef MQTT_PORT
#ifdef UNIT_TEST_HOST
#define MQTT_PORT                1883U
#else
#error "MQTT_PORT must be defined (set in .env)"
#endif
#endif

#ifndef MQTT_USER
#ifdef UNIT_TEST_HOST
#define MQTT_USER               "test_user"
#else
#error "MQTT_USER must be defined (set in .env)"
#endif
#endif
#ifndef MQTT_PASSWORD
#ifdef UNIT_TEST_HOST
#define MQTT_PASSWORD           "test_mqtt_pass"
#else
#error "MQTT_PASSWORD must be defined (set in .env)"
#endif
#endif

#define MQTT_BASE_TOPIC          "water_monitor/" DEVICE_HOSTNAME
#define MQTT_TOPIC_LEONARDO      MQTT_BASE_TOPIC "/leonardo"
#define MQTT_TOPIC_WATLVL        MQTT_BASE_TOPIC "/watlvl"
#define MQTT_TOPIC_ESP8266       MQTT_BASE_TOPIC "/esp8266"
#define MQTT_TOPIC_MAC           MQTT_BASE_TOPIC "/mac"
#define MQTT_TOPIC_CMD           MQTT_BASE_TOPIC "/cmd"
#define PUMP_NODE_NAME           "node_pump_controller"
#define MQTT_TOPIC_PUMP_MAC      "water_monitor/" PUMP_NODE_NAME "/mac"
#define MQTT_LWT_PAYLOAD         "{}\n"

#define MQTT_KEEPALIVE_S         15U
#define MQTT_TCP_CONNECT_MS      250UL      // Bounded TCP SYN timeout (keeps loop/WDT fast)
#define MQTT_DNS_TIMEOUT_MS      2500UL     // Non-blocking DNS lookup deadline per broker
#define MQTT_CONNECT_TIMEOUT_MS  5000UL     // TCP + MQTT CONNACK deadline per broker
#define MQTT_RECONNECT_MIN_MS    1000UL     // Initial reconnect backoff after full cycle
#define MQTT_RECONNECT_MAX_MS    30000UL    // Capped reconnect backoff (30 s)
#define MQTT_STATUS_INTERVAL_MS  4000UL     // ESP-07 JSONL telemetry period (4 s, matches Leonardo)
#define MQTT_PUBLISH_RETRY_MS    50UL       // Pacing delay between publish retries
#define MQTT_PUBLISH_MAX_RETRIES 3U         // Max publish retries per slot before drop
#define MQTT_LEO_OUTBOX_SLOTS    2U         // Isolated static slots for Leonardo JSONL frames
#define MQTT_LEO_PAYLOAD_MAX     1104U      // Max Leonardo JSONL line length (water + 5 ROMs + ra + TDS)
#define MQTT_WATLVL_OUTBOX_SLOTS 2U         // Isolated static slots for /watlvl JSONL frames
#define MQTT_WATLVL_PAYLOAD_MAX  96U        // Max /watlvl JSONL line length (incl. seq + newline)
#define MQTT_ESP_OUTBOX_SLOTS    2U         // Isolated static slots for ESP-07 JSONL telemetry
#define MQTT_ESP_PAYLOAD_MAX     320U       // Max ESP-07 JSONL telemetry (incl. ch, frag, rst, en/leo stats)
#define ESP_DRAM_TOTAL_BYTES     81920UL    // ESP8266 80 KB DRAM total

#define PROBE_LEVEL_COUNT        5U         // P1..P5 tank probes
#define PROBE_WET_ON_ADC         820U       // Default Schmitt wet threshold (< 820 = wet)
#define PROBE_WET_OFF_ADC        880U       // Default Schmitt dry threshold (> 880 = dry)

// Default OTA/EEPROM-configurable TDS & tank geometry (jug cal: 1615 ppm @ 137.5 Ohm, 25.81 C)
#define ESP_CFG_TDS_K25_DEFAULT  225660UL   // Default k25 = ppm * R_25 (0 = uncalibrated)
#define ESP_CFG_TDS_ALPHA_PCT10  20U        // 2.0%/degC temperature coefficient (x10)
#define ESP_CFG_TDS_R_LEAD_OHM   0U         // Optional series lead/contact offset (Ohms)
#define ESP_CFG_ULVL_EMPTY_MM    0U         // Empty tank ultrasonic distance (0 = disabled -> null)
#define ESP_CFG_ULVL_FULL_MM     0U         // Full tank ultrasonic distance (0 = disabled -> null)
#define TDS_R_MIN_OHM            40UL       // Physical lower water R1 bound (Ohms)
#define TDS_R_MAX_OHM            15000UL    // Physical upper water R1 bound (Ohms)
#define TDS_K25_MAX              450000000UL // Max calibrated k25 ceiling across full range
#define TDS_T_MIN_C100           (-1000)    // -10.00 C minimum valid water temp
#define TDS_T_MAX_C100           8500       // +85.00 C maximum valid water temp
#define TDS_MAX_PPM              9999U      // Upper sanity cap for TDS output
#define TDS_STATS_DAY_MS         86400000UL // 24-hour rolling min/max/avg window (ms)

/* ============================================================================
 * 5. ESP-NOW FALLBACK PEER CONFIGURATION (node_pump_controller)
 *    - Used automatically when Wi-Fi or MQTT is disconnected, and for 4 s link check.
 *    - Leave ESPNOW_PEER_MAC as all zeros until configured manually.
 * ========================================================================== */
#define ESPNOW_ENABLED           1
#define ESPNOW_WIFI_CHANNEL      1U         // Shared fallback radio channel when Wi-Fi AP is down
#define ESPNOW_LINK_STALE_MS     12000UL    // Mark ESP-NOW link down if no peer ACK for 12 s
#define ESPNOW_PING_INTERVAL_MS  8000UL     // Async ESP-NOW RTT ping cadence
#define ESPNOW_PING_TIMEOUT_MS   2000UL     // Async ESP-NOW pong timeout
#define ESPNOW_TX_PACE_MS        60UL       // Minimum gap between ESP-NOW TX frames (prevents SDK collision)
#define ESPNOW_FAIL_STREAK_MAX   3U         // Consecutive TX failures before clearing link_alive
#ifndef ESPNOW_PEER_MAC
#define ESPNOW_PEER_MAC          { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }
#endif

/* ============================================================================
 * 6. SILENT NATIVE HARDWARE UART0 (ESP-07 GPIO1 TX / GPIO3 RX <-> LEONARDO)
 *    - USB / serial monitor debugging is completely disabled.
 *    - Only valid JSONL commands ({"ep":...}, {"cmd":"..."}) are sent.
 * ========================================================================== */
#define LEO_UART_BAUD           38400UL     // Matches Leonardo UART_UBRR=51 (38400 bps, BSS138-safe)
#define LEO_UART_RX_HW_BUF      1536U       // Hardware UART0 RX ring buffer size
#define LEO_LINE_BUF_CAP        1104U       // Holds worst-case 6-DS18B20 + ra JSONL frame + TDS splice
#define LEO_LINE_TIMEOUT_MS     1000UL      // Discard incomplete UART line after 1 s gap (frame TX < 300 ms)
#define LEO_EPOCH_SYNC_MS       5000UL      // Send {"ep":...} every 5 s (Leo stale = 60 s)
#define LEO_UART_RX_BATCH_CAP   256U        // Cap bytes processed per loop() tick for WDT/MQTT safety

/* ============================================================================
 * 7. ONBOARD STATUS LED (GPIO2 Digital Output — UART1 TX Never Enabled)
 * ========================================================================== */
#define STATUS_LED_ENABLED      1
#define STATUS_LED_PIN          2U          // ESP-07 / NodeMCU onboard blue LED (GPIO2)
#define STATUS_LED_ACTIVE_LOW   1
#define STATUS_LED_OTA_MS       100UL       // Fast blink during active OTA flash
#define STATUS_LED_WIFI_WAIT_MS 1000UL      // Slow blink while connecting to Wi-Fi
#define STATUS_LED_RX_PULSE_MS  60UL        // Brief flash on each valid Leonardo JSONL frame

/* ============================================================================
 * 8. WATCHDOG, UPTIME RESTART & SYSTEM TIMING
 * ========================================================================== */
#define ESP_WDT_TIMEOUT_MS      4000U       // Core arg ignored on NonOS SDK (actual SW WDT ~3.2 s, HW ~8.2 s)
#define ESP_REBOOT_UPTIME_S     604800UL    // Mandatory auto-restart at 7 days uptime (7 * 86400 s)
#define ESP_ADC_SAMPLE_MS       1000UL      // 1 Hz Wi-Fi RF-safe A0 sampling (4 samples / 4 s)
#define ESP_SELF_REBOOT_DELAY_MS 50UL       // Non-blocking UART0 drain before ESP-07 self-reboot

static inline uint32_t elapsed_ms_safe(uint32_t now_ms, uint32_t since_ms) {
    int32_t diff = (int32_t)(now_ms - since_ms);
    return (diff > 0) ? (uint32_t)diff : 0UL;
}

#endif /* ESP8266_CONFIG_H */
