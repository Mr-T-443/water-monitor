#ifndef PUMP_CTRL_CONFIG_H
#define PUMP_CTRL_CONFIG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if defined(__has_include)
#if __has_include("secrets.h")
#include "secrets.h"
#endif
#endif

/* ============================================================================
 * 1. WI-FI & MDNS CONFIGURATION
 *    - Same Wi-Fi SSID and router as node_water_monitor.
 *    - Advertises <DEVICE_HOSTNAME>.local via mDNS.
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
#define DEVICE_HOSTNAME         "node_pump_controller"
#else
#error "DEVICE_HOSTNAME must be defined (set PUMP_HOSTNAME in .env)"
#endif
#endif

#define WIFI_CONNECT_TIMEOUT_MS 15000UL     // Max wait per association attempt
#define WIFI_RECONNECT_MIN_MS   1000UL      // Initial reconnect backoff
#define WIFI_RECONNECT_MAX_MS   30000UL     // Capped reconnect backoff (30 s)

/* ============================================================================
 * 2. SECURE OVER-THE-AIR (OTA) FIRMWARE UPDATE CONFIGURATION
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
 *    - Subscribes to water_monitor/node_water_monitor/watlvl (level 0..5)
 *      and water_monitor/node_pump_controller/cmd.
 *    - Publishes independent system telemetry on .../telemetry every 4 s.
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

#define MONITOR_NODE_NAME        "node_water_monitor"
#define MQTT_TOPIC_WATLVL        "water_monitor/" MONITOR_NODE_NAME "/watlvl"
#define MQTT_BASE_TOPIC          "water_monitor/" DEVICE_HOSTNAME
#define MQTT_TOPIC_TELEMETRY     MQTT_BASE_TOPIC "/telemetry"
#define MQTT_TOPIC_CMD           MQTT_BASE_TOPIC "/cmd"
#define MQTT_LWT_PAYLOAD         "{}\n"

#define MQTT_KEEPALIVE_S         15U
#define MQTT_TCP_CONNECT_MS      250UL      // Bounded TCP SYN timeout
#define MQTT_DNS_TIMEOUT_MS      2500UL     // Non-blocking DNS lookup deadline
#define MQTT_CONNECT_TIMEOUT_MS  5000UL     // TCP + MQTT CONNACK deadline
#define MQTT_RECONNECT_MIN_MS    1000UL
#define MQTT_RECONNECT_MAX_MS    30000UL
#define MQTT_STATUS_INTERVAL_MS  4000UL     // Pump controller telemetry interval (4 s)
#define MQTT_PUBLISH_MAX_RETRIES 3U
#define MQTT_TEL_OUTBOX_SLOTS    2U         // Isolated static outbox for telemetry JSONL
#define MQTT_TEL_PAYLOAD_MAX     280U       // Max compact telemetry JSONL line length

/* ============================================================================
 * 5. ESP-NOW FALLBACK RECEIVER CONFIGURATION (node_water_monitor peer)
 *    - Leave ESPNOW_PEER_MAC as all zeros until configured manually.
 * ========================================================================== */
#define ESPNOW_ENABLED           1
#define ESPNOW_WIFI_CHANNEL      1U         // Shared fallback radio channel when Wi-Fi AP is down
#ifndef ESPNOW_PEER_MAC
#define ESPNOW_PEER_MAC          { 0x68, 0xC6, 0x3A, 0xF2, 0x88, 0xEA }
#endif

/* ============================================================================
 * 6. WATER-LEVEL PRIORITY ARBITER & PUMP RELAY CONTROL
 * ========================================================================== */
#define WATLVL_MQTT_TIMEOUT_MS   12000UL    // Fall back to ESP-NOW if MQTT silent > 12 s
#define WATLVL_HOLD_TIMEOUT_MS   20000UL    // Fail-safe pump OFF if all links silent > 20 s
#define WATLVL_STALE_AGE_S       30UL       // Reject retained/delayed frames older than 30 s
#define WATLVL_SEQ_RESET_MS      30000UL    // Allow sequence reset after sender restart gap

#define PUMP_RELAY_ENABLED       1
#define PUMP_RELAY_PIN           5U         // GPIO5 (D1 on NodeMCU/ESP-12F; safe boot LOW)
#define PUMP_RELAY_ACTIVE_LOW    0          // 0 = active HIGH, 1 = active LOW relay board
#define PUMP_ON_MAX_LVL          1U         // Auto start pump when tank level <= 1 (20%)
#define PUMP_OFF_MIN_LVL         5U         // Auto stop pump when tank level >= 5 (100% Full)
#define PUMP_MAX_RUN_MS          1800000UL  // 30-minute continuous run safety cutoff

/* ============================================================================
 * 7. ONBOARD STATUS LED (GPIO2 Digital Output — Zero Serial/USB Dependency)
 * ========================================================================== */
#define STATUS_LED_ENABLED       1
#define STATUS_LED_PIN           2U         // ESP-12F / NodeMCU onboard blue LED (GPIO2)
#define STATUS_LED_ACTIVE_LOW    1
#define STATUS_LED_OTA_MS        100UL      // Fast blink during active OTA flash
#define STATUS_LED_WIFI_WAIT_MS  1000UL     // Slow blink while connecting to Wi-Fi
#define STATUS_LED_RX_PULSE_MS   60UL       // Brief flash on each valid level update

/* ============================================================================
 * 8. WATCHDOG & UPTIME RESTART TIMING
 * ========================================================================== */
#define ESP_WDT_TIMEOUT_MS       4000U      // 4 s hardware watchdog timeout
#define ESP_REBOOT_UPTIME_S      604800UL   // Mandatory auto-restart at 7 days uptime

#endif /* PUMP_CTRL_CONFIG_H */
