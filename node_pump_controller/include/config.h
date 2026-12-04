#ifndef PUMP_CTRL_CONFIG_H
#define PUMP_CTRL_CONFIG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if !defined(UNIT_TEST_HOST) && defined(__has_include)
#if __has_include("secrets.h")
#include "secrets.h"
#endif
#endif

/* ============================================================================
 * 1. WI-FI & MDNS CONFIGURATION (Loaded from .env via scripts/load_env.py)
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

#define WIFI_CONNECT_TIMEOUT_MS 15000UL
#define WIFI_RECONNECT_MIN_MS   1000UL
#define WIFI_RECONNECT_MAX_MS   30000UL
#define WIFI_PING_INTERVAL_MS   12000UL     // Async ICMP ping cadence to Wi-Fi gateway
#define WIFI_PING_TIMEOUT_MS    2000UL      // Async ICMP reply timeout
#define WIFI_PING_ZOMBIE_MISSES 10U         // Consecutive GW ping misses (after prior RX) -> Wi-Fi recovery
#define WIFI_PING_ICMP_ID       0x5043U     // "PC" ICMP Echo ID for node_pump_controller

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
 * 3. SNTP TIME SYNCHRONIZATION & LOCAL SCHEDULE TIMEZONE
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
#define NTP_SYNC_INTERVAL_MS    3600000UL   // Hourly SNTP sync
#define NTP_RETRY_UNSYNCED_MS   60000UL     // Retry every 60 s until synced
#define MIN_VALID_EPOCH         1700000000UL

// Daily scheduled fills (07:00, 15:00, 21:00 IST = UTC+5:30; edit before compiling)
#define SCHEDULE_ENABLED        1
#define SCHEDULE_SLOT_COUNT     3U
#define SCHEDULE_SLOT_0_HOUR    7U          // 07:00 IST (7:00 AM)
#define SCHEDULE_SLOT_0_MIN     0U
#define SCHEDULE_SLOT_1_HOUR    15U         // 15:00 IST (3:00 PM)
#define SCHEDULE_SLOT_1_MIN     0U
#define SCHEDULE_SLOT_2_HOUR    21U         // 21:00 IST (9:00 PM)
#define SCHEDULE_SLOT_2_MIN     0U
#define SCHEDULE_ALL_MASK       ((uint8_t)((1U << SCHEDULE_SLOT_COUNT) - 1U))
#define SCHEDULE_TZ_OFFSET_S    19800L      // +05:30 IST (+19800 s)
// Slot 0 compatibility aliases
#define SCHEDULE_HOUR           SCHEDULE_SLOT_0_HOUR
#define SCHEDULE_MINUTE         SCHEDULE_SLOT_0_MIN

/* ============================================================================
 * 4. NON-BLOCKING JSONL MQTT CONFIGURATION & FAILOVER BROKERS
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
#define MQTT_TOPIC_MON_MAC       "water_monitor/" MONITOR_NODE_NAME "/mac"
#define MQTT_BASE_TOPIC          "water_monitor/" DEVICE_HOSTNAME
#define MQTT_TOPIC_TELEMETRY     MQTT_BASE_TOPIC "/telemetry"
#define MQTT_TOPIC_EVENTS        MQTT_BASE_TOPIC "/events"
#define MQTT_TOPIC_MAC           MQTT_BASE_TOPIC "/mac"
#define MQTT_TOPIC_FILL_HISTORY  MQTT_BASE_TOPIC "/fill_history"
#define MQTT_TOPIC_CMD           MQTT_BASE_TOPIC "/cmd"
#define MQTT_LWT_PAYLOAD         "{}\n"

#define MQTT_KEEPALIVE_S         15U
#define MQTT_TCP_CONNECT_MS      250UL
#define MQTT_DNS_TIMEOUT_MS      2500UL
#define MQTT_CONNECT_TIMEOUT_MS  5000UL
#define MQTT_RECONNECT_MIN_MS    1000UL
#define MQTT_RECONNECT_MAX_MS    30000UL
#define MQTT_STATUS_INTERVAL_MS  4000UL      // Mandatory 4 s JSONL telemetry cadence
#define MQTT_PUBLISH_RETRY_MS    50UL        // Backoff between retries on low mem / full queue
#define MQTT_PUBLISH_MAX_RETRIES 3U
#define MQTT_TEL_OUTBOX_SLOTS    2U
#define MQTT_TEL_PAYLOAD_MAX     896U        // Telemetry + INA3221 + Wi-Fi/ESP-NOW/streak diag JSONL
#define MQTT_EVT_OUTBOX_SLOTS    4U
#define MQTT_EVT_PAYLOAD_MAX     160U        // Event JSONL outbox
#define MQTT_FILL_PAYLOAD_MAX    1792U       // Daily 0->5 fills + lockout history JSONL (16 entries)
#define ESP_DRAM_TOTAL_BYTES     81920UL

/* ============================================================================
 * 5. ESP-NOW BACKUP LINK & STARTUP MAC REGISTRATION (node_water_monitor)
 * ========================================================================== */
#define ESPNOW_ENABLED           1
#define ESPNOW_WIFI_CHANNEL      1U
#define ESPNOW_HELLO_INTERVAL_MS 10000UL     // Beacon MAC to ESP-07 every 10 s until synced
#define ESPNOW_HELLO_BOOT_MS     60000UL     // Startup registration window (60 s)
#define ESPNOW_PING_INTERVAL_MS  8000UL      // Async ESP-NOW RTT ping cadence
#define ESPNOW_PING_TIMEOUT_MS   2000UL      // Async ESP-NOW pong timeout
#define ESPNOW_TX_PACE_MS        60UL        // Minimum gap between ESP-NOW TX frames (prevents SDK collision)
#ifndef ESPNOW_PEER_MAC
#define ESPNOW_PEER_MAC          { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }
#endif

/* ============================================================================
 * 6. HARDWARE PIN MAP (NodeMCU ESP-12F) — COMPILE-TIME CONFLICT VERIFIED
 * ========================================================================== */
#define PUMP_SSR_ENABLED         1
#define PUMP_SSR_PIN             5U          // GPIO5  (D1) : 100A DC SSR (active HIGH, 10k pull-down)
#define PUMP_RELAY_ENABLED       1
#define PUMP_RELAY_PIN           4U          // GPIO4  (D2) : 30A Mech Relay (active LOW, 10k pull-up)
#define PUMP_RELAY_ACTIVE_LOW    1           // 1: LOW = ON, HIGH = OFF
#define PUMP_RELAY_ON_DELAY_MS   2000UL      // Close Mech Relay -> wait 2 s -> energize SSR
#define PUMP_RELAY_OFF_DELAY_MS  3000UL      // Cut SSR -> wait 3 s -> open Mech Relay
#define INA_I2C_SDA_PIN          14U         // GPIO14 (D5) : INA3221 SDA (3.3 V + 4.7k pull-up)
#define INA_I2C_SCL_PIN          12U         // GPIO12 (D6) : INA3221 SCL (3.3 V + 4.7k pull-up)
#define BTN_START_PIN            13U         // GPIO13 (D7) : START button (INPUT_PULLUP, active LOW)
#define BTN_STOP_PIN             0U          // GPIO0  (D3) : STOP button (10k boot pull-up, active LOW)
#define BUZZER_PIN               15U         // GPIO15 (D8) : NMOS buzzer gate (onboard 10k pull-down)
#define WS2812B_PIN              2U          // GPIO2  (D4) : WS2812B DIN (Hardware UART1 TX FIFO)
#define STATUS_LED_PIN           16U         // GPIO16 (D0) : NodeMCU aux onboard LED (active LOW)

#ifdef __cplusplus
static_assert(PUMP_SSR_PIN != PUMP_RELAY_PIN &&
              PUMP_SSR_PIN != INA_I2C_SDA_PIN && PUMP_SSR_PIN != INA_I2C_SCL_PIN &&
              PUMP_SSR_PIN != BTN_START_PIN   && PUMP_SSR_PIN != BTN_STOP_PIN &&
              PUMP_SSR_PIN != BUZZER_PIN      && PUMP_SSR_PIN != WS2812B_PIN &&
              PUMP_SSR_PIN != STATUS_LED_PIN, "Pin conflict on PUMP_SSR_PIN");
static_assert(PUMP_RELAY_PIN != INA_I2C_SDA_PIN && PUMP_RELAY_PIN != INA_I2C_SCL_PIN &&
              PUMP_RELAY_PIN != BTN_START_PIN   && PUMP_RELAY_PIN != BTN_STOP_PIN &&
              PUMP_RELAY_PIN != BUZZER_PIN      && PUMP_RELAY_PIN != WS2812B_PIN &&
              PUMP_RELAY_PIN != STATUS_LED_PIN, "Pin conflict on PUMP_RELAY_PIN");
static_assert(INA_I2C_SDA_PIN != INA_I2C_SCL_PIN &&
              BTN_START_PIN   != BTN_STOP_PIN    &&
              BUZZER_PIN      != WS2812B_PIN     &&
              WS2812B_PIN     != STATUS_LED_PIN, "Pin conflict in NodeMCU GPIO map");
static_assert(PUMP_SSR_PIN != 0U && PUMP_SSR_PIN != 1U &&
              PUMP_SSR_PIN != 2U && PUMP_SSR_PIN != 3U &&
              PUMP_SSR_PIN != 15U && PUMP_SSR_PIN != 16U,
              "PUMP_SSR_PIN must be a glitch-free non-strapping GPIO");
static_assert(PUMP_RELAY_PIN != 0U && PUMP_RELAY_PIN != 1U &&
              PUMP_RELAY_PIN != 2U && PUMP_RELAY_PIN != 3U &&
              PUMP_RELAY_PIN != 15U && PUMP_RELAY_PIN != 16U,
              "PUMP_RELAY_PIN must be a glitch-free non-strapping GPIO");
static_assert(PUMP_RELAY_ON_DELAY_MS <= 10000UL && PUMP_RELAY_OFF_DELAY_MS <= 10000UL,
              "Relay sequencing delays out of safe range");
#endif

/* ============================================================================
 * 7. WATER-LEVEL ARBITER, PUMP CONTROL & SAFETY PROTECTIONS
 * ========================================================================== */
#define WATLVL_MQTT_TIMEOUT_MS   12000UL     // Fail over to ESP-NOW if MQTT silent > 12 s
#define WATLVL_HOLD_TIMEOUT_MS   20000UL     // Mark level invalid if all links silent > 20 s
#define WATLVL_STALE_AGE_S       30UL        // Reject retained/old frames > 30 s behind NTP
#define WATLVL_SEQ_RESET_MS      30000UL     // Allow sequence restart after 30 s gap

#define PUMP_AUTO_START_LVL      0U          // Auto start when tank reaches level 0 (Empty)
#define PUMP_AUTO_STOP_LVL       5U          // Auto & scheduled stop at level 5 (100% Full)
#define PUMP_SCHED_MAX_START_LVL 4U          // Scheduled fills (07:00/15:00/21:00) start if level <= 4
#define PUMP_WLVL_ON_CONSEC      2U          // Consecutive valid wlvl==0 readings before Auto ON
#define PUMP_WLVL_OFF_CONSEC     4U          // Consecutive valid wlvl==5 readings before Auto OFF
#define PUMP_ULVL_ON_CONSEC      2U          // Consecutive valid ulvl==0 readings (future ultrasonic)
#define PUMP_ULVL_OFF_CONSEC     4U          // Consecutive valid ulvl==5 readings (future ultrasonic)
#define PUMP_ULVL_ENABLED        0           // 0 = track ulvl passively (wlvl controls); 1 = allow ulvl fallback
#define PUMP_MIN_FILL_LVL_STEP   1U          // Universal: must rise >= +1 level within 5 min
#define PUMP_FILL_CHECK_MS       300000UL    // 5-minute filling verification window
#define PUMP_MAX_RUN_MS          1800000UL   // 30-minute maximum continuous runtime
#define PUMP_FAULT_LOCKOUT_MS    10800000UL  // 3-hour fault persistence unless manually acked
#define PUMP_FILL_LOG_CAP        16U         // Compact RAM daily 0->5 fill log capacity (12 AM reset)

#ifdef __cplusplus
static_assert(PUMP_WLVL_ON_CONSEC  >= 1U && PUMP_WLVL_ON_CONSEC  <= 30U, "Invalid PUMP_WLVL_ON_CONSEC");
static_assert(PUMP_WLVL_OFF_CONSEC >= 1U && PUMP_WLVL_OFF_CONSEC <= 30U, "Invalid PUMP_WLVL_OFF_CONSEC");
static_assert(PUMP_ULVL_ON_CONSEC  >= 1U && PUMP_ULVL_ON_CONSEC  <= 30U, "Invalid PUMP_ULVL_ON_CONSEC");
static_assert(PUMP_ULVL_OFF_CONSEC >= 1U && PUMP_ULVL_OFF_CONSEC <= 30U, "Invalid PUMP_ULVL_OFF_CONSEC");
#endif

/* ============================================================================
 * 8. ADC MODE SWITCH & DIGITAL BUTTON FILTERING / HOLD TIMING
 * ========================================================================== */
#define INPUT_ADC_PERIOD_MS      100UL       // 10 Hz ADC sampling (lower Wi-Fi RF mux contention)
#define INPUT_MODE_AUTO_MAX_ADC  300U        // <= 300 counts -> Automatic mode (LOW)
#define INPUT_MODE_MAN_MIN_ADC   720U        // >= 720 counts -> Manual mode (HIGH)
#define INPUT_MODE_MID_ADC       512U        // Boot-time split threshold
#define INPUT_MODE_STABLE_TICKS  4U          // 4 x 100 ms = 400 ms stability filter

#define INPUT_BTN_PERIOD_MS      10UL        // 100 Hz button polling
#define INPUT_BTN_DEBOUNCE_TICKS 5U          // 5 x 10 ms = 50 ms debounce
#define INPUT_BTN_HOLD_MS        3000UL      // Mandatory 3-second hold for START/STOP/ACK

/* ============================================================================
 * 9. BUZZER (NMOS), WS2812B (8 LEDs) & INA3221 POWER MONITOR
 * ========================================================================== */
#define BUZZER_ENABLED           1
#define BUZZER_PASSIVE_PWM       0           // 0 = active DC buzzer via NMOS, 1 = passive PWM
#define BUZZER_PWM_FREQ_HZ       2700U       // Tone frequency if BUZZER_PASSIVE_PWM == 1
#define BUZZER_FAULT_REPEAT_MS   30000UL     // Periodic fault reminder beep interval (30 s)

#define WS2812B_ENABLED          1
#define WS2812B_LED_COUNT        8U          // 8-LED strip
#define WS2812B_BRIGHTNESS       64U         // 0..255 global brightness cap (64 = 25%)
#define WS2812B_FRAME_MS         40UL        // 25 FPS smooth animations & color blending

#define INA3221_ENABLED          1
#define INA3221_I2C_HZ           100000UL    // 100 kHz Standard-Mode I2C
#define INA3221_SHUNT_MOHM       100U        // 0.100 Ohm shunts (R100)
#define INA3221_INVERT_SHUNT     1           // 1: negate shunt voltage (matches Leonardo INA3221 polarity)
#define INA3221_SAMPLE_MS        500UL       // 2 Hz triggered bursts (8 samples / 4 s)
#define INA3221_CONV_WAIT_MS     110UL       // Wait for AVG=4, 4.156 ms CT (~99.7 ms total)
#define INA3221_MAX_ERRORS       4U          // Consecutive I2C failures before recovery
#define INA3221_RETRY_MIN_MS     5000UL
#define INA3221_RETRY_MAX_MS     30000UL

#define STATUS_LED_ENABLED       1
#define STATUS_LED_ACTIVE_LOW    1
#define STATUS_LED_OTA_MS        100UL
#define STATUS_LED_WIFI_WAIT_MS  1000UL
#define STATUS_LED_RX_PULSE_MS   60UL

/* ============================================================================
 * 10. WATCHDOG & 7-DAY UPTIME RESTART
 * ========================================================================== */
#define ESP_WDT_TIMEOUT_MS       4000U       // Core arg ignored on NonOS SDK (SW WDT ~3.2 s, HW ~8.2 s)
#define ESP_REBOOT_UPTIME_S      604800UL    // 7 days monotonic uptime restart

static inline uint32_t elapsed_ms_safe(uint32_t now_ms, uint32_t since_ms) {
    int32_t diff = (int32_t)(now_ms - since_ms);
    return (diff > 0) ? (uint32_t)diff : 0UL;
}

#endif /* PUMP_CTRL_CONFIG_H */
