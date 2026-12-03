#ifndef CONFIG_H
#define CONFIG_H

#include <stdbool.h>
#include <stdint.h>

#if defined(__AVR__) && defined(__GNUC__)
#define AVR_NOINLINE            __attribute__((noinline))
#define AVR_NOCLONE             __attribute__((noinline, noclone))
#else
#define AVR_NOINLINE
#define AVR_NOCLONE
#endif

/* ============================================================================
 * 1. SYSTEM TIMING, SERIAL & UPTIME CONFIGURATION
 * ========================================================================== */
#ifndef F_CPU
#define F_CPU                   16000000UL
#endif

#define I2C_FAST                0           // 0 = 100 kHz (wire-safe), 1 = 400 kHz
#define I2C_TIMEOUT_MS          25UL        // Hardware TWI bus hang timeout
#define UART_UBRR               51          // U2X1=1 @ 16MHz: 51 = 38400 bps (+0.16% err, BSS138-safe)
#define UART_RX_STALE_MS        60000UL     // Flag RX stale if silent > 60 s (covers slow OTA)
#define REBOOT_UPTIME_S         604800UL    // Mandatory auto-reboot at 7 days uptime (7 * 86400 s)
#define MIN_VALID_EPOCH         1700000000UL

#define SAMPLE_MS               1000UL      // Base 1 Hz reference cadence
#define OUTPUT_MS               4000UL      // 4 s JSONL telemetry emission period
#define DAY_MS                  86400000UL  // 24-hour rolling min/max/avg window
#define MAX_SAMPLES             (OUTPUT_MS / SAMPLE_MS)
#define MIN_VALID               3U          // Default minimum valid samples per 4 s window
#define WIN_MAX_SAMPLES         8U          // Max per-window sample capacity (2 Hz * 4 s, fits 2.5 KB SRAM)

#define RX_BUF_SIZE             64U         // Holds back-to-back ep (18 B) + wrom (28 B) safely
#define RX_BUF_MASK             (RX_BUF_SIZE - 1U)
#define RX_LINE_MAX             36U         // Max single inbound command line (wrom = 28 B + margin)
#define TX_BUF_SIZE             512U
#define TX_BUF_MASK             (TX_BUF_SIZE - 1U)
#define TX_MIN_LINE_FREE        220U        // Stage 1: ep + sht40 + bmp280 (max 213 B) + margin

/* ============================================================================
 * 2. HARDWARE PIN MAP & ADC SETTINGS (Arduino Leonardo / ATmega32U4)
 *    - PD0 (D3)     : I2C SCL (INA3221 @ 5V direct; SHT40 + BMP280 via 3.3V shifter)
 *    - PD1 (D2)     : I2C SDA (INA3221 @ 5V direct; SHT40 + BMP280 via 3.3V shifter)
 *    - PD2 (D0)     : USART1 RX (ESP-07 TX via 3.3V<->5V level shifter)
 *    - PD3 (D1)     : USART1 TX (ESP-07 RX via 3.3V<->5V level shifter)
 *    - PD4 (D4)     : 1-Wire DQ (up to 6x DS18B20 @ 5V with 2.2k pull-up on 5m Cat6)
 *    - D5..D9       : Graphite Level Probes P1..P5 Digital Excitation (via 1.0k Rs)
 *    - D10          : Graphite Bottom Common Probe P0 Digital Excitation (via 47R)
 *    - PB7 (D11)    : 1-Pin 9600 bps 8N1 UART Ultrasonic RX (A02YYUW / AJ-SR04M TX -> PCINT7)
 *    - PD6 (D12/A11): Rainwater Sensor Analog Output AO (ADC9 via 1.0k Rprot)
 *    - PC7 (D13)    : Arduino Leonardo Built-In Status LED (LED_BUILTIN)
 *    - A5..A1       : Graphite Level Probes P1..P5 ADC Sense (via 1.0k Rprot; A5=P1..A1=P5)
 *    - A0           : Graphite Bottom Common Probe P0 ADC Sense (via 1.0k Rprot)
 * ========================================================================== */
#define OW_PORT                 PORTD
#define OW_DDR                  DDRD
#define OW_PINR                 PIND
#define OW_BIT                  PD4

#define BUILTIN_LED_PORT        PORTC
#define BUILTIN_LED_DDR         DDRC
#define BUILTIN_LED_PINR        PINC
#define BUILTIN_LED_BIT         PC7         // D13 = PC7 (Arduino Leonardo built-in LED)
#define LED_HEARTBEAT_PERIOD_MS 2000UL      // Normal status heartbeat period (2.0 s)
#define LED_PULSE_ON_MS         80UL        // Crisp blink ON pulse duration
#define LED_DOUBLE_GAP_MS       240UL       // Second flash offset when ESP-07 link is synced
#define LED_FAULT_HALF_MS       150UL       // Fast blink half-period on critical fault / WDT
#define LED_RX_STALE_MS         UART_RX_STALE_MS // Clear RX sync indicator on link stale timeout
#define LED_WDT_LATCH_MS        10000UL     // Show WDT crash alert on boot for 10 s
#define LED_POLL_INTERVAL_MS    10UL        // Pace idle 32-bit LED eval to 100 Hz (~90% less CPU)

#define RAIN_AO_DDR             DDRD
#define RAIN_AO_PORT            PORTD
#define RAIN_AO_BIT             PD6         // A11 = PD6 = ADC9 (analog input AO)
#define RAIN_AO_MUX             0x01U       // ADC9 with MUX5=1 (ADMUX MUX4:0 = 00001)
#define RAIN_SAMPLE_MS          500UL       // 2 Hz ADC burst sampling (8 bursts * 4 ADC = 32 reads / 4 s)
#define RAIN_BURST_SAMPLES      4U          // 4 rapid ADC9 reads per poll reduced via midmean
#define RAIN_SETTLE_US          20U         // S/H settle after MUX5 switch (10k pull-up + 1k Rprot)
#define RAIN_WIN_CAP            8U          // 8 burst samples per 4 s reporting window
#define RAIN_MIN_VALID          4U          // Survives 3-sample step settle across 7-8 bursts without null
#define RAIN_MAX_JUMP_ADC       400U        // Max ADC jump per 500 ms step before spike reject
#define RAIN_MAX_ERR            6U          // Consecutive invalid bursts before pin reinit

#define USONIC_RX_DDR           DDRB
#define USONIC_RX_PORT          PORTB
#define USONIC_RX_PINR          PINB
#define USONIC_RX_BIT           PB7         // D11 = PB7 / PCINT7 (sensor TX only)
#define USONIC_RX_PULLUP        1           // 1 = internal pull-up (safe for 5V TX, prevents floating noise)
#define USONIC_HDR_BYTE         0xFFU       // A02YYUW / AJ-SR04M 4-byte UART frame header
#define USONIC_MIN_MM           20U         // Physical lower distance bound (20 mm)
#define USONIC_MAX_MM           4500U       // Physical upper distance bound (4500 mm)
#define USONIC_SAMPLE_MS        450UL       // Accept up to 8 evenly-spaced frames per 4 s window
#define USONIC_WIN_CAP          8U          // 8 samples per 4 s window (25% IQR trimmed mean)
#define USONIC_MIN_VALID        3U          // Minimum valid samples per 4 s window
#define USONIC_MAX_JUMP_MM      250U        // Max distance jump (mm) per sample before spike reject
#define USONIC_TIMEOUT_MS       2000UL      // RX silence timeout -> fault & emit null
#define USONIC_MAX_ERR          6U          // Consecutive invalid/out-of-range frames before fault
#define USONIC_RX_RING_SIZE     16U         // Lock-free ISR RX byte ring (power of 2)
#define USONIC_RX_RING_MASK     (USONIC_RX_RING_SIZE - 1U)

#define ADC_CH_CPU_TEMP         0x07U       // ADC8 with MUX5=1 (internal die sensor)
#define ADC_CPU_OFFSET_K        273         // Raw ADC to degC offset
#define CPU_TEMP_SAMPLE_MS      1000UL      // 1 Hz burst sampling (4 bursts * 4 ADC = 16 reads / 4 s)
#define CPU_TEMP_BURST_SAMPLES  4U          // 4 back-to-back ADC8 conversions after AREF settle
#define CPU_TEMP_REF_SETTLE_MS  30UL        // Non-blocking 2.56V AREF (100 nF * 32k -> >9 tau)
#define CPU_TEMP_AVCC_SETTLE_MS 5UL         // Non-blocking 5.0V AVCC (100 nF) recharge window
#define CPU_TEMP_WIN_CAP        4U          // 4 burst-averaged samples per 4 s reporting window
#define CPU_TEMP_MIN_VALID      3U          // Minimum valid bursts per 4 s window
#define CPU_TEMP_MAX_JUMP       15U         // Max die temp jump (degC) per 500 ms step

/* ============================================================================
 * 3. DS18B20 HARDCODED WATER + AUTO-DETECTED 64-BIT ROM PROBES (1-Wire)
 *    - Slot 0 hardcoded: water (used for ESP-07 TDS temp compensation).
 *    - Slots 1..5 dynamically auto-detected via non-blocking SEARCH ROM (0xF0)
 *      and emitted under each probe's 16-hex-char ROM code (original & clone).
 *    - 1300 ms interval -> 3 conversions per 4 s window (finishes ~3.43 s).
 * ========================================================================== */
#define DS18B20_STATIC_DEVS     1U          // Hardcoded slot: water only
#define DS18B20_MAX_DEVS        6U          // 1 hardcoded water + up to 5 auto-detected probes
#define DS18B20_FAMILY          0x28U
#define DS18B20_CFG_12BIT       0x7FU       // R1=1, R0=1 -> 12-bit (0.0625 C, 750 ms max)
#define DS18B20_CFG_RES_MASK    0x60U       // R1:R0 resolution bits in scratchpad config byte
#define DS18B20_CFG_RES_12      0x60U       // Tolerates clone vendor bits outside R1:R0 (e.g. 0xFF)
#define DS18B20_CFG_MAX_TRIES   2U          // Stop 0x4E retries on immutable clone EEPROMs
#define DS18B20_POR_RAW         0x0550      // +85.00 C power-on reset scratchpad register
#define DS18B20_SAMPLE_MS       1300UL      // 3 conversions per 4 s window (~56% active duty)
#define DS18B20_CONV_MS         800UL       // 800 ms conversion budget (clone & cable headroom)
#define DS18B20_WIN_CAP         3U          // 3 samples per 4 s window (median-of-3)
#define DS18B20_MIN_VALID       2U          // Minimum 2 valid samples per 4 s window
#define DS18B20_MAX_ERR         3U          // Consecutive errors before targeted recovery
#define DS18B20_SEARCH_EVERY    3U          // Run 1-Wire SEARCH ROM pass every ~4 s window
#define DS18B20_UNPLUG_SCANS    2U          // Evict absent dynamic slot after 2 clean scans

#ifndef DS18B20_ROM_WATER
#define DS18B20_ROM_WATER       { 0x28, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x8C }
#endif

/* ============================================================================
 * 4. 6-PROBE GRAPHITE TANK ARRAY & TDS CALIBRATION SETTINGS
 *    - P0: Bottom common reference probe (0 cm)
 *    - P1: Empty-water reference probe (10 cm above P0; also TDS cell pair)
 *    - P2..P4: Intermediate level probes; P5: Full-water reference probe
 *    - Zero-skew 80 us micro-pulsed biphasic excitation + sample-by-sample
 *      polarity alternation cuts Faradaic electrolysis charge by ~68% per read
 *      while enabling 2 Hz (8-sample 25% trimmed mean) acquisition per 4 s.
 * ========================================================================== */
#define PROBE_LEVEL_COUNT       5U          // P1..P5
#define PROBE_ADJ_COUNT         (PROBE_LEVEL_COUNT - 1U) // P1-P2..P4-P5
#define PROBE_SAMPLE_MS         500UL       // 2 Hz sweep cadence (7 sweeps / 4 s window)
#define PROBE_STEP_MS           8UL         // 8 ms spacing between 9 sweep steps (72 ms sweep)
#define PROBE_SETTLE_US         80U         // Micro-pulse settle before S/H capture (80 us)
#define PROBE_DEADTIME_US       30U         // High-Z dead-time between opposite pulses
#define PROBE_WIN_CAP           8U          // 8 sweeps per 4 s window (anchored to burst start)
#define PROBE_MIN_VALID         4U          // Survives 3-sample step confirm within 8 sweeps -> 0 nulls
#define PROBE_VREF_MV           5000UL      // AVCC reference in millivolts
#define PROBE_RS_OHM            1000U       // Series excitation resistor Rs (1.0 kOhm 1%)
#define PROBE_GPIO_RON_OHM      25U         // ATmega32U4 GPIO output driver Ron (~25 Ohm)
#define PROBE_REFF_OHM          (PROBE_RS_OHM + PROBE_GPIO_RON_OHM)
#define PROBE_MAX_JUMP_ADC      300U        // Max ADC jump per 500 ms step before spike reject
#define PROBE_AF_MAX_ADC        180U        // P0 fwd ceiling (~0.88 V even at 0 Ohm short)
#define PROBE_AR_MIN_ADC        840U        // P0 rev floor (~4.10 V even at 0 Ohm short)
#define PROBE_SYM_SUM_MIN       880U        // Healthy Pk/Pa fwd+rev sum lower bound (~1023 - margin)
#define PROBE_SYM_SUM_MAX       1166U       // Healthy Pk/Pa fwd+rev sum upper bound (~1023 + margin)
#define PROBE_MAX_ERR           5U          // Consecutive fault streak before window reset
#define PROBE_R_REPORT_MIN_OHM  20U         // Raw resistance lower capture bound (Ohms)
#define PROBE_R_REPORT_MAX_OHM  65000U      // Raw resistance upper capture bound (Ohms)
#define PROBE_R_JUMP_OHM        12000U      // Raw resistance slew guard per 500 ms step

/* ============================================================================
 * 5. I2C SENSORS CONFIGURATION (SHT40, BMP280, INA3221)
 * ========================================================================== */
#define SHT40_ADDR              0x44U
#define SHT40_CMD_MEAS          0xFDU       // High-precision read (~8.3 ms)
#define SHT40_CMD_HEAT          0x2FU       // 110 mW heater pulse for 1.0 s + read
#define SHT40_CMD_RST           0x94U       // Soft reset (~1 ms)
#define SHT40_SAMPLE_MS         500UL       // 2 Hz (8 samples/4 s; < 0.01 C self-heating)
#define SHT40_WIN_CAP           8U          // 8 samples per 4 s window (25% trimmed mean)
#define SHT40_MIN_VALID         5U          // Minimum valid samples per 4 s window
#define SHT40_MAX_ERR           3U          // Consecutive errors before soft reset

#define BMP280_ADDR_PRI         0x76U       // SDO -> GND
#define BMP280_ADDR_SEC         0x77U       // SDO -> VDDIO
#define BMP280_CHIP_ID          0x58U
#define BMP280_SAMPLE_MS        500UL       // 2 Hz forced mode (8 samples/4 s; ~0.2 mW avg)
#define BMP280_CONV_MS          48UL        // Max conversion time for 2x T + 16x P (44.2 ms)
#define BMP280_WIN_CAP          8U          // 8 samples per 4 s window (25% trimmed mean)
#define BMP280_MIN_VALID        5U          // Minimum valid samples per 4 s window
#define BMP280_MAX_ERR          3U
#define SEA_LEVEL_PA            101325UL    // Standard sea-level pressure in Pa

#define INA3221_ADDR_BASE       0x40U       // A0=GND:0x40, VS:0x41, SDA:0x42, SCL:0x43
#define INA3221_ADDR_COUNT      4U
#define INA3221_CHANNELS        3U
#define INA3221_SHUNT_MOHM      100U        // On-board shunt resistor in milliohms (0.100 Ohm)
#define INA3221_INVERT_SHUNT    1U          // 1: negate shunt voltage (IN+/IN- wired in reverse)
#define INA3221_SAMPLE_MS       500UL       // 2 Hz bursts (8 bursts * 4 hw avg = 32 conv/ch/4 s)
#define INA3221_CONV_MS         115UL       // 3ch * 4avg * 8.312ms * 1.10 max = 109.7ms + margin
#define INA3221_RETRY_PACE_MS   8UL         // Min delay between MASK CVRF retries to prevent I2C flooding
#define INA3221_WIN_CAP         8U          // 8 bursts per 4 s window (25% trimmed mean)
#define INA3221_MIN_VALID       5U          // Minimum valid bursts per 4 s window
#define INA3221_MAX_ERR         3U

/* ============================================================================
 * 6. SIGNAL BOUNDS, SLEW-RATE GUARDS & SHARED FIXED-POINT OFFSETS
 * ========================================================================== */
#define T_OFFSET_C100           5500U       // Shared temperature offset (+55.00 C -> unsigned)
#define SHT_T_MIN_OFF           1500U       // -40.00 C
#define SHT_T_MAX_OFF           18000U      // +125.00 C
#define SHT_T_BASE_OFF          1000U       // SHT40 -45.00 C base offset (-4500 + 5500)
#define RH_RAW_OFFSET           600U        // SHT40 RH offset (-6.00 %RH)
#define RH_RAW_MAX              12500U      // +119.00 %RH unclipped ceiling
#define RH_CLAMP_MAX            10000U      // 100.00 %RH

#define BMP_T_MIN_OFF           1500U       // -40.00 C
#define BMP_T_MAX_OFF           14000U      // +85.00 C
#define BMP_P_MIN_PA            30000UL     // 300.00 hPa
#define BMP_P_MAX_PA            110000UL    // 1100.00 hPa
#define ALT_OFFSET_DM           10000UL     // +1000.0 m offset in decimeters (0.1 m)

#define DS_RAW_MIN              (-880)      // -55.00 C in 1/16 C
#define DS_RAW_MAX              2000        // +125.00 C in 1/16 C
#define DS_T_MAX_OFF            18000U      // +125.00 C

#define CPU_T_OFFSET            55U         // +55 C offset -> unsigned 0..180
#define CPU_T_MIN_OFF           15U         // -40 C
#define CPU_T_MAX_OFF           180U        // +125 C

#define MAX_JUMP_T              800U        // 8.00 C max step (DS18B20 1.3 s interval)
#define SHT40_MAX_JUMP_T        400U        // 4.00 C max step per 500 ms sample
#define SHT40_MAX_JUMP_RH       1000U       // 10.00 %RH max step per 500 ms sample
#define BMP280_MAX_JUMP_T       200U        // 2.00 C max step per 500 ms sample
#define BMP280_MAX_JUMP_P_PA    150UL       // 1.50 hPa (150 Pa) max step per 500 ms sample
#define MAX_JUMP_VBUS_MV        3000U       // 3.000 V max step per 500 ms sample
#define MAX_JUMP_SH_10UV        20000U      // 200.0 mV (2.0 A on 0.1 Ohm) allows relay/pump load steps

#define HEAT_RH_THRESH          9500U       // Trigger SHT40 heater at >= 95.00 %RH
#define HEAT_MAX_T_OFF          11500U      // Never fire heater if T >= 60.00 C
#define HEAT_STREAK_REQ         10U         // Require 10 consecutive high-RH samples (5 s @ 2 Hz)
#define HEAT_COOL_MS            20000UL     // 20 s thermal cooldown blanking after heater pulse
#define HEAT_LOCKOUT_MS         60000UL     // Minimum 60 s between heater pulses

/* ============================================================================
 * 7. TYPED CONFIGURATION ACCESSORS (Stored in Flash / PROGMEM)
 * ========================================================================== */
void config_get_ds18b20_rom(uint8_t slot, uint8_t rom_out[8]);

#endif /* CONFIG_H */
