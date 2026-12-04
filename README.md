# Unattended Multi-Sensor Telemetry & Autonomous Pump Control System

Deterministic, fault-isolated three-node environmental, electrical, rainwater, water-tank telemetry, and automatic pump control architecture pairing an **Arduino Leonardo (`ATmega32U4`, 16 MHz)** data-acquisition node, an autonomous **ESP-07 (`ESP8266`, 160 MHz)** Wi-Fi/MQTT/ESP-NOW monitor bridge (`node_water_monitor.local`), and an autonomous **ESP-12F / NodeMCU (`ESP8266`, 160 MHz)** pump controller (`node_pump_controller.local`).

* **Arduino Leonardo (`leonardo/`):** Bare-metal `avr-gcc` pure Data-Acquisition (DAQ) firmware sampling `BMP280`, `INA3221`, `Rain AO`, `SHT40`, `6x Graphite Tank Probes` (`P0..P5`), `Ultrasonic 9600 bps UART` (`D11`/`PB7`/`PCINT7`), and internal `ADC8` CPU temp at `2 Hz` (`8` samples/`4 s`), plus `1` hardcoded water + up to `5` dynamically discovered `DS18B20` probes (`SEARCH ROM` on `D4`) every `1.3 s` (`3` samples/`4 s`). It reduces windows via `25%` IQR trimmed mean / median-of-3, validates frames against hardware faults and slew-rate spikes, maintains `O(1)` 24-hour rolling statistics in static SRAM (`1,796 B` / `70.2%` static SRAM leaving `764 B` for stack; `24,698 B` / `75.4%` Flash), persists `wrom` water-ROM overrides strictly on explicit command in `42 B` dual A/B EEPROM (`ds_ee_store[3]`), leaves tank level and TDS decisions to ESP-07, and streams JSONL telemetry at `38400 bps` over hardware `USART1` every `4 s`.
* **ESP-07 Monitor Bridge (`esp8266/` — `node_water_monitor`):** Autonomous Wi-Fi STA + mDNS (`node_water_monitor.local`) + hourly SNTP Unix epoch sync + async ICMP gateway ping (`gw_ms`) + Wi-Fi RF-safe `1 Hz` median-5 `A0` ADC (`adc`) + password-protected `ArduinoOTA` (`port 8266`) + flash-wear protection (`RF_NO_CAL` + `WiFi.persistent(false)`) + `7-day` monotonic auto-restart (`rbt`). Computes temperature-compensated TDS (`tds_mgr`, splicing `probes.tds`), derives `/watlvl` (`wlvl` via Schmitt hysteresis + wet-above-dry anomaly safety on `probes.adc`, calibrated `ulvl` when configured, and live ultrasonic `mm`), exchanges `/mac` and bidirectional `WLVD` pings (`el`, `en_rtt`) with the pump controller, handles `reboot` (Leonardo), `reboot_esp` (ESP-07), and `reboot_all` (Leonardo + ESP-07), and publishes four **JSONL MQTT** topics (`/leonardo`, `/watlvl`, `/esp8266`, `/mac`) with multi-broker failover (`mqtt.lan` -> `mqtt.local` -> `192.168.1.1`) and **ESP-NOW** fallback (`wlvl` + `ulvl`). USB/serial debug output is disabled; `UART0` (`GPIO1`/`GPIO3`) talks directly to Leonardo.
* **ESP-12F Pump Controller (`node_pump_controller/` — `node_pump_controller`):** Autonomous pump controller with zero runtime Serial/USB dependencies. Shares non-blocking Wi-Fi, mDNS (`node_pump_controller.local`), hourly SNTP, gateway ICMP ping (`gw_ms`), password-protected `ArduinoOTA`, `RF_NO_CAL`, and `7-day` restart (`rbt`). Subscribes to `water_monitor/node_water_monitor/watlvl` (Priority 1) with automatic **ESP-NOW fallback** (Priority 2) and instant MQTT switch-back (without double-counting same-`seq` promotions), rejects stale/null frames, debounces Auto ON (`2` consecutive `lvl == 0`) & Auto OFF / full-skip (`4` consecutive `lvl >= 5`), runs the 3-slot IST schedule (`07:00`, `15:00`, `21:00`, persisted in `36 B` `PCN3` A/B NV flash), allows safe Manual START in both Auto (`lvl < 5`) and Manual modes while enforcing `30 min` max-run, `5 min` `+1` level fill-check, and `20 s` link-loss interlocks, monitors 3-rail power (`ina3221_mgr`), drives `WS2812B` LEDs, active buzzer, physical START/STOP buttons & AUTO/MANUAL switch, and publishes `/telemetry`, `/events`, `/mac`, and daily `/fill_history`.

---

## Table of Contents

1. [Project Directory Structure](#1-project-directory-structure)
2. [System Architecture, Flash-Wear Protection & Fault Isolation](#2-system-architecture-flash-wear-protection--fault-isolation)
3. [Complete Hardware & Component List (BOM)](#3-complete-hardware--component-list-bom)
4. [Complete Pinout Tables (Arduino Leonardo & ESP-07)](#4-complete-pinout-tables-arduino-leonardo--esp-07)
5. [Full Wiring Schematics & Hardware Connection Diagrams](#5-full-wiring-schematics--hardware-connection-diagrams)
6. [Water Tank Probe Placement & Biphasic Measurement Principle](#6-water-tank-probe-placement--biphasic-measurement-principle)
7. [Onboard Status LEDs & Supervisor Fail-Safe](#7-onboard-status-leds--supervisor-fail-safe)
8. [JSONL UART Protocol & Independent MQTT Topics](#8-jsonl-uart-protocol--independent-mqtt-topics)
9. [Configuration, Calibration & First-Boot Setup](#9-configuration-calibration--first-boot-setup)
10. [Universal Makefile Build, Test & Upload Commands](#10-universal-makefile-build-test--upload-commands)
11. [Hardware Notes & Troubleshooting](#11-hardware-notes--troubleshooting)

---

## 1. Project Directory Structure

```text
/home/YOUR_USER/embedded/
├── .env.example                            # Template for gitignored .env Wi-Fi/MQTT/OTA/MAC/ROM settings
├── .gitignore                              # Allowlist keeping secrets and scratch/report files out of git
├── Makefile                                # Parallel, ccache-accelerated build, upload, monitor, test & audit interface
├── README.md                               # Complete hardware, wiring, protocol & setup reference
├── mqtt_docs.md                            # Authoritative MQTT topics, JSONL schemas & /cmd specification
├── water_monitor_pump_controller_dashboard.html # Standalone live WebSocket MQTT dashboard
├── scripts/
│   ├── jsonl_v2.py                         # Legacy/utility JSONL script helper
│   ├── load_env.py                         # PlatformIO/Makefile .env credential & macro injector
│   ├── monesp.py                           # Zero-dependency Python MQTT 3.1.1 live pretty-JSON monitor (`make monesp`)
│   ├── monleo.py                           # Leonardo USB CDC serial monitor helper (`make monleo`)
│   ├── pio_ccache.py                       # PlatformIO build wrapper routing Xtensa gcc/g++ through ccache
│   └── test_load_env.py                    # Unit tests for scripts/load_env.py
├── leonardo/                               # ATmega32U4 bare-metal avr-gcc firmware
│   ├── main.c / main.h                     # 1 ms Timer0 clock, 2-phase 4x ADC8 die temp, WDT & supervisor loop
│   ├── config.c / config.h                 # Centralized pin map, default water ROM & INA3221 shunt config
│   ├── sampler.c / sampler.h               # Slew guards, multi-rate 25% IQR trimmed mean, 24h O(1) stats & CRC-8
│   ├── adc_hal.c / adc_hal.h               # Shared AVCC-parked ADC HAL & bounded conversion watchdog
│   ├── twi.c / twi.h                       # Non-blocking interrupt-driven I2C master & 25 ms bus recovery
│   ├── sht40.c / sht40.h                   # Sensirion SHT40 2 Hz acquisition (0x44) & anti-condensation heater
│   ├── bmp280.c / bmp280.h                 # Bosch BMP280 2 Hz acquisition (0x76/0x77) & 32-bit ISA altitude LUT
│   ├── ina3221.c / ina3221.h               # TI INA3221 2 Hz (AVG=4) 3-channel 24V/5V/3.3V bus/shunt V, I, W driver
│   ├── ds18b20.c / ds18b20.h               # 1-Wire bit HAL, SEARCH ROM dynamic slots, A/B EEPROM wrom & EMI recovery
│   ├── probe.c / probe.h                   # 6-probe 80 us biphasic array: P0-ref ADC/V, P0-Pk & P(k-1)-Pk R
│   ├── rain.c / rain.h                     # Rainwater 4x burst analog ADC9 (D12/A11) acquisition
│   ├── ultrasonic.c / ultrasonic.h         # 1-pin 9600 bps Timer3/PCINT7 RX (D11/PB7) for A02YYUW / AJ-SR04M
│   ├── uart.c / uart.h                     # 38400 bps USART1 ISR ring buffers, command parser & zero-copy JSONL TX
│   ├── led.c / led.h                       # Built-in D13 status LED blinker & Timer1 250 ms supervisor ISR
│   └── tests/test_firmware.c               # Host ASan/UBSan unit & 50,000-iteration UART/math fuzz tests
├── esp8266/                                # ESP-07 / ESP8266 autonomous Wi-Fi, NTP, OTA, MQTT & ESP-NOW bridge
│   ├── platformio.ini                      # PlatformIO envs (esp07 1MB, nodemcuv2 4MB, 160 MHz, ccache, USB & OTA)
│   ├── include/
│   │   ├── config.h                        # Wi-Fi, mDNS, SNTP, MQTT, TDS/wlvl/ulvl defaults, ESP-NOW & OTA config
│   │   ├── secrets.example.h               # Optional template for gitignored secrets.h credential/MAC overrides
│   │   ├── wifi_mgr.h                      # Non-blocking Wi-Fi STA, backoff, mDNS, SNTP & async ICMP ping
│   │   ├── ota_mgr.h                       # Password-protected ArduinoOTA update manager (port 8266)
│   │   ├── leo_uart.h                      # Zero-copy 38400 bps UART0 JSONL bridge, TDS splice & level extractor
│   │   ├── mqtt_mgr.h                      # Non-blocking espMqttClient failover, /cmd handler & JSONL outboxes
│   │   ├── espnow_link.h                   # 16-byte CRC-16 ESP-NOW transmitter, RTT ping & MAC pairing
│   │   ├── tds_mgr.h                       # Temperature-compensated TDS & dual-sector EEPROM config store
│   │   └── status_led.h                    # Non-blocking GPIO2 onboard LED state evaluator
│   ├── src/                                # main.cpp, wifi_mgr, ota_mgr, leo_uart, mqtt_mgr, espnow_link, tds_mgr, status_led
│   └── tests/test_esp8266.cpp              # Host ASan/UBSan unit & fuzz tests
├── node_pump_controller/                   # ESP-12F / NodeMCU autonomous pump controller firmware
│   ├── platformio.ini                      # PlatformIO envs (esp12f, nodemcuv2, 160 MHz, ccache, USB & OTA)
│   ├── include/                            # config.h, secrets.example.h, wifi_mgr, ota_mgr, nv_store, input_mgr,
│   │                                       # ina3221_mgr, buzzer, led_strip, espnow_rx, pump_ctrl, mqtt_mgr, status_led
│   ├── src/                                # Zero-Serial setup, RF_NO_CAL, 4 s WDT, 7-day restart & pump loop
│   └── tests/test_pump_controller.cpp      # Host ASan/UBSan unit & fuzz tests
└── extras/                                 # Standalone supporting utilities
    ├── ds18b20_rom_scanner/                # ESP8266 1-Wire ROM scanner sketch
    └── leonardo_ds18b20_scanner/           # Standalone Arduino Leonardo USB CDC 1-Wire ROM scanner (`make build-ds18b20-scanner`)
```

## 2. System Architecture, Flash-Wear Protection & Fault Isolation

### High-Level Three-Node Data & Control Flow

```text
  [SHT40]  [BMP280]  [INA3221]  [1..6x DS18B20]  [6x Probes]   [Rain AO]  [Ultrasonic]
     │        │          │             │              │             │           │
     └─── I2C (D2/D3) ───┘        1-Wire (D4)    D5..D10+A5..A0  D12/A11    D11/PB7 (TX)
              │                        │              │             │           │
              └────────────────────────┴──────┬───────┴─────────────┴───────────┘
                                              ▼
                                   ┌───────────────────────────────────────┐
                                   │   Arduino Leonardo (ATmega32U4)       │
                                   │   - Multi-rate 0.77-2 Hz & 25% IQR    │
                                   │   - O(1) 24h [live, avg, min, max]    │
                                   │   - Command-only 42B A/B wrom EEPROM  │
                                   │   - 2 s WDT + 7-day auto-restart      │
                                   └──────────────────┬────────────────────┘
                                                      │ Hardware USART1 (38400 bps, 8N1)
                                                      │ D0 (RX1) / D1 (TX1) <-> BSS138 Shifter
                                                      ▼
                                   ┌───────────────────────────────────────┐
                                   │  ESP-07 Monitor (node_water_monitor)  │
                                   │  - Silent UART0 + TDS splice (tds_mgr)│
                                   │  - mDNS + hourly SNTP + OTA (8266)    │
                                   │  - RF_NO_CAL + WiFi.persistent(0)     │
                                   │  - /leonardo,/watlvl,/esp8266,/mac    │
                                   └──────┬──────────┬──────────┬──────────┘
                                          │          │          │
                 Topic 1: .../leonardo    │          │          │ ESP-NOW (16 B CRC-16)
                 Topic 3: .../esp8266     ▼          ▼          │ (Backup when Wi-Fi/MQTT down)
                 [MQTT Broker Failover: mqtt.lan -> 192.168.1.1]│
                                                     │          │
                                Topic 2: .../watlvl  │          │
                                (Priority 1: 0..5)   ▼          ▼
                                   ┌───────────────────────────────────────┐
                                   │ ESP-12F Pump (node_pump_controller)   │
                                   │ - Zero Serial/USB dependencies        │
                                   │ - MQTT primary -> ESP-NOW fallback    │
                                   │ - Dedup, stale & 20 s fail-safe OFF   │
                                   │ - SSR GPIO5 (ON==0, OFF==5, 07:00 IST)│
                                   │ - /telemetry, /events, /mac,          │
                                   │   /fill_history                       │
                                   └───────────────────────────────────────┘
```

### Aggressive Flash-Wear Protection (Both MCUs)

Both microcontrollers keep all telemetry, rolling statistics, ring buffers, network state, and uptime counters strictly in RAM and eliminate background SDK/library flash writes:

* **Arduino Leonardo (`ATmega32U4`):**
  * **Minimal Command-Only A/B EEPROM Persistence:** Executes zero periodic loop writes and zero `SPM` self-programming instructions. All 24-hour accumulators, sample windows, fault states, and UART ring buffers live strictly in static SRAM (`1,796 B` of `2,560 B`). EEPROM (`42 B` dual A/B `ds_ee_store[3]`, skipping `0x0000`) is written *only* on an explicit `{"wrom":...}` command.
  * **Boot-Time RAM Caching (`ds18b20.c`):** The `DS18B20` default water ROM (`DS18B20_ROM_WATER`) or persisted `ds_ee_store` override is loaded **once at boot** into SRAM, avoiding flash/EEPROM reads during acquisition loops.
* **ESP-07 (`ESP8266`):**
  * **Suppress Periodic SDK `RF_CAL` Flash Erases (`main.cpp`):** Declares `RF_MODE(RF_NO_CAL)` so the NonOS SDK reuses existing RF calibration data without erasing/rewriting the `RF_CAL` flash sector (`flash_size - 0x4000`) on periodic `7-day` restarts.
  * **Suppress Wi-Fi Credential Flash Writes (`wifi_mgr.cpp`):** Enforces `WiFi.persistent(false)` during initialization and before every `WiFi.begin()` / `WiFi.disconnect()` call so station credentials stay in RAM (`wifi_station_set_config_current`) and never write to the SDK system parameter flash sector.
  * **Explicit Dirty-Flag Dual-Sector Flash Persistence (`tds_mgr.cpp`):** Runtime TDS calibration (`k25`, `alpha`, `r_lead`), Schmitt level thresholds (`wet_on`, `wet_off`), ultrasonic calibration (`u_empty`, `u_full`), and peer MAC/custom `wrom` state reside in dedicated A/B flash sectors written *only* when an explicit command changes values (`0` writes on steady-state loops or MQTT drops).
  * **Power-Safe Explicit OTA Only (`ota_mgr.cpp`):** Flash writes happen **only** during an explicit password-authenticated `ArduinoOTA` update (`port 8266`). `ArduinoOTA` writes the incoming binary into unused upper flash, validates its MD5/CRC checksum before switching the `eboot` boot vector (preserving the active firmware if power drops mid-update), and pauses UART/MQTT traffic while writing flash.

### Complete Operational Independence & Fault Isolation

Every subsystem initializes, runs, detects faults, and recovers independently without blocking `loop()` or cascading into unrelated modules:

| Failure Scenario | Affected Subsystem | Unaffected Subsystems (Continue Operating Normally) |
| :--- | :--- | :--- |
| **Single sensor disconnects / shorts / EMI glitch** | Emits `null` for that sensor only; runs per-sensor recovery | All other I2C, 1-Wire, probe, rain & CPU sensors, `24 h` stats, LED & `38400 bps` UART TX |
| **I2C slave hangs SDA/SCL** | `25 ms` `twi.c` watchdog runs 9-clock recovery & resets only stalled owner | Other I2C devices, `DS18B20`, tank probes, rain sensor, UART & LED supervisor |
| **Wi-Fi connects, NTP servers unreachable** | `wifi_mgr` retries SNTP every `60 s` (`NTP_RETRY_UNSYNCED_MS`) while unsynced | Wi-Fi STA, `mDNS`, `ArduinoOTA`, `UART0` bridge & `4 s` JSONL MQTT publishing (`ep: 0`) |
| **MQTT broker offline / drops packets** | `FastMqttClient` (`250 ms` TCP timeout) rotates `mqtt.lan -> mqtt.local -> 192.168.1.1` with `1–30 s` backoff | Wi-Fi STA, `mDNS`, hourly SNTP, `ArduinoOTA`, `UART0` frame intake & `4 s` WDT |
| **OTA update fails or aborts** | `ota_on_error()` clears `OTA_ST_UPDATING` (`OTA_ST_ERROR`) immediately | `UART0` epoch sync, `4 s` MQTT telemetry streams, Wi-Fi, `mDNS` & SNTP |
| **Leonardo UART disconnected or stalled** | ESP-07 flags `"leo_link":"waiting"` or `"stale"` after `12 s` | ESP-07 `4 s` internal MQTT telemetry, Wi-Fi, `mDNS`, SNTP & `ArduinoOTA` |

### Arduino Leonardo (`leonardo/`)
* **Continuous Real-Time Execution & Zero Heap Allocation:** Runs at `16 MHz` with zero `malloc`/heap usage (`1,796 B` static SRAM out of `2,560 B`; `24,698 B` Flash out of `28,672 B` behind 4 KB Caterina), interrupt-driven `USART1` (`512 B` TX ring, `64 B` RX ring), interrupt-driven `TWI` (I2C), and `1 ms` Timer0 scheduling.
* **Complete Per-Module Fault Isolation & Self-Recovery:**
  * **I2C (`twi.c`):** `25 ms` hardware bus hang watchdog executes per-owner 9-clock open-drain SCL recovery and resets only the stalled device (`SHT40`, `BMP280`, or `INA3221`); supervisor operations (`service_supervisor_ops`) run right after watchdog recovery so a shorted I2C bus never starves `wrom` or reboots.
  * **1-Wire (`ds18b20.c`) 3-Tier EMI Recovery:**
    * *Tier 1 (Transient EMI bit flip during read):* Re-reads only the affected sensor's scratchpad once (`Match ROM 0x55` + `Read Scratchpad 0xBE`) before marking a sample failed—recovering valid conversions in `< 1.5 ms` without resetting the bus or touching the other sensor.
    * *Tier 2 (Single-sensor scratchpad/POR corruption):* If EMI resets a sensor's volatile config (`(rx[4] & 0x60) != 0x60` or `+85.00 °C` POR register `0x0550`), re-writes `12-bit` configuration (`0x4E`) to **only that ROM** (bounded by `DS18B20_CFG_MAX_TRIES = 2` for immutable clones).
    * *Tier 3 (1-Wire slave FSM desync / stuck line):* Executes an extended `600 µs` 1-Wire bus recovery pulse (`ow_bus_recover()`) only when `!ow_is_idle_high()` confirms a stuck low line—never wasting recovery time on an idle open bus.
  * **ADC & Analog Sensors (`adc_hal.c`, `probe.c`, `rain.c`, `main.c`):** Shared `adc_hal` parks `ADMUX` on `AVCC` (`5.0 V`) so `probe.c` and `rain.c` read consecutive `AVCC` channels cleanly, with symmetric rail checks (`probe_pair_rails_ok()`) catching open `P0` / shorted `Pk` wiring. Internal die temperature (`ADC8`) uses a non-blocking `30 ms` 2-phase settle (`CPU_TEMP_REF_SETTLE_MS`) for the `2.56 V` reference (`100 nF` `AREF` cap) before converting and returning `ADMUX` to `AVCC` (`5 ms` settle). Bounded conversion guards auto-reset `ADEN` if an ADC conversion stalls, and phase-anchored `rain_poll()` maintains `2 Hz` (`8` bursts/`4 s`).
  * **UART (`uart.c`):** Tracks hardware framing/overrun/parity errors (`FE1`, `DOR1`, `UPE1`), embedded NUL bytes, and RX ring overflows; latches inbound link staleness after `60 s` (`UART_RX_STALE_MS = 60000 ms`, both on cold boot silence and post-RX timeout across 49.7-day wrap).
  * **Hardware Watchdog & 7-Day Reboot:** `2 s` hardware watchdog (`WDTO_2S`), Timer1 `250 ms` `hb_alive` supervisor ISR on `D13`, and mandatory monotonic **7-day (`604,800 s`)** uptime auto-reboot immune to NTP/epoch jumps.

### ESP-07 (`esp8266/`)
* **Silent Native Hardware `UART0` (`GPIO1` TX / `GPIO3` RX):** `Serial.setDebugOutput(false)` and `-DNO_GLOBAL_SERIAL1` disable all SDK/lwIP/boot debug prints. Only valid JSONL commands (`{"ep":<epoch>}\n` and `{"cmd":"reboot"}\n`) are ever transmitted to Leonardo, and received JSONL frames are validated (rejecting embedded NUL bytes and malformed framing) and dispatched in-place without intermediate buffer copies.
* **Non-Blocking Wi-Fi, mDNS & SNTP (`wifi_mgr.cpp`):**
  * Runs at `160 MHz` (`board_build.f_cpu = 160000000L`) for fast `38400 bps` UART0 ring draining and TCP/IP processing.
  * Connects to Wi-Fi autonomously on boot, fast-fails immediately on `WL_CONNECT_FAILED` / `WL_NO_SSID_AVAIL` with capped exponential backoff (`1 s` to `30 s`), and advertises `node_water_monitor.local` via mDNS (`MDNS.begin(DEVICE_HOSTNAME)` with `5 s` retry while connected + `MDNS.update()`).
  * Synchronizes Unix epoch time hourly (`3,600,000 ms`)—and retries every `60 s` (`NTP_RETRY_UNSYNCED_MS`) while initially unsynced—against three NTP servers in strict priority order:
    1. `time.cloudflare.com`
    2. `time.google.com`
    3. `192.168.1.1` (`mqtt.local` local OpenWrt router)
  * If all NTP servers are temporarily unreachable, the 64-bit hardware microsecond clock maintains monotonic Unix epoch time from the last valid synchronization while all other services keep running.
* **Non-Blocking `4 s` JSONL MQTT (`mqtt_mgr.cpp`):**
  * Uses `espMqttClient` (`ClientSync` over `WiFiClient` with `250 ms` bounded TCP SYN timeout, `g_mqtt.loop()`, and `g_mqtt.disconnected()` reconnect guard), static buffers (`EMC_RX_BUFFER_SIZE=256`, `EMC_TX_BUFFER_SIZE=1184`), non-blocking lwIP DNS resolution (`dns_gethostbyname`), zero dynamic `String` heap allocations, and sequential failover across `mqtt.lan` -> `mqtt.local` -> `192.168.1.1`.
  * Publishes **four JSONL streams** (`/leonardo`, `/watlvl`, `/esp8266`, `/mac`) using isolated static ring outboxes (`2` slots each for `/leonardo`, `/watlvl`, `/esp8266`) drained in round-robin order—congestion or drops on one topic never interrupt another, and MQTT outages never affect UART, NTP, or OTA.
* **Password-Protected `ArduinoOTA` (`ota_mgr.cpp`):**
  * Listens on TCP/UDP port `8266` with mandatory password authentication (`OTA_PASSWORD` in `esp8266/include/config.h`).
  * Pauses outbound UART and MQTT transmissions during active OTA flash writes (`OTA_ST_UPDATING`) and reboots cleanly upon completion.
* **Mandatory 7-Day Monotonic Auto-Restart (`main.cpp`):**
  * Tracks continuous uptime via a 64-bit millisecond accumulator (`g_uptime_ms`) using unsigned `millis()` deltas (immune to 49.7-day rollover and NTP jumps).
  * At `ESP_REBOOT_UPTIME_S` (`604,800 s` = `7 days`), defers if an OTA update or UART command TX is in progress, otherwise feeds the WDT, cleanly disconnects MQTT (`mqtt_mgr_shutdown()`), flushes `UART0`, and calls `ESP.restart()`, automatically reconnecting to Wi-Fi, mDNS, SNTP, and MQTT on boot.

---

## 3. Complete Hardware & Component List (BOM)

### Microcontrollers & Logic-Level Translation
| Qty | Component | Specification / Notes |
| :-: | :--- | :--- |
| 1 | **Arduino Leonardo** (`ATmega32U4`) | `16 MHz`, `5.0V` logic, powered directly via `5V` pin from `5.0V` buck converter |
| 1 | **ESP-07 (`ESP8266`)** (`node_water_monitor`) | `160 MHz`, `3.3V` logic, `1 MB` Flash (`eagle.flash.1m.ld`), native `UART0` (`GPIO1`/`GPIO3`) |
| 1 | **ESP-12F / NodeMCU (`ESP8266`)** (`node_pump_controller`) | `160 MHz`, `3.3V` logic, `4 MB` Flash, drives pump relay (`GPIO5`), zero Serial/USB dependency |
| 1 | **Pump Relay Module** | Opto-isolated / transistor-driven relay (`GPIO5` control, mains-rated contacts for water pump) |
| 1 | **4-Channel Bidirectional MOSFET Level Shifter** | `BSS138`-based (`5.0V` HV <-> `3.3V` LV) for `SHT40`, `BMP280`, and `ESP-07 UART0` |

### Sensors & Probes
| Qty | Component | Interface / Address | Measured Parameters |
| :-: | :--- | :--- | :--- |
| 1 | **Sensirion SHT40** | I2C (`0x44`, `3.3V`) | Air Temperature (`0.01 °C`), Relative Humidity (`0.01 %RH`), anti-condensation heater |
| 1 | **Bosch BMP280** | I2C (`0x76` or `0x77`, `3.3V`) | Temperature (`0.01 °C`), Barometric Pressure (`0.01 hPa`), ISA Altitude (`0.1 m`) |
| 1 | **TI INA3221** (3-Channel) | I2C (`0x40..0x43`, `5.0V`) | 3x Bus Voltage (`V`), Current (`mA`), Power (`W`), Shunt Voltage (`mV`) |
| 2 | **Maxim DS18B20** (Waterproof) | 1-Wire (`D4`, `5.0V`) | `12-bit` (`0.0625 °C`) Water Temp (submerged) & Ambient Temp (unshaded) |
| 6 | **Graphite Rods** (`6–8 mm` dia.) | GPIO + ADC (`D5..D10`, `A0..A5`) | `P0` bottom common + `P1..P5` level probes (`ADC`, `V`, `r1` Ω, `TDS` ppm) |
| 1 | **Rainwater Sensor Module** (`AO`) | ADC (`D12/A11`, `5.0V`) | Rain pad analog voltage (`0..1023` ADC, `0..5.000 V`) |

### Power Supply, Resistors, Capacitors & Cabling
| Qty | Component | Value / Rating | Placement & Purpose |
| :-: | :--- | :--- | :--- |
| 1 | **5.0V Buck Converter** | Regulated `5.0V` DC | Powers Leonardo `5V` pin, `INA3221`, `2x DS18B20`, `Rain Sensor`, and shifter `HV` |
| 1 | **3.3V Buck Converter** | Regulated `3.3V` DC | Powers `ESP-07 VCC`, `SHT40`, `BMP280`, and shifter `LV` |
| 5 | **Metal Film Resistors ($R_s$)** | `1.0 kΩ`, `1%`, `0.25W` | Series excitation resistors from `D5..D9` to tank probes `P1..P5` |
| 7 | **Resistors ($R_{\text{prot}}$)** | `1.0 kΩ`, `0.25W` | Series protection resistors on `A0..A5` (`P0..P5`) and `D12/A11` (`Rain AO`) |
| 1 | **Resistor ($R_0$)** | `47 Ω`, `0.25W` | Current-limiting series resistor from `D10` to common tank probe `P0` |
| 2 | **I2C Pull-Up Resistors** | `4.7 kΩ`, `0.25W` | `SDA -> 5V` and `SCL -> 5V` on the `5.0V` I2C bus side |
| 1 | **1-Wire Pull-Up Resistor** | `2.2 kΩ`, `0.25W` | `D4 (DQ) -> 5V` for `5 m` shielded Cat6 cable capacitance |
| 4 | **ESP-07 Strapping Resistors** | `10 kΩ`, `0.25W` | `CH_PD -> 3.3V`, `GPIO0 -> 3.3V`, `GPIO2 -> 3.3V`, `GPIO15 -> GND` |
| 4 | **MLCC Capacitors** | `100 nF`, `50V` X7R | `AREF -> GND`, `5V -> GND` near Leonardo, `3.3V -> GND` near ESP-07, and far `DS18B20 5V -> GND` |
| 2 | **Bulk + MLCC Capacitors** | `100 µF` + `1 µF` | `5.0V -> GND` and `3.3V -> GND` buck converter output decoupling |
| 1 | **Shielded Cat6 Cable** | `~5 m` STP/FTP | Carries `5.0V`, `GND`, and `DQ` to the two waterproof `DS18B20` probes |

---

## 4. Complete Pinout Tables (Arduino Leonardo & ESP-07)

### 4.1 Arduino Leonardo (`ATmega32U4`, `5.0V` Logic) Pinout

| Leonardo Pin | AVR Port / ADC | Direction | Connected To | Series / Pull Component |
| :--- | :--- | :--- | :--- | :--- |
| **`D0` (`RX1`)** | `PD2` | Input (Pull-up) | Level Shifter `HV1` (<- `LV1` <- ESP-07 `TXD` / `GPIO1`) | Internal pull-up enabled |
| **`D1` (`TX1`)** | `PD3` | Output | Level Shifter `HV2` (-> `LV2` -> ESP-07 `RXD` / `GPIO3`) | Direct `5.0V` `USART1` (`38400 bps`) |
| **`D2` (`SDA`)** | `PD1` | Open-Drain I/O | `INA3221 SDA` + Shifter `HV3` (<-> `LV3` <-> `SHT40`/`BMP280`) | `4.7 kΩ` pull-up to `5.0V` |
| **`D3` (`SCL`)** | `PD0` | Open-Drain I/O | `INA3221 SCL` + Shifter `HV4` (<-> `LV4` <-> `SHT40`/`BMP280`) | `4.7 kΩ` pull-up to `5.0V` |
| **`D4`** | `PD4` | Open-Drain I/O | `2x DS18B20 DQ` (Water + Ambient over 5 m Cat6) | `2.2 kΩ` pull-up to `5.0V` |
| **`D5`** | `PC6` | Tri-state / Out | Tank Level Probe **`P1`** (Empty ref, `10 cm` above `P0`) | `1.0 kΩ` (`1%`) series $R_s$ |
| **`D6`** | `PD7` | Tri-state / Out | Tank Level Probe **`P2`** (Intermediate Level 2) | `1.0 kΩ` (`1%`) series $R_s$ |
| **`D7`** | `PE6` | Tri-state / Out | Tank Level Probe **`P3`** (Intermediate Level 3) | `1.0 kΩ` (`1%`) series $R_s$ |
| **`D8`** | `PB4` | Tri-state / Out | Tank Level Probe **`P4`** (Intermediate Level 4) | `1.0 kΩ` (`1%`) series $R_s$ |
| **`D9`** | `PB5` | Tri-state / Out | Tank Level Probe **`P5`** (Full-water reference) | `1.0 kΩ` (`1%`) series $R_s$ |
| **`D10`** | `PB6` | Tri-state / Out | Tank Bottom Common Probe **`P0`** (`0 cm` reference) | `47 Ω` series $R_0$ |
| **`D11`** | `PB7` (`PCINT7`) | Input (`Timer3` SW UART) | **Ultrasonic Sensor `TX` (`9600 bps` 8N1)** (`A02YYUW` / `AJ-SR04M`) | `USONIC_RX_PULLUP=1` (internal pull-up) |
| **`D12` (`A11`)** | `PD6` (`ADC9`) | Analog Input | **Rainwater Sensor `AO`** (Analog Pad Output) | `1.0 kΩ` series protection resistor |
| **`D13`** | `PC7` | Output | **Arduino Leonardo Built-In Status LED (`LED_BUILTIN`)** | Onboard resistor + yellow LED |
| **`A0`** | `PF7` (`ADC7`) | Analog Input | Sense node of Common Probe **`P0`** (`0 cm`, paired with `D10`) | `1.0 kΩ` $R_{\text{prot}}$ series resistor |
| **`A1`** | `PF6` (`ADC6`) | Analog Input | Sense node of Probe **`P5`** (Full ref, paired with `D9`) | `1.0 kΩ` $R_{\text{prot}}$ series resistor |
| **`A2`** | `PF5` (`ADC5`) | Analog Input | Sense node of Probe **`P4`** (Level 4, paired with `D8`) | `1.0 kΩ` $R_{\text{prot}}$ series resistor |
| **`A3`** | `PF4` (`ADC4`) | Analog Input | Sense node of Probe **`P3`** (Level 3, paired with `D7`) | `1.0 kΩ` $R_{\text{prot}}$ series resistor |
| **`A4`** | `PF1` (`ADC1`) | Analog Input | Sense node of Probe **`P2`** (Level 2, paired with `D6`) | `1.0 kΩ` $R_{\text{prot}}$ series resistor |
| **`A5`** | `PF0` (`ADC0`) | Analog Input | Sense node of Probe **`P1`** (Empty ref `+10 cm`, paired with `D5`) | `1.0 kΩ` $R_{\text{prot}}$ series resistor |
| **`AREF`** | `AREF` | Analog Ref | External decoupling capacitor only | `100 nF` MLCC to `GND` |
| **`5V` / `GND`** | `VCC` / `GND` | Power Input | External `5.0V` Buck Converter & Star Ground | `100 µF` + `1 µF` + `100 nF` to `GND` |

### 4.2 ESP-07 (`ESP8266`, `3.3V` Logic) Pinout & Boot Strapping

> **Voltage Warning:** ESP-07 I/O pins are **strictly `3.3V`**. Never connect `5.0V` signals from the Arduino Leonardo directly to `GPIO1` (`TXD`) or `GPIO3` (`RXD`) without the `BSS138` bidirectional level shifter.

| ESP-07 Pin | Function / Direction | Connected To | Required External Component |
| :--- | :--- | :--- | :--- |
| **`VCC`** | `3.3V` Power Input | External `3.3V` Buck Converter (`3.3V` rail) | `100 µF` + `100 nF` decoupling to `GND` |
| **`GND`** | Ground | Common Star Ground (`GND`) | Shared with Leonardo & buck converters |
| **`TXD` (`GPIO1`)** | Hardware `UART0` TX | Level Shifter `LV1` (-> `HV1` -> Leonardo `D0` / `RX1`) | `38400 bps` 8N1 (debug output disabled) |
| **`RXD` (`GPIO3`)** | Hardware `UART0` RX | Level Shifter `LV2` (<- `HV2` <- Leonardo `D1` / `TX1`) | `38400 bps` 8N1 |
| **`CH_PD` (`EN`)** | Chip Enable (Active High) | `3.3V` Rail | `10 kΩ` pull-up resistor to `3.3V` |
| **`RST`** | External Reset (Active Low) | `3.3V` Rail (or momentary reset button to `GND`) | `10 kΩ` pull-up to `3.3V` (+ opt. `100 nF` to `GND`) |
| **`GPIO0`** | Boot Mode Select | `3.3V` Rail (Run) / `GND` (UART0 Flash Mode) | `10 kΩ` pull-up to `3.3V` + flash jumper |
| **`GPIO2`** | Boot Strap + Onboard Blue LED | `3.3V` Rail (active-low onboard blue LED) | `10 kΩ` pull-up to `3.3V` (must be HIGH at boot) |
| **`GPIO15`** | Boot Mode Select | `GND` | `10 kΩ` pull-down resistor to `GND` (must be LOW at boot) |
| **`ADC` (`A0`)** | Analog Input (`0..1023`) | Sampled at `1 Hz` (`1000 ms`, 5-sample median) | Reported as `adc` on `/esp8266`; paused during Wi-Fi scan & OTA for RF safety |
| **`GPIO4, 5, 12, 13, 14, 16`** | Unused | Leave unconnected / floating | Not used in production firmware |

### 4.3 NodeMCU ESP-12F (`node_pump_controller`, `3.3 V` Logic) Pinout

| NodeMCU Pin | ESP8266 GPIO | Direction | Connected To | Notes / Boot Safety |
| :--- | :--- | :--- | :--- | :--- |
| **`A0`** | `ADC0` | Analog Input | 3-Way Mode Switch (`LOW` <= 300 = Auto, `HIGH` >= 720 = Manual) | 10 Hz median-5 + rolling avg + hysteresis (400 ms stable) |
| **`D1`** | `GPIO5` | Digital Output | **100 A DC-AC SSR Control (`PUMP_SSR_PIN`)** | Active `HIGH` = ON, `LOW` = OFF; glitch-free boot `LOW` + external `10 kΩ` pull-down |
| **`D2`** | `GPIO4` | Digital Output | **30 A Mechanical Relay (`PUMP_RELAY_PIN`)** | Active `LOW` = ON, `HIGH` = OFF; glitch-free High-Z + `10 kΩ` pull-up; `2 s` ON / `3 s` OFF SSR sequencing |
| **`D5`** | `GPIO14` | Open-Drain I2C | **INA3221 `SDA`** (`3.3 V`, `0x40..0x43`) | `4.7 kΩ` pull-up to `3.3 V`; non-strapping |
| **`D6`** | `GPIO12` | Open-Drain I2C | **INA3221 `SCL`** (`3.3 V`) | `4.7 kΩ` pull-up to `3.3 V`; non-strapping |
| **`D7`** | `GPIO13` | Digital Input | **START Pushbutton** (momentary to GND) | Internal `INPUT_PULLUP`, active-`LOW`, 3 s hold |
| **`D3`** | `GPIO0` | Digital Input | **STOP Pushbutton** (momentary to GND) | Mandatory `10 kΩ` boot pull-up, active-`LOW`, 3 s hold (START+STOP 3 s = fault ACK) |
| **`D8`** | `GPIO15` | Digital Output | **NMOS Buzzer Gate** | Active `HIGH` = ON; onboard `10 kΩ` pull-down satisfies boot `LOW` strap & keeps buzzer silent at boot |
| **`D4`** | `GPIO2` | Hardware `UART1 TX` | **8-LED WS2812B Strip `DIN`** (via `330 Ω`) | Hardware FIFO (`NeoPixelBus`), zero IRQ lock; high-Z CMOS input preserves boot `HIGH` strap |
| **`D0`** | `GPIO16` | Digital Output | NodeMCU Aux Status LED (active-`LOW`) | OTA fast blink / Wi-Fi slow blink / level RX pulse |
| **`TX`/`RX`** | `GPIO1`/`3` | Unused at runtime | USB flashing only | Runtime UART/Serial completely disabled |

---

## 5. Full Wiring Schematics & Hardware Connection Diagrams

### 5.1 Power Distribution, Voltage Rails & Decoupling

```text
  [External 5.0V Buck] ──┬──► Arduino Leonardo 5V Pin (bypassing barrel jack / VIN)
                         ├──► TI INA3221 VCC (5.0V)
                         ├──► 2x DS18B20 VDD (5.0V via Cat6 twisted pair)
                         ├──► Rainwater Sensor Module VCC (5.0V)
                         ├──► BSS138 Level Shifter HV (5.0V reference)
                         ├──[ 100 µF ]──┬──[ 1 µF ]──┬──[ 100 nF ]──► Star GND
                                        │            │
  [External 3.3V Buck] ──┬──► ESP-07 VCC│            │
                         ├──► SHT40 VDD │            │
                         ├──► BMP280 VDD│            │
                         ├──► BSS138 Level Shifter LV (3.3V reference)
                         └──[ 100 µF ]──┴──[ 100 nF ]┴──────────────► Star GND

  Leonardo AREF ─────────[ 100 nF MLCC ]────────────────────────────► Star GND
```

### 5.2 Shared Multi-Voltage I2C Bus (`INA3221` @ `5.0V` + `SHT40` & `BMP280` @ `3.3V`)

```text
                   5.0V Rail                                 3.3V Rail
                  ┌────┴────┐                               ┌────┴────┐
               [4.7k]    [4.7k]                       (Built-in 10k pull-ups on
                  │         │                          shifter LV, SHT40, BMP280)
  Leonardo D2 ────┼─────────┼────┬────► INA3221 SDA (5V)
  (SDA / PD1)     │         │    │
                  │         │    └────► Shifter HV3 <==> LV3 ──┬──► SHT40 SDA (3.3V)
                  │         │                                  └──► BMP280 SDA (3.3V)
                  │         │
  Leonardo D3 ────┴─────────┼────┬────► INA3221 SCL (5V)
  (SCL / PD0)               │    │
                            │    └────► Shifter HV4 <==> LV4 ──┬──► SHT40 SCL (3.3V)
                            │                                  └──► BMP280 SCL (3.3V)
                            │
  All Grounds ──────────────┴─────────────────────────────────────► Star GND
```

> **Note on I2C Pull-Ups:** Install the `4.7 kΩ` pull-ups on the **`5.0V` (`HV`) side only**. The `BSS138` level shifter and the `SHT40`/`BMP280` breakout boards already include `10 kΩ` pull-ups on the `3.3V` (`LV`) side (`10k || 10k || 10k = 3.33 kΩ`), keeping total bus sink current around `3.0 mA`.

### 5.3 Native Hardware `UART0` Link & ESP-07 Boot/Flash Circuit

```text
  Arduino Leonardo (5.0V)           BSS138 Shifter             ESP-07 Module (3.3V)
  =======================           ==============             ====================
  D0 (RX1 / PD2) <------------------ HV1 <--- LV1 <----------- TXD  (GPIO1 / UART0 TX)
  D1 (TX1 / PD3) ------------------> HV2 ---> LV2 -----------> RXD  (GPIO3 / UART0 RX)
  5.0V Rail      ------------------> HV       LV  <----------- VCC  (3.3V Buck)
  Star GND       ------------------> GND      GND ------------ GND

  ESP-07 Strapping & Reset Network (3.3V Rail):
  =============================================
  3.3V Rail ──┬──[ 10 kΩ ]──► CH_PD (EN)
              ├──[ 10 kΩ ]──► RST  ──┬──[ Pushbutton ]──► GND (Manual Reset)
              │                     ═╧═ 100 nF (optional)
              │                      │
              │                     GND
              ├──[ 10 kΩ ]──► GPIO0 ────[ 2-Pin Jumper ]──► GND (Close ONLY for USB-UART flash)
              └──[ 10 kΩ ]──► GPIO2 (Onboard blue LED anode -> 3.3V, cathode -> GPIO2)

  GPIO15 ────────[ 10 kΩ ]────────────────────────────────► GND (Always LOW for SPI Flash boot)
```

### 5.4 `2x DS18B20` over 5 m Shielded Cat6 Cable (`1-Wire` on `D4`)

```text
  Leonardo Side                                   5 m Shielded Cat6 Cable                     Tank / Far End
  =============                                   =======================                     ==============
  5.0V Rail ──[ 2.2 kΩ ]──┐
                          │
  Leonardo D4 (PD4) ──────┴─── Pair 1 (White/Orange) ───────────────────────────────────────┬─► DS18B20 #1 DQ (Water)
  Star GND  ────────────────── Pair 1 (Orange)       ─────────────────────────────────┬─────┼─► DS18B20 #1 GND
                                                                                      │     │
  5.0V Rail ────────────────── Pair 2 (White/Green)  ───────────────────────────┬─────┼─────┼─► DS18B20 #1 VDD
  Star GND  ────────────────── Pair 2 (Green)        ─────────────────────┬─────┼─────┼─────┼─► DS18B20 #2 GND
                                                                          │     │     │     │
  Cat6 Foil/Braid Shield ──► Star GND (Leonardo end ONLY;                 │    ===   │     ├─► DS18B20 #2 DQ (Ambient)
                                       leave floating at far end!)        │  100 nF  │     └─► DS18B20 #2 VDD
                                                                          └─────┴────┘
```

### 5.5 6-Probe Graphite Tank Level & TDS Array (`D5..D10` + `A5..A0`, Non-Crossing Layout)

On the Arduino Leonardo headers, `D10..D5` align directly across from `A0..A5`, so pairing `D10↔A0` (`P0`) through `D5↔A5` (`P1`) allows all 6 excitation/sense pairs to route straight across without crossing wires:

```text
  ATmega32U4 (Leonardo)                                      Overhead Water Tank (6 Wires Only)
  =====================                                      ==================================
  D5 ──[ Rs = 1.0k (1%) ]──┬────────────────────────────────► P1 (Empty Ref, +10 cm & TDS Cell)
  A5 ◄─[ Rprot = 1.0k ]────┘

  D6 ──[ Rs = 1.0k (1%) ]──┬────────────────────────────────► P2 (Intermediate Level 2)
  A4 ◄─[ Rprot = 1.0k ]────┘

  D7 ──[ Rs = 1.0k (1%) ]──┬────────────────────────────────► P3 (Intermediate Level 3)
  A3 ◄─[ Rprot = 1.0k ]────┘

  D8 ──[ Rs = 1.0k (1%) ]──┬────────────────────────────────► P4 (Intermediate Level 4)
  A2 ◄─[ Rprot = 1.0k ]────┘

  D9 ──[ Rs = 1.0k (1%) ]──┬────────────────────────────────► P5 (Full-Water Ref)
  A1 ◄─[ Rprot = 1.0k ]────┘

  D10 ─[ R0 = 47 Ω ]───────┬────────────────────────────────► P0 (Bottom Common Ref, 0 cm)
  A0 ◄─[ Rprot = 1.0k ]────┘
```

> **Important Wiring Rules:**
> * **Do NOT add capacitors on `A0..A5`:** Even `1 nF` capacitors only roll off above `159 kHz` (well above 50/60 Hz mains or pump noise) while adding 14 solder joints and risking `150 µs` edge distortion if a larger value is accidentally fitted. The `1.0 kΩ` $R_{\text{prot}}$ resistors clamp transient ESD/surge currents safely (`< 1 mA`), while biphasic differencing, slew guards, and 4-sample trimmed midmeans reject low-frequency and impulsive EMI in firmware.
> * **Do NOT run a dedicated `GND` wire into the tank:** Only the 6 insulated probe wires (`P0..P5`) enter the water. `P0` provides the floating biphasic reference; adding a grounded 7th conductor creates a DC galvanic corrosion path and shunts reverse-pulse current.

### 5.6 Rainwater Sensor (`AO` on `D12/A11`) & Built-In LED (`D13`)

```text
  Rainwater Sensor Module                           Arduino Leonardo (ATmega32U4)
  =======================                           =============================
  VCC  ───────────────────────────────────────────► 5.0V Rail
  GND  ───────────────────────────────────────────► Star GND
  AO   ───[ 1.0 kΩ ]──────────────────────────────► D12 / A11 (PD6 / ADC9)

  Onboard Status Indicator:
  Arduino Leonardo Built-In LED (LED_BUILTIN) ◄─── D13 (PC7, Internal Board Trace)
```

---

## 6. Water Tank Probe Placement, Anti-Corrosion Excitation & Calibration

### Physical Tank Layout

```text
       ┌────────────────────────────────────────┐
       │  ● P5  (Full-Water Reference, 100%)    │
       │                                        │
       │  ● P4  (Intermediate Level 4, 80%)     │
       │                                        │
       │  ● P3  (Intermediate Level 3, 60%)     │
       │                                        │
       │  ● P2  (Intermediate Level 2, 40%)     │
       │                                        │
       │  ● P1  (Empty Ref, +10 cm, 20%) ───────┼── Fixed 10 cm spacing above P0
       │  ● DS18B20 #1 (Water Temp)             │   (Forms calibrated TDS cell with P0)
       │  ● P0  (Bottom Common, 0 cm)           │
       └────────────────────────────────────────┘
```

### Zero-Skew Micro-Pulsed Biphasic Excitation (Anti-Corrosion for 1300–1500 ppm Water)

In high-TDS water (`1300–1500 ppm`, $\approx 2.0\text{–}2.3\text{ mS/cm}$), dissolved $\text{Cl}^-$, $\text{SO}_4^{2-}$, and hardness ions accelerate graphite binder oxidation, anion intercalation/exfoliation, and $\text{CaCO}_3$ scaling if DC bias or long pulses are applied. `leonardo/probe.c` minimizes Faradaic charge transfer while doubling sample count to **`2 Hz` (`8` samples per `4 s` window)**:

1. **Idle High-Z:** All 6 drive pins (`D5..D10`) remain in `INPUT` (High-Z, pull-ups disabled) between measurements so zero DC current flows through the water.
2. **Matched `80 µs` Micro-Pulses with Immediate High-Z Release:**
   * Rather than holding drive pins active across two consecutive `104 µs` ADC conversions (`358 µs` per polarity), each of the 4 sense taps (`Pk_f`, `P0_f`, `P0_r`, `Pk_r`) is driven for `PROBE_SETTLE_US = 80 µs`, captured by the ATmega32U4 sample-and-hold capacitor (`12 µs` aperture), and **immediately returned to High-Z** (`probe_hiz_all()`) while the remaining `88 µs` SAR conversion finishes, separated by `PROBE_DEADTIME_US = 30 µs` High-Z dead-time.
   * **Exact Charge Balance & Zero Time Skew:** Forward active drive time ($96 + 96 = 192\ \mu\text{s}$) equals reverse active drive time ($192\ \mu\text{s}$, $Q_{\text{net}} = 0$), cutting Faradaic electrolysis charge by **~68% per measurement** (`~46%` less total charge per second even at `2 Hz`), keeping double-layer polarization below `~5 mV` (`~1 LSB`), and sampling every tap at the exact same `80 µs` post-edge instant.
3. **Sample-by-Sample Polarity Alternation:** Even `2 Hz` sweeps drive Forward-then-Reverse; odd sweeps drive Reverse-then-Forward (`polarity_flip`), canceling residual double-layer memory across consecutive cycles.
4. **Reported Probe Values (`P1..P5`), Schmitt-Trigger Level & TDS:**
   * **Raw Differential ADC & Voltage:** $\text{ADC}_{w,k} = (\Delta_F + \Delta_R) / 2$ reduced over `8` samples (`2 Hz` $\times 4\text{ s}$) via **25% IQR trimmed mean** (`trim = 2`), plus $V_{w,k} = (\text{ADC}_{w,k} \times 5.000\text{ V}) / 1023$.
   * **Contiguous Water Level & Anomaly Safety (on ESP-07 `/watlvl`):** Leonardo reports raw filtered `probes.adc` (`P0–P1..P5`), `probes.v`, and adjacent resistances `probes.r` (`[r1..r5]`) without deciding tank level. ESP-07 applies Schmitt-trigger hysteresis (`< 820` counts = wet, `> 880` counts = dry) to derive `wlvl` (`0..5`), setting `"wlvl": null` on impossible wet-above-dry contradictions (e.g., `P4` wet while `P2` dry) and self-healing as soon as readings return contiguous.
   * **Two-Point Temperature-Compensated TDS (`P0` <-> `P1`):**
     $$R_{w,1} = \frac{R_{\text{eff}}}{2} \left( \frac{\Delta_F}{1023 - \text{ADC}_{Pk,F}} + \frac{\Delta_R}{\text{ADC}_{Pk,R}} \right), \quad R_{\text{eff}} = R_s + R_{\text{GPIO}} \approx 1025\ \Omega$$
     $$\text{TDS}_{25} = \overline{\text{TDS}_{\text{cal}}} \cdot \frac{R_{\text{cal}}}{R_{w,1}} \cdot \frac{1 + 0.02(T_{\text{cal}} - 25)}{1 + 0.02(T_{\text{water}} - 25)}$$

## 7. Onboard Status LEDs & Supervisor Fail-Safe

### Arduino Leonardo Built-In LED (`D13` / `PC7`)
A dedicated **hardware Timer1 interrupt (`250 ms` CTC ISR)** monitors the main loop heartbeat (`led_heartbeat()`) independently of all sensor state machines and drives the onboard `D13` LED:

| Blink Pattern | System State |
| :--- | :--- |
| **Fast Blink (`150 ms` on / `150 ms` off)** | **Critical Fault / Emergency:** Main loop stalled `>= 500 ms` (driven directly by Timer1 ISR), unscheduled WDT reset (`10 s` boot alert), all external sensors simultaneously offline, or `> 60 s` UART link silence (`UART_RX_STALE_MS`) |
| **Crisp `80 ms` Flash** | **Active Acquisition / TX:** `2 Hz` sensor cycle or `38400 bps` `USART1` frame transmission |
| **Double Flash every `2.0 s`** | **Healthy & Synced:** All systems nominal and receiving periodic epoch syncs from ESP-07 |
| **Single Flash every `2.0 s`** | **Healthy & Standalone:** All sensors nominal, waiting for initial ESP-07 epoch sync |

### ESP-07 Onboard Blue LED (`GPIO2`, Active-Low)
Driven as a pure digital GPIO output (`UART1` TX is never enabled):

| Blink Pattern | ESP-07 State |
| :--- | :--- |
| **Fast Blink (`100 ms` half-period)** | Password-protected `ArduinoOTA` firmware update actively writing to flash |
| **Slow Blink (`1.0 s` half-period)** | Associating or reconnecting to Wi-Fi |
| **Brief `60 ms` Flash** | Valid JSONL telemetry frame received from Arduino Leonardo over `UART0` |

### ESP-12F Pump Controller Onboard Blue LED (`GPIO2`, Active-Low)
| Blink Pattern | `node_pump_controller` State |
| :--- | :--- |
| **Fast Blink (`100 ms` half-period)** | Password-protected `ArduinoOTA` firmware update actively writing to flash |
| **Slow Blink (`1.0 s` half-period)** | Associating or reconnecting to Wi-Fi |
| **Brief `60 ms` Flash** | Valid water-level update accepted from MQTT `/watlvl` or ESP-NOW fallback |

---

## 8. JSONL UART Protocol & Independent MQTT Topics

### 8.1 Native Hardware `UART0` / `USART1` (`38400 bps`, `8N1`, `\n`-delimited JSONL)
* **Epoch-First & Array Ordering:** All live telemetry payloads place **`"ep"` first**. All 4-element statistical arrays follow **`[live, avg, min, max]`**.
* **Outbound Telemetry (`Leonardo` -> `ESP-07`, every `4,000 ms`):** Emits one JSONL line (`{...}\n`).
* **Inbound Commands (`ESP-07` -> `Leonardo`, `\n`-terminated):**
  * `{"ep":1795292700}\n` — Sent immediately on SNTP sync and every `5,000 ms` thereafter (paused during active OTA flash).
  * `{"cmd":"reboot"}\n` — Forwarded when `{"cmd":"reboot"}` is published to `water_monitor/node_water_monitor/cmd`; triggers a clean `15 ms` watchdog reset on Leonardo without triggering the WDT crash LED alert.

### 8.2 Independent JSONL MQTT Streams & ESP-NOW Fallback (`port 1883`, QoS 0)

> See [mqtt_docs.md](mqtt_docs.md) for the complete topic directory, field-by-field JSONL payload schemas, `/fill_history` format, and `/cmd` validation rules.

| Stream | Topic | Interval | Retain | Outbox | Description |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **1. Leonardo Sensor Data** | `water_monitor/node_water_monitor/leonardo` | `4 s` | No | `2 x 1104 B` | Enriched DAQ JSONL (`{...}\n` incl. ESP-07 `probes.tds`) |
| **2. Water Level (`wlvl`/`ulvl`/`mm`)** | `water_monitor/node_water_monitor/watlvl` | `4 s` | Yes | `2 x 96 B` | `{"ep":...,"wlvl":0..5\|null,"ulvl":0..5\|null,"mm":<u16>\|null,"seq":<u32>}\n` |
| **3. ESP-07 Telemetry** | `water_monitor/node_water_monitor/esp8266` | `4 s` | Yes | `2 x 224 B` | `ep`, host, IP, RSSI, `gw_ms`, `up`, `rbt`, `adc`, DRAM `[used,free]`, `el`, `en_rtt` (`{}\n` LWT) |
| **4. Pump Telemetry** | `water_monitor/node_pump_controller/telemetry` | `4 s` | Yes | `2 x 768 B` | ESP-12F health, `rbt`, `gw_ms`, `src`, `pump`, `mode`, `sched_mask`, `espnow`, `en_rtt`, 3-rail `ina` (`{}\n` LWT) |
| **5. Pump Events & History** | `.../events` & `.../fill_history` | On event / boot | No / Yes | `4 x 160 B` / `1792 B` | State/fault events (`events`) and daily 12 AM IST `0->5` fill & lockout log |
| **6. Discovery MACs** | `.../node_water_monitor/mac` & `.../node_pump_controller/mac` | Connect | Yes | Single-shot | Runtime STA MAC discovery for automatic ESP-NOW pairing |
| **7. Monitor Commands** | `water_monitor/node_water_monitor/cmd` | On demand | No | Subscribed | `wrom`, `tds_cal`, `tds_reset`, `cfg`, `reboot` (Leo), `reboot_esp` (ESP-07), `reboot_all` |
| **8. Pump Commands** | `water_monitor/node_pump_controller/cmd` | On demand | No | Subscribed | `pump_on` / `start`, `pump_off` / `stop`, `fill_history`, and `reboot` (mode switch stays physical `A0`) |

* **ESP-07 Level Decision & ESP-NOW Link Verification (`node_water_monitor` -> `node_pump_controller`):**
  1. **Priority 1 (MQTT over Wi-Fi):** ESP-07 applies configurable Schmitt hysteresis (default `< 820` wet / `> 880` dry) to `leonardo.probes.adc`, rejects impossible wet-above-dry anomalies as `"wlvl": null` (self-healing once contiguous), derives calibrated `ulvl` (`u_empty`/`u_full`) when configured, forwards `usonic.mm[0]` as `"mm"`, and publishes `/watlvl`.
  2. **Priority 2 (ESP-NOW Link Check & Backup):** When `wlvl` or `ulvl` is valid, `node_water_monitor` transmits the `16-byte` CRC-16 `watlvl_espnow_pkt_t` (carrying `wlvl`, nullable `WLVL_NULL`, and `ulvl` bits `[5:3]`) every `4 s` and runs periodic `WLVD` ping/pong checks (`el: 0|1`, `en_rtt`). Pump Controller prefers MQTT `/watlvl` when healthy (`<= 12 s`) and seamlessly fails over to ESP-NOW when MQTT is silent (`> 12 s`), switching back via same-`seq` promotion without double-counting consecutive level streaks.

### 8.3 Example JSONL Payload — `water_monitor/node_water_monitor/leonardo`

```json
{"ep":1796200000,"sht40":{"t":[29.25,29.18,29.02,29.47],"rh":[61.55,61.29,60.97,61.60]},"bmp280":{"t":[29.31,29.13,28.90,29.45],"p":[978.53,978.54,978.49,978.58],"alt":[293.2,293.2,292.8,293.6]},"ds18b20":{"water":{"t":[26.63,26.60,26.50,26.75]},"2814552a190100aa":{"t":[28.50,28.40,26.80,29.50]}},"ina3221":{"24v":{"v":0.008,"i":0.0,"w":0.000,"sv":0.00},"5v":{"v":4.984,"i":0.8,"w":0.004,"sv":0.08},"3.3v":{"v":3.344,"i":-76.9,"w":-0.257,"sv":-7.69}},"probes":{"adc":[1023,1023,1023,1023,1023],"v":[5.000,5.000,5.000,5.000,5.000],"r":[null,null,null,null,null],"ra":[null,null,null,null],"tds":null},"rain":{"adc":264,"v":1.290},"usonic":{"mm":null},"cpu":[35,35,34,36],"up":1096,"rbt":603704,"mem":[1796,764]}
```

#### Leonardo Telemetry Field Summary
| Key | Unit | Description |
| :--- | :--- | :--- |
| `ep` | `seconds` | Synchronized Unix epoch timestamp (`0` if unsynced), always emitted first |
| `sht40.t` / `sht40.rh` | `°C` / `%RH` | SHT40 temperature & humidity (`[live, avg, min, max]`) |
| `bmp280.t` / `p` / `alt` | `°C` / `hPa` / `m` | BMP280 temperature, pressure & ISA altitude (`[live, avg, min, max]`) |
| `ds18b20.water` / `<16hex>` | `°C` | Hardcoded/EEPROM `water` probe plus 0..5 auto-discovered ROM probes (`[live, avg, min, max]` or `null`) |
| `ina3221["24v"\|"5v"\|"3.3v"]` | `V`, `mA`, `W`, `mV` | Rail-keyed filtered 4 s bus voltage, current, power, and shunt voltage |
| `probes.adc` / `probes.v` | `0..1023` / `V` | 25% IQR trimmed differential ADC and voltage across `P0` <-> `P1..P5` |
| `probes.r` / `probes.ra` | `Ω` | Common (`P0–P1..P5`) & adjacent (`P1–P2..P4–P5`) probe resistances in `[20, 65000] Ω` |
| `probes.tds` | `ppm` | Spliced by ESP-07 `tds_mgr` (`[live, avg, min, max]`, `null` if dry/uncalibrated/outside `[40, 15000] Ω`) |
| `rain.adc` / `v` | `0..1023` / `V` | Filtered rainwater analog ADC9 (`D12/A11`) and voltage |
| `usonic.mm` | `mm` | Filtered A02YYUW / AJ-SR04M ultrasonic distance `[live, avg, min, max]` (`null` on fault/silence) |
| `cpu` | `°C` | ATmega32U4 internal die temperature (`[live, avg, min, max]`) |
| `up` / `rbt` | `seconds` | Monotonic uptime and seconds left until 7-day reboot |
| `mem` | `bytes` | `[used_sram, free_sram]` |

### 8.4 Example JSONL Payload — `water_monitor/node_water_monitor/esp8266` & `/watlvl`

```json
{"ep":1796200000,"host":"node_water_monitor.local","ip":"192.168.1.14","rssi":-64,"gw_ms":1.4,"up":1507,"rbt":603293,"adc":405,"mem":[34876,47044],"el":1,"en_rtt":1.5}
```
```json
{"ep":1796200000,"wlvl":0,"ulvl":null,"mm":null,"seq":12}
```

### 8.5 Pump Controller Operating Modes, Scheduling, Safety & JSONL MQTT

- **Automatic Mode (`A0` LOW):**
  - **3-Slot Daily Schedule (`07:00`, `15:00`, `21:00` IST, `SCHEDULE_SLOT_COUNT=3`, `SCHEDULE_TZ_OFFSET_S=19800`):** At each slot time, skips (after `4` consecutive `lvl >= 5` confirmations) or starts filling to `5` if `lvl <= 4` (coalescing multiple missed due slots after an outage into a single run). Daily slot bitmasks (`done_slot_mask`, `run_slot_mask`) and `run_in_progress` persist in CRC-16 dirty-flag `36 B` A/B flash (`PCN3`). If power drops mid-fill, the controller waits for live level verification after reboot before deciding whether to run/resume—never blindly restarts.
  - **Consecutive-Reading Level Control & Manual Override:** Starts automatically on `2` consecutive `wlvl == 0` readings (`PUMP_WLVL_ON_CONSEC`), and stops automatically on `4` consecutive `wlvl >= 5` readings (`PUMP_WLVL_OFF_CONSEC`). Explicit Manual START (`pump_on`/`start` or `3 s` physical START) is also permitted in Auto mode when `lvl_valid && lvl < 5 && fault == none && !pump_on`, auto-stopping on `4` consecutive level `5`s. Stops immediately on total link loss (`> 20 s` without MQTT or ESP-NOW). (`ulvl` is tracked passively by default, `PUMP_ULVL_ENABLED = 0`.)
- **Manual Mode (`A0` HIGH):**
  - Explicit START/STOP only (3 s physical button hold or MQTT `pump_on`/`pump_off`). Ignores `0`/`5` water levels and ignores the 3-slot schedule.
- **Always-Active Safety Protections (Auto, Manual & MQTT):**
  - **30-Minute Continuous Runtime Cutoff (`PUMP_MAX_RUN_MS`):** Forces SSR `LOW`, sounds buzzer alarm, strobes WS2812B red, and latches fault for **3 hours** (`PUMP_FAULT_LOCKOUT_MS`, persisted across brief power drops).
  - **5-Minute Fill Verification (`PUMP_FILL_CHECK_MS`):** Tank must rise by at least `+1` level (`PUMP_MIN_FILL_LVL_STEP = 1`) within 5 minutes of pump start, else forces SSR `LOW` and triggers the same 3-hour fault lockout.
  - **Manual Fault Reset:** Hold **both START and STOP buttons simultaneously for 3 seconds** (cannot be bypassed over MQTT or by flipping the mode switch).
- **ESP-NOW Auto-Pairing:** On startup, ESP-12F publishes its STA MAC on retained `water_monitor/node_pump_controller/mac` (JSONL) and transmits `16-byte` CRC-16 `WLVH` ESP-NOW beacons to ESP-07 (`ESPNOW_WATER_MON_MAC` in `.env`). ESP-07 dynamically adds the peer and persists its MAC in dirty-flag EEPROM.

---

## 9. Configuration, Calibration & First-Boot Setup

### Step 1: Configure `.env` Network, MQTT, OTA & Peer Defaults
Copy `.env.example` to `.env` (gitignored) and populate your credentials and local host settings before building (`scripts/load_env.py` injects them at compile/upload time for `Makefile` and PlatformIO; optional `secrets.h` files remain supported for per-node overrides):

```sh
cp .env.example .env
```

```ini
WIFI_SSID=YOUR_WIFI_SSID
WIFI_PASSWORD=YOUR_WIFI_PASSWORD
OTA_PASSWORD=CHANGE_ME_STRONG_OTA_PASS
OTA_PORT=8266
MQTT_USER=YOUR_MQTT_USER
MQTT_PASSWORD=YOUR_MQTT_PASSWORD
MQTT_PORT=1883
MQTT_BROKER_1=mqtt.lan
MQTT_BROKER_2=mqtt.local
MQTT_BROKER_3=192.168.1.1
NTP_SERVER_3=192.168.1.1
ESP8266_HOSTNAME=node_water_monitor
PUMP_HOSTNAME=node_pump_controller
DS18B20_ROM_WATER=0x28,0x00,0x00,0x00,0x00,0x00,0x00,0x8C
# Optional static ESP-NOW MAC overrides (nodes also auto-pair via MQTT /mac + ESP-NOW HELLO):
# ESPNOW_WATER_MON_MAC=00:00:00:00:00:00
# ESPNOW_PUMP_CTRL_MAC=
```

* Pump dual-relay polarity & sequencing (`PUMP_SSR_PIN` active-HIGH `GPIO5`, `PUMP_RELAY_PIN` active-LOW `GPIO4`, `2 s` ON / `3 s` OFF) and ESP-NOW channel (`ESPNOW_WIFI_CHANNEL`) are centralized in `node_pump_controller/include/config.h` and `esp8266/include/config.h`.

### Step 2: Scan & Assign the Default Water `DS18B20` ROM (`DS18B20_ROM_WATER`)
1. Connect your DS18B20 probe(s) and either run `make upload-ds18b20-scanner` + `make monleo` (using Leonardo directly) or flash `extras/ds18b20_rom_scanner/ds18b20_rom_scanner.ino` onto an ESP8266 (`115200 baud`).
2. Copy the 8-byte water probe ROM into `DS18B20_ROM_WATER` in `.env` (or `leonardo/config.h` fallback). Additional probes plugged onto `D4` are **auto-discovered** via non-blocking `SEARCH ROM` (`0xF0`), and the active water slot can also be hot-swapped at runtime without re-flashing via `{"cmd":"wrom","rom":"<16-hex>"}` on `water_monitor/node_water_monitor/cmd`.

### Step 3: Live 1-Point TDS & Ultrasonic Calibration (via MQTT `/cmd`)
1. Measure a water sample with a reference TDS meter (or **KAIWEETS HT118A** once probes `P0`/`P1` are submerged) and publish to `water_monitor/node_water_monitor/cmd` (no firmware recompile required; persisted in ESP-07 `tds_mgr` dual-sector EEPROM):
   ```json
   {"cmd":"tds_cal","ppm":1615,"t":25.81}
   ```
   Or omit `"t"` to use live `ds18b20.water.t`, or adjust `k25`, `alpha`, `r_lead`, `wet_on`/`wet_off`, and ultrasonic `u_empty`/`u_full` atomically via `{"cmd":"cfg",...}` (see [mqtt_docs.md](mqtt_docs.md) Section 5.1).

### Step 4: Verify `INA3221` Shunt Value (`leonardo/config.h` & `node_pump_controller/include/config.h`)
If your INA3221 module uses shunt resistors other than `0.100 Ω` (`R100`) or opposite `IN+`/`IN-` polarity, update:
```c
#define INA3221_SHUNT_MOHM   100U     // Shunt resistance in milliohms
#define INA3221_INVERT_SHUNT 1U       // Negate shunt sign when IN+/IN- are wired reversed
```

---

## 10. Universal Makefile Build, Test & Upload Commands

The `Makefile` automatically runs across all available CPU cores (`-j$(nproc)`, `pio run -j`, `avr-gcc -flto=auto`, `lizard -t`) with incremental object dependency/flag tracking and `ccache` + PlatformIO `CacheDir` caching. Run all commands from `/home/YOUR_USER/embedded`:

```sh
# Build production firmware for Leonardo (.hex), ESP-07 monitor (.bin) & ESP-12F pump controller (.bin)
make release

# Build individual targets
make build-leonardo          # -> build/leonardo/sht40_node.hex (24,698 B Flash, 1,796 B SRAM, 42 B EEPROM)
make build-esp8266           # -> build/esp8266/firmware.bin (355,632 B bin; 351,483 B ELF Flash, 34,756 B RAM)
make build-pump              # -> build/node_pump_controller/firmware.bin (365,824 B bin; 361,679 B ELF Flash, 36,352 B RAM)
make build-nodemcuv2         # -> build/esp8266/firmware_nodemcuv2.bin
make build-pump-nodemcuv2    # -> build/node_pump_controller/firmware_nodemcuv2.bin

# Host unit & adversarial fuzz tests (ASan + UBSan) and CC <= 10 complexity audit across all firmware C/H/C++ files
make test
make audit

# Flash Arduino Leonardo over USB (auto-waits for /dev/ttyACM* bootloader port unless PORT= is passed)
make upload-leonardo
make upload-leonardo PORT=/dev/ttyACM0

# Initial USB-UART flashes (no USB connection needed during normal operation)
make upload-esp8266-usb ESP_PORT=/dev/ttyUSB0
make upload-pump-usb PUMP_PORT=/dev/ttyUSB1

# Wireless password-protected OTA updates
make upload-esp8266-ota
make upload-pump-ota

# Monitor live MQTT JSONL messages across all water_monitor/# topics
make monesp
make monesp MQTT_TOPIC=water_monitor/node_water_monitor/watlvl

# Clean build artifacts (keeps PlatformIO libdeps) or full distclean (removes .pio/)
make clean
make distclean
```

## 11. Hardware Notes & Troubleshooting

* **ESP-07 Hardware Details (Verified on `/dev/ttyUSB0` via CH340):**
  * **SoC:** `ESP8266EX`, `26 MHz` crystal, `160 MHz` CPU, `80 KB` RAM, Wi-Fi (STA MAC configured via `ESPNOW_WATER_MON_MAC` in `.env` or MQTT `/mac`).
  * **Flash:** `1 MB` (`Manufacturer: 68`, `Device: 4014`), `esp07` PlatformIO environment (`eagle.flash.1m64.ld`, `351,483 B` / `36.7%` Flash, `34,756 B` / `42.4%` RAM).
* **ESP-07 Initial USB-UART Flashing & Boot Strapping:**
  * Ensure `CH_PD` (`EN`), `GPIO0`, and `GPIO2` have `10 kΩ` pull-ups to `3.3V` and `GPIO15` has a `10 kΩ` pull-down to `GND`.
  * Before flashing over `GPIO1`/`GPIO3` with a `3.3V` USB-UART adapter, disconnect the `BSS138` level-shifter `LV1`/`LV2` jumpers so the Leonardo's `TX1` does not contend on `GPIO3`, hold `GPIO0` `LOW`, and reset. Reconnect `LV1`/`LV2` afterward—all future updates use wireless password-protected OTA (`make upload-esp8266-ota`).
* **Graphite Probe Construction:** Coat the copper wire crimp/solder joint at the top of each graphite rod in waterproof neutral-cure silicone or marine epoxy so **only bare graphite** contacts the water. Copper exposed to water will corrode and skew `r1`.
* **5 m Cat6 DS18B20 Reliability:** Always pair `DQ` with `GND` and `5.0V` with `GND` (never twist `DQ` with `5.0V`). Ground the Cat6 shield at the **Leonardo star ground only** to prevent ground loops, and place the `100 nF` ceramic capacitor right across `VDD` and `GND` at the far sensor splice.
* **Rainwater Sensor Placement & Protection:** Mount the rain plate at a `30–45°` tilt so water sheds cleanly after rain stops. Keep the `1.0 kΩ` series protection resistor on `AO` (`D12/A11`) close to the Leonardo header.
* **Buck Converter Ripple:** Feed the `5.0V` buck output directly into Leonardo's **`5V` pin** (feeding `5.0V` into `VIN` starves the onboard linear regulator). Keep `100 µF` + `100 nF` capacitors close to the `INA3221`, `ESP-07`, and `AREF` pins so buck switching noise does not enter the `40 µV` shunt ADC or the `5.0V` analog reference.
* **MQTT Broker Failover & Stream Isolation:** On connect or disconnect, the ESP-07 tries `mqtt.lan`, then `mqtt.local`, then `192.168.1.1`. If all three are unreachable, it backs off exponentially (`1 s` up to `30 s`) while buffering Leonardo, `/watlvl`, and `/esp8266` JSONL frames in separate `2`-slot static ring outboxes without blocking `UART0`, hourly SNTP, or `ArduinoOTA`.
* **Reading `null` or Fast-Blinking `D13` Status LED:**
  * **Leonardo `D13` fast-blinking (`150 ms`):** Either the ESP-07 stopped sending periodic epoch messages (`> 60 s` silence / `UART_RX_STALE_MS`), Leonardo experienced an unscheduled watchdog reset (`10 s` boot alert), the main loop stalled (`250 ms` Timer1 ISR), or all external sensors are simultaneously offline.
  * **`probes.tds` is `null` (or `probes.r` entry is `null`):** For that probe pair, resistance is outside `[20, 65000] Ω` (air/dry or short); `tds` additionally requires `r1` inside `[40, 15000] Ω` and valid `k25` + `ds18b20.water.t` on ESP-07.
  * **`sht40` is `null`:** Either I2C wiring/shifter fault or `SHT40` is in its `20 s` post-heater thermal cooldown after triggering anti-condensation heating (`>= 95 %RH`).
  * **`bmp280` or `ina3221` is `null`:** Check `4.7 kΩ` `5.0V` I2C pull-ups and power rails; both drivers hot-recover automatically and cycle alternate I2C addresses (`0x76/0x77` and `0x40..0x43`) on repeated bus faults.
