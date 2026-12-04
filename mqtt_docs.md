# Water Monitor & Pump Controller — Complete MQTT Protocol & Integration Reference

> **Purpose:** Authoritative, firmware-verified MQTT specification for the multi-node embedded water-monitoring ecosystem (`leonardo/` ATmega32U4 + `esp8266/` ESP-07 bridge + `node_pump_controller/` ESP-12F). Designed as a complete single-file reference for building web dashboards, mobile apps, or automation clients with zero guesswork.

---

## 1. System Overview & Data Flow

```text
[Sensors: SHT40, BMP280, INA3221, 1..6x DS18B20, 6x Graphite Probes, Rain AO, Ultrasonic]
                                        │
                                        ▼
                      Arduino Leonardo (ATmega32U4, 16 MHz)
                      - Emits JSONL telemetry every 4 s over UART1 (38400 bps)
                      - Receives {"ep":...}, {"wrom":...}, {"cmd":"reboot"}
                                        │
                              UART0 (38400 bps JSONL)
                                        ▼
                       ESP-07 Bridge (node_water_monitor)
                      - Splices temperature-compensated TDS into probes.tds
                       - Evaluates Schmitt wet/dry hysteresis -> wlvl (0..5 | null)
                       - Maps ultrasonic mm -> ulvl (0..5 | null) when configured
                       - Publishes /leonardo, /watlvl, /esp8266, /mac + ESP-NOW fallback
                       - Subscribes to .../node_water_monitor/cmd & pump .../mac
                                        │
                   ┌────────────────────┴────────────────────┐
                   ▼                                         ▼
        Mosquitto MQTT Broker                     ESP-NOW Fallback (Ch 1)
   TCP :1883 (MCUs) | WS :9001 (Browsers)                    │
                   │                                         │
      ┌────────────┴────────────┐                            │
      ▼                         ▼                            ▼
Web Dashboard (On-Demand)  ESP-12F Pump Controller (node_pump_controller)
(Sub explicit 8 topics     - Sub: .../watlvl, monitor .../mac & pump .../cmd
 only while visible;       - Pub: .../telemetry, /events, /mac, /fill_history
 Pub: .../cmd)             - Arbitrates MQTT (primary) vs ESP-NOW (fallback)
```

---

## 2. Broker Connectivity, Failover & Browser Transport

### 2.1 Broker Failover Order
All embedded nodes attempt brokers in strict priority order:
1. `mqtt.lan`
2. `mqtt.local`
3. `192.168.1.1`

### 2.2 Ports, Protocol & Defaults
| Parameter | Embedded MCUs | Web Browser Clients |
|---|---|---|
| **Protocol** | MQTT 3.1.1 over TCP | MQTT 3.1.1 (`protocolVersion: 4`) over WebSockets (`ws://` or `wss://`) |
| **Default Port** | `1883` | `9001` (Mosquitto `listener 9001` / `protocol websockets`) |
| **WebSocket Path** | N/A | Blank `""` (default Mosquitto) or optional `/mqtt` |
| **Clean Session** | `true` | `true` |
| **Keepalive** | `15 s` | `25–30 s` recommended |
| **Default Username** | `YOUR_USER` | `YOUR_USER` (override via UI settings / `localStorage`) |
| **Default Password** | `YOUR_PASSWORD` | `YOUR_PASSWORD` (override via UI settings / `localStorage`) |
| **Recommended Subscribe** | Topic-specific | Explicit topic list (on-demand connect/subscribe only when page is visible) |

### 2.3 Browser Constraints & Wire Format Notes
- **Mixed-Content Policy:** Browsers block insecure `ws://` connections when a page is served over `https://`. Open static dashboards via `file://` or `http://`, or terminate TLS with `wss://`.
- **JSONL Wire Format:** Every telemetry message is a single UTF-8 JSON object terminated by `\n`. Clients should `.trim()` payloads before `JSON.parse()`.
- **No Retained Commands:** Always publish commands to `.../cmd` with **`qos: 0` and `retain: false`**. Retaining a command causes it to re-execute on every node reconnect or restart.

---

## 3. Complete MQTT Topic Directory (Pub & Sub)

| Topic | Node Role | Publisher | Subscribers | QoS | Retain | Cadence | LWT (Offline) |
|---|---|---|---|---|---|---|---|
| `water_monitor/node_water_monitor/leonardo` | **PUB** | ESP-07 (`node_water_monitor`) | Dashboard, monitors | `0` | `false` | Every `4 s` | None |
| `water_monitor/node_water_monitor/watlvl` | **PUB** | ESP-07 (`node_water_monitor`) | Pump controller, Dashboard | `0` | `true` | Every `4 s` | None |
| `water_monitor/node_water_monitor/esp8266` | **PUB** | ESP-07 (`node_water_monitor`) | Dashboard | `0` (LWT `1`) | `true` | Every `4 s` | `{}\n` (retained) |
| `water_monitor/node_water_monitor/mac` | **PUB** | ESP-07 (`node_water_monitor`) | ESP-12F (`node_pump_controller`), Dashboard | `0` | `true` | Startup / reconnect | None |
| `water_monitor/node_water_monitor/cmd` | **SUB** | Dashboard / operator | ESP-07 (`node_water_monitor`) | `0` | `false` | On demand | N/A |
| `water_monitor/node_pump_controller/telemetry` | **PUB** | ESP-12F (`node_pump_controller`) | Dashboard | `0` (LWT `1`) | `true` | Every `4 s` | `{}\n` (retained) |
| `water_monitor/node_pump_controller/events` | **PUB** | ESP-12F (`node_pump_controller`) | Dashboard, monitors | `0` | `false` | On event | None |
| `water_monitor/node_pump_controller/mac` | **PUB** | ESP-12F (`node_pump_controller`) | ESP-07 (`node_water_monitor`), Dashboard | `0` | `true` | Startup / reconnect | None |
| `water_monitor/node_pump_controller/fill_history` | **PUB** | ESP-12F (`node_pump_controller`) | Dashboard (on-demand) | `0` | `true` | On change, 12 AM IST reset, boot, or `fill_history` cmd | None |
| `water_monitor/node_pump_controller/cmd` | **SUB** | Dashboard / operator | ESP-12F (`node_pump_controller`) | `0` | `false` | On demand | N/A |

### 3.1 How Command Responses Work (No Separate `/ack` Topic)
Neither firmware publishes a dedicated `/ack` or `/resp` topic. Commands are processed asynchronously and verified through the next `4 s` telemetry frames:
- **`wrom`:** `ds18b20.water` updates on `/leonardo` and any matching dynamic ROM key is evicted from `ds18b20`.
- **`tds_cal` / `tds_reset`:** `probes.tds` updates (or resets its 24-hour `[live, avg, min, max]` stats) on `/leonardo`.
- **`cfg`:** `watlvl.wlvl`, `watlvl.ulvl`, and `probes.tds` immediately reflect the new thresholds/geometry on subsequent `4 s` frames.
- **Water node `reboot` / `reboot_esp` / `reboot_all`:** `reboot` forwards `{"cmd":"reboot"}\n` to Leonardo over UART0 (`leonardo.up` resets near `0`, `leonardo.rbt` near `604800`); `reboot_esp` restarts ESP-07 cleanly (`esp8266.up` resets near `0`); `reboot_all` sends UART0 `reboot` to Leonardo, drains TX + `50 ms`, then restarts ESP-07.
- **Pump `pump_on` / `pump_off`:** `node_pump_controller/telemetry` updates `pump` and `reason` on the next `4 s` tick (`pump_on` works in Manual mode and in Auto mode when `lvl_valid && lvl < 5 && fault == none && !pump_on`; mode changes stay physical via `A0`).
- **Pump `fill_history` / `get_fill_history`:** ESP-12F immediately publishes the current daily RAM `0 -> 5` log snapshot (including live elapsed time for any active `0 -> 5` fill) to `water_monitor/node_pump_controller/fill_history`.
- **Pump `reboot`:** Pump controller sets relay OFF, closes MQTT, and restarts ESP-12F (`up` resets near `0`).

### 3.2 LWT Offline Detection & Stream Staleness
- **Offline (LWT):** If `.../esp8266` or `.../telemetry` delivers an empty JSON object `{}` (0 keys), the broker fired the node's Last Will & Testament -> display **Offline (LWT)**.
- **Staleness Timing (4 s expected cadence):**
  - `<= 8.5 s` since last packet: **Live**
  - `8.5 s – 12.5 s`: **Delayed / Warning**
  - `> 12.5 s`: **Stale**
- **Clock Sync (`ep`):** Valid Unix epoch timestamps are `>= 1700000000`. A value of `0` means SNTP has not synced yet.

---

## 4. Published Telemetry Schemas

### 4.1 `water_monitor/node_water_monitor/esp8266` (ESP-07 Bridge Health)
- **Retained:** `true` | **Cadence:** `4 s` | **Max Size:** `320 B` | **LWT:** `{}\n`

**Example Payload:**
```json
{"ep":1796200000,"host":"node_water_monitor.local","ip":"192.168.1.14","rssi":-64,"ch":6,"gw_ms":1.4,"up":1507,"rbt":603293,"adc":405,"mem":[35076,46844],"frag":4,"rst":4,"el":1,"en_rtt":2.6,"en_ok":88,"en_fail":0,"leo_ok":375,"leo_bad":0}
```

| Field | Type | Range / Unit | Meaning |
|---|---|---|---|
| `ep` | `uint32` | Unix seconds (`0` = unsynced) | SNTP-synced epoch timestamp |
| `host` | `string` | mDNS hostname | `"node_water_monitor.local"` |
| `ip` | `string` | IPv4 dotted quad | Current LAN IP address |
| `rssi` | `int` | dBm (typ. `-100..-30`) | Wi-Fi signal strength |
| `ch` | `uint8` | `0..14` | Active Wi-Fi/ESP-NOW radio channel |
| `gw_ms` | `float \| null` | ms (0.1 ms precision) | Non-blocking lwIP raw ICMP Echo RTT to AP gateway (`null` if timed out) |
| `up` | `uint32` | seconds | ESP-07 uptime (auto-restarts at `604800 s` = 7 days) |
| `rbt` | `uint32` | seconds | Countdown remaining to mandatory 7-day (`604,800 s`) auto-restart (saturated at `0`) |
| `adc` | `uint16` | `0..1023` ADC | Wi-Fi RF-safe `1 Hz` (`1000 ms`) 5-sample median filtered `A0` reading |
| `mem` | `[uint32, uint32]` | `[used, free]` bytes | ESP8266 DRAM usage out of `81,920 B` (`80 KB`) |
| `frag` | `uint8` | `%` | ESP8266 heap fragmentation percentage |
| `rst` | `uint8` | `0..6` | SDK reset reason code (`0=PWR`, `1=HW_WDT`, `2=EXCP`, `3=SW_WDT`, `4=SW_RST`, `5=WAKE`, `6=EXT_RST`) |
| `el` | `0 \| 1` | boolean int | ESP-NOW peer link (`1` = ACK within `12 s` / `< 3` consecutive TX failures, `0` = down/unconfigured) |
| `en_rtt` | `float \| null` | ms (0.1 ms precision) | Bidirectional ESP-NOW `WLVD` ping/pong round-trip latency (`null` if stale/down) |
| `en_ok` / `en_fail` | `uint32` | packet count | Cumulative ESP-NOW TX ACK successes and failures |
| `leo_ok` / `leo_bad` | `uint32` | frame count | Valid vs rejected Arduino Leonardo UART0 JSONL frames |

---

### 4.2 `water_monitor/node_water_monitor/watlvl` (Compact Water Level)
- **Retained:** `true` | **Cadence:** `4 s` | **Max Size:** `96 B`

**Example Payload:**
```json
{"ep":1796200000,"wlvl":3,"ulvl":null,"mm":425,"seq":42}
```

| Field | Type | Range / Unit | Meaning |
|---|---|---|---|
| `ep` | `uint32` | Unix seconds (`0` = unsynced) | Timestamp when ESP-07 published the sample |
| `wlvl` | `0..5 \| null` | Discrete tank step (`20%` each) | Probe-based tank level from P1..P5 Schmitt hysteresis. **`null`** if any probe is `null` or missing, **OR** an **anomalous non-contiguous wet pattern** occurs (upper probe wet above a dry lower probe). |
| `ulvl` | `0..5 \| null` | Discrete tank step (`20%` each) | Ultrasonic-derived level (`round((u_empty - mm) * 5 / (u_empty - u_full))`, clamped `0..5`). **`null`** when ultrasonic mapping is disabled (`u_empty=0` or `u_full=0`) or ultrasonic sensor is faulted. |
| `mm` | `uint16 \| null` | millimeters (`20..4500`) | Live ultrasonic air-gap distance from sensor to water surface, or `null` on fault. |
| `seq` | `uint32` | Monotonic (`>= 1`) | Per-sample sequence number starting at `1` per boot; used by the pump controller to deduplicate across MQTT and ESP-NOW (`< 8` packet reorder window; resets cleanly after `30 s` silence). |

---

### 4.3 `water_monitor/node_water_monitor/leonardo` (Full ATmega32U4 Sensor Telemetry)
- **Retained:** `false` | **Cadence:** `4 s` | **Max Size:** `1104 B`
- **4-Tuple Convention (`Tuple4`):** Every `[live, avg, min, max]` array holds:
  - `[0] live`: Current 4 s trimmed-mean window reading
  - `[1] avg`: Rolling 24-hour (`86,400 s`) average
  - `[2] min`: Rolling 24-hour minimum
  - `[3] max`: Rolling 24-hour maximum
- **Per-Sensor Fault Isolation:** Any unplugged, timed-out, or CRC-failed sensor emits `null` independently without affecting any other sensor in the JSON object.

**Example Payload:**
```json
{
  "ep": 1796200000,
  "sht40": {
    "t": [29.25, 29.41, 27.80, 31.10],
    "rh": [61.97, 61.90, 55.40, 71.20]
  },
  "bmp280": {
    "t": [29.18, 29.36, 27.60, 30.90],
    "p": [978.43, 978.48, 976.80, 980.10],
    "alt": [294.1, 293.7, 281.4, 308.2]
  },
  "ds18b20": {
    "water": { "t": [26.12, 26.05, 24.90, 27.40] },
    "2814552a190100aa": { "t": [28.50, 28.40, 26.80, 29.50] }
  },
  "ina3221": {
    "24v": { "v": 24.080, "i": 112.4, "w": 2.707, "sv": 11.24 },
    "5v": { "v": 4.984, "i": 48.2, "w": 0.240, "sv": 4.82 },
    "3.3v": { "v": 3.344, "i": -76.7, "w": -0.256, "sv": -7.67 }
  },
  "probes": {
    "adc": [180, 210, 245, 1023, 1023],
    "v": [0.880, 1.026, 1.197, 5.000, 5.000],
    "r": [142, 188, 234, null, null],
    "ra": [195, 220, null, null],
    "tds": [1480, 1475, 1410, 1520]
  },
  "rain": { "adc": 985, "v": 4.814 },
  "usonic": { "mm": [425, 410, 120, 600] },
  "cpu": [33, 33, 31, 36],
  "up": 1492,
  "rbt": 603308,
  "mem": [1161, 1399]
}
```

#### Field Reference
| Path | Type | Unit / Range | Notes |
|---|---|---|---|
| `ep` | `uint32` | Unix seconds | Synced from ESP-07 every `5 s` (`0` if unsynced) |
| `sht40.t` | `Tuple4 \| null` | `°C` (2 dec, `-40..125`) | `null` on I2C fault or during `20 s` post-heater cooldown (heater triggers at `>= 95% RH`) |
| `sht40.rh` | `Tuple4 \| null` | `%RH` (2 dec, `0..100`) | Relative humidity (can derive Magnus dew point client-side) |
| `bmp280.t` | `Tuple4 \| null` | `°C` (2 dec, `-40..85`) | Barometer temperature |
| `bmp280.p` | `Tuple4 \| null` | `hPa` (2 dec, `300..1100`) | Barometric pressure |
| `bmp280.alt` | `Tuple4 \| null` | `m` (1 dec) | ISA barometric altitude referenced to `1013.25 hPa` |
| `ds18b20.water.t` | `Tuple4 \| null` | `°C` (2 dec, `-55..125`) | Primary water probe slot (default ROM `280000000000008c`, used for TDS temp compensation) |
| `ds18b20.<16hex>.t` | `Tuple4 \| null` | `°C` (2 dec, `-55..125`) | **0..5 dynamic keys** (16 lowercase hex chars, family `28`). Auto-discovered on 1-Wire bus; evicted after 2 clean scans when unplugged |
| `ina3221["24v"\|"5v"\|"3.3v"]` | `object \| null` | — | Per-rail object or `null` if rail/chip faulted |
| `ina3221.<rail>.v` | `number` | `V` (3 dec, `0..32.760`) | Bus voltage |
| `ina3221.<rail>.i` | `number` | `mA` (1 dec, **signed**) | Rail current (negative values valid) |
| `ina3221.<rail>.w` | `number` | `W` (3 dec, **signed**) | Rail power |
| `ina3221.<rail>.sv` | `number` | `mV` (2 dec, **signed**) | Shunt voltage across `0.100 Ω` (`INA3221_INVERT_SHUNT = 1`) |
| `probes.adc` | `(int \| null)[5]` | `0..1023` ADC | Biphasic P0–P1..P0–P5 differential ADC. `1023` = dry/open/unplugged. Default wet `< 820`, dry `> 880` |
| `probes.v` | `(number \| null)[5]` | `V` (3 dec, `0..5.000`) | Voltage equivalent of `probes.adc` |
| `probes.r` | `(int \| null)[5]` | `Ω` (`20..65000`) | Common-ref water resistance `P0–P1..P0–P5` (`null` if open/out-of-range). `r[0]` (`P0–P1`) drives TDS |
| `probes.ra` | `(int \| null)[4]` | `Ω` (`20..65000`) | Adjacent inter-probe resistance `[P1-P2, P2-P3, P3-P4, P4-P5]` |
| `probes.tds` | `Tuple4 \| null` | `ppm` (int `1..9999`) | Spliced by ESP-07 (`null` if `k25==0`, `r[0]` outside `40..15000 Ω`, or `ds18b20.water.t` invalid) |
| `rain.adc` / `rain.v` | `int \| null`, `num \| null` | `0..1023`, `0..5.000 V` | Analog rain plate AO (`D12/A11`); dry ≈ `1023` / `5.0 V`, drops when wet |
| `usonic.mm` | `Tuple4 \| null` | `mm` (int `20..4500`) | A02YYUW / AJ-SR04M distance tuple (`null` on timeout/fault) |
| `cpu` | `Tuple4 \| null` | `°C` (int `-40..125`) | ATmega32U4 internal die temperature |
| `up` | `uint32` | seconds | Leonardo uptime |
| `rbt` | `uint32` | seconds | Countdown remaining to mandatory 7-day (`604,800 s`) auto-restart |
| `mem` | `[uint16, uint16]` | `[used, free]` bytes | ATmega32U4 SRAM out of `2,560 B` total |

---

### 4.4 `water_monitor/node_pump_controller/telemetry`, `/events`, and `/mac` (ESP-12F Pump Controller)
- **`/telemetry`:** Retained `true`, cadence `4 s`, max size `896 B`, LWT `{}\n`. Reports: `ep`, `host`, `ip`, `mac`, `rssi`, `ch`, `gw_ms` (async gateway ICMP RTT ms or `null`), `up`, `rbt` (seconds left to 7-day reboot, saturated at `0`), `mem` (`[used,free]`), `frag` (`%` heap fragmentation), `rst` (SDK reset reason), physical `mode` (`"auto"` / `"manual"`), `adc`, `lvl`, `stk` (`[on_streak, off_streak]`), `src` (`"none"` / `"mqtt"` / `"espnow"`), `seq`, `pump` (`0|1`), `ssr` (`0|1`), `rly` (`0|1`), `rseq` (`"off" | "starting" | "on" | "stopping"`), `reason`, `run_s`, `fault`, `flt_rem`, `flt_cnt`, `sched_day`, `sched_mask` (`0..7` bitmask for `07:00`/`15:00`/`21:00` IST slots), `rec`, `espnow`, `en_ack`, `en_rtt` (bidirectional `WLVD` ESP-NOW RTT ms or `null`), `en_ok`, `en_fail`, `en_ign` (ESP-NOW `WLV1` packets ignored while MQTT is primary), `en_bad`, `mrx`, `erx`, `dup`, `stale`, `pok`, `drop`, and 3-rail `ina` (`{"24v","5v","3.3v"} | null` each with `v`, `i`, `w`, `sv`).
- **`/events`:** Retained `false`, max size `160 B`, on-event JSONL (e.g., `{"ep":...,"evt":"fault_timeout_30m","mode":"auto","pump":0,"lvl":1,"fault":"timeout_30m","run_s":1800}\n`).
- **`/mac` (and `node_water_monitor/mac`):** Retained `true`, published at startup/reconnect (`{"ep":...,"mac":"a4:cf:12:34:56:78","host":"node_pump_controller.local"}\n`) for mutual ESP-NOW peer auto-pairing.

### 4.5 `water_monitor/node_pump_controller/fill_history` (Daily `0 -> 5` Fill & Lockout Logs)
- **Retained:** `true` | **Cadence:** Event-driven (completion, lockout latch, `12:00 AM IST` reset, reconnect/boot, or `{"cmd":"fill_history"}`) | **Max Size:** `1792 B`
- **Storage & Reset Policy:** Stored strictly in a compact packed C RAM ring (`16` entries x `12 B` = `192 B` RAM, **zero flash writes**). Resets daily at **`12:00 AM IST` (`day` rollover)**. Tracks both Auto and Manual `0 -> 5` fills as well as safety lockout latches (`timeout_30m`, `no_fill_5m`).

**Example Payload:**
```json
{"ep":1796200000,"day":20789,"cnt":2,"tot":1,"lck":1,"max":16,"active":null,"logs":[{"tp":"fill","st":1796199000,"en":1796199480,"dur":480,"rsn":"auto_low"},{"tp":"lockout","st":1796199600,"en":1796199900,"dur":300,"rsn":"schedule","flt":"no_fill_5m"}]}
```
- `day`: Local IST day ID (`floor((ep + 19800) / 86400)`).
- `cnt` / `tot` / `lck` / `max`: Entries currently returned in `logs[]`, total `0 -> 5` completions today, safety lockouts latched today, and RAM ring capacity (`16`).
- `active`: `null` or `{"st":<epoch_s>,"el":<elapsed_s>,"rsn":"<reason>"}` when a `0 -> 5` fill is currently in progress.
- `logs[]`: Chronological array of `{tp, st, en, dur, rsn[, flt]}` (`tp` is `"fill"` or `"lockout"`, `flt` present on lockouts as `"timeout_30m"` / `"no_fill_5m"`, `st`/`en` in Unix seconds or `0` if SNTP unsynced, `dur` in seconds, `rsn` one of `auto_low`, `schedule`, `recovery`, `button`, `mqtt`).

**Pump Safety Interlocks (Enforced in Firmware `pump_ctrl.cpp`):**
- **Auto Mode (`A0` LOW):** Starts on `2` consecutive `wlvl == 0` readings, stops on `4` consecutive `wlvl >= 5` readings, and runs **3 daily scheduled fills (`07:00`, `15:00`, `21:00` IST)** (`sched_mask` bitmask `0..7`; confirms `4x` `lvl >= 5` to skip, fills to `5` if `lvl <= 4`, coalesces missed due slots across outages). Manual START (`pump_on`/`start` or physical START) is also permitted when `lvl_valid && lvl < 5 && fault == none && !pump_on`, auto-stopping at `4x lvl 5`. Stops immediately on total link loss (`> 20 s`). Stopping at `lvl == 0` inhibits Auto-Low until `lvl > 0` or mode toggle. (`ulvl` is decoded passively when `PUMP_ULVL_ENABLED = 0`.)
- **Manual Mode (`A0` HIGH):** Explicit START/STOP only (3 s button hold or MQTT `pump_on`/`pump_off`); ignores `0`/`5` water levels and the 3-slot schedule.
- **30-Minute Max-Run & Universal 5-Minute `+1 Level` Fill-Check Lockouts:** Both Auto and Manual enforce a `30 min` continuous runtime cutoff and require the tank to rise by at least `+1` level within `5 min` of starting (`0 -> >= 1`, `3 -> >= 4`, `4 -> 5`, only `5` passes at `5`). Violations latch a `3-hour` persisted lockout cleared by holding START + STOP for `3 s`.
- **Hardware & Flash Guards:** `GPIO5` DC SSR (active-HIGH, recommend external `10 kΩ` pull-down), `GPIO15` `10 kΩ` pull-down, `GPIO2` WS2812B UART1 TX (`10 kΩ` pull-up), and dedicated dual-sector A/B flash stores (`0xFA`/`0xFB` on `esp07` `1M64`, `0x3FA`/`0x3FB` `PCN3` on `esp12e` `4M1M`) keeping `RF_CAL` sectors untouched.

---

## 5. Subscribed Command Reference (Client -> Node)

> **Important:** Publish all commands with **QoS `0`** and **`retain: false`**. Keep JSON compact (no unnecessary whitespace) so payloads stay strictly inside the firmware parser byte caps.

### 5.1 Water Monitor Node — `water_monitor/node_water_monitor/cmd`

#### 1) Hot-Swap Water DS18B20 ROM (`wrom`)
Assigns any DS18B20 probe on the 1-Wire bus as the primary `ds18b20.water` sensor (persisted in both ESP-07 flash EEPROM and Leonardo A/B AVR EEPROM).
```json
{"cmd":"wrom","rom":"2814552a190100aa"}
```
Restore compiled factory default ROM (`280000000000008c`):
```json
{"cmd":"wrom","rom":"default"}
```
- **Max Payload:** `128 B` (min `22 B`).
- **Validation Rules (MUST verify client-side before sending):**
  - Either exact literal `"default"` OR exactly **16 hexadecimal characters** (`0-9`, `a-f`).
  - Byte 0 MUST be `0x28` (DS18B20 family code).
  - Byte 7 MUST equal the **Maxim/Dallas 1-Wire CRC-8** (reflected polynomial `0x8C`, initial value `0x00`) over bytes `0..6`.

#### 2) 1-Point TDS Calibration (`tds_cal`)
Computes and persists the cell constant `k25` in ESP-07 EEPROM using the current live `probes.r[0]` (`P0–P1`) resistance and either the live `ds18b20.water` temperature or an explicit override `t`.
```json
{"cmd":"tds_cal","ppm":500}
```
With explicit water temperature override (`°C`):
```json
{"cmd":"tds_cal","ppm":1615,"t":25.81}
```
Disable TDS calculation (`k25 = 0`):
```json
{"cmd":"tds_cal","ppm":0}
```
- **Max Payload:** `128 B` (min `22 B`).
- **Validation Rules:**
  - `ppm`: integer `0..9999` (use `1..9999` for calibration; `0` clears `k25`).
  - `t` (optional): non-negative decimal `0` to `60.00` °C (up to 2 decimal places). If omitted, `ds18b20.water.t` must currently be valid on the device.
  - Device precondition: Live `probes.r[0] - r_lead` must be within `[40, 15000] Ω`.
- **Firmware Calibration Math:**
  - `f_cal = 1 + (alpha_pct10 / 1000) * (T_cal - 25)` (clamped to `[0.2, 3.0]`)
  - `k25 = ppm * (r1 - r_lead) * f_cal`
  - Live `ppm = k25 / ((r1 - r_lead) * f_now)`

#### 3) Reset ESP-07 TDS & Runtime Config Defaults (`tds_reset`)
Restores **all** ESP-07 EEPROM runtime parameters (`k25`, `alpha`, `r_lead`, `wet_on`, `wet_off`, `u_empty`, `u_full`, custom `wrom` flag) to compiled defaults and clears TDS 24h stats.
```json
{"cmd":"tds_reset"}
```
- **Max Payload:** `128 B` (min `14 B`).

#### 4) Patch ESP-07 Runtime Thresholds, TDS & Ultrasonic Geometry (`cfg`)
Updates one or more ESP-07 runtime settings atomically in a single EEPROM write. Omitted fields keep their current values.
```json
{"cmd":"cfg","k25":225660,"alpha":20,"r_lead":0,"wet_on":820,"wet_off":880,"u_empty":1200,"u_full":180}
```
Minimal single-field patch example:
```json
{"cmd":"cfg","wet_on":800,"wet_off":860}
```
Disable ultrasonic `ulvl` mapping:
```json
{"cmd":"cfg","u_empty":0,"u_full":0}
```
- **Max Payload:** `192 B` (min `13 B`). At least one parameter key is required.
- **Parameter Constraints (verified against `mqtt_mgr.cpp`, `tds_mgr.cpp`, `leo_uart.cpp`):**

| Key | Wire Type | Allowed Range | Default | Scaling / Validation Notes |
|---|---|---|---|---|
| `k25` | `uint32` | `0..450000000` | `225660` | Cell constant (`0` disables TDS). Changing resets 24h TDS stats. |
| `alpha` | `uint16` | `0..50` | `20` | **Integer tenths of `%/°C`** (`20` = `2.0 %/°C`, `25` = `2.5 %/°C`, max `5.0 %/°C`). |
| `r_lead` | `uint16` | `0..500` | `0` | Series probe cable/contact offset in `Ω`. |
| `wet_on` | `uint16` | `1..1022` | `820` | Schmitt wet threshold (`adc < wet_on` -> wet). **Must satisfy `wet_on < wet_off`**. |
| `wet_off` | `uint16` | `2..1023` | `880` | Schmitt dry threshold (`adc > wet_off` -> dry). **Must satisfy `wet_on < wet_off`**. |
| `u_empty` | `uint16` | `0` or `2..4500` | `0` | Empty-tank ultrasonic distance in `mm` (larger number). |
| `u_full` | `uint16` | `0` or `1..4499` | `0` | Full-tank ultrasonic distance in `mm` (smaller number). |

- **Ultrasonic Cross-Field Rule:** Either set **both `u_empty: 0` and `u_full: 0`** (disables `ulvl` -> `null`), OR set **`1 <= u_full < u_empty <= 4500`**. Both `mqtt_mgr.cpp` (`parse_cfg_fields`) and `tds_mgr.cpp` (`ulvl_cfg_valid`) enforce this exact `[0..4500]` range, and `leo_uart.cpp` requires `u_full > 0` to emit `ulvl`.

#### 5) Restart Commands (`reboot`, `reboot_esp`, `reboot_all`)
```json
{"cmd":"reboot"}
{"cmd":"reboot_esp"}
{"cmd":"reboot_all"}
```
- **Max Payload:** `128 B` (min `14 B`).
- **Behavior:**
  - `reboot`: queues `{"cmd":"reboot"}\n` over UART0 to Arduino Leonardo only (ESP-07 stays online).
  - `reboot_esp`: performs a clean non-blocking MQTT shutdown and restarts ESP-07 (`up` resets near `0`, `rbt` near `604800`).
  - `reboot_all`: queues `{"cmd":"reboot"}\n` over UART0 to Leonardo, waits for TX completion + `50 ms` drain, then restarts ESP-07. Guard destructive reboots behind a confirmation modal.

---

### 5.2 Pump Controller Node — `water_monitor/node_pump_controller/cmd`

- **Max Payload:** `128 B` (min `12 B`). Publish with QoS `0`, `retain: false`. Mode changes are strictly forbidden over MQTT (controlled only by the physical `A0` switch).

| Command Payload | Effect |
|---|---|
| `{"cmd":"pump_on"}` (or `"start"`) | Starts pump in Manual mode OR in Auto mode when `lvl_valid && lvl < 5 && fault == none && !pump_on` (honors 30-min max-run, universal +1 lvl 5-min fill-check, Auto lvl-5 stop, and 3-hour lockout). |
| `{"cmd":"pump_off"}` (or `"stop"`) | Stops pump immediately (works in Auto and Manual modes). |
| `{"cmd":"fill_history"}` (or `"get_fill_history"`) | Immediately publishes the daily `0 -> 5` RAM log snapshot to `water_monitor/node_pump_controller/fill_history`. |
| `{"cmd":"reboot"}` | Forces pump SSR OFF, shuts down MQTT cleanly, and restarts the ESP-12F. |

---

## 6. Reference Maxim/Dallas CRC-8 Validator (TypeScript / JS)

Use this exact reflected CRC-8 (`0x8C`) check before allowing a user to submit `{"cmd":"wrom","rom":"..."}`:

```ts
export function crc8Maxim(bytes: Uint8Array, len = bytes.length): number {
  let crc = 0;
  for (let i = 0; i < len; i++) {
    let cur = bytes[i] ?? 0;
    for (let b = 0; b < 8; b++) {
      const mix = (crc ^ cur) & 0x01;
      crc >>= 1;
      if (mix !== 0) crc ^= 0x8c;
      cur >>= 1;
    }
  }
  return crc;
}

export function isValidDs18b20Rom(hex16: string): boolean {
  const s = hex16.trim().toLowerCase();
  if (!/^[0-9a-f]{16}$/.test(s)) return false;
  const bytes = new Uint8Array(8);
  for (let i = 0; i < 8; i++) bytes[i] = Number.parseInt(s.slice(i * 2, i * 2 + 2), 16);
  return bytes[0] === 0x28 && crc8Maxim(bytes, 7) === bytes[7];
}
```

---

## 7. Quick Checklist for Webpage / LLM Code Generation

1. **Connect over WebSockets (`ws://<host>:9001`)** with auto-failover across `mqtt.lan -> mqtt.local -> 192.168.1.1` and persistent settings in `localStorage`.
2. **Subscribe explicitly on-demand** to the required node topics (`/esp8266`, `/watlvl`, `/leonardo`, `water/mac`, `pump/telemetry`, `pump/events`, `pump/mac`, `pump/fill_history`) only while actively viewed (`document.visibilityState === "visible"`), and send `UNSUBSCRIBE` + `DISCONNECT` + stop timers immediately on hide/pause/unload.
3. **Never crash on partial or `null` telemetry:** validate every JSON field at runtime; handle `null` tuples/rails/probes gracefully and flag `watlvl.wlvl === null` (when probes are present) as an anomalous probe pattern.
4. **Detect `{}` LWT payloads** on `/esp8266` and `/telemetry` as **Offline**, and track per-topic staleness against the `4 s` publish cadence.
5. **Render dynamic DS18B20 keys** (any 16-hex-char key under `ds18b20` other than `"water"`) dynamically as sensors are plugged/unplugged, with a one-click **"Set as Water Probe"** action (`wrom`).
6. **Validate all `/cmd` inputs client-side** (CRC-8 for `wrom`, `wet_on < wet_off`, `alpha` entered in `%/°C` and multiplied by `10`, `u_empty`/`u_full` pair rule, byte-length limits) and always publish with `qos: 0, retain: false`.
