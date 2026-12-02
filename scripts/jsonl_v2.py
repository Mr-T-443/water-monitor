#!/usr/bin/env python3
"""JSONL v2 codec: pack legacy MQTT frames and expand them back.

Reference implementation for jsonl-v2.md. Standard library only.

    python3 scripts/jsonl_v2.py --selftest
    python3 scripts/jsonl_v2.py --pack captures/raw.log > captures/v2.jsonl
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

HEALTH_KEYS = (
    "i2c", "sht40", "bmp280", "ina3221", "ds18b20_water",
    "ds18b20_ambient", "probes", "rain", "usonic", "uart",
)
HEALTH_NAMES = (
    "ok", "fault", "recovering", "unconfigured",
    "disconnected", "stale", "unsynced",
)
HEALTH_CODES = {name: code for code, name in enumerate(HEALTH_NAMES)}

ESPNOW_CODES = {"unconfigured": 0, "ready": 1, "ok": 2, "error": 3}
ESPNOW_NAMES = {code: name for name, code in ESPNOW_CODES.items()}
LEO_CODES = {"waiting": 0, "ok": 1, "stale": 2}
LEO_NAMES = {code: name for name, code in LEO_CODES.items()}
SRC_CODES = {"none": 0, "mqtt": 1, "espnow": 2}
SRC_NAMES = {code: name for name, code in SRC_CODES.items()}
MODE_CODES = {"auto": 0, "manual_on": 1, "manual_off": 2}
MODE_NAMES = {code: name for name, code in MODE_CODES.items()}

LINE_RE = re.compile(r"^\[[0-9:]+\] (water_monitor/\S+) \| (\{.*\})\s*$", re.M)


def _scale(value: float | None, factor: int) -> int | None:
    return None if value is None else int(round(value * factor))


def _scaled(values: list[float] | None, factor: int) -> list[int] | None:
    return None if values is None else [_scale(v, factor) for v in values]


def _unscaled(values: list[int] | None, factor: int) -> list[float] | None:
    return None if values is None else [v / factor for v in values]


def pack_health(health: dict[str, str]) -> int:
    return sum((HEALTH_CODES[health[k]] & 7) << (3 * i) for i, k in enumerate(HEALTH_KEYS))


def expand_health(packed: int) -> dict[str, str]:
    out = {k: HEALTH_NAMES[(packed >> (3 * i)) & 7] for i, k in enumerate(HEALTH_KEYS)}
    return {"status": "degraded" if packed else "ok", **out}


WET_NULL = 0
WET_DRY = 1
WET_WET = 2


def _pack_wet(values: list[int | None]) -> int:
    bits = 0
    for i, value in enumerate(values):
        code = WET_NULL if value is None else (WET_WET if value else WET_DRY)
        bits |= code << (2 * i)
    return bits


def _unpack_wet(bits: int, count: int) -> list[int | None]:
    out = []
    for i in range(count):
        code = (bits >> (2 * i)) & 3
        out.append(None if code == WET_NULL else (1 if code == WET_WET else 0))
    return out


def _pack_sht(sht: dict) -> list[list[int]] | None:
    if sht["t"] is None:
        return None
    return [_scaled(sht["t"], 100), _scaled(sht["rh"], 100)]


def _pack_bmp(bmp: dict) -> list[list[int]] | None:
    if bmp["t"] is None:
        return None
    return [_scaled(bmp["t"], 100), _scaled(bmp["p"], 100), _scaled(bmp["alt"], 10)]


def _pack_rain(rain: dict) -> list[int] | None:
    if rain["adc"] is None:
        return None
    return [rain["adc"], _scale(rain["v"], 1000)]


def pack_leonardo(d: dict) -> dict:
    probes = d["probes"]
    return {
        "v": 2,
        "sht": _pack_sht(d["sht40"]),
        "bmp": _pack_bmp(d["bmp280"]),
        "ds": [_scaled(d["ds18b20"]["water"]["t"], 100),
               _scaled(d["ds18b20"]["ambient"]["t"], 100)],
        "ina": [
            None if ch is None else
            [_scale(ch["v"], 1000), _scale(ch["i"], 10), _scale(ch["sv"], 100)]
            for ch in d["ina3221"]
        ],
        "prb": {
            "adc": probes["adc"],
            "wet": _pack_wet(probes["wet"]),
            "lvl": probes["lvl"],
            "r1": probes["r1"],
            "tds": probes["tds"],
        },
        "rain": _pack_rain(d["rain"]),
        "us": d["usonic"]["mm"],
        "cpu": d["cpu"],
        "h": pack_health(d["health"]),
        "up": d["up"],
        "ep": d["ep"],
        "mem": d["mem"][0],
    }


def _power_mw(v_mv: int, i_0p1ma: int) -> int:
    product = v_mv * i_0p1ma
    if product >= 0:
        return (product + 5000) // 10000
    return -((abs(product) + 5000) // 10000)


def _adc_mv(adc: int) -> int:
    return (adc * 5000 + 511) // 1023


def _expand_sht(sht: list[list[int]] | None) -> dict:
    if sht is None:
        return {"t": None, "rh": None}
    return {"t": _unscaled(sht[0], 100), "rh": _unscaled(sht[1], 100)}


def _expand_bmp(bmp: list[list[int]] | None) -> dict:
    if bmp is None:
        return {"t": None, "p": None, "alt": None}
    return {"t": _unscaled(bmp[0], 100), "p": _unscaled(bmp[1], 100),
            "alt": _unscaled(bmp[2], 10)}


def _expand_rain(rain: list[int] | None) -> dict:
    if rain is None:
        return {"adc": None, "v": None}
    return {"adc": rain[0], "v": rain[1] / 1000}


def expand_leonardo(f: dict) -> dict:
    adc = f["prb"]["adc"]
    return {
        "sht40": _expand_sht(f["sht"]),
        "bmp280": _expand_bmp(f["bmp"]),
        "ds18b20": {
            "water": {"t": _unscaled(f["ds"][0], 100)},
            "ambient": {"t": _unscaled(f["ds"][1], 100)},
        },
        "ina3221": [
            None if ch is None else {
                "v": ch[0] / 1000,
                "i": ch[1] / 10,
                "w": _power_mw(ch[0], ch[1]) / 1000,
                "sv": ch[2] / 100,
            }
            for ch in f["ina"]
        ],
        "probes": {
            "adc": adc,
            "v": [None if a is None else _adc_mv(a) / 1000 for a in adc],
            "wet": _unpack_wet(f["prb"]["wet"], len(adc)),
            "lvl": f["prb"]["lvl"],
            "r1": f["prb"]["r1"],
            "tds": f["prb"]["tds"],
        },
        "rain": _expand_rain(f["rain"]),
        "usonic": {"mm": f["us"]},
        "cpu": f["cpu"],
        "health": expand_health(f["h"]),
        "up": f["up"],
        "rbt": 604800 - f["up"],
        "ep": f["ep"],
        "mem": [f["mem"], 2560 - f["mem"]],
    }


def pack_esp(d: dict) -> dict:
    return {
        "v": 2, "host": d["host"].replace(".local", ""), "ip": d["ip"],
        "rssi": d["rssi"], "up": d["up"], "ep": d["ep"], "heap": d["heap"],
        "lvl": d["lvl"], "en": ESPNOW_CODES[d["espnow"]], "etx": d["en_tx"],
        "leo": LEO_CODES[d["leo_link"]], "rok": d["leo_rx_ok"],
        "rbad": d["leo_rx_bad"], "pok": d["leo_pub_ok"], "pdrop": d["leo_drop"],
        "eok": d["esp_pub_ok"], "edrop": d["esp_drop"],
    }


def expand_esp(f: dict) -> dict:
    return {
        "host": f["host"] + ".local", "ip": f["ip"], "rssi": f["rssi"],
        "up": f["up"], "ep": f["ep"], "heap": f["heap"], "lvl": f["lvl"],
        "espnow": ESPNOW_NAMES[f["en"]], "en_tx": f["etx"],
        "leo_link": LEO_NAMES[f["leo"]], "leo_rx_ok": f["rok"],
        "leo_rx_bad": f["rbad"], "leo_pub_ok": f["pok"], "leo_drop": f["pdrop"],
        "esp_pub_ok": f["eok"], "esp_drop": f["edrop"],
    }


def pack_pump(d: dict) -> dict:
    return {
        "v": 2, "host": d["host"].replace(".local", ""), "ip": d["ip"],
        "rssi": d["rssi"], "up": d["up"], "ep": d["ep"], "heap": d["heap"],
        "lvl": d["lvl"], "src": SRC_CODES[d["src"]], "seq": d["seq"],
        "pump": d["pump"], "mode": MODE_CODES[d["mode"]],
        "en": ESPNOW_CODES[d["espnow"]], "mrx": d["mqtt_rx"], "erx": d["en_rx"],
        "dup": d["dup"], "stale": d["stale"], "pok": d["pub_ok"], "drop": d["drop"],
    }


def expand_pump(f: dict) -> dict:
    return {
        "host": f["host"] + ".local", "ip": f["ip"], "rssi": f["rssi"],
        "up": f["up"], "ep": f["ep"], "heap": f["heap"], "lvl": f["lvl"],
        "src": SRC_NAMES[f["src"]], "seq": f["seq"], "pump": f["pump"],
        "mode": MODE_NAMES[f["mode"]], "espnow": ESPNOW_NAMES[f["en"]],
        "mqtt_rx": f["mrx"], "en_rx": f["erx"], "dup": f["dup"],
        "stale": f["stale"], "pub_ok": f["pok"], "drop": f["drop"],
    }


PACK = {"leonardo": pack_leonardo, "esp8266": pack_esp, "telemetry": pack_pump}
EXPAND = {"leonardo": expand_leonardo, "esp8266": expand_esp, "telemetry": expand_pump}

# Worst-case shapes that never appeared in the live capture: every sensor
# present, and every sensor absent. Built from the exact strings in
# leonardo/uart.c (P_*_NULL) so a regression in null handling fails loudly.
SYNTHETIC_FULL = {
    "sht40": {"t": [24.5, 24.62, 24.41, 24.88], "rh": [55.1, 55.4, 54.8, 55.9]},
    "bmp280": {"t": [24.4, 24.51, 24.32, 24.7],
               "p": [101325, 101330, 101310, 101340],
               "alt": [110.2, 110.0, 111.4, 109.3]},
    "ds18b20": {"water": {"t": [18.5, 18.62, 18.44, 18.75]},
                "ambient": {"t": [22.1, 22.18, 22.0, 22.31]}},
    "ina3221": [
        {"v": 5.012, "i": 12.3, "w": 0.062, "sv": 1.23},
        {"v": 3.301, "i": -45.6, "w": -0.151, "sv": -4.56},
        None,
    ],
    "probes": {"adc": [512, 1023, None, 700, 300],
               "v": [2.502, 5.0, None, 3.421, 1.466],
               "wet": [1, 0, None, 1, 0],
               "lvl": 40, "r1": 1234, "tds": [150, 152, 148, 155]},
    "rain": {"adc": 300, "v": 1.466},
    "usonic": {"mm": [412, 410, 405, 418]},
    "cpu": [33, 33, 33, 34],
    "health": {"status": "ok", "i2c": "ok", "sht40": "ok", "bmp280": "ok",
               "ina3221": "ok", "ds18b20_water": "ok", "ds18b20_ambient": "ok",
               "probes": "ok", "rain": "ok", "usonic": "ok", "uart": "ok"},
    "up": 3600, "rbt": 601200, "ep": 1795970598, "mem": [2085, 475],
}

SYNTHETIC_EMPTY = {
    "sht40": {"t": None, "rh": None},
    "bmp280": {"t": None, "p": None, "alt": None},
    "ds18b20": {"water": {"t": None}, "ambient": {"t": None}},
    "ina3221": [None, None, None],
    "probes": {"adc": [None, None, None, None, None],
               "v": [None, None, None, None, None],
               "wet": [None, None, None, None, None],
               "lvl": 0, "r1": None, "tds": None},
    "rain": {"adc": None, "v": None},
    "usonic": {"mm": None},
    "cpu": None,
    "health": {"status": "degraded", "i2c": "fault", "sht40": "fault",
               "bmp280": "fault", "ina3221": "fault", "ds18b20_water": "fault",
               "ds18b20_ambient": "fault", "probes": "fault", "rain": "fault",
               "usonic": "fault", "uart": "stale"},
    "up": 12, "rbt": 604788, "ep": 0, "mem": [1900, 660],
}


def _frames(log: str) -> list[tuple[str, dict]]:
    return [(m.group(1), json.loads(m.group(2))) for m in LINE_RE.finditer(log)]


def _selftest() -> int:
    log = (ROOT / "captures" / "raw.log").read_text(encoding="utf-8", errors="replace")
    frames = _frames(log)
    if not frames:
        print("selftest: no frames in captures/raw.log", file=sys.stderr)
        return 1
    ok = 0
    fail = 0
    for topic, raw in frames:
        leaf = topic.rsplit("/", 1)[-1]
        if leaf not in PACK:
            continue
        if EXPAND[leaf](PACK[leaf](raw)) == raw:
            ok += 1
        else:
            fail += 1
            print(f"selftest FAIL: {topic}", file=sys.stderr)
    for name, frame in (("full", SYNTHETIC_FULL), ("empty", SYNTHETIC_EMPTY)):
        expanded = EXPAND["leonardo"](pack_leonardo(frame))
        if expanded == frame:
            ok += 1
        else:
            fail += 1
            print(f"selftest FAIL: synthetic {name}", file=sys.stderr)
            for key in frame:
                if expanded.get(key) != frame[key]:
                    print(f"  {key}: want {frame[key]!r} got {expanded.get(key)!r}",
                          file=sys.stderr)
    print(f"jsonl_v2 selftest: {ok} exact, {fail} fail")
    return 0 if fail == 0 else 1


def _main() -> int:
    parser = argparse.ArgumentParser(description="JSONL v2 codec")
    parser.add_argument("--selftest", action="store_true",
                        help="round-trip captures/raw.log")
    parser.add_argument("--pack", metavar="LOG",
                        help="pack a monesp raw log to JSONL")
    args = parser.parse_args()

    if args.selftest:
        return _selftest()
    if args.pack:
        log = Path(args.pack).read_text(encoding="utf-8", errors="replace")
        for topic, raw in _frames(log):
            leaf = topic.rsplit("/", 1)[-1]
            payload = PACK[leaf](raw) if leaf in PACK else raw
            print(json.dumps({"topic": topic, "payload": payload},
                             separators=(",", ":")))
        return 0

    parser.print_help()
    return 0


if __name__ == "__main__":
    raise SystemExit(_main())
