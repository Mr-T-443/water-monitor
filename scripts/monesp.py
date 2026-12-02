#!/usr/bin/env python3
"""Zero-dependency MQTT 3.1.1 monitor with live pretty-printed JSONL per topic."""

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import re
import select
import socket
import struct
import sys
import time

CONNECT_PKT = 0x10
CONNACK_PKT = 0x20
PUBLISH_PKT = 0x30
PUBACK_PKT = 0x40
SUBSCRIBE_PKT = 0x82
SUBACK_PKT = 0x90
PINGREQ_PKT = 0xC0
KEEPALIVE_S = 15

_DEFINE_STR_RE = re.compile(r'^\s*#define\s+(\w+)\s+"([^"]*)"')
_DEFINE_INT_RE = re.compile(r'^\s*#define\s+(\w+)\s+(\d+)U?L?\b')


def _ansi(code: str, text: str, color: bool) -> str:
    """Wrap text in ANSI escape codes when color output is enabled."""
    return f"\033[{code}m{text}\033[0m" if color else text


def format_pretty_json(payload: bytes) -> list[str]:
    """Decode payload bytes into pretty-printed indented JSON lines."""
    text = payload.decode("utf-8", errors="replace").strip()
    try:
        data = json.loads(text)
    except json.JSONDecodeError:
        return [f"  [non-JSON] {text}"]
    pretty = json.dumps(data, indent=2, ensure_ascii=False)
    return [f"  {line}" for line in pretty.splitlines()]


def load_mqtt_config(root: Path) -> dict[str, str]:
    """Load MQTT defaults from secrets.h (if present) and config.h."""
    cfg: dict[str, str] = {}
    inc = root / "esp8266" / "include"
    for path in (inc / "secrets.h", inc / "config.h"):
        if not path.is_file():
            continue
        for line in path.read_text(encoding="utf-8").splitlines():
            m = _DEFINE_STR_RE.match(line) or _DEFINE_INT_RE.match(line)
            if m and m.group(1) not in cfg:
                cfg[m.group(1)] = m.group(2)
    return cfg


def _encode_rem_len(length: int) -> bytes:
    """Encode an MQTT remaining length field."""
    out = bytearray()
    while True:
        byte = length % 128
        length //= 128
        if length > 0:
            byte |= 0x80
        out.append(byte)
        if length == 0:
            return bytes(out)


def _recv_exact(sock: socket.socket, count: int) -> bytes:
    """Read exactly `count` bytes or raise EOFError on disconnect."""
    buf = bytearray()
    while len(buf) < count:
        chunk = sock.recv(count - len(buf))
        if not chunk:
            raise EOFError("broker closed connection")
        buf.extend(chunk)
    return bytes(buf)


def _decode_rem_len(sock: socket.socket) -> int:
    """Decode an MQTT remaining length field from a socket."""
    mult = 1
    value = 0
    for _ in range(4):
        byte = _recv_exact(sock, 1)[0]
        value += (byte & 0x7F) * mult
        if (byte & 0x80) == 0:
            return value
        mult *= 128
    raise ValueError("malformed MQTT remaining length")


def _encode_str(text: str) -> bytes:
    """Encode a UTF-8 length-prefixed MQTT string."""
    raw = text.encode("utf-8")
    return struct.pack("!H", len(raw)) + raw


def _build_connect(client_id: str, user: str, password: str) -> bytes:
    """Build an MQTT 3.1.1 CONNECT packet."""
    flags = 0x02
    payload = _encode_str(client_id)
    if user:
        flags |= 0x80
        payload += _encode_str(user)
    if password:
        flags |= 0x40
        payload += _encode_str(password)
    vhdr = _encode_str("MQTT") + bytes([0x04, flags]) + struct.pack("!H", KEEPALIVE_S)
    body = vhdr + payload
    return bytes([CONNECT_PKT]) + _encode_rem_len(len(body)) + body


def _build_subscribe(packet_id: int, topic: str) -> bytes:
    """Build an MQTT 3.1.1 SUBSCRIBE packet for QoS 0."""
    body = struct.pack("!H", packet_id) + _encode_str(topic) + b"\x00"
    return bytes([SUBSCRIBE_PKT]) + _encode_rem_len(len(body)) + body


def _parse_publish(body: bytes, flags: int) -> tuple[str, int, bytes]:
    """Extract (topic, packet_id, payload) from a PUBLISH packet body."""
    tlen = struct.unpack("!H", body[:2])[0]
    pos = 2 + tlen
    topic = body[2:pos].decode("utf-8", errors="replace")
    qos = (flags >> 1) & 0x03
    pkt_id = 0
    if qos > 0:
        pkt_id = struct.unpack("!H", body[pos:pos + 2])[0]
        pos += 2
    return topic, pkt_id, body[pos:]


def _render_dashboard(
    host: str, port: int, topic_filter: str,
    state: dict[str, tuple[float, str, list[str]]], color: bool
) -> None:
    """Redraw a live-updating view of pretty JSONL separated per topic."""
    now_mono = time.monotonic()
    now_str = datetime.now().strftime("%H:%M:%S")
    hdr = f"MQTT Monitor | {host}:{port} | topic: {topic_filter} | {now_str} (Ctrl-C to quit)"
    sep = "=" * min(88, len(hdr))
    out = ["\033[H\033[2J" + _ansi("1;36", hdr, color), sep]
    if not state:
        out.append("  Waiting for messages...")
    for t in sorted(state.keys()):
        rx_mono, wall_ts, lines = state[t]
        age = max(0, int(now_mono - rx_mono))
        out.append(_ansi("1;34", f"[{wall_ts} | {age}s ago] {t}", color))
        out.extend(lines)
        out.append(_ansi("2", "-" * 72, color))
    sys.stdout.write("\n".join(out) + "\n")
    sys.stdout.flush()


def _print_stream(topic: str, payload: bytes, raw: bool, color: bool) -> None:
    """Print one message in append-only stream mode with topic separation."""
    ts = datetime.now().strftime("%H:%M:%S")
    if raw:
        text = payload.decode("utf-8", errors="replace").strip()
        print(f"[{ts}] {topic} | {text}", flush=True)
        return
    print(_ansi("1;34", f"[{ts}] {topic}", color), flush=True)
    for line in format_pretty_json(payload):
        print(line, flush=True)
    print(_ansi("2", "-" * 72, color), flush=True)


def _connect_and_subscribe(
    host: str, port: int, user: str, password: str, topic: str, timeout: float
) -> socket.socket:
    """Open TCP, perform MQTT CONNECT/CONNACK, and send SUBSCRIBE."""
    sock = socket.create_connection((host, port), timeout=timeout)
    sock.settimeout(timeout)
    sock.sendall(_build_connect(f"monesp-{os.getpid()}", user, password))
    hdr = _recv_exact(sock, 1)[0]
    body = _recv_exact(sock, _decode_rem_len(sock))
    if (hdr & 0xF0) != CONNACK_PKT or len(body) < 2 or body[1] != 0:
        rc = body[1] if len(body) >= 2 else -1
        sock.close()
        raise ConnectionError(f"MQTT CONNACK rejected (rc={rc})")
    sock.sendall(_build_subscribe(1, topic))
    return sock


def _process_packet(
    sock: socket.socket, hdr: int, body: bytes,
    state: dict[str, tuple[float, str, list[str]]],
    args: argparse.Namespace, live_tty: bool, color: bool
) -> bool:
    """Handle one MQTT packet; return True if a PUBLISH updated state."""
    ptype = hdr & 0xF0
    if ptype == PUBLISH_PKT:
        topic, pkt_id, payload = _parse_publish(body, hdr & 0x0F)
        if ((hdr >> 1) & 0x03) == 1:
            sock.sendall(bytes([PUBACK_PKT, 0x02]) + struct.pack("!H", pkt_id))
        if live_tty:
            state[topic] = (time.monotonic(), datetime.now().strftime("%H:%M:%S"), format_pretty_json(payload))
            return True
        _print_stream(topic, payload, args.raw, color)
    elif ptype == SUBACK_PKT and len(body) >= 3 and body[2] == 0x80:
        raise RuntimeError("broker rejected topic subscription")
    return False


def _run_session(
    host: str, args: argparse.Namespace, state: dict[str, tuple[float, str, list[str]]],
    live_tty: bool, color: bool
) -> None:
    """Run one connected MQTT monitoring session until disconnect."""
    sock = _connect_and_subscribe(host, args.port, args.user, args.password, args.topic, args.timeout)
    if not live_tty:
        print(f"[monesp] Connected to {host}:{args.port} | subscribed: {args.topic}", file=sys.stderr, flush=True)
    last_ping = time.monotonic()
    last_draw = 0.0
    try:
        while True:
            ready, _, _ = select.select([sock], [], [], 1.0)
            updated = False
            if ready:
                hdr = _recv_exact(sock, 1)[0]
                body = _recv_exact(sock, _decode_rem_len(sock))
                updated = _process_packet(sock, hdr, body, state, args, live_tty, color)
            now = time.monotonic()
            if live_tty and (updated or now - last_draw >= 1.0):
                _render_dashboard(host, args.port, args.topic, state, color)
                last_draw = now
            if now - last_ping >= KEEPALIVE_S * 0.7:
                sock.sendall(bytes([PINGREQ_PKT, 0x00]))
                last_ping = now
    finally:
        sock.close()


def _run_self_test() -> int:
    """Verify pretty JSON formatting and non-JSON fallback."""
    lines = format_pretty_json(b'{"lvl":2,"usonic":{"mm":[412,410,405,418]}}')
    joined = "\n".join(lines)
    assert '  "lvl": 2,' in joined
    assert '    "mm": [' in joined
    assert "[non-JSON]" in format_pretty_json(b"reboot")[0]
    print("ALL MONESP PRETTY-JSON SELF-TESTS PASSED")
    return 0


def _parse_args(cfg: dict[str, str]) -> argparse.Namespace:
    """Build and parse CLI arguments using config.h defaults."""
    parser = argparse.ArgumentParser(description="Monitor ESP8266 MQTT JSONL output.")
    parser.add_argument("-b", "--broker", help="MQTT broker host (overrides failover list)")
    parser.add_argument("-p", "--port", type=int, default=int(cfg.get("MQTT_PORT", "1883")))
    parser.add_argument("-u", "--user", default=cfg.get("MQTT_USER", ""))
    parser.add_argument("-P", "--password", default=cfg.get("MQTT_PASSWORD", ""))
    parser.add_argument("-t", "--topic", default="water_monitor/#", help="MQTT topic filter")
    parser.add_argument("--raw", action="store_true", help="Print raw payload without formatting")
    parser.add_argument("--stream", action="store_true", help="Append-only pretty JSON output instead of live refresh")
    parser.add_argument("--no-color", action="store_true", help="Disable ANSI colors")
    parser.add_argument("--timeout", type=float, default=3.0, help="Connect/read timeout in seconds")
    parser.add_argument("--self-test", action="store_true", help="Run offline self-tests and exit")
    return parser.parse_args()


def _broker_list(cfg: dict[str, str], override: str | None) -> list[str]:
    """Return ordered list of MQTT broker hostnames to try."""
    if override:
        return [override]
    brokers = [cfg.get(f"MQTT_BROKER_{i}", "") for i in (1, 2, 3)]
    return [b for b in brokers if b] or ["192.168.1.1"]


def main() -> int:
    """Entry point: cycle through configured brokers and monitor MQTT output."""
    cfg = load_mqtt_config(Path(__file__).resolve().parent.parent)
    args = _parse_args(cfg)
    if args.self_test:
        return _run_self_test()
    brokers = _broker_list(cfg, args.broker)
    live_tty = sys.stdout.isatty() and not args.raw and not args.stream
    color = sys.stdout.isatty() and not args.no_color
    state: dict[str, tuple[float, str, list[str]]] = {}
    idx = 0
    while True:
        host = brokers[idx % len(brokers)]
        try:
            _run_session(host, args, state, live_tty, color)
        except KeyboardInterrupt:
            print("\n[monesp] Stopped.", file=sys.stderr)
            return 0
        except (OSError, EOFError, ValueError, RuntimeError) as exc:
            print(f"[monesp] {host}:{args.port} disconnected ({exc}); retrying...", file=sys.stderr, flush=True)
            idx += 1
            try:
                time.sleep(2.0)
            except KeyboardInterrupt:
                print("\n[monesp] Stopped.", file=sys.stderr)
                return 0


if __name__ == "__main__":
    sys.exit(main())
