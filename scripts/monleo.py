#!/usr/bin/env python3
"""Minimal USB CDC serial monitor for Arduino Leonardo (/dev/ttyACM*)."""

import errno
import fcntl
import glob
import os
import select
import struct
import sys
import termios
import time


def wait_for_port(preferred: str) -> str:
    """Block until preferred port exists or any /dev/ttyACM* node enumerates."""
    print("Waiting for Leonardo USB serial (/dev/ttyACM*)...", flush=True)
    while True:
        if preferred and os.path.exists(preferred):
            return preferred
        devs = sorted(glob.glob("/dev/ttyACM*"))
        if devs:
            return devs[0]
        time.sleep(0.1)


def open_raw_cdc(port: str) -> int:
    """Open USB CDC port in non-blocking 115200 8N1 raw mode with DTR+RTS."""
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, attrs)

    modem = struct.unpack("I", fcntl.ioctl(fd, termios.TIOCMGET, struct.pack("I", 0)))[0]
    modem |= termios.TIOCM_DTR | termios.TIOCM_RTS
    fcntl.ioctl(fd, termios.TIOCMSET, struct.pack("I", modem))
    return fd


def pump_io(cdc_fd: int) -> None:
    """Forward Leonardo USB output to stdout and optional stdin keys to USB."""
    watch_fds = [cdc_fd]
    stdin_fd = sys.stdin.fileno()
    if os.isatty(stdin_fd):
        watch_fds.append(stdin_fd)

    while True:
        readable, _, _ = select.select(watch_fds, [], [], 0.2)
        if cdc_fd in readable:
            data = os.read(cdc_fd, 4096)
            if not data:
                raise OSError(errno.ENXIO, "USB CDC EOF")
            sys.stdout.buffer.write(data)
            sys.stdout.buffer.flush()
        if stdin_fd in readable:
            key = os.read(stdin_fd, 256)
            if key:
                os.write(cdc_fd, key)


def main() -> int:
    preferred = sys.argv[1] if len(sys.argv) > 1 else ""
    try:
        port = wait_for_port(preferred)
        time.sleep(0.4)
        print(f"Connected: {port} (Ctrl-C to exit)", flush=True)
        fd = open_raw_cdc(port)
        try:
            pump_io(fd)
        finally:
            os.close(fd)
    except KeyboardInterrupt:
        print("\nDisconnected.", flush=True)
    except OSError as exc:
        print(f"\nSerial closed: {exc}", file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
