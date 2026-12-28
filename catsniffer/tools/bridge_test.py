#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Electronic Cats
# SPDX-License-Identifier: MIT
"""Measure the Mac -> CC1352 direction of the CatSniffer's RP2040 USB-UART
bridge against the fm_tx firmware's `sink` command (no radio involved).

Sends byte[i] = i & 0xFF at a fixed rate, then reads the board's report
(bytes received, pattern errors) and checks that the console still answers.

usage: bridge_test.py <KB/s> [--ascii] [--seconds S] [--chunk N] [--port P] [--baud B]
  --ascii sends only printable bytes (0x20 + i % 95) instead of all 256 values.
"""
import argparse, os, sys, time

import serial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import csboard  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("rate", type=float, help="KB/s (1 KB = 1000 bytes)")
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--chunk", type=int, default=64)
    ap.add_argument("--ascii", action="store_true")
    ap.add_argument("--port", default=None, help="default: CatSniffer bridge port (tools/csboard.py)")
    ap.add_argument("--baud", type=int, default=921600)
    a = ap.parse_args()

    s = serial.Serial(a.port or csboard.bridge_port(), a.baud, timeout=0.2, write_timeout=2)
    s.reset_input_buffer()
    s.write(b"\r")
    time.sleep(0.3)
    s.reset_input_buffer()
    s.write(b"sink a\r" if a.ascii else b"sink\r")
    buf, t0 = b"", time.time()
    while b"SINKREADY" not in buf:
        buf += s.read(64)
        if time.time() - t0 > 3:
            sys.exit("no SINKREADY - console not answering (got %r)" % buf[-100:])

    total = int(a.rate * 1000 * a.seconds)
    dt = a.chunk / (a.rate * 1000)
    sent, t_start = 0, time.time()
    t_next = t_start
    while sent < total:
        while time.time() < t_next:
            time.sleep(0.0005)
        t_next += dt
        n = min(a.chunk, total - sent)
        data = bytes((0x20 + (sent + i) % 95) if a.ascii else ((sent + i) & 0xFF) for i in range(n))
        try:
            s.write(data)
        except serial.SerialTimeoutException:
            print("WRITE BLOCKED after %d bytes (%.2f s): bridge stopped accepting data"
                  % (sent, time.time() - t_start))
            sys.exit(2)
        sent += n
    t_send = time.time() - t_start

    rep, t1 = b"", time.time()
    while b"SINK bytes" not in rep and time.time() - t1 < 6:
        rep += s.read(256)
    line = rep[rep.find(b"SINK bytes"):].split(b"\n")[0].decode(errors="replace").strip()
    s.write(b"\rh\r")
    time.sleep(0.5)
    alive = b"fm_tx" in s.read(2000)
    s.close()
    print("sent %d B in %.2f s (%.1f KB/s) | board: %s | console after: %s"
          % (sent, t_send, sent / t_send / 1000, line or "NO REPORT", "OK" if alive else "DEAD"))


if __name__ == "__main__":
    main()
