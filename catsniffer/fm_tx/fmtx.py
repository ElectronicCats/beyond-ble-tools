#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Electronic Cats
# SPDX-License-Identifier: MIT
"""Stream audio to the fm_tx firmware's `stream` command (FM transmit).

The board sends one 'C' credit byte per 512-sample block it has room for; this
script answers each credit with a frame A5 5A + 512 x int16 LE (25 kHz mono),
so the PC never over- or under-runs the board's FIFO. A5 5B stops the TX.
Frames are also paced to at most 1.5x real time (~75 KB/s, below the
921600 UART's ~92 KB/s) so the RP2040 bridge never gets a large burst.

Input: a WAV file (any rate, mono or stereo; resampled to 25 kHz) or raw
25 kHz s16le (.s16).

usage: fmtx.py <audio.wav|.s16> [--freq kHz] [--dev code] [--pwr hex]
               [--port P] [--baud B] [--gain G]
  --dev is the FSK deviation in 250 Hz steps (20 = 5 kHz, full-scale audio).
"""
import argparse, os, struct, sys, time, wave

import numpy as np
import serial

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools"))
import csboard  # noqa: E402

FS = 25000
BLK = 512


def load(path, gain):
    if path.endswith(".s16"):
        x = np.fromfile(path, "<i2").astype(np.float64) / 32768.0
    else:
        with wave.open(path, "rb") as w:
            n, ch, sw, rate = w.getnframes(), w.getnchannels(), w.getsampwidth(), w.getframerate()
            raw = w.readframes(n)
        if sw != 2:
            sys.exit("only 16-bit WAV supported")
        x = np.frombuffer(raw, "<i2").astype(np.float64).reshape(-1, ch).mean(1) / 32768.0
        if rate != FS:                       # linear-interpolation resample
            t = np.arange(int(len(x) * FS / rate)) * rate / FS
            x = np.interp(t, np.arange(len(x)), x)
    x = x / (np.abs(x).max() + 1e-12) * gain
    pcm = np.clip(x * 32767, -32768, 32767).astype("<i2")
    pad = (-len(pcm)) % BLK
    return np.concatenate([pcm, np.zeros(pad, "<i2")])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("audio")
    ap.add_argument("--port", default=None, help="default: CatSniffer bridge port (tools/csboard.py)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--freq", type=int, default=433920, help="kHz")
    ap.add_argument("--dev", type=int, default=20, help="deviation code, 250 Hz steps")
    ap.add_argument("--pwr", default="9413", help="raw PA value, hex")
    ap.add_argument("--gain", type=float, default=0.7, help="peak level (<= 0.7)")
    a = ap.parse_args()

    pcm = load(a.audio, min(a.gain, 0.7))
    nblk = len(pcm) // BLK
    print("audio: %.2f s, %d blocks" % (len(pcm) / FS, nblk))

    s = serial.Serial(a.port or csboard.bridge_port(), a.baud, timeout=0.2)
    s.reset_input_buffer()
    s.write(b"\r")
    time.sleep(0.5)
    s.reset_input_buffer()
    s.write(b"stream %d %d %s\r" % (a.freq, a.dev, a.pwr.encode()))

    buf = b""
    t0 = time.time()
    while b"FMTXREADY\n" not in buf.replace(b"\r", b""):
        buf += s.read(256)
        if time.time() - t0 > 10:
            sys.exit("no FMTXREADY (got %r)" % buf[-300:])
    buf = buf.replace(b"\r", b"")
    buf = buf[buf.index(b"FMTXREADY\n") + 10:]
    sys.stdout.write(buf.decode(errors="replace").replace("C", ""))

    sent = 0
    credits = buf.count(b"C")
    t_start = time.time()
    min_dt = BLK / FS / 1.5               # pacing: <= 1.5x real time
    t_next = time.time()
    while sent < nblk:
        if credits == 0:
            d = s.read(64)
            credits += d.count(b"C")
            continue
        while time.time() < t_next:
            time.sleep(0.001)
        t_next = max(t_next + min_dt, time.time() - 0.05)
        blk = pcm[sent * BLK:(sent + 1) * BLK].tobytes()
        s.write(b"\xa5\x5a" + blk)
        sent += 1
        credits -= 1
        d = s.read(s.in_waiting or 0)
        credits += d.count(b"C")
    # let the board play out its FIFO, then stop
    time.sleep(0.4)
    s.write(b"\xa5\x5b")
    tail = b""
    t1 = time.time()
    while b"fmtx: refilled" not in tail and time.time() - t1 < 5:
        tail += s.read(512)
    s.close()
    dur = time.time() - t_start
    print("sent %d blocks (%.2f s audio) in %.2f s wall" % (sent, sent * BLK / FS, dur))
    txt = tail.replace(b"C", b"").decode(errors="replace").strip()
    print(txt)


if __name__ == "__main__":
    main()
