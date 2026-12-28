#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Electronic Cats
# SPDX-License-Identifier: MIT
"""Turn an audio file into an NBFM IQ file for `hackrf_transfer -t`.

The signal is placed at +OFFSET Hz from the HackRF center so the HackRF's own
LO leakage stays off the channel. To land on F_target, tune the HackRF to
F_target - OFFSET (plus any crystal correction).

usage: hackrf_nbfm.py <in.wav|.s16> <out.s8> [--dev Hz] [--offset Hz] [--rate S/s]
  .wav: 16-bit PCM, any rate, mono or stereo. .s16: raw 25 kHz s16le.
  Other formats: convert first, e.g. ffmpeg -i in.m4a -ac 1 -ar 25000 in.wav

Then (433.92 MHz, CatSniffer running fm_rx, received with fm_rx/fmrx.py):
  hackrf_transfer -t out.s8 -f 433828130 -s 2000000 -a 0 -x 30
"""
import argparse, sys, wave

import numpy as np


def load(path):
    if path.endswith(".s16"):
        return np.fromfile(path, "<i2").astype(np.float64) / 32768.0, 25000
    with wave.open(path, "rb") as w:
        n, ch, sw, rate = w.getnframes(), w.getnchannels(), w.getsampwidth(), w.getframerate()
        raw = w.readframes(n)
    if sw != 2:
        sys.exit("only 16-bit PCM WAV supported (convert with ffmpeg)")
    return np.frombuffer(raw, "<i2").astype(np.float64).reshape(-1, ch).mean(1) / 32768.0, rate


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("inp")
    ap.add_argument("out")
    ap.add_argument("--dev", type=float, default=3000.0, help="peak deviation, Hz")
    ap.add_argument("--offset", type=float, default=100000.0, help="Hz above HackRF center")
    ap.add_argument("--rate", type=float, default=2e6, help="HackRF sample rate")
    a = ap.parse_args()

    x, rate = load(a.inp)
    # band-limit to ~3.4 kHz (voice channel) with an FFT brick-wall
    X = np.fft.rfft(x)
    X[np.fft.rfftfreq(len(x), 1 / rate) > 3400] = 0
    x = np.fft.irfft(X, len(x))
    x = x - x.mean()
    x = x / (np.abs(x).max() + 1e-12)                  # peak = full deviation
    # resample to the RF rate (linear interpolation is fine after band-limiting)
    n = int(len(x) * a.rate / rate)
    m = np.interp(np.arange(n) * rate / a.rate, np.arange(len(x)), x)
    phase = 2 * np.pi * np.cumsum(a.offset + a.dev * m) / a.rate
    iq = np.empty(2 * n, np.int8)
    iq[0::2] = np.round(100 * np.cos(phase)).astype(np.int8)
    iq[1::2] = np.round(100 * np.sin(phase)).astype(np.int8)
    iq.tofile(a.out)
    print("%s: %.2f s audio -> %d IQ samples (%.1f MB), dev %.0f Hz, offset %+.0f Hz"
          % (a.out, len(x) / rate, n, iq.nbytes / 1e6, a.dev, a.offset))


if __name__ == "__main__":
    main()
