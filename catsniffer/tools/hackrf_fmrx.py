#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Electronic Cats
# SPDX-License-Identifier: MIT
"""Live NBFM receiver with a HackRF (e.g. to hear the CatSniffer's fm_tx).

hackrf_transfer streams 2 MS/s IQ to stdout; this script mixes the channel
down, filters (+-20 kHz, wide enough for the ~19 ppm crystal offset between
boards), decimates to 50 kHz, FM-demodulates, low-passes the audio and plays
25 kHz audio through ffplay (and/or writes a WAV).

The HackRF is tuned 100 kHz below the channel so its own DC spike stays out.

Squelch: with no carrier the discriminator output is wideband noise (std of
the 50 kHz instantaneous frequency ~10+ kHz); with a carrier it stays near
the deviation. Blocks above --sq Hz std are muted, so you hear silence until
the CatSniffer transmits. Without it the noise plays at full scale and the
voice is ~16 dB below it (measured).

usage: hackrf_fmrx.py [--freq kHz] [--seconds S] [--wav out.wav] [--no-play]
                      [--lna dB] [--vga dB] [--dev Hz] [--sq Hz]
"""
import argparse, subprocess, sys, wave

import numpy as np
from scipy import signal

FS = 2_000_000
OFFSET = 100_000
D1, D2 = 40, 2                     # 2 MHz -> 50 kHz -> 25 kHz
BLOCK = FS // 10                   # 0.1 s per block


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--freq", type=float, default=433920, help="channel, kHz")
    ap.add_argument("--seconds", type=float, default=0, help="0 = until Ctrl-C")
    ap.add_argument("--wav", default=None)
    ap.add_argument("--no-play", action="store_true")
    ap.add_argument("--lna", type=int, default=32)
    ap.add_argument("--vga", type=int, default=30)
    ap.add_argument("--dev", type=float, default=3500, help="deviation that maps to ~full scale")
    ap.add_argument("--sq", type=float, default=6000, help="squelch: mute if freq std above this (Hz)")
    a = ap.parse_args()

    center = int(a.freq * 1000 - OFFSET)
    hrf = ["hackrf_transfer", "-r", "-", "-f", str(center), "-s", str(FS),
           "-l", str(a.lna), "-g", str(a.vga), "-a", "0"]
    if a.seconds:
        hrf += ["-n", str(int(a.seconds * FS))]
    src = subprocess.Popen(hrf, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)

    player = None
    if not a.no_play:
        player = subprocess.Popen(
            ["ffplay", "-loglevel", "quiet", "-nodisp", "-autoexit",
             "-f", "s16le", "-ar", "25000", "-ch_layout", "mono", "-i", "-"],
            stdin=subprocess.PIPE)
    wv = None
    if a.wav:
        wv = wave.open(a.wav, "wb")
        wv.setnchannels(1); wv.setsampwidth(2); wv.setframerate(25000)

    ch = signal.firwin(255, 20_000, fs=FS)                 # channel filter
    au = signal.firwin(101, 4_000, fs=FS // D1)            # audio filter
    zi_ch = np.zeros(len(ch) - 1, complex)
    zi_au = np.zeros(len(au) - 1)
    lo_ph = 0.0
    prev = 1 + 0j
    dc = 0.0
    scale = 32767 / a.dev
    n_out = 0
    open_sq = False
    print("HackRF at %.6f MHz, listening on %.3f MHz (Ctrl-C to stop)" % (center / 1e6, a.freq / 1e3),
          file=sys.stderr)
    try:
        while True:
            raw = src.stdout.read(2 * BLOCK)
            if not raw or len(raw) < 2 * D1 * D2 * 2:
                break
            raw = raw[:len(raw) // (2 * D1 * D2) * (2 * D1 * D2)]
            v = np.frombuffer(raw, np.int8).astype(np.float32)
            x = v[0::2] + 1j * v[1::2]
            n = np.arange(len(x))
            x = x * np.exp(-1j * (lo_ph + 2 * np.pi * OFFSET / FS * n))      # channel -> 0 Hz
            lo_ph = (lo_ph + 2 * np.pi * OFFSET / FS * len(x)) % (2 * np.pi)
            y, zi_ch = signal.lfilter(ch, 1, x, zi=zi_ch)
            y = y[::D1]                                                    # 50 kHz
            yy = np.concatenate(([prev], y))
            prev = y[-1]
            f = np.angle(yy[1:] * np.conj(yy[:-1])) * (FS / D1) / (2 * np.pi)  # Hz
            spread = f.std()
            was = open_sq
            open_sq = spread < (a.sq if not open_sq else a.sq * 1.2)        # hysteresis
            if open_sq != was:
                print("\r%-60s" % ("SIGNAL  (offset %+.0f Hz, spread %.0f Hz)" % (f.mean(), spread)
                                    if open_sq else "no signal (squelched)"), end="", file=sys.stderr)
            if open_sq and not was:
                dc = f.mean()                                               # snap to the offset on open
            elif open_sq:
                dc += 0.2 * (f.mean() - dc)                                 # then track slowly
            f = f - dc
            z, zi_au = signal.lfilter(au, 1, f, zi=zi_au)
            pcm = np.clip(z[::D2] * scale, -32768, 32767).astype("<i2")
            if not open_sq:
                pcm[:] = 0
            pcm = pcm.tobytes()
            n_out += len(pcm) // 2
            if player:
                player.stdin.write(pcm)
            if wv:
                wv.writeframes(pcm)
    except (KeyboardInterrupt, BrokenPipeError):
        pass
    finally:
        src.terminate()
        if player:
            try:
                player.stdin.close()
            except BrokenPipeError:
                pass
        if wv:
            wv.close()
        print("\n%.2f s of audio, carrier offset ~%+.0f Hz" % (n_out / 25000, dc), file=sys.stderr)


if __name__ == "__main__":
    main()
