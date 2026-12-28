#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Electronic Cats
# SPDX-License-Identifier: MIT
"""Write an audio clip into the CatSniffer's flash for fm_tx's `play` command.

The clip goes to 0x10000 (after the app, before the CCFG page) over JTAG with
OpenOCD, the same path as `make flash`; reflashing the app leaves it intact
because OpenOCD only erases the sectors an image touches.

Format: u32 'FMCL', u32 sample rate, u32 sample count, u32 0, int8 samples.
Capacity 0x9DFF0 bytes: ~25 s at 25 kHz, ~50 s at 12.5 kHz.

usage: fmclip.py <audio.wav|.s16> [--rate Hz] [--bw Hz] [--out clip.bin] [--no-flash]
  .wav: 16-bit PCM, any rate (other formats: ffmpeg -i in.mp3 -ac 1 -ar 25000 in.wav)
  --bw  audio low-pass before quantizing (default 4000 Hz, voice NBFM)
Then on the board console:  play [kHz [dev [pwr [loop]]]]
"""
import argparse, os, struct, subprocess, sys, wave

import numpy as np

CLIP_ADDR = 0x10000
CLIP_MAX = 0xAE000 - CLIP_ADDR - 16
HERE = os.path.dirname(os.path.abspath(__file__))
OCD_CFG = os.path.join(HERE, "..", "common", "openocd_catsniffer.cfg")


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
    ap.add_argument("audio")
    ap.add_argument("--rate", type=int, default=25000, help="clip sample rate (4000-100000)")
    ap.add_argument("--bw", type=float, default=4000.0, help="low-pass, Hz")
    ap.add_argument("--out", default=None, help="clip .bin path (default: next to the audio)")
    ap.add_argument("--no-flash", action="store_true", help="only write the .bin")
    a = ap.parse_args()

    x, rate = load(a.audio)
    X = np.fft.rfft(x)
    X[np.fft.rfftfreq(len(x), 1 / rate) > min(a.bw, a.rate / 2 * 0.9)] = 0   # band-limit
    x = np.fft.irfft(X, len(x))
    if rate != a.rate:
        n = int(len(x) * a.rate / rate)
        x = np.interp(np.arange(n) * rate / a.rate, np.arange(len(x)), x)
    x = x - x.mean()
    x = x / (np.abs(x).max() + 1e-12) * 0.7        # 0.7 = sigma-delta stable range
    rng = np.random.default_rng(0)
    tpdf = (rng.random(len(x)) - rng.random(len(x))) / 128.0        # dither for int8
    pcm = np.clip(np.round((x + tpdf) * 128), -128, 127).astype(np.int8)
    if len(pcm) > CLIP_MAX:
        print("clip too long: %.1f s, truncating to %.1f s" % (len(pcm) / a.rate, CLIP_MAX / a.rate))
        pcm = pcm[:CLIP_MAX]
    out = a.out or os.path.splitext(a.audio)[0] + ".clip.bin"
    with open(out, "wb") as f:
        f.write(struct.pack("<4I", 0x4C434D46, a.rate, len(pcm), 0))
        f.write(pcm.tobytes())
    print("%s: %d samples at %d Hz (%.2f s), %d bytes" % (out, len(pcm), a.rate, len(pcm) / a.rate, 16 + len(pcm)))
    if a.no_flash:
        return
    cmd = ["openocd", "-f", OCD_CFG, "-c", "init", "-c", "reset halt",
           "-c", "flash write_image erase %s 0x%x bin" % (out, CLIP_ADDR),
           "-c", "verify_image %s 0x%x bin" % (out, CLIP_ADDR),
           "-c", "reset run", "-c", "shutdown"]
    r = subprocess.run(cmd, capture_output=True, text=True)
    log = r.stdout + r.stderr
    ok = "verified" in log and r.returncode == 0
    print("flash: %s" % ("OK (verified), board reset" if ok else "FAILED"))
    if not ok:
        print(log[-1500:])
        sys.exit(1)


if __name__ == "__main__":
    main()
