#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Electronic Cats
# SPDX-License-Identifier: MIT
"""Audio quality bench for the walkie link: one CatSniffer here transmits a
fixed test signal, another (on this PC or over ssh) receives it.

Test signal (25 kHz): 0.5 s silence, 3 s 1 kHz tone at full scale, 3 s
silence (unmodulated carrier), then the voice clip at the tone's peak.
Metrics on the received audio (what walkie.py would play, 300-3400 Hz):
  SINAD      tone power / everything else in the band (1 kHz notched out)
  pause      noise during the silent carrier, dB below the tone
  voice      mean per-second correlation with the voice clip

usage: bench.py voice.wav [--rx-host user@host --rx-dir DIR] [--rx-board SER]
                          [--tx-board SER] [--label TEXT]
"""
import argparse, os, subprocess, sys, tempfile, time, wave

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FS = 25000


def read_wav(path):
    with wave.open(path, "rb") as w:
        n, ch, rate = w.getnframes(), w.getnchannels(), w.getframerate()
        x = np.frombuffer(w.readframes(n), "<i2").astype(np.float64).reshape(-1, ch).mean(1)
    if rate != FS:
        t = np.arange(int(len(x) * FS / rate)) * rate / FS
        x = np.interp(t, np.arange(len(x)), x)
    return x / 32768.0


def write_wav(path, x):
    with wave.open(path, "wb") as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(FS)
        w.writeframes(np.clip(x * 32767, -32768, 32767).astype("<i2").tobytes())


def make_signal(voice):
    t = np.arange(3 * FS) / FS
    tone = np.sin(2 * np.pi * 1000 * t)
    v = voice / (np.abs(voice).max() + 1e-12)
    parts = [np.zeros(FS // 2), tone, np.zeros(3 * FS), v, np.zeros(FS // 2)]
    return np.concatenate(parts), len(parts[0]), len(v)


def bandpass(x, lo=300.0, hi=3400.0):
    X = np.fft.rfft(x)
    f = np.fft.rfftfreq(len(x), 1 / FS)
    X[(f < lo) | (f > hi)] = 0
    return np.fft.irfft(X, len(x))


def metrics(rx, voice_len, src_voice):
    # align on the tone onset: first 20 ms window with strong 1 kHz content
    env = np.convolve(np.abs(rx), np.ones(500) / 500, "same")
    hi = env > 0.5 * np.percentile(env, 99)                    # sustained 0.5 s: the tone,
    run = np.convolve(hi, np.ones(FS // 2), "valid") >= FS // 2  # not a squelch-open burst
    on = int(np.argmax(run))
    tone = rx[on + FS // 2: on + int(2.5 * FS)]                # middle 2 s of the tone
    tb = bandpass(tone)
    X = np.fft.rfft(tb * np.hanning(len(tb)))
    f = np.fft.rfftfreq(len(tb), 1 / FS)
    P = np.abs(X) ** 2
    pk = np.argmax(P)
    sig = P[max(pk - 8, 0):pk + 9].sum()
    band = P[(f >= 300) & (f <= 3400)].sum()
    sinad = 10 * np.log10(sig / max(band - sig, 1e-20))
    hd = [10 * np.log10(P[max(h * pk - 8, 0):h * pk + 9].sum() / sig + 1e-20) for h in (2, 3)]
    tone_rms = np.sqrt(np.mean(bandpass(rx[on + FS // 2: on + int(2.5 * FS)]) ** 2))
    quiet = rx[on + int(3.5 * FS): on + int(5.5 * FS)]          # inside the 3 s silence
    q_rms = np.sqrt(np.mean(bandpass(quiet) ** 2))
    pause_db = 20 * np.log10(tone_rms / max(q_rms, 1e-9))
    # voice: starts 6 s after the tone onset
    vs = on + 6 * FS
    y = bandpass(rx[vs - FS // 4: vs + voice_len + FS // 4])
    s = bandpass(src_voice)
    n = len(y) + len(s)                                          # global offset by FFT xcorr
    c = np.fft.irfft(np.fft.rfft(y, n) * np.conj(np.fft.rfft(s, n)), n)[:len(y) - len(s) + 1]
    g = int(np.argmax(np.abs(c)))
    cs = []
    W = 1000                                                     # +-40 ms: a lost 20 ms block
    for k in range(int(len(s) / FS)):                            # shifts everything after it
        seg = s[k * FS:(k + 1) * FS]
        a0 = max(g + k * FS - W, 0)
        win = y[a0: g + k * FS + FS + W]
        if len(win) < FS:
            break
        m = len(win) + FS
        cc = np.fft.irfft(np.fft.rfft(win, m) * np.conj(np.fft.rfft(seg, m)), m)[:len(win) - FS + 1]
        o = a0 + int(np.argmax(np.abs(cc)))
        v = y[o: o + FS]
        cs.append(abs(np.dot(seg, v)) / np.sqrt(np.dot(seg, seg) * np.dot(v, v) + 1e-12))
    metrics.hd = hd
    return sinad, pause_db, float(np.mean(cs)), min(cs)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("voice")
    ap.add_argument("--rx-host", default=None, help="ssh target running the receiver (default: this PC)")
    ap.add_argument("--rx-dir", default="catsniffer-walkie/walkie", help="walkie.py directory on the rx host")
    ap.add_argument("--rx-board", default=None)
    ap.add_argument("--tx-board", default=None)
    ap.add_argument("--label", default="")
    ap.add_argument("--keep", default=None, help="save the received WAV here")
    ap.add_argument("--tx-args", default="", help="extra walkie.py options for the transmitter")
    ap.add_argument("--rx-args", default="", help="extra walkie.py options for the receiver")
    ap.add_argument("--runs", type=int, default=3, help="runs per measurement (median reported)")
    ap.add_argument("--verbose", action="store_true")
    a = ap.parse_args()

    voice = read_wav(a.voice)
    sig, lead, vlen = make_signal(voice)
    tmp = tempfile.mkdtemp()
    txw = os.path.join(tmp, "bench_tx.wav")
    write_wav(txw, sig * 0.999)
    dur = len(sig) / FS

    rxb = ("--board %s " % a.rx_board) if a.rx_board else ""
    rx_cmd = "python3 walkie.py --no-play %s--rx-wav bench_rx.wav --seconds %.0f %s" % (rxb, dur + 9, a.rx_args)
    tx_cmd = [sys.executable, os.path.join(HERE, "walkie.py"), "--no-play", "--tx-wav", txw,
              "--auto-tx", "1", "--seconds", "%.0f" % (dur + 3)]
    if a.tx_board:
        tx_cmd += ["--board", a.tx_board]
    tx_cmd += a.tx_args.split()
    vn = voice / (np.abs(voice).max() + 1e-12)
    results, tries = [], 0
    while len(results) < a.runs and tries < a.runs + 2:
        tries += 1
        if a.rx_host:
            rx = subprocess.Popen(["ssh", "-o", "BatchMode=yes", a.rx_host,
                                   "cd %s && rm -f bench_rx.wav && %s" % (a.rx_dir, rx_cmd)],
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        else:
            if os.path.exists(os.path.join(HERE, "bench_rx.wav")):
                os.remove(os.path.join(HERE, "bench_rx.wav"))
            rx = subprocess.Popen([sys.executable] + rx_cmd.split()[1:], cwd=HERE,
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        time.sleep(4)
        tr = subprocess.run(tx_cmd, capture_output=True, text=True)
        txo = tr.stdout + tr.stderr
        rxo = rx.communicate()[0]
        out = (a.keep + ".%d.wav" % tries) if a.keep else os.path.join(tmp, "bench_rx.wav")
        if a.rx_host:
            got = subprocess.run(["scp", "-q", "%s:%s/bench_rx.wav" % (a.rx_host, a.rx_dir), out]).returncode == 0
        else:
            got = os.path.exists(os.path.join(HERE, "bench_rx.wav"))
            if got:
                os.replace(os.path.join(HERE, "bench_rx.wav"), out)
        rxa = read_wav(out) if got else np.zeros(1)
        if not np.any(rxa):
            print("  run %d: %s - status lines:" % (tries, "received only silence" if got else "receiver wrote no file"))
            for tag, o in (("tx", txo), ("rx", rxo)):
                for ln in o.replace("\r", "\n").splitlines()[-6:]:
                    if ln.strip():
                        print("    [%s] %s" % (tag, ln.strip()))
            continue
        m = metrics(rxa, vlen, vn)
        results.append(m + tuple(metrics.hd))
        if a.verbose:
            print("  run %d: SINAD %.1f pause %.1f voice %.3f (min %.3f) H2 %.0f H3 %.0f" % ((tries,) + results[-1]))
    if not results:
        sys.exit("%s: no run received anything" % a.label)
    r = np.median(np.array(results), axis=0)
    print("%-26s SINAD %5.1f dB (H2 %4.0f H3 %4.0f dBc) | pause %5.1f dB | voice %.3f (min %.3f) | median of %d"
          % (a.label, r[0], r[4], r[5], r[1], r[2], r[3], len(results)))

if __name__ == "__main__":
    main()
