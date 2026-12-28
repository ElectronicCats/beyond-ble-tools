#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Electronic Cats
# SPDX-License-Identifier: MIT
"""Receive the live NBFM audio stream from the fm_rx firmware (`fm` command).

The firmware demodulates FM on the CC1352 Cortex-M4 and sends frames over the
UART: A5 5A seqLo seqHi + 512 x int16 LE (25 kHz mono). Any byte sent to the
board stops the stream.

usage: fmrx.py [--freq kHz] [--port P] [--baud B] [--seconds S] [--wav out.wav] [--play]
  --play pipes the audio live into ffplay, after --buffer seconds of audio
  have arrived (the USB serial link delivers frames in bursts with gaps of
  ~0.33 s; without a cushion ffplay underruns and the audio stops).
"""
import argparse, os, struct, subprocess, sys, time, wave

import serial

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools"))
import csboard  # noqa: E402

FS = 25000
NSAMP = 512
FRAME = 4 + 2 * NSAMP


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None, help="default: CatSniffer bridge port (tools/csboard.py)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--wav", default="fm.wav")
    ap.add_argument("--play", action="store_true")
    ap.add_argument("--buffer", type=float, default=0.6, help="seconds buffered before playback starts")
    ap.add_argument("--freq", type=int, default=0, help="tune frequency in kHz (default firmware 433920)")
    a = ap.parse_args()

    s = serial.Serial(a.port or csboard.bridge_port(), a.baud, timeout=0.5)
    s.reset_input_buffer()
    s.write(b"\r")                    # also stops a stream left running
    time.sleep(1.0)
    s.reset_input_buffer()
    s.write(b"fm %d\r" % a.freq if a.freq else b"fm\r")

    # wait for the text header
    hdr = b""
    t0 = time.time()
    while b"FMSTREAM" not in hdr or b"\n" not in hdr[hdr.index(b"FMSTREAM"):]:
        hdr += s.read(64)
        if time.time() - t0 > 10:
            sys.exit("no FMSTREAM header (got %r)" % hdr[-200:])
    buf = hdr[hdr.index(b"FMSTREAM"):]
    buf = buf[buf.index(b"\n") + 1:]

    player = None
    pending = []                      # audio held back until --buffer is reached
    def start_player():
        return subprocess.Popen(
            ["ffplay", "-loglevel", "quiet", "-nodisp", "-autoexit",
             "-f", "s16le", "-ar", str(FS), "-ch_layout", "mono", "-i", "-"],
            stdin=subprocess.PIPE)

    wv = wave.open(a.wav, "wb")
    wv.setnchannels(1); wv.setsampwidth(2); wv.setframerate(FS)
    frames = gaps = resyncs = 0
    last = None
    t_start = time.time()
    t_last = None
    max_gap = 0.0
    while time.time() - t_start < a.seconds:
        buf += s.read(4096)
        while len(buf) >= FRAME:
            if buf[0] != 0xA5 or buf[1] != 0x5A:
                k = buf.find(b"\xa5\x5a", 1)
                buf = buf[k:] if k >= 0 else buf[-1:]
                resyncs += 1
                continue
            seq = struct.unpack_from("<H", buf, 2)[0]
            pcm = buf[4:FRAME]
            buf = buf[FRAME:]
            if last is not None and seq != ((last + 1) & 0xFFFF):
                gaps += (seq - last - 1) & 0xFFFF
            last = seq
            frames += 1
            now = time.time()
            if t_last is not None:
                max_gap = max(max_gap, now - t_last)
            t_last = now
            wv.writeframes(pcm)
            if a.play:
                if player is None:
                    pending.append(pcm)
                    if len(pending) * NSAMP >= a.buffer * FS:
                        player = start_player()
                        player.stdin.write(b"".join(pending))
                        pending = []
                else:
                    player.stdin.write(pcm)
    s.write(b"x")                     # stop the stream
    time.sleep(0.3)
    tail = s.read(4096)
    s.close()
    wv.close()
    if player:
        player.stdin.close()
    dur = time.time() - t_start
    print("frames=%d (%.2f s audio in %.2f s wall) seq_gaps=%d resyncs=%d max_arrival_gap=%.0f ms -> %s"
          % (frames, frames * NSAMP / FS, dur, gaps, resyncs, max_gap * 1e3, a.wav))
    if b"recycle:" in tail:
        print(tail[tail.index(b"recycle:"):].split(b"\n")[0].decode(errors="replace"))


if __name__ == "__main__":
    main()
