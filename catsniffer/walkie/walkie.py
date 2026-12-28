#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Electronic Cats
# SPDX-License-Identifier: MIT
"""Walkie-talkie with a CatSniffer running the `walkie` firmware.

One PC + one CatSniffer per side, both on the same --freq. Half duplex:
press Enter to talk, Enter again to listen; q + Enter quits.

RX: the board demodulates and squelches (no carrier -> silence, not noise);
this low-passes the audio at 3.4 kHz and plays it (python sounddevice if
installed, else pacat, else ffplay - see --player). TX: the mic is captured with ffmpeg
(25 kHz mono), band-limited to 300-3000 Hz, scaled by --gain, clipped and
sent as int8 frames against the board's credits.

usage: walkie.py [--freq kHz] [--dev N] [--pwr hex] [--sq Hz] [--gain G]
                 [--mic "ffmpeg input args"] [--rx-wav out.wav]
                 [--tx-wav in.wav --auto-tx S] [--seconds S] [--board SERIAL]
  --sq      squelch threshold (Hz of frequency spread; lower = stricter)
  --mic     default macOS "-f avfoundation -i :0", Linux "-f pulse -i default"
  --tx-wav  transmit this file instead of the mic (tests); --auto-tx S
            starts that TX S seconds after start without a key press,
            --auto-tx-len S limits it (also works with the mic)
"""
import argparse, collections, os, queue, shlex, shutil, subprocess, sys, threading, time, traceback, wave

import numpy as np
import serial

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools"))
import csboard  # noqa: E402

FS = 25000
BLK = 512
class LowPass:
    """Streaming FIR low-pass (windowed sinc). The TX sigma-delta puts its
    quantisation noise above the voice band; without this a silent carrier
    (pauses) plays as loud hiss and tones. Measured on a received recording:
    silent-carrier noise 5.6 dB below the voice raw, 26.8 dB with 3.4 kHz."""

    def __init__(self, fc=3400.0, ntaps=101):
        n = np.arange(ntaps) - (ntaps - 1) / 2
        h = np.sinc(2 * fc / FS * n) * np.hamming(ntaps)
        self.h = (h / h.sum()).astype(np.float32)
        self.state = np.zeros(ntaps - 1, np.float32)

    def __call__(self, x):
        buf = np.concatenate([self.state, x])
        self.state = buf[-(len(self.h) - 1):]
        return np.convolve(buf, self.h, "valid")


EVENTS = []                                  # (time, name, value) for --debug


def ev(name, value=0):
    if EVENTS is not None:
        EVENTS.append((time.time(), name, value))


class Emphasis:
    """First-order FM pre-emphasis (TX) / de-emphasis (RX), unity gain at 1 kHz.
    H_pre(s) = (1 + s*tau) / (1 + s*tau_p), tau_p = 1/(2 pi 8 kHz); de-emphasis is
    the inverse. FM receiver noise rises with audio frequency (measured: -50
    dBc/kHz at 300-1000 Hz, -38 at 2-3.4 kHz), so boosting the treble before
    TX and cutting it after RX lowers the noise where it is strongest."""

    def __init__(self, tau_us, inverse):
        from scipy import signal
        self.signal = signal
        tau, tp = tau_us * 1e-6, 1 / (2 * np.pi * 8000)
        num, den = [tau, 1.0], [tp, 1.0]
        if inverse:
            num, den = den, num
        b, a = signal.bilinear(num, den, FS)
        w, h = signal.freqz(b, a, worN=[1000.0], fs=FS)
        self.b, self.a = b / abs(h[0]), a
        self.zi = signal.lfilter_zi(self.b, self.a) * 0.0

    def __call__(self, x):
        y, self.zi = self.signal.lfilter(self.b, self.a, x, zi=self.zi)
        return y.astype(np.float32)


class NoiseGate:
    """Adaptive TX gate: tracks the input's noise floor (follows drops at once,
    rises ~4 dB/s) and passes audio only while a block is RATIO above it,
    holding HOLD blocks after the last loud one, with a short fade. Keeps
    room/mic noise off the air between words without per-mic tuning."""
    RATIO, HOLD, FADE = 4.0, 15, 5               # 12 dB, 0.3 s, 0.1 s

    def __init__(self):
        self.floor = None
        self.hold = 0
        self.g = 0.0

    HOT = 0.1                                    # floor this loud: speech cannot clear it

    def __call__(self, x):
        r = float(np.sqrt(np.mean(x * x))) + 1e-6
        self.floor = r if self.floor is None or r < self.floor else self.floor * 1.01
        if self.floor > self.HOT:                # mic too hot / clipping: bypass
            self.g = 1.0
            return x
        if r > self.RATIO * self.floor:
            self.hold = self.HOLD
        elif self.hold:
            self.hold -= 1
        target = 1.0 if self.hold else 0.0
        g0 = self.g
        self.g = target if target > g0 else max(target, g0 - 1.0 / self.FADE)
        return x * np.linspace(g0, self.g, len(x), dtype=np.float32)


MIC_DEFAULT = {"darwin": "-f avfoundation -i :0", "linux": "-f pulse -i default"}


class Board:
    """Serial link + reader thread for the walkie binary protocol."""

    def __init__(self, port, a, shell_port=None):
        self.shell_port = shell_port
        self.s = serial.Serial(port, 921600, timeout=0.1)
        self.a = a
        self.credits = 0
        self.cv = threading.Condition()
        self.mode = None                     # 'RX' / 'TX' / 'QUIT'
        self.sq_open = False
        self.spread = 0
        self.stats = dict(rx=0, open=0, gaps=0, tx=0, max_gap=0.0, late_drop=0)
        self.last_seq = None
        self.t_last = None
        self.player = None
        self.player_kind = None
        self.filling = True
        self.playq = collections.deque()
        self.lpf = LowPass()
        self.deemph = Emphasis(a.emph, True) if a.emph else None
        self.preemph = Emphasis(a.emph, False) if a.emph else None
        self.wav = None
        self.tx_log = None
        if a.tx_log:
            self.tx_log = wave.open(a.tx_log, "wb")
            self.tx_log.setnchannels(1); self.tx_log.setsampwidth(2); self.tx_log.setframerate(FS)
        self.stop = False

    def start(self):
        s, a = self.s, self.a
        s.write(b"\xa5\x51")                 # leave a walkie session left running
        time.sleep(0.3)
        s.write(b"\r")
        time.sleep(0.3)
        s.reset_input_buffer()
        for attempt in (1, 2):
            s.write(b"walkie %d %d %s %d %d\r" % (a.freq, a.dev, a.pwr.encode(), a.sq, a.kbps))
            buf, t0 = b"", time.time()
            while (b"WALKIE" not in buf or b"\n" not in buf[buf.index(b"WALKIE"):]) and time.time() - t0 < 3:
                buf += s.read(256)
            if b"WALKIE" in buf:
                break
            if attempt == 1 and self.shell_port:
                # Measured after a catnip flash with RP2040 fw v3.1.0.0: the
                # bridge stayed silent until a real boot/exit cycle on Cat-Shell
                # ('exit' alone is a no-op in passthrough).
                print("board silent - resetting the CC1352 through Cat-Shell")
                csboard.shell("boot", 0.5, self.shell_port)
                csboard.shell("exit", 1.2, self.shell_port)
                s.reset_input_buffer()
                s.write(b"\r")
                time.sleep(0.3)
                s.reset_input_buffer()
        else:
            sys.exit("board did not enter walkie mode (got %r) - is the walkie firmware flashed?" % buf[-200:])
        i = buf.index(b"WALKIE")
        print(buf[i:buf.index(b"\n", i)].decode().strip())
        if not a.no_play:
            self.open_player(a.player)
        if a.rx_wav:
            self.wav = wave.open(a.rx_wav, "wb")
            self.wav.setnchannels(1); self.wav.setsampwidth(2); self.wav.setframerate(FS)
        self.th = threading.Thread(target=self.reader, daemon=True)
        self.th.start()

    # Playback never runs in the serial reader (writing to a player there
    # blocked the reader and everything fell behind for good). The reader only
    # queues blocks; next_block() is a jitter buffer: PRE blocks are collected
    # after an underrun, the oldest are dropped above MAXQ, so the delay stays
    # bounded. ffplay is only a fallback: on omarchy it added ~3 s of its own
    # queue (measured with the PulseAudio monitor), pacat 141 ms, the Mac's
    # sounddevice stream 134 ms.
    PRE, MAXQ = 6, 15                        # 0.12 s / 0.31 s

    def next_block(self):
        q = self.playq
        while len(q) > self.MAXQ:
            q.popleft(); self.stats["late_drop"] += 1; ev("late_drop", len(q))
        if self.filling and len(q) >= self.PRE:
            self.filling = False
        if not self.filling and q:
            pcm = q.popleft()
        else:
            if not self.filling:
                ev("underrun")
            pcm = bytes(2 * BLK)
            self.filling = True
        ev("play", len(q))
        return pcm

    def open_player(self, kind):
        self.filling = True
        if kind == "auto":
            try:
                import sounddevice  # noqa: F401
                kind = "sd"
            except Exception:
                kind = "pacat" if shutil.which("pacat") else "ffplay"
        self.player_kind = kind
        if kind == "sd":
            import sounddevice as sd
            pend = bytearray()

            def cb(outdata, frames, t, status):
                while len(pend) < 2 * frames:
                    pend.extend(self.next_block())
                outdata[:] = bytes(pend[:2 * frames])
                del pend[:2 * frames]
            self.player = sd.RawOutputStream(samplerate=FS, channels=1, dtype="int16",
                                             blocksize=BLK, latency="low", callback=cb)
            self.player.start()
        else:
            cmd = (["pacat", "--raw", "--format=s16le", "--rate=%d" % FS, "--channels=1",
                    "--latency-msec=60", "--client-name=walkie"] if kind == "pacat" else
                   ["ffplay", "-loglevel", "quiet", "-nodisp", "-autoexit",
                    "-f", "s16le", "-ar", str(FS), "-ch_layout", "mono", "-i", "-"])
            self.player = subprocess.Popen(cmd, stdin=subprocess.PIPE)
            threading.Thread(target=self.play_loop, daemon=True).start()
        print("audio out: %s" % kind)

    def play_loop(self):                         # pipe players, paced to real time
        t_next = time.time()
        while not self.stop and self.player:
            try:
                self.player.stdin.write(self.next_block())
                self.player.stdin.flush()
            except (BrokenPipeError, ValueError, AttributeError):
                break
            t_next += BLK / FS
            dt = t_next - time.time()
            if dt > 0:
                time.sleep(dt)
            elif dt < -0.5:                      # fell far behind: resync
                t_next = time.time()

    def audio_out(self, pcm):
        x = np.frombuffer(pcm, "<i2").astype(np.float32)
        if self.deemph:
            x = self.deemph(x)
        x = self.lpf(x)
        pcm = np.clip(x, -32768, 32767).astype("<i2").tobytes()
        if self.player:
            self.playq.append(pcm)
        if self.wav:
            self.wav.writeframes(pcm)

    def status(self, text):
        print("\r%-70s" % text, end="", flush=True)

    def reader(self):
        try:
            self.read_loop()
        except Exception:
            print("\nserial reader stopped:", file=sys.stderr)
            traceback.print_exc()
            with self.cv:
                self.mode = "DEAD"; self.cv.notify_all()

    def read_loop(self):
        buf = bytearray()
        silence = bytes(2 * BLK)
        while not self.stop:
            buf += self.s.read(4096)
            while True:
                i = buf.find(0xA5)
                if i < 0:
                    buf.clear(); break
                if i:
                    del buf[:i]
                if len(buf) < 2:
                    break
                t = buf[1]
                need = {0x5A: 6 + 2 * BLK, 0x5C: 6, 0x52: 2, 0x54: 2, 0x43: 2, 0x51: 2, 0x45: 5}.get(t)
                if need is None:
                    del buf[0]; continue
                if len(buf) < need:
                    break
                if t in (0x5A, 0x5C):
                    seq = buf[2] | buf[3] << 8
                    self.spread = buf[4] | buf[5] << 8
                    if self.last_seq is not None:
                        self.stats["gaps"] += (seq - self.last_seq - 1) & 0xFFFF
                    self.last_seq = seq
                    now = time.time()
                    if self.t_last:
                        self.stats["max_gap"] = max(self.stats["max_gap"], now - self.t_last)
                    self.t_last = now
                    self.stats["rx"] += 1
                    is_open = t == 0x5A
                    ev("rx", 1 if is_open else 0)
                    if is_open:
                        self.stats["open"] += 1
                    # The first block after the squelch opens still holds noise from
                    # before the carrier arrived (measured: a 20 ms burst ~22 dB below
                    # a full tone); play it as silence.
                    first = is_open and not self.sq_open
                    self.audio_out(bytes(buf[6:need]) if is_open and not first else silence)
                    if is_open != self.sq_open:
                        self.sq_open = is_open
                        self.status("RX  %s  (spread %d Hz)" % ("SIGNAL" if is_open else "squelched", self.spread))
                elif t == 0x45:
                    where = {1: "RX tune", 2: "RX op ended", 3: "TX tune", 4: "TX op ended"}.get(buf[2], buf[2])
                    st = buf[3] | buf[4] << 8
                    ev("radio_error", "%s 0x%04X" % (where, st))
                    print("\nBOARD RADIO ERROR: %s, status 0x%04X - board left walkie mode" % (where, st))
                elif t == 0x43:
                    with self.cv:
                        self.credits += 1; self.cv.notify_all()
                else:
                    with self.cv:
                        self.mode = {0x52: "RX", 0x54: "TX", 0x51: "QUIT"}[t]
                        if t == 0x52:
                            self.credits = 0
                            self.last_seq = None; self.t_last = None
                            self.status("RX  listening (Enter = talk)")
                        elif t == 0x54:
                            self.status("TX  talking   (Enter = listen)")
                        self.cv.notify_all()
                del buf[:need]

    def wait_mode(self, m, timeout=3.0):
        with self.cv:
            return self.cv.wait_for(lambda: self.mode == m, timeout)

    def take_credit(self, timeout=0.5):
        with self.cv:
            if not self.cv.wait_for(lambda: self.credits > 0 or self.mode != "TX", timeout):
                return False
            if self.mode != "TX":
                return False
            self.credits -= 1
            return True

    def close(self):
        try:
            self.s.write(b"\xa5\x51")
            self.wait_mode("QUIT", 2.0)
        finally:
            self.stop = True
            self.th.join(1)
            self.s.close()
            if self.player:
                try:
                    if self.player_kind == "sd":
                        self.player.stop(); self.player.close()
                    else:
                        self.player.stdin.close()
                except Exception:
                    pass
            if self.wav:
                self.wav.close()
            if self.tx_log:
                self.tx_log.close()


class Mic:
    """ffmpeg capture -> 512-sample float frames; only the newest ~0.2 s kept."""

    def __init__(self, args, gain):
        cmd = (["ffmpeg", "-loglevel", "error", "-nostdin"] + shlex.split(args) +
               ["-ac", "1", "-ar", str(FS), "-af", "highpass=f=300,lowpass=f=3000",
                "-f", "s16le", "-"])
        self.p = subprocess.Popen(cmd, stdout=subprocess.PIPE)
        self.q = queue.Queue(maxsize=10)
        self.gain = gain
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while True:
            raw = self.p.stdout.read(2 * BLK)
            if len(raw) < 2 * BLK:
                return
            x = np.frombuffer(raw, "<i2").astype(np.float32) / 32768.0 * self.gain
            if self.q.full():
                try:
                    self.q.get_nowait(); ev("mic_drop")
                except queue.Empty:
                    pass
            self.q.put(x)
            ev("mic", self.q.qsize())

    def flush(self):
        while not self.q.empty():
            self.q.get_nowait()

    def get(self):
        try:
            return self.q.get(timeout=0.5)
        except queue.Empty:
            return None

    def close(self):
        self.p.kill()                         # terminate() makes ffmpeg log a broken pipe
        self.p.wait()


class WavSource:
    def __init__(self, path, gain):
        with wave.open(path, "rb") as w:
            n, ch, sw, rate = w.getnframes(), w.getnchannels(), w.getsampwidth(), w.getframerate()
            raw = w.readframes(n)
        if sw != 2:
            sys.exit("--tx-wav: only 16-bit WAV")
        x = np.frombuffer(raw, "<i2").astype(np.float32).reshape(-1, ch).mean(1) / 32768.0
        if rate != FS:
            t = np.arange(int(len(x) * FS / rate)) * rate / FS
            x = np.interp(t, np.arange(len(x)), x).astype(np.float32)
        x = x / (np.abs(x).max() + 1e-9) * gain
        x = np.concatenate([x, np.zeros((-len(x)) % BLK, np.float32)])
        self.frames = list(x.reshape(-1, BLK))
        self.t_next = None

    def flush(self):
        self.t_next = time.time()

    def get(self):                            # real-time paced, None at the end
        if not self.frames:
            return None
        while time.time() < self.t_next:
            time.sleep(0.002)
        self.t_next += BLK / FS
        return self.frames.pop(0)

    def close(self):
        pass


def talk(board, src, keys, stats, max_s=0):
    """One push-to-talk period: until Enter (or the source ends)."""
    src.flush()
    ev("ptt_on")
    for attempt in (1, 2):
        board.s.write(b"\xa5\x54")
        if board.wait_mode("TX", 1.5):
            break
        print("\nboard did not confirm TX (attempt %d, mode %s)" % (attempt, board.mode))
    else:
        return
    peak = 0.0
    gate = NoiseGate() if board.a.gate else None
    t_end = time.time() + max_s if max_s else None
    while keys.empty() and not (t_end and time.time() > t_end):
        x = src.get()
        if x is None:
            if isinstance(src, WavSource):
                break
            continue
        peak = max(peak, float(np.abs(x).max()))
        t_c = time.time()
        got = board.take_credit()
        if time.time() - t_c > 0.03:
            ev("credit_wait", time.time() - t_c)
        if not got:
            if board.mode != "TX":
                break
            continue
        if gate:
            x = gate(x)
        if board.preemph:
            x = board.preemph(x)
        pk = board.a.tx_peak
        pcm = (np.clip(x * (pk / 0.7), -pk, pk) * 127).astype(np.int8).tobytes()   # sources peak at 0.7
        board.s.write(b"\xa5\x5a" + pcm)
        ev("tx", float(np.abs(x).max()))
        if board.tx_log:
            board.tx_log.writeframes((np.frombuffer(pcm, np.int8).astype("<i2") << 8).tobytes())
        stats["tx"] += 1
    board.s.write(b"\xa5\x5b")
    ev("ptt_off")
    board.wait_mode("RX", 5.0)
    ev("rx_ack")
    print("\n  sent %.1f s, mic peak %.2f (TX clips at 0.70; adjust --gain)" %
          (stats["tx"] * BLK / FS, peak))
    if gate and gate.floor is not None:
        print("  mic noise floor %.3f%s" % (gate.floor, "  - TOO HOT: noise gate bypassed, lower the "
              "mic boost / --gain" if gate.floor > gate.HOT else ""))
    stats["tx"] = 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--freq", type=int, default=433920, help="kHz (same on both boards)")
    ap.add_argument("--dev", type=int, default=28, help="TX deviation, 250 Hz steps (28 = 4.9 kHz peak)")
    ap.add_argument("--pwr", default="9413", help="raw PA value, hex")
    ap.add_argument("--sq", type=int, default=6000, help="squelch, Hz of frequency spread")
    ap.add_argument("--gain", type=float, default=2.0, help="mic gain")
    ap.add_argument("--mic", default=MIC_DEFAULT.get(sys.platform), help="ffmpeg input args")
    ap.add_argument("--rx-wav", default=None)
    ap.add_argument("--tx-wav", default=None)
    ap.add_argument("--tx-log", default=None, help="save exactly what is sent (WAV)")
    ap.add_argument("--auto-tx", type=float, default=None, help="start one TX after S seconds")
    ap.add_argument("--auto-tx-len", type=float, default=0, help="length of that TX (0 = until Enter / end of --tx-wav)")
    ap.add_argument("--seconds", type=float, default=0, help="quit after S seconds (0 = q + Enter)")
    ap.add_argument("--no-play", action="store_true")
    ap.add_argument("--emph", type=float, default=300, help="pre/de-emphasis time constant, us (0 = off; same on both sides)")
    ap.add_argument("--no-gate", dest="gate", action="store_false", help="disable the TX noise gate")
    ap.add_argument("--kbps", type=int, default=200, choices=[100, 200, 400], help="TX sigma-delta bit rate")
    ap.add_argument("--tx-peak", type=float, default=0.7, help="TX drive: audio peak sent to the modulator (<= 0.7)")
    ap.add_argument("--player", default="auto", choices=["auto", "sd", "pacat", "ffplay"],
                    help="audio out: sounddevice, pacat (PulseAudio/PipeWire) or ffplay")
    ap.add_argument("--debug", default=None, help="write a timestamped event log (TSV)")
    ap.add_argument("--no-band", action="store_true", help="do not select the sub-GHz antenna path")
    ap.add_argument("--board", default=None, help="USB serial (prefix) when several CatSniffers are plugged in")
    a = ap.parse_args()

    ports = csboard.find_ports(a.board)
    if not a.no_band and ports["shell"]:
        rep = csboard.shell("band2", 0.5, ports["shell"])
        print("antenna: sub-GHz path" if "SUB-GHz" in rep else "WARNING: band2 not confirmed: %r" % rep)
    if a.tx_wav:
        src = WavSource(a.tx_wav, 0.7)
    else:
        if not a.mic:
            sys.exit("pass --mic with ffmpeg input args for this OS")
        src = Mic(a.mic, a.gain)

    board = Board(ports["bridge"], a, ports["shell"])
    board.start()
    board.wait_mode("RX")
    keys = queue.Queue()

    def keyboard():
        for line in sys.stdin:
            keys.put(line.strip().lower())
    if sys.stdin.isatty():
        threading.Thread(target=keyboard, daemon=True).start()
        print("Enter = talk / listen, q + Enter = quit")

    stats = {"tx": 0}
    t0 = time.time()
    auto = a.auto_tx
    try:
        while not (a.seconds and time.time() - t0 > a.seconds):
            if auto is not None and time.time() - t0 > auto:
                auto = None
                talk(board, src, keys, stats, a.auto_tx_len)
                continue
            try:
                k = keys.get(timeout=0.2)
            except queue.Empty:
                continue
            if k == "q":
                break
            talk(board, src, keys, stats)
            while not keys.empty():           # the Enter that ended TX
                if keys.get() == "q":
                    raise KeyboardInterrupt
    except KeyboardInterrupt:
        pass
    finally:
        board.close()
        src.close()
        if a.debug:
            with open(a.debug, "w") as f:
                for t, n, v in EVENTS:
                    f.write("%.4f\t%s\t%s\n" % (t, n, v))
        st = board.stats
        print("\nRX blocks %d (squelch open %d), seq gaps %d, max arrival gap %.0f ms, "
              "playback late-drops %d" % (st["rx"], st["open"], st["gaps"], st["max_gap"] * 1e3, st["late_drop"]))


if __name__ == "__main__":
    main()
