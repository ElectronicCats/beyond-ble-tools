# CatSniffer v3 radio apps (CC1352P7, bare metal)

Small single-purpose firmwares built on a shared RF-core layer. They drive the
CC1352P7 RF core with stock TI commands plus TI's MCE IQ-dump patch; all were
verified with a HackRF on 433.92 MHz.

```
common/   board.h, console.c (UART + JTAG mailbox), rfcore.c (RF core
          bring-up, tune, op helpers), startup, linker script, OpenOCD
          config, common.mk (shared build)
fm_rx/    NBFM receiver: raw I/Q -> M4 demodulator -> 25 kHz audio over UART
          + fmrx.py (live playback / WAV)
fm_tx/    NBFM transmitter: GFSK used as a 1-bit DAC (sigma-delta on the M4)
          + fmclip.py (audio clip into flash), fmtx.py (UART stream, see below)
walkie/   half-duplex NBFM walkie-talkie (fm_rx + fm_tx in one firmware,
          squelch on the board) + walkie.py (mic, speaker, push-to-talk)
tools/    jcmd.py (console command over JTAG), hackrf_nbfm.py (WAV -> HackRF
          NBFM IQ), hackrf_fmrx.py (live HackRF NBFM receiver),
          bridge_test.py (USB-UART bridge test), csboard.py (find the
          ports, pick a board, Cat-Shell commands)
```

Requires `arm-none-eabi-gcc` and SimpleLink SDK 8.31
(`make SIMPLELINK_SDK_PATH=...` to override). The RP2040 runs one of:

| RP2040 firmware | Flash CC1352 | Serial PC -> CC1352 | Extras |
|---|---|---|---|
| official `catsniffer-v3.1.0.1.uf2` (recommended) | `make flash-catnip` (ROM bootloader via catnip) | works: 2.25 MB at 49.4 KB/s, 0 errors, 0 drops | antenna switch (`band2`), app boots at power-up |
| `free_dap_catsniffer.uf2` | `make flash` (JTAG, OpenOCD 0.12) | stalls after < 1 KB - 14 KB | JTAG debug, `tools/jcmd.py` |

Switch by holding BOOTSEL while plugging in and copying the .uf2 to `RPI-RP2`.

## Build, flash (official RP2040 firmware)

```
cd walkie           # or fm_rx, fm_tx
make flash-catnip   # build + catnip flash (several boards: DEV=<n> from `catnip devices`)
python3 ../tools/csboard.py shell band2    # sub-GHz antenna path (after every replug)
```

catnip puts the CC1352 into its bootloader through Cat-Shell, mass-erases,
writes the whole .hex (app + CCFG, bootloader kept enabled) and checks a
CRC32 (measured: works, also from a board that ran Sniffle). The mass erase
also wipes fm_tx's audio clip; reload it after flashing. Scripts find the
ports themselves; with several boards pick one by USB serial number
(`python3 ../tools/csboard.py ports`, then `--board <serial>` or
`CATSNIFFER=<serial>`).

Antenna path, measured: a 433.92 MHz tone (0x9413) is 16.5 dB stronger on
the HackRF with `band2` than with the boot default `band1` (2.4 GHz path).

## Build, flash, reset (free_dap)

```
make flash          # build + program over JTAG
make reset          # needed after every USB replug (see Known issues)
```

## Walkie-talkie (walkie)

Two PCs (tested: macOS + Arch Linux), each with a CatSniffer flashed with
`walkie` (`make flash-catnip`):

```
python3 walkie.py                 # Enter = talk / listen, q + Enter = quit
```

Same `--freq` on both sides (default 433920 kHz). walkie.py selects the
sub-GHz antenna path, captures the mic with ffmpeg (macOS avfoundation `:0`,
Linux pulse `default`, else `--mic "<ffmpeg input args>"`) and plays through
python `sounddevice` if installed, else `pacat`, else ffplay (`--player`).
Half duplex: while you talk your board does not receive. After each over it
prints the mic peak (aim 0.3-0.7, `--gain`) and the mic noise floor.

Signal chain and defaults (each measured on the bench below):

| stage | setting | why |
|---|---|---|
| TX gate (PC) | adaptive, 12 dB over the mic's noise floor, 0.3 s hold | room noise stays off the air; bypassed with a warning if the floor is > 0.1 (mic too hot) |
| pre/de-emphasis (PC) | 300 us, unity at 1 kHz (`--emph`, same on both sides) | FM noise rises with audio frequency |
| TX modulator (board) | 2nd-order sigma-delta, 200 kbit/s (`--kbps`) | 100 kbit/s left H3 at -50 dBc |
| deviation | 4.9 kHz peak (`--dev 28`, 250 Hz steps) | the residual noise is fixed in Hz, more deviation = more SNR; stays within +-5 kHz |
| RX decimation (board) | 31-tap FIR, 50 -> 25 kHz | the old 2-sample average folded 12.5-25 kHz FM noise into the voice band |
| squelch (board) | frequency spread per 20 ms block, `--sq` 6000 Hz | no carrier: 9.8-11.3 kHz; carrier: 0.35-0.85 kHz |
| RX (PC) | first block after squelch-open muted, 3.4 kHz low-pass, jitter buffer 0.12-0.31 s | open click, out-of-band modulator noise, bursty USB delivery |

Quality bench (`bench.py voice.wav --rx-host user@host`): a 1 kHz tone, a
silent carrier and the voice clip over the air, median of 3 runs.
SINAD = tone vs everything else in 300-3400 Hz; pause = silent-carrier noise
below the tone.

| step (cumulative) | SINAD | pause | voice corr (min) |
|---|---|---|---|
| first version | 33 dB | 38 dB | 0.985 (0.955) |
| + emphasis 300 us | 39.6 | 43.9 | 0.994 (0.983) |
| + FIR decimation | 41.6 | 46.1 | 0.996 (0.991) |
| + 200 kbit/s modulator | 43.5 | 46.0 | 0.996 (0.989) |
| + 4.9 kHz deviation | 45.2 | 48.7 | 0.997 (0.992) |

Not helpful (measured): lower TX drive with more deviation (noise rises
faster than distortion falls), 400 kbit/s (same as 200). Odd: 4.2 kHz
deviation (`--dev 24`) showed H2/H3 near -50 dBc, 4.9 and 5.6 kHz did not.

Latency, measured: Enter -> board transmitting 10 ms, back to RX 58 ms,
PC -> PC over the air 113 ms, playback ~0.4 s (pacat on Linux; ffplay
there added ~3 s of its own queue). TX ends on the PC's end-of-over, or
after 2 s without audio (PC gone). A board radio error is reported as
`BOARD RADIO ERROR: <where>, status 0x....` (one unexplained early TX stop
was seen once and not reproduced).

Mic level matters: one laptop's internal mic at Internal Mic Boost +30 dB
measured RMS 0.11-0.47 in a quiet room (clipping); boost 1 (+10 dB): 0.013
(`amixer -c 0 sset "Internal Mic Boost" 1`).

## Receive (fm_rx)

```
python3 fmrx.py --freq 433920 --seconds 30 --play --wav rx.wav
```

Tunes from 145 MHz up with stock settings (fails at <= 140 MHz). `--buffer`
(default 0.6 s) absorbs the bursty USB delivery (gaps up to ~330 ms).
Measured: HackRF 1 kHz tone -> 999.99 Hz, 0 frame gaps; HackRF speech
correlates 0.961 with the source. To send a test signal with the HackRF:

```
python3 ../tools/hackrf_nbfm.py voice.wav voice.s8
hackrf_transfer -t voice.s8 -f 433828130 -s 2000000 -a 0 -x 30
```

(-f is 100 kHz below the channel, minus 8.13 kHz crystal correction measured
between this CatSniffer and this HackRF.)

## Transmit (fm_tx)

Transmitting is an outward-facing act: keep power low and bursts short, and
stay in a band you may use. txPower 0x9413 is the measured working value;
the SDK's CC1352P7 table values 0x04C0 / 0x10C8 produced nothing visible on
the HackRF (cause unknown).

Play a recording (works independently of the serial bridge):

```
ffmpeg -f avfoundation -i ":0" -t 10 -ac 1 -ar 25000 voice.wav   # record (macOS)
python3 fmclip.py voice.wav                    # -> flash 0x10000 over JTAG
python3 ../tools/jcmd.py . "play 433920 20 9413" --listen 14
python3 ../tools/jcmd.py . "" --stop           # stop early (or loop=1 runs forever)
```

One command for the whole demo (HackRF listens on the speakers, then the
CatSniffer plays the clip): `tools/tx_demo.sh [kHz]`.

Or by hand, listen live with a HackRF (second terminal, start it first):

```
python3 ../tools/hackrf_fmrx.py --freq 433920 --wav heard.wav    # Ctrl-C to stop
```

Measured: your voice clip played by fm_tx and received live this way
correlates 0.99-0.998 per second with the clip; processing keeps real time.

Clips: int8 at `--rate` (default 25 kHz), up to ~25 s (12.5 kHz: ~50 s).
They survive app reflashes (OpenOCD erases only the sectors an image touches).

Test tone: `tone [kHz [Hz [dev [s [pwr]]]]]` (default 433920 1000 20 3 9413).
dev is in 250 Hz steps; audio full scale (0.7) gives 0.7 x dev deviation.

Measured at 433.92 MHz, 0x9413, dev 20: tone 1000.0 Hz, 3043 Hz deviation,
SINAD 28.9 dB (200-3400 Hz), H2 -63 dBc, H3 -43 dBc; speech clip played
back correlates 0.997 with the source (per-second alignment; the two
crystals drift ~19 ppm).

Live stream from the PC (official RP2040 firmware):

```
python3 fmtx.py voice.wav --freq 433920
```

Measured: 429/429 frames, 0 dropped; the board reports 3.3 % underrun
(the bridge carries 49.4 KB/s, the int16 stream needs 50.2 KB/s), received
audio correlates 0.90-0.98 per second with the source (flash playback:
0.997).

## Known issues (measured)

- **Official RP2040 firmware after hours of heavy serial traffic:** catnip
  flashing failed on both boards (mass erase OK, then "Timeout waiting for
  ACK/NACK after Send data"), also with a hex that had flashed before.
  Restarting the RP2040 fixed it: Cat-Shell `reboot` (USB bootloader), copy
  the same .uf2 back, then flash. With RP2040 v3.1.0.0 the bridge stayed
  silent after the flash until a real Cat-Shell `boot` + `exit` cycle
  (`exit` alone is a no-op in passthrough); walkie.py does that itself.

- **Official RP2040 firmware, bridge throughput:** PC -> CC1352 tops out at
  49.4 KB/s (host writes are throttled, nothing is dropped), just below the
  int16 audio stream's 50.2 KB/s.
- **free_dap only - RP2040 bridge, Mac -> board direction:** stops accepting data after
  sustained traffic - after 832 bytes at only 2 KB/s with printable bytes,
  and after the first ~14 KB of audio frames. Board -> Mac streaming
  (50 KB/s for minutes) and JTAG are unaffected; short console commands work.
  Recovery: USB replug + `make reset`. Cause unknown (free_dap firmware).
  That is why `fm_tx` plays clips from flash and takes commands over JTAG
  (`tools/jcmd.py`); `stream` / `fmtx.py` are kept for a fixed bridge.
- **free_dap only - power-up lands in the ROM serial bootloader** (PC in 0x1000xxxx) instead
  of the app; `make reset` (JTAG) boots the app. The CCFG keeps the BOOT
  backdoor on DIO_15 active low; why DIO_15 reads low at power-up is not
  measured.
