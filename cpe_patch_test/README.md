# CPE patch test app (CatSniffer v3 / LP-CC1352P7-4)

Bare-metal firmware that proves this repo's CPE patch runs on the radio core:

1. Powers up the RF core domain (`PRCMPowerDomainOn(PRCM_DOMAIN_RFCORE)` — same
   sequence as TI's power driver)
2. Loads the CPE patch built by `../cpe_patch_compiler` (`rf_patch_cpe_custom()`)
3. Sends the patch's custom radio commands (type 7, `0x7xxx`) through the RFC
   doorbell and checks the results
4. Prints everything on UART0 (921600 8N1 by default; `make UART_BAUD=115200` to change) and shows PASS/FAIL on the LED
   (solid = pass, fast blink = fail)

Default board is the **CatSniffer v3** (`make BOARD=catsniffer`, default). For
the LaunchPad use `make BOARD=launchpad` (+ `make flash` via DSLite/XDS110).

## CatSniffer v3 board map (extracted from the official KiCad files)

| Function | CC1352P7 pin | Notes |
|---|---|---|
| UART0 RX | **DIO_12** | net TXD -> RP2040 GPIO0 (USB-CDC bridge) |
| UART0 TX | **DIO_13** | net RXD -> RP2040 GPIO1 |
| LED4 (blue) | **DIO_24** | active high (anode on DIO, cathode -> R9 -> GND) |
| BOOT button | **DIO_15** | active low; CCFG bootloader backdoor pin |
| RESET_N | driven by RP2040 | GPIO3 (and GPIO15 via resistor), plus Tag-Connect J3 |
| JTAG TMSC/TCKC | dedicated pads 24/25 | to RP2040 (free_dap) and J3 |
| JTAG TDI/TDO | **DIO_16 / DIO_17** | to RP2040 (GPIO13/GPIO14) |
| LEDs 1-3 | RP2040 GPIOs | not usable from CC1352 firmware |
| SX1262 | RP2040 SPI only | not wired to the CC1352 |

Other pins: DIO_5..DIO_11, DIO_14, DIO_18..DIO_23, DIO_25..DIO_30 are
unconnected (free for experiments). The `DIO1/2/3` test points belong to the
SX1262, not the CC1352.

## Build

```
make                # BOARD=catsniffer by default; also rebuilds the CPE patch
```

Requires `arm-none-eabi-gcc` and a SimpleLink CC13xx/CC26xx SDK 8.x install
(defaults to `~/ti/simplelink_cc13xx_cc26xx_sdk_8_31_00_11`; override with
`make SIMPLELINK_SDK_PATH=...`).

### CCFG / bootloader (important on CatSniffer)

The build keeps the TI serial bootloader enabled with the factory backdoor
(BOOT button = DIO15 active low) and the CatSniffer crystal cap-array delta
(0xC1). TI's SDK default would disable the bootloader — do not build this
firmware with a stock CCFG on a CatSniffer, or serial recovery dies and only
JTAG can bring it back.

## Flash and debug (CatSniffer, via the onboard RP2040)

One-time prep (RP2040 as CMSIS-DAP probe):

1. Hold **BOOT** (RP2040) while pressing reset — RP2040 enters BOOTSEL and
   mounts as USB drive, or from a shell port: `catnip`'s reboot-to-BOOTSEL.
2. Copy `free_dap_catsniffer.uf2` (from the
   [CatSniffer-Firmware releases](https://github.com/ElectronicCats/CatSniffer-Firmware/releases))
   onto it. The RP2040 is now a CMSIS-DAP JTAG probe for the CC1352P7.

Then:

```
make flash-openocd    # openocd: program, verify, reset run (TAPID 0x1BB7702F)
make debug-openocd    # or: GDB server on :3333 (arm-none-eabi-gdb cpe_patch_test.out, target remote :3333)
```

With free_dap on the RP2040 the CC1352 serial stays live (CMSIS-DAP + CDC on
one USB device), so you can flash/debug over OpenOCD **and** watch the UART
output simultaneously - no firmware swapping in the dev loop. Keep free_dap
loaded while iterating.

`catnip update` is only needed when you want the board back to normal
CatSniffer duty (3-port bridge, SX1262/LoRa control, catnip sniffing).

## Expected output

Open the CatSniffer's CC1352 serial port (921600 8N1) after flashing:

```
=== CPE patch test (CatSniffer v3) ===
[1] CPE patch loaded, image check at 0x2100404C:
    patchImageCpe[0] = 0x21004065  RF RAM readback = 0x21004065
    OK
[2] CMD7_ECHO_TEST: CMDSTA=0x00BEEF01 (Done)      <- 0xBEEF echoed in bits 8..23
[3] CMD7_MEM_WRITE -> ARM SRAM: CMDSTA=0x00000001 (Done), scratch now 0xC0DEC0DE
[4] CMD7_MEM_READ  <- ARM SRAM: CMDSTA=0x00000001 (Done), value_out 0xC0DEC0DE
[5] CMD7_MEM_READ  <- 0x2100404C: CMDSTA=0x00000001 (Done), value_out 0x21004065
ALL TESTS PASSED - custom code is running on the CPE (radio core)
```

## Talking to the radio core (interactive console)

After the boot tests the firmware drops into a REPL — every command below
executes **on the radio core's Cortex-M0** through the CPE patch and returns
CMDSTA + data. Open the serial port (921600) with any terminal
(`screen /dev/tty.usb* 921600`, minicom, catnip, ...):

```
radio> e BEEF                     ; echo: arg comes back in CMDSTA = 0x00BEEF01
radio> r32 21008000               ; read MCE RAM through the radio core
radio> dump 2100404C 40           ; hexdump the loaded CPE patch image
radio> w32 20000000 C0DEC0DE      ; write anywhere the radio core can see
radio> fill 21009000 20 AA        ; bulk-write via the array command
radio> d 30080001                 ; submit ANY raw doorbell command
radio> t                          ; rerun self-tests
radio> h                          ; help
```

- `r*`/`w*`/`dump`/`fill` go through the patched CMD7 handlers — reading RFC
  RAM regions (0x21000000-0x2100FFFF) powers the radio domains up/down around
  the access automatically (the patch calls `enablePwr(0xFFFF)`).
- `d` is a raw doorbell submit: that's real TI command territory too — any
  immediate/direct command the CPE ROM understands can be sent this way
  (command format: `(cmdId << 16) | param | 1`, see `CMDR_DIR_CMD*` in the
  SDK's `rf_mailbox.h`). This works even without the patch loaded.
- `x` (force CPE crash) deliberately kills the radio core to test recovery —
  after using it you must reset the board (button or `make debug-openocd` +
  reset).

The whole chain for every command: terminal -> RP2040 USB-CDC -> CC1352
Cortex-M4F (this firmware) -> RFC doorbell -> CPE (radio core M0, running the
patched handler) -> back up the same path.

Blue LED4 (DIO_24) stays solid on pass, fast-blinks on fail. If `[2]` returns
`UnknownCommand`, rebuild `../cpe_patch_compiler` (stale patch header). If
`[1]` fails, the RF core domain never powered on.

Note: free_dap keeps the CC1352 serial alive (CMSIS-DAP + CDC composite), so
the UART report works while free_dap is loaded. Power-cycle or reset the
CC1352 to rerun the test after flashing.

## Extending

- Add a command handler in `../cpe_patch_compiler/src/patch_custom_cmd.c`
  (register it with `PATCH_TAB_DEF(PATCH_IDX_CMD7, ...)` — already wired) and
  its command number + arg struct in `include/custom_cmd_defs.h`
- `make` in `../cpe_patch_compiler`, then `make` here — the header is copied in
  automatically
- Add a test case in `main.c` following the existing `cmd_*` helpers
- DIO_5..DIO_11, DIO_14, DIO_18..DIO_23, DIO_25..DIO_30 are free on the
  CatSniffer if your patch experiment needs external signals

## Files

| File | Purpose |
|------|---------|
| `main.c` | test application (power-up, patch load, CMD7 tests, UART report) |
| `startup.c` | minimal vector table + reset handler for `cc13x2x7_cc26x2x7_nortos.lds` |
| `cc13x2x7_cc26x2x7_nortos.lds` | linker script (from the SDK's LP_CC1352P7_4 gcc example) |
| `openocd_catsniffer.cfg` | OpenOCD config: RP2040 free_dap (CMSIS-DAP) -> CC1352P7, with inlined TAPID patch (`0x1BB7702F`) |
| `CC1352P7.ccxml` | XDS110 target config (LaunchPad DSLite flashing only) |
| `cpe_patch.h` | copied build output from `../cpe_patch_compiler` (gitignored) |

## Live NBFM receive (`fm`)

`fm` runs the IQ-dump RX at 433.92 MHz, demodulates FM on the Cortex-M4 and
streams 25 kHz int16 audio over the UART (needs 921600 baud; any key stops it).
Receive it on the host with:

```
python3 fmrx.py --seconds 30 --wav fm.wav          # record
python3 fmrx.py --seconds 30 --play                # also play live via ffplay
```

Frames are `A5 5A seqLo seqHi` + 512 x int16 LE; fmrx.py reports sequence gaps.
