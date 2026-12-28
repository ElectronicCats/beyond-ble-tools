#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Electronic Cats
# SPDX-License-Identifier: MIT
"""CatSniffer v3 serial ports and the official RP2040 firmware's shell.

The official RP2040 firmware (ElectronicCats/CatSniffer-Firmware, measured
with v3.1.0.1) enumerates as VID 0x1209 / PID 0xBABB with three CDC ports,
in interface order: Cat-Bridge (CC1352 UART, 921600), Cat-LoRa (SX1262),
Cat-Shell (control, 115200). Sorting the three device names gives that order
(verified on macOS: the shell answers on the 3rd, fm_tx on the 1st).
With free_dap there is a single CDC port; it is returned as the bridge.

Several boards: select one by USB serial number (prefix) or port with
CATSNIFFER=<serial> (or the scripts' --board option).

usage: csboard.py ports
       [CATSNIFFER=<serial>] csboard.py shell <command ...>   e.g. shell band2
"""
import os, sys, time

import serial
from serial.tools import list_ports

VID, PID = 0x1209, 0xBABB


def boards():
    """{usb_serial: [bridge, lora, shell]} for every CatSniffer (official firmware)."""
    by = {}
    for p in list_ports.comports():
        if p.vid == VID and p.pid == PID:
            by.setdefault(p.serial_number or p.location, []).append(p.device)
    return {k: sorted(v) for k, v in sorted(by.items())}


def find_ports(board=None):
    """{'bridge':..., 'lora':..., 'shell':...}; lora/shell are None on free_dap.

    board: USB serial number (or a prefix of it) or any of the board's port
    paths; default $CATSNIFFER, needed only when several boards are plugged in.
    """
    board = board or os.environ.get("CATSNIFFER")
    bs = boards()
    if board:
        bs = {k: v for k, v in bs.items() if k.startswith(board) or board in v}
    if len(bs) == 1:
        cs = next(iter(bs.values()))
        if len(cs) != 3:
            raise SystemExit("CatSniffer: expected 3 ports, found %s" % cs)
        return {"bridge": cs[0], "lora": cs[1], "shell": cs[2]}
    if len(bs) > 1:
        raise SystemExit("several CatSniffers - pick one with --board / CATSNIFFER=<serial>:\n" +
                         "\n".join("  %s  %s" % (k, v[0]) for k, v in bs.items()))
    if board:
        raise SystemExit("no CatSniffer matches %r" % board)
    other = [p.device for p in list_ports.comports()
             if p.vid is not None and ("usbmodem" in p.device or "ttyACM" in p.device)]
    if len(other) == 1:
        return {"bridge": other[0], "lora": None, "shell": None}
    raise SystemExit("CatSniffer not found (USB serial ports: %s)" % (other or "none"))


def bridge_port(board=None):
    return find_ports(board)["bridge"]


def shell(cmd, wait=0.6, port=None):
    """Send one Cat-Shell command, return its reply text."""
    port = port or find_ports()["shell"]
    if not port:
        raise SystemExit("no Cat-Shell port (RP2040 not running the official firmware?)")
    with serial.Serial(port, 115200, timeout=0.2) as s:
        time.sleep(0.1)
        s.reset_input_buffer()
        s.write(cmd.encode() + b"\r\n")
        time.sleep(wait)
        return s.read(8192).decode(errors="replace")


def main():
    if len(sys.argv) >= 2 and sys.argv[1] == "ports":
        for k, v in boards().items():
            print("%s  bridge %s  lora %s  shell %s" % (k, *v))
    elif len(sys.argv) >= 3 and sys.argv[1] == "shell":
        print(shell(" ".join(sys.argv[2:])).replace("\r", "").strip())
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
