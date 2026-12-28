#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Electronic Cats
# SPDX-License-Identifier: MIT
"""Send a console command to a CatSniffer app over JTAG (no serial input).

The CatSniffer's RP2040 bridge stops forwarding Mac -> CC1352 serial data
after sustained traffic (measured: sometimes after <1 KB, see AGENTS.md),
while the board -> Mac direction and JTAG keep working. This writes the
command line into the app's JTAG mailbox (jtag_line / jtag_flag, see
common/console.h) with OpenOCD, without halting the CPU, then prints the
board's serial output for --listen seconds.

usage: jcmd.py <app_dir> "<command line>" [--listen S] [--stop]
  app_dir   e.g. ../fm_tx (uses build/<name>.out for the mailbox address)
  --stop    request a stop of the running operation (jtag_flag = 2)
examples:
  jcmd.py ../fm_tx "play 433920 20 9413" --listen 14
  jcmd.py ../fm_tx "" --stop
"""
import argparse, os, subprocess, sys, threading, time

import serial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import csboard  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
OCD_CFG = os.path.join(HERE, "..", "common", "openocd_catsniffer.cfg")


def symbols(elf):
    out = subprocess.run(["arm-none-eabi-nm", elf], capture_output=True, text=True, check=True).stdout
    syms = {}
    for ln in out.splitlines():
        p = ln.split()
        if len(p) == 3:
            syms[p[2]] = int(p[0], 16)
    return syms


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("app_dir")
    ap.add_argument("line")
    ap.add_argument("--listen", type=float, default=3.0)
    ap.add_argument("--stop", action="store_true")
    ap.add_argument("--port", default=None, help="default: CatSniffer bridge port (tools/csboard.py)")
    ap.add_argument("--baud", type=int, default=921600)
    a = ap.parse_args()

    app = os.path.abspath(a.app_dir)
    elf = os.path.join(app, "build", os.path.basename(app) + ".out")
    syms = symbols(elf)
    if "jtag_line" not in syms or "jtag_flag" not in syms:
        sys.exit("%s has no JTAG mailbox (rebuild with the current common/)" % elf)
    data = a.line.encode()[:63] + b"\0"
    cmds = ["init"]
    if not a.stop:
        cmds.append("write_memory 0x%x 8 {%s}" % (syms["jtag_line"], " ".join("0x%02x" % b for b in data)))
    cmds += ["mww 0x%x %d" % (syms["jtag_flag"], 2 if a.stop else 1), "shutdown"]

    s = serial.Serial(a.port or csboard.bridge_port(), a.baud, timeout=0.2)
    s.reset_input_buffer()
    out = []
    done = threading.Event()

    def reader():
        while not done.is_set():
            d = s.read(4096)
            if d:
                out.append(d)
                sys.stdout.write(d.decode(errors="replace").replace("\r", ""))
                sys.stdout.flush()
    th = threading.Thread(target=reader, daemon=True)
    th.start()
    args = ["openocd", "-f", OCD_CFG]
    for c in cmds:
        args += ["-c", c]
    r = subprocess.run(args, capture_output=True, text=True)
    if r.returncode != 0:
        done.set()
        sys.exit("openocd failed:\n" + (r.stdout + r.stderr)[-800:])
    time.sleep(a.listen)
    done.set()
    th.join()
    s.close()


if __name__ == "__main__":
    main()
