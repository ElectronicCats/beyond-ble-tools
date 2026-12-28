################################################################################
# TopSM Simulator
#
# Runs a TopSM binary (.bin) produced by topsm_assembler.py, instruction by
# instruction, and prints every write to the io bus (output/input instructions).
# Semantics follow ghidra_topsm/data/languages/topsm.sinc.
#
# Usage: topsm_sim.py <file.bin> [--steps N] [--trace]
#
# SPDX-FileCopyrightText: 2026
# SPDX-License-Identifier: MIT
################################################################################

import argparse
import sys

M16 = 0xFFFF

class TopSMError(RuntimeError):
    pass

class TopSM:
    def __init__(self, image: bytes, trace=False):
        if len(image) % 2 != 0:
            raise TopSMError("Image size must be a multiple of 2 bytes")
        self.mem = [int.from_bytes(image[i:i+2], 'little') for i in range(0, len(image), 2)]
        self.regs = [0] * 16
        self.pc = 0               # in halfword units, like branch labels
        self.z = False
        self.n = False
        self.io = {}              # io bus space, 0x00-0xFF
        self.stack = []           # jsr/rts hardware stack
        self.trace = trace
        self.steps = 0

    def setNZ(self, result):
        self.z = (result & M16) == 0
        self.n = bool(result & 0x8000)

    def io_write(self, addr, value):
        self.io[addr] = value & M16
        print(f"io[0x{addr:02X}] <= 0x{value & M16:04X}")

    def io_read(self, addr):
        if addr not in self.io:
            raise TopSMError(f"Read of uninitialized io[0x{addr:02X}] "
                             f"(io bus only has values after an 'output' writes it)")
        return self.io[addr]

    def step(self):
        if self.pc >= len(self.mem):
            raise TopSMError(f"PC ran past end of image (halfword {self.pc})")
        hw = self.mem[self.pc]
        inst_pc = self.pc
        self.pc += 1
        ra = (hw >> 4) & 0xF
        rb = hw & 0xF

        def imm4():  return (hw >> 4) & 0xF
        def imm5():  return (hw >> 4) & 0x1F
        def imm7():  return (hw >> 4) & 0x7F
        def imm8():  return hw & 0xFF
        def imm8h(): return (hw >> 4) & 0xFF
        def imm10(): return hw & 0x3FF
        def imm10h(): return (hw >> 4) & 0x3FF

        op8 = hw >> 8
        op7 = (hw >> 9) & 0x7F
        op6 = (hw >> 10) & 0x3F
        op5 = (hw >> 11) & 0x1F
        op4 = hw >> 12

        name = None
        if op8 == 0x00:
            if hw == 0: name, _ = "nop", None
            else: name = f"or r{ra}, r{rb}"; self.regs[rb] = (self.regs[rb] | self.regs[ra]) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x02: name = f"or {imm4()}, r{rb}"; self.regs[rb] = (self.regs[rb] | imm4()) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x04: name = f"and r{ra}, r{rb}"; self.regs[rb] = (self.regs[rb] & self.regs[ra]) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x06: name = f"and {imm4()}, r{rb}"; self.regs[rb] = (self.regs[rb] & imm4()) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x08: name = f"xor r{ra}, r{rb}"; self.regs[rb] = (self.regs[rb] ^ self.regs[ra]) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x0A: name = f"xor {imm4()}, r{rb}"; self.regs[rb] = (self.regs[rb] ^ imm4()) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x10: name = f"mov r{ra}, r{rb}"; self.regs[rb] = self.regs[ra]
        elif op8 == 0x11: name = f"mov pc, r{rb}"; self.regs[rb] = inst_pc
        elif op7 == 0x09: name = f"mov {imm5()}, r{rb}"; self.regs[rb] = imm5()
        elif op8 == 0x14: name = f"add r{ra}, r{rb}"; self.regs[rb] = (self.regs[rb] + self.regs[ra]) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x16: name = f"add {imm4()}, r{rb}"; self.regs[rb] = (self.regs[rb] + imm4()) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x18: name = f"sub r{ra}, r{rb}"; self.regs[rb] = (self.regs[rb] - self.regs[ra]) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x1A: name = f"sub {imm4()}, r{rb}"; self.regs[rb] = (self.regs[rb] - imm4()) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x1C: name = f"cmp r{ra}, r{rb}"; self.setNZ(self.regs[rb] - self.regs[ra])
        elif op8 == 0x1E: name = f"cmp {imm4()}, r{rb}"; self.setNZ(self.regs[rb] - imm4())
        elif op8 == 0x22: name = f"btst {imm4()}, r{rb}"; self.setNZ(self.regs[rb] & (1 << imm4()))
        elif op8 == 0x24: name = f"sad r{ra}, r{rb}"; self.regs[rb] = (self.regs[rb] + (1 << ra)) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x26: name = f"sad {imm4()}, r{rb}"; self.regs[rb] = (self.regs[rb] + (1 << imm4())) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x2A: name = f"bclr {imm4()}, r{rb}"; self.regs[rb] &= ~(1 << imm4()) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x30: name = f"sl0 r{ra}, r{rb}"; self.regs[rb] = (self.regs[rb] << self.regs[ra]) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x31: name = f"sl0 {imm4()}, r{rb}"; self.regs[rb] = (self.regs[rb] << imm4()) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x34: name = f"slx r{ra}, r{rb}"; self.regs[rb] = (self.regs[rb] << self.regs[ra]) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x35: name = f"slx {imm4()}, r{rb}"; self.regs[rb] = (self.regs[rb] << imm4()) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x38: name = f"sr0 r{ra}, r{rb}"; self.regs[rb] = (self.regs[rb] >> self.regs[ra]) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x39: name = f"sr0 {imm4()}, r{rb}"; self.regs[rb] = (self.regs[rb] >> imm4()) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x3C: name = f"srx r{ra}, r{rb}"; self.regs[rb] = (self.regs[rb] >> self.regs[ra]) & M16; self.setNZ(self.regs[rb])
        elif op8 == 0x3D: name = f"srx {imm4()}, r{rb}"; self.regs[rb] = (self.regs[rb] >> imm4()) & M16; self.setNZ(self.regs[rb])
        elif op6 == 0x10: name = f"beq {imm10()}"; self.pc = imm10() if self.z else self.pc
        elif op6 == 0x11: name = f"bne {imm10()}"; self.pc = imm10() if not self.z else self.pc
        elif op6 == 0x12: name = f"bmi {imm10()}"; self.pc = imm10() if not self.n else self.pc   # per topsm.sinc
        elif op6 == 0x13: name = f"bpl {imm10()}"; self.pc = imm10() if self.n else self.pc       # per topsm.sinc
        elif op6 == 0x18: name = f"jmp {imm10()}"; self.pc = imm10()
        elif op6 == 0x19: name = f"jsr {imm10()}"; self.stack.append(self.pc); self.pc = imm10()
        elif op6 == 0x1A:
            name = f"loop {imm10()}"
            if self.regs[0] != 0:
                self.regs[0] = (self.regs[0] - 1) & M16
                self.pc = imm10()
        elif op8 == 0x6C: name = f"jmp (r{rb})"; self.pc = self.regs[rb]
        elif op8 == 0x6E: name = f"output r{rb}, (r{ra})"; self.io_write(self.regs[ra], self.regs[rb])
        elif op8 == 0x6F: name = f"lmd (r{ra}), r{rb}"; self.regs[rb] = self.mem[self.regs[ra]] if self.regs[ra] < len(self.mem) else 0
        elif hw == 0x7000:
            name = "rts"
            if not self.stack: raise TopSMError("rts with empty stack")
            self.pc = self.stack.pop()
        elif hw == 0x7100:
            name = "wait"
            print(f"[sim] 'wait' at halfword {inst_pc}: MCE idles until next event - stopping here")
            return False
        elif op8 == 0x72: name = f"outclr {imm8():#04x}"; self.io_write(imm8(), 0)
        elif op8 == 0x73: name = f"outset {imm8():#04x}"; self.io_write(imm8(), 0xFFFF)  # topsm.sinc: "TODO: Verify operation"
        elif op5 == 0x0F: name = f"lmd {imm7()}, r{rb}"; self.regs[rb] = self.mem[imm7()] if imm7() < len(self.mem) else 0
        elif op4 == 0x8: name = f"input {imm8():#04x}, r{rb}"; self.regs[rb] = self.io_read(imm8h())
        elif op4 == 0x9: name = f"output r{rb}, {imm8h():#04x}"; self.io_write(imm8h(), self.regs[rb])
        elif op4 == 0xA:
            name = f"outbclr {imm4() & 0xF}, {imm8h():#04x}"
            cur = self.io.get(imm8h(), 0)
            self.io_write(imm8h(), cur & ~(1 << (hw & 0xF)))
        elif op4 == 0xB:
            name = f"outbset {hw & 0xF}, {imm8h():#04x}"
            cur = self.io.get(imm8h(), 0)
            self.io_write(imm8h(), cur | (1 << (hw & 0xF)))
        elif hw >= 0xC000: name = f"lli {imm10h():#x}, r{rb}"; self.regs[rb] = imm10h()
        else:
            raise TopSMError(f"Unknown opcode halfword 0x{hw:04X} at {inst_pc}")

        if self.trace:
            regs = " ".join(f"r{i}={v:04X}" for i, v in enumerate(self.regs) if v)
            print(f"[{inst_pc:4d}] {hw:04X}  {name:<22} {regs} Z={int(self.z)} N={int(self.n)}")
        return True

    def run(self, max_steps):
        while self.steps < max_steps:
            self.steps += 1
            if not self.step():
                break
        print(f"\n[sim] stopped after {self.steps} steps, pc={self.pc}")

if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="TopSM binary simulator")
    ap.add_argument("binfile", help="TopSM binary from topsm_assembler.py")
    ap.add_argument("--steps", type=int, default=100, help="max steps to execute (default 100)")
    ap.add_argument("--trace", action="store_true", help="trace every instruction")
    args = ap.parse_args()

    with open(args.binfile, "rb") as f:
        image = f.read()
    print(f"[sim] loaded {args.binfile}: {len(image)} bytes, {len(image)//2} halfwords\n")
    try:
        TopSM(image, trace=args.trace).run(args.steps)
    except TopSMError as e:
        print(f"[sim] ERROR: {e}", file=sys.stderr)
        sys.exit(1)
