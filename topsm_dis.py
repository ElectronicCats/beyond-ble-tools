#!/usr/bin/env python3
"""Minimal TopSM disassembler, derived from topsm_assembler.py's encodings."""
import sys

data = open(sys.argv[1], 'rb').read()
base = int(sys.argv[2], 0) if len(sys.argv) > 2 else 0x21008000
hw = [int.from_bytes(data[i:i+2], 'little') for i in range(0, len(data) - 1, 2)]

def dis(w):
    ra, rb = (w >> 4) & 0xF, w & 0xF
    imm4 = (w >> 4) & 0xF
    imm5 = (w >> 4) & 0x1F
    imm7 = (w >> 4) & 0x7F
    imm8h = (w >> 4) & 0xFF
    imm10 = w & 0x3FF
    imm10h = (w >> 4) & 0x3FF
    op8 = w >> 8
    op7 = (w >> 9) & 0x7F
    op6 = (w >> 10) & 0x3F
    op4 = w >> 12
    if w == 0: return "nop"
    if op8 in (0x00, 0x02, 0x04, 0x06, 0x08, 0x0A, 0x14, 0x16, 0x18, 0x1A,
               0x1C, 0x1E, 0x24, 0x26, 0x30, 0x31, 0x34, 0x35, 0x38, 0x39, 0x3C, 0x3D):
        mn = {0x00:"or",0x02:"or",0x04:"and",0x06:"and",0x08:"xor",0x0A:"xor",
              0x14:"add",0x16:"add",0x18:"sub",0x1A:"sub",0x1C:"cmp",0x1E:"cmp",
              0x24:"sad",0x26:"sad",0x30:"sl0",0x31:"sl0",0x34:"slx",0x35:"slx",
              0x38:"sr0",0x39:"sr0",0x3C:"srx",0x3D:"srx"}[op8]
        if op8 in (0x00,0x04,0x08,0x14,0x18,0x1C,0x24,0x30,0x34,0x38,0x3C):
            return f"{mn} r{ra}, r{rb}"
        return f"{mn} {imm4}, r{rb}"
    if op8 == 0x10: return f"mov r{ra}, r{rb}"
    if op8 == 0x11: return f"mov pc, r{rb}"
    if op7 == 0x09: return f"mov {imm5}, r{rb}"
    if op8 == 0x22: return f"btst {imm4}, r{rb}"
    if op8 == 0x2A: return f"bclr {imm4}, r{rb}"
    if op6 == 0x10: return f"beq {imm10}"
    if op6 == 0x11: return f"bne {imm10}"
    if op6 == 0x12: return f"bmi {imm10}"
    if op6 == 0x13: return f"bpl {imm10}"
    if op6 == 0x18: return f"jmp {imm10}"
    if op6 == 0x19: return f"jsr {imm10}"
    if op6 == 0x1A: return f"loop {imm10}"
    if op8 == 0x6C: return f"jmp (r{rb})"
    if op8 == 0x6E: return f"output r{rb}, (r{ra})"
    if op8 == 0x6F: return f"lmd (r{ra}), r{rb}"
    if w == 0x7000: return "rts"
    if w == 0x7100: return "wait"
    if op8 == 0x72: return f"outclr {imm8h:#04x}"
    if op8 == 0x73: return f"outset {imm8h:#04x}"
    if (w >> 11) & 0x1F == 0x0F: return f"lmd {imm7}, r{rb}"
    if op4 == 0x8: return f"input {imm8h:#04x}, r{rb}"
    if op4 == 0x9: return f"output r{rb}, {imm8h:#04x}"
    if op4 == 0xA: return f"outbclr {w & 0xF}, {imm8h:#04x}"
    if op4 == 0xB: return f"outbset {w & 0xF}, {imm8h:#04x}"
    if w >= 0xC000: return f"lli {imm10h:#x}, r{rb}"
    return f".word {w:#06x}"

for i, w in enumerate(hw):
    print(f"{base + 2*i:08x}: {w:04x}  {dis(w)}")
