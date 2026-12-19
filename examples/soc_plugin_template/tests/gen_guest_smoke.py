#!/usr/bin/env python3
"""
Generates a self-verifying RV64 bare-metal smoke-test binary (`guest_smoke.bin`)
that validates all four zero-recompile extension surfaces of `vendor_soc_plugin`:
  1. Custom CSR `0x810` (`CSR_VENDOR_KEY`) read/write (`0x11223344`)
  2. Custom-0 (`0x0B`, funct7=0x01, funct3=0) non-palindromic bitrev32+XOR under JIT
  3. Auxiliary SRAM (`0x08000000`) + `vendor,crc-timer-v1` (`0x10030000`) IEEE
     802.3 CRC-32 DMA over `"123456789"` -> expected `0xCBF43926` + DMA writeback
     + PLIC `STATUS_IRQ_PENDING` & `CTRL_IRQ_ACK` deassertion
  4. Prints `"VENDOR_PLUGIN_TEMPLATE_OK\\n"` over UART `0x10000000` and exits 0.
"""
import struct
import sys

def r_type(f7, rs2, rs1, f3, rd, op):
    return ((f7 & 0x7F) << 25) | ((rs2 & 0x1F) << 20) | ((rs1 & 0x1F) << 15) | ((f3 & 0x7) << 12) | ((rd & 0x1F) << 7) | (op & 0x7F)

def i_type(imm, rs1, f3, rd, op):
    return ((imm & 0xFFF) << 20) | ((rs1 & 0x1F) << 15) | ((f3 & 0x7) << 12) | ((rd & 0x1F) << 7) | (op & 0x7F)

def s_type(imm, rs2, rs1, f3, op):
    imm &= 0xFFF
    return (((imm >> 5) & 0x7F) << 25) | ((rs2 & 0x1F) << 20) | ((rs1 & 0x1F) << 15) | ((f3 & 0x7) << 12) | ((imm & 0x1F) << 7) | (op & 0x7F)

def b_type(off, rs2, rs1, f3, op=0x63):
    assert (off & 1) == 0 and -4096 <= off < 4096
    u = off & 0x1FFF
    b12 = (u >> 12) & 1
    b11 = (u >> 11) & 1
    b10_5 = (u >> 5) & 0x3F
    b4_1 = (u >> 1) & 0xF
    return (b12 << 31) | (b10_5 << 25) | ((rs2 & 0x1F) << 20) | ((rs1 & 0x1F) << 15) | ((f3 & 0x7) << 12) | (b4_1 << 8) | (b11 << 7) | op

def u_type(imm20, rd, op):
    return ((imm20 & 0xFFFFF) << 12) | ((rd & 0x1F) << 7) | (op & 0x7F)

def li32(rd, val):
    """Materialize an arbitrary 32-bit unsigned value zero-extended to 64 bits."""
    val &= 0xFFFFFFFF
    lo = val & 0xFFF
    if lo >= 0x800:
        lo_s = lo - 0x1000
        hi = ((val - lo_s) >> 12) & 0xFFFFF
    else:
        lo_s = lo
        hi = (val >> 12) & 0xFFFFF
    return [
        u_type(hi, rd, 0x37),
        i_type(lo_s, rd, 0, rd, 0x1B),
        i_type(32, rd, 1, rd, 0x13),
        i_type(32, rd, 5, rd, 0x13),
    ]

prog = []
fail_branches = []

def emit_bne_fail(rs1, rs2):
    idx = len(prog)
    prog.append(0)
    fail_branches.append((idx, rs1, rs2))

# x5 = UART (0x10000000), x6 = SRAM (0x08000000), x7 = DEV (0x10030000)
prog.append(u_type(0x10000, 5, 0x37))
prog.append(u_type(0x08000, 6, 0x37))
prog.append(u_type(0x10030, 7, 0x37))

# 1. Check REG_MAGIC == 0x56435243 ("VCRC")
prog.append(i_type(0x00, 7, 6, 8, 0x03))
prog.extend(li32(9, 0x56435243))
emit_bne_fail(8, 9)

# 2. Write & read back custom CSR 0x810 = 0x11223344
prog.extend(li32(10, 0x11223344))
prog.append(i_type(0x810, 10, 1, 0, 0x73))
prog.append(i_type(0x810, 0,  2, 11, 0x73))
emit_bne_fail(10, 11)

# 3. Custom-0 (0x0B, f7=0x01, f3=0): bitrev32(0xF0000002)=0x4000000F ^ 0x01010101 ^ 0x11223344 = 0x5023324A
prog.extend(li32(12, 0xF0000002))
prog.extend(li32(13, 0x01010101))
prog.append(r_type(0x01, 13, 12, 0, 14, 0x0B))
prog.extend(li32(15, 0x5023324A))
emit_bne_fail(14, 15)

# 4. Write ASCII "123456789" into SRAM at 0x08000100
for i, ch in enumerate(b"123456789"):
    prog.append(i_type(ch, 0, 0, 8, 0x13))
    prog.append(s_type(0x100 + i, 8, 6, 0, 0x23))

# 5. Program DMA: SRC=0x08000100, DST=0x08000200, LEN=9, CTRL=START|WRITEBACK|IRQ_EN (0x7)
prog.extend(li32(8, 0x08000100))
prog.append(s_type(0x08, 8, 7, 2, 0x23))
prog.append(s_type(0x0C, 0, 7, 2, 0x23))
prog.extend(li32(8, 0x08000200))
prog.append(s_type(0x10, 8, 7, 2, 0x23))
prog.append(s_type(0x14, 0, 7, 2, 0x23))
prog.append(i_type(9, 0, 0, 8, 0x13))
prog.append(s_type(0x18, 8, 7, 2, 0x23))
prog.append(i_type(7, 0, 0, 8, 0x13))
prog.append(s_type(0x1C, 8, 7, 2, 0x23))

# 6. Verify REG_STATUS == (STATUS_DMA_DONE | STATUS_IRQ_PENDING) == 0x5
prog.append(i_type(0x20, 7, 6, 8, 0x03))
prog.append(i_type(5, 0, 0, 9, 0x13))
emit_bne_fail(8, 9)

# 7. Verify REG_CRC_RESULT == 0xCBF43926 AND SRAM writeback *(u32*)0x08000200 == 0xCBF43926
prog.extend(li32(9, 0xCBF43926))
prog.append(i_type(0x24, 7, 6, 8, 0x03))
emit_bne_fail(8, 9)
prog.append(i_type(0x200, 6, 6, 8, 0x03))
emit_bne_fail(8, 9)

# 8. Acknowledge IRQ (CTRL_IRQ_ACK = 0x8) and verify STATUS == 0x1 (IRQ_PENDING cleared)
prog.append(i_type(8, 0, 0, 8, 0x13))
prog.append(s_type(0x1C, 8, 7, 2, 0x23))
prog.append(i_type(0x20, 7, 6, 8, 0x03))
prog.append(i_type(1, 0, 0, 9, 0x13))
emit_bne_fail(8, 9)

# 9. Success: print "VENDOR_PLUGIN_TEMPLATE_OK" to UART and ECALL exit(0)
for ch in b"VENDOR_PLUGIN_TEMPLATE_OK\n":
    prog.append(i_type(ch, 0, 0, 8, 0x13))
    prog.append(s_type(0, 8, 5, 0, 0x23))
prog.append(i_type(0, 0, 0, 10, 0x13))
prog.append(0x00000073)

fail_idx = len(prog)
for ch in b"FAIL\n":
    prog.append(i_type(ch, 0, 0, 8, 0x13))
    prog.append(s_type(0, 8, 5, 0, 0x23))
prog.append(i_type(1, 0, 0, 10, 0x13))
prog.append(0x00000073)

for idx, rs1, rs2 in fail_branches:
    off = (fail_idx - idx) * 4
    prog[idx] = b_type(off, rs2, rs1, 1)

with open(sys.argv[1], "wb") as f:
    for w in prog:
        f.write(struct.pack("<I", w))
