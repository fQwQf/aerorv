#!/bin/sh
set -eu
cli="$1"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
python3 - "$tmp/smoke.bin" "$tmp/smoke.elf" <<'PY'
import struct, sys
def i(rd, rs1, imm, f3=0, op=0x13):
    return ((imm & 0xfff) << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op
def sw(rs2, rs1, imm):
    u = imm & 0xfff
    return ((u >> 5) << 25) | (rs2 << 20) | (rs1 << 15) | (2 << 12) | ((u & 31) << 7) | 0x23
ops = [(0x10000 << 12) | (5 << 7) | 0x37]  # lui x5, 0x10000
for ch in b"CLI-OK\n":
    ops.append(i(6, 0, ch))
    ops.append(sw(6, 5, 0))
ops.append(i(10, 0, 7))  # a0 = 7
ops.append(0x00000073)  # ecall
code = b"".join(struct.pack("<I", x) for x in ops)
open(sys.argv[1], "wb").write(code)
# Minimal ELF64 LE RISC-V ET_EXEC with one PT_LOAD at 0x80000000.
ehsize, phentsize = 64, 56
off = ehsize + phentsize
ident = b"\x7fELF" + bytes([2, 1, 1, 0]) + b"\x00" * 8
ehdr = struct.pack("<16sHHIQQQIHHHHHH", ident, 2, 243, 1, 0x80000000,
                   ehsize, 0, 0, ehsize, phentsize, 1, 0, 0, 0)
phdr = struct.pack("<IIQQQQQQ", 1, 5, off, 0x80000000, 0x80000000,
                   len(code), len(code), 0x1000)
open(sys.argv[2], "wb").write(ehdr + phdr + code)
PY
for mode in "" "--no-jit"; do
  set +e
  out=$("$cli" --raw $mode --base 0x80000000 "$tmp/smoke.bin")
  rc=$?
  set -e
  printf '%s' "$out" | grep -q '^CLI-OK$' || { echo "CLI raw output mismatch ($mode): $out" >&2; exit 1; }
  [ "$rc" -eq 7 ] || { echo "CLI raw exit mismatch ($mode): $rc" >&2; exit 1; }
done
set +e
out=$("$cli" "$tmp/smoke.elf")
rc=$?
set -e
printf '%s' "$out" | grep -q '^CLI-OK$' || { echo "CLI ELF output mismatch: $out" >&2; exit 1; }
[ "$rc" -eq 7 ] || { echo "CLI ELF exit mismatch: $rc" >&2; exit 1; }
# Disk image probe + snapshot save/load + all-device CLI smoke.
dd if=/dev/zero of="$tmp/raw.img" bs=1024 count=64 2>/dev/null
info=$("$cli" --disk-info "$tmp/raw.img")
printf '%s' "$info" | grep -q 'format=raw size=65536' || { echo "CLI disk-info mismatch: $info" >&2; exit 1; }
printf 'PF' > "$tmp/pf.bin"
set +e
"$cli" --raw --base 0x80000000 --snapshot-save "$tmp/snap.bin" "$tmp/smoke.bin" >/dev/null
savrc=$?
out=$("$cli" --snapshot-load "$tmp/snap.bin" --max-steps 10000 2>/dev/null)
loadrc=$?
if [ "${AEROVM_TEST_MINIMAL:-0}" = "1" ]; then
  out2=$("$cli" --raw --base 0x80000000 --pflash "$tmp/pf.bin" --rtc --fwcfg --virtio-console --virtio-net --drive "$tmp/raw.img" --dma "$tmp/smoke.bin")
  allrc=$?
  "$cli" --raw --virtio-gpu "$tmp/smoke.bin" >/dev/null 2>&1
  if [ "$?" -ne 2 ]; then echo "Expected minimal build to reject --virtio-gpu" >&2; exit 1; fi
else
  out2=$("$cli" --raw --base 0x80000000 --pflash "$tmp/pf.bin" --rtc --fwcfg --virtio-console --virtio-net --virtio-gpu --virtio-input --virtio-sound --virtio-scsi --scsi-drive "$tmp/raw.img" --ipc-bridge --gfx --pci --bochs-display --xhci --ac97 --hda --sb16 "$tmp/smoke.bin")
  allrc=$?
fi
set -e
[ "$savrc" -eq 7 ] && [ "$loadrc" -eq 7 ] && [ "$allrc" -eq 7 ] || { echo "CLI snapshot/device rc: $savrc/$loadrc/$allrc" >&2; exit 1; }
printf '%s' "$out2" | grep -q '^CLI-OK$' || { echo "CLI all-device output mismatch: $out2" >&2; exit 1; }
# Verify the pure-C FDT builder path exposed by aerovm.
"$cli" --dtb "$tmp/control.dtb" --harts 4 --virtio-blk 2 --bootargs "console=ttyS0" --fdt-flags 0x3fff
python3 - "$tmp/control.dtb" <<'PY'
import struct, sys
b = open(sys.argv[1], 'rb').read()
magic, total, off_struct, off_strings, off_mem, ver, last, boot, strsz, structsz = struct.unpack('>10I', b[:40])
assert magic == 0xd00dfeed, hex(magic)
assert total == len(b) and total % 8 == 0
assert off_mem == 40 and off_struct == 56 and ver == 17 and last == 16
assert off_strings == off_struct + structsz
strings = b[off_strings:off_strings + strsz]
for needle in (b'riscv-virtio,aerovm', b'riscv,cboz-block-size', b'pci@30000000', b'cpu@3', b'riscv,isa'):
    assert needle in b, needle
assert b'_zicboz' in b
print('CLI_DTB_TEST_OK')
PY
# Interactive raw stdin event loop -> queued UART RX injection + guest echo.
python3 - "$tmp/uart_echo.bin" <<'PY2'
import struct, sys
def i(rd, rs1, imm, f3=0, op=0x13): return ((imm & 0xfff) << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op
def lui(rd, imm): return ((imm & 0xfffff) << 12) | (rd << 7) | 0x37
def load(rd, rs1, off, f3): return ((off & 0xfff) << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | 0x03
def store(rs2, rs1, off, f3): return (((off >> 5) & 0x7f) << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | ((off & 31) << 7) | 0x23
def beq(rs1, rs2, off):
    u = off & 0x1fff
    return (((u >> 12) & 1) << 31) | (((u >> 5) & 0x3f) << 25) | (rs2 << 20) | (rs1 << 15) | (((u >> 1) & 0xf) << 8) | (((u >> 11) & 1) << 7) | 0x63
prog = [
    lui(5, 0x10000),          # UART base
    load(6, 5, 5, 4),         # lbu LSR
    i(7, 6, 1, 7),            # andi bit0
    beq(7, 0, -8),            # poll
    load(8, 5, 0, 4),         # lbu RBR
    store(8, 5, 0, 0),        # sb THR (echo)
    i(9, 0, 10),              # newline
    store(9, 5, 0, 0),
    i(10, 0, 7),              # a0 = 7
    0x00000073,               # ecall
]
open(sys.argv[1], 'wb').write(b''.join(struct.pack('<I', x) for x in prog))
PY2
set +e
out=$(printf 'Z' | "$cli" --raw --no-jit -i --max-steps 10000000 "$tmp/uart_echo.bin" 2>/dev/null)
rc=$?
set -e
[ "$rc" -eq 7 ] || { echo "CLI interactive echo rc=$rc" >&2; exit 1; }
printf '%s' "$out" | grep -q '^Z$' || { echo "CLI interactive echo output: $out" >&2; exit 1; }
echo "CLI_INTERACTIVE_TEST_OK"
# Dual PFlash EDK2-style boot: compressed CODE, read-only PFlash0 reset vector,
# writable PFlash1 VARS writeback, and guest SBI legacy shutdown.
python3 - "$tmp/pfcode.bin" "$tmp/pfcode.bin.gz" "$tmp/pfvars.bin" <<'PY2'
import struct, gzip, sys
def lui(rd, imm20): return ((imm20 & 0xfffff) << 12) | (rd << 7) | 0x37
def addi(rd, rs1, imm): return ((imm & 0xfff) << 20) | (rs1 << 15) | (rd << 7) | 0x13
def sw(rs2, rs1, off): return (((off >> 5) & 0x7f) << 25) | (rs2 << 20) | (rs1 << 15) | (2 << 12) | ((off & 0x1f) << 7) | 0x23
prog = [
    lui(5, 0x22080), addi(6, 0, 0x40), sw(6, 5, 0),
    lui(7, 0x12345), addi(7, 7, 0x678), sw(7, 5, 0),
    addi(6, 0, 0xFF), sw(6, 5, 0),
    lui(9, 0x10000), addi(10, 0, ord('V')), sw(10, 9, 0),
    addi(17, 0, 8), addi(16, 0, 0), addi(10, 0, 0), 0x73,
]
raw = b''.join(struct.pack('<I', x) for x in prog)
open(sys.argv[1], 'wb').write(raw)
open(sys.argv[2], 'wb').write(gzip.compress(raw))
open(sys.argv[3], 'wb').write(b'VARS')
PY2
out=$("$cli" --edk2 --pflash0 "$tmp/pfcode.bin.gz" --pflash1 "$tmp/pfvars.bin" \
    --max-steps 100000 --no-jit --reset-vector 0x20000000)
printf '%s' "$out" | grep -q '^V' || { echo "CLI dual pflash output mismatch: $out" >&2; exit 1; }
python3 - "$tmp/pfvars.bin" <<'PY2'
import sys
b = open(sys.argv[1], 'rb').read()
assert len(b) == 32 * 1024 * 1024, len(b)
assert b[0x80000:0x80004] == bytes.fromhex('78563412'), b[0x80000:0x80004].hex()
print('CLI_DUAL_PFLASH_TEST_OK')
PY2
# Optional real TianoCore EDK II firmware banner smoke (uses bundled stripped .fd.gz assets).
edk2_code="$tmp/../__missing__"
for base in ".." "."; do
  if [ -f "$base/src/main/resources/assets/aerovm/roms/edk2/RISCV_VIRT_CODE.fd.gz" ]; then
    edk2_code="$base/src/main/resources/assets/aerovm/roms/edk2/RISCV_VIRT_CODE.fd.gz"
    edk2_vars="$base/src/main/resources/assets/aerovm/roms/edk2/RISCV_VIRT_VARS.fd.gz"
    if [ -f "$edk2_vars" ]; then
      out=$("$cli" --edk2 --pflash0 "$edk2_code" --pflash1 "$edk2_vars" --max-steps 500000000 2>/dev/null || true)
      printf '%s' "$out" | grep -q 'RISC-V EDK2 firmware version' || { echo "CLI EDK2 firmware banner missing" >&2; exit 1; }
      echo "CLI_EDK2_FIRMWARE_TEST_OK"
    fi
    break
  fi
done

# Zero-recompile CLI test: external .board auto-discovery + standalone .so plugin + --board-dtb
"$cli" --list-machines | grep -q 'starfive-jh7110' || { echo "CLI external .board auto-discovery missing" >&2; exit 1; }
"$cli" -M starfive-jh7110 --dtb "$tmp/jh7110.dtb"
${CC:-cc} -O2 -std=c11 -shared -fPIC -Iinclude tests/sample_acme_plugin.c -o "$tmp/cli_acme.so"
"$cli" --plugin "$tmp/cli_acme.so:seed=0x77889900" --list-cpus | grep -q 'acme-x1' || { echo "CLI plugin --list-cpus missing acme-x1" >&2; exit 1; }
# Boot a tiny RV64 flat binary using `--board-dtb "$tmp/jh7110.dtb"` + `--plugin` that prints 'P' over UART and exits 0 via ECALL
python3 - "$tmp/plug_guest.bin" << 'PYBIN'
import struct, sys
prog = [
    0x100002b7, # lui  x5, 0x10000 (UART 0x10000000)
    0x05000313, # addi x6, x0, 80 ('P')
    0x00628023, # sb   x6, 0(x5)
    0x00000513, # addi a0, x0, 0
    0x00000073, # ecall
]
with open(sys.argv[1], "wb") as f:
    for w in prog:
        f.write(struct.pack("<I", w))
PYBIN
pout=$("$cli" --harts 1 --plugin "$tmp/cli_acme.so" --board-dtb "$tmp/jh7110.dtb" --raw "$tmp/plug_guest.bin")
[ "$pout" = "P" ] || { echo "CLI --plugin + --board-dtb guest output mismatch: $pout" >&2; exit 1; }
echo "CLI_ZERO_RECOMPILE_PLUGIN_DTB_OK"
${CC:-gcc} -O2 -std=c11 -Wall -Wextra -shared -fPIC -Iinclude tests/sample_jit_ext_plugin.c -o "$tmp/cli_jit_ext.so"
"$cli" --plugin "$tmp/cli_jit_ext.so" --jit-list-passes | grep -q "ext-fold-alu-imm"
"$cli" --plugin "$tmp/cli_jit_ext.so" --jit-list-idioms | grep -q "ext-xor32-reduce-loop"
"$cli" --plugin "$tmp/cli_jit_ext.so" --jit-list-backends | grep -q "mini-native-jit"
jout=$("$cli" --harts=1 --jit-backend="$tmp/cli_jit_ext.so:mini-native-jit" --jit-stats --plugin "$tmp/cli_acme.so" --board-dtb "$tmp/jh7110.dtb" --raw "$tmp/plug_guest.bin" 2>"$tmp/jit_stats.txt")
[ "$jout" = "P" ] || { echo "CLI --jit-backend mini-native-jit output mismatch: $jout" >&2; exit 1; }
grep -q "backend=mini-native-jit" "$tmp/jit_stats.txt"
echo "CLI_PLUGGABLE_JIT_BACKEND_OK"
# SBI v3.0 CLI --sbi-impl-id + custom plugin SBI extension + Tier-1/Tier-2 telemetry check
python3 - "$tmp/sbi_v3_cli.bin" << 'PYSBI'
import struct, sys
def lui(rd, imm20): return ((imm20 & 0xfffff) << 12) | (rd << 7) | 0x37
def addi(rd, rs1, imm): return ((imm & 0xfff) << 20) | (rs1 << 15) | (rd << 7) | 0x13
def bne(rs1, rs2, off):
    u = off & 0x1fff
    return (((u >> 12) & 1) << 31) | (((u >> 5) & 0x3f) << 25) | (rs2 << 20) | (rs1 << 15) | (1 << 12) | (((u >> 1) & 0xf) << 8) | (((u >> 11) & 1) << 7) | 0x63
prog = [
    # 1. BASE get_spec_version (EID=0x10, FID=0) -> expect 0x03000000
    addi(17, 0, 0x10), addi(16, 0, 0), 0x73,
    lui(5, 0x03000), bne(11, 5, 48),
    # 2. BASE get_impl_id (EID=0x10, FID=1) -> expect --sbi-impl-id=12
    addi(17, 0, 0x10), addi(16, 0, 1), 0x73,
    addi(5, 0, 12), bne(11, 5, 32),
    # 3. Custom plugin SBI 0x0A000042 FID 0: 6*7+0 == 42 -> print '*' (42) via DBCN write_byte
    lui(17, 0x0A000), addi(17, 17, 0x042), addi(16, 0, 0),
    addi(10, 0, 6), addi(11, 0, 7), addi(12, 0, 0), 0x73,
    addi(10, 11, 0), lui(17, 0x44424), addi(17, 17, 0x34E), addi(16, 0, 2), 0x73,
    # 4. SRST shutdown (exit 0) -> on failure jump lands after this with exit 9
    lui(17, 0x53525), addi(17, 17, 0x354), addi(16, 0, 0), addi(10, 0, 0), addi(11, 0, 0), 0x73,
    addi(10, 0, 9), 0x73,
]
open(sys.argv[1], "wb").write(b"".join(struct.pack("<I", w) for w in prog))
PYSBI
sout=$("$cli" --sbi-impl-id=12 --plugin "$tmp/cli_jit_ext.so" --jit-stats --supervisor --raw "$tmp/sbi_v3_cli.bin" 2>"$tmp/sbi_stats.txt")
[ "$sout" = "*" ] || { echo "CLI SBI v3.0 output mismatch: $sout" >&2; exit 1; }
grep -q "tier1_zero_exit=2 tier2_platform=3" "$tmp/sbi_stats.txt" || { echo "CLI SBI fastpath stat mismatch" >&2; cat "$tmp/sbi_stats.txt" >&2; exit 1; }
echo "CLI_SBI_V3_CONFORMANCE_OK"
make -s -C examples/soc_plugin_template test clean AEROVM_CLI="$(cd "$(dirname "$cli")" && pwd)/$(basename "$cli")"

# Wave-10 CLI regression checks:
# 1) `--virtio-fs .:host` + `--9p .:host9p` single-char path parsing & FORTIFY_SOURCE=3 realpath
# 2) `--kernel` transparent gzip decompression (.bin.gz)
# 3) 4-hart SMP interactive PTY `Ctrl-A x` clean exit from unbounded WFI
python3 - "$cli" "$tmp" << 'PYW10'
import gzip, os, pty, select, struct, subprocess, sys, time

cli, tmp = sys.argv[1], sys.argv[2]

# A. Gzipped RISC-V Linux Image header (`RSC\x05`) + `.:host` + `--9p .:host9p`
prog = [
    0x100002b7, # lui  x5, 0x10000 (UART 0x10000000)
    0x04700313, # addi x6, x0, 71 ('G')
    0x00628023, # sb   x6, 0(x5)
    0x535258b7, # lui  a7, 0x53525 (0x53525000)
    0x35488893, # addi a7, a7, 0x354 (SRST 0x53525354)
    0x00000813, # addi a6, x0, 0
    0x00000513, # addi a0, x0, 0 (shutdown)
    0x00000593, # addi a1, x0, 0
    0x00000073, # ecall
]
hdr = bytearray(64)
struct.pack_into("<I", hdr, 0x00, 0x0400006F)      # jal x0, +64
struct.pack_into("<Q", hdr, 0x08, 0x200000)        # text_offset = 2 MiB
struct.pack_into("<Q", hdr, 0x10, 4096)            # image_size
hdr[0x38:0x3C] = b"RSC\x05"                       # RISC-V Linux Image magic
gz_kern = os.path.join(tmp, "vmlinuz_mini.gz")
with gzip.open(gz_kern, "wb") as f:
    f.write(bytes(hdr) + b"".join(struct.pack("<I", w) for w in prog))

res = subprocess.run(
    [cli, "--no-interactive", "--harts", "2", "--supervisor",
     "--virtio-fs", ".:host", "--9p", ".:host9p", "--kernel", gz_kern],
    capture_output=True, text=True, timeout=10
)
assert res.returncode == 0 and res.stdout == "G", f"gzip kernel / .:host failed: rc={res.returncode} out={res.stdout!r} err={res.stderr!r}"

# B. 4-hart SMP unbounded WFI exited via PTY `Ctrl-A x` (`\x01x`)
wfi_prog = [
    0x100002b7, # lui  x5, 0x10000
    0x05700313, # addi x6, x0, 87 ('W')
    0x00628023, # sb   x6, 0(x5)
    0x10500073, # wfi
    0xffdff06f, # jal  x0, -4
]
wfi_bin = os.path.join(tmp, "wfi4.bin")
with open(wfi_bin, "wb") as f:
    f.write(bytes(hdr) + b"".join(struct.pack("<I", w) for w in wfi_prog))

mfd, sfd = pty.openpty()
proc = subprocess.Popen(
    [cli, "--harts", "4", "--max-steps", "0x7fffffffffffffff", "--supervisor", "--kernel", wfi_bin],
    stdin=sfd, stdout=sfd, stderr=sfd, close_fds=True
)
os.close(sfd)
buf = bytearray()
deadline = time.monotonic() + 5.0
while time.monotonic() < deadline:
    r, _, _ = select.select([mfd], [], [], 0.05)
    if r:
        chunk = os.read(mfd, 1024)
        if chunk:
            buf.extend(chunk)
            if b"W" in buf:
                break
assert b"W" in buf, f"Did not see 'W' from 4-hart WFI guest: {buf!r}"
time.sleep(0.05)
os.write(mfd, b"\x01x")
end = time.monotonic() + 3.0
while proc.poll() is None and time.monotonic() < end:
    r, _, _ = select.select([mfd], [], [], 0.05)
    if r:
        try:
            os.read(mfd, 1024)
        except OSError:
            break
os.close(mfd)
rc = proc.wait(timeout=2.0)
assert rc == 0, f"4-hart PTY Ctrl-A x expected rc=0, got {rc}"
PYW10
echo "CLI_WAVE10_DOT_FS_GZIP_SMP_EXIT_OK"

# Wave-13 CLI Regression: live in-process VM reboot loop (`SBI SRST COLD_REBOOT` -> Boot #2 -> `SBI SRST SHUTDOWN`)
# Boot #1 inspects writable PFlash at 0x20000000 (initial 0xFF), writes '1' to UART, programs 0x42 via CFI word-program (0x40),
# resets PFlash to read-array (0xFF), and invokes SBI SRST COLD_REBOOT (a0=1).
# CLI resets RAM/CPUs/devices in-process while preserving PFlash; Boot #2 reads 0x42 at 0x20000000, writes '2' to UART,
# and invokes SBI SRST SHUTDOWN (a0=0) -> stdout == "12", rc == 0!
python3 - "$cli" "$tmp" << 'PYW13'
import os, struct, subprocess, sys

cli, tmp = sys.argv[1], sys.argv[2]
pf_path = os.path.join(tmp, "reboot_state.pflash")
with open(pf_path, "wb") as f:
    f.write(b"\xff" * 4096)

prog = [
    0x100002b7, # 00: lui  t0, 0x10000      (UART 0x10000000)
    0x20000337, # 04: lui  t1, 0x20000      (PFlash0 0x20000000)
    0x00034383, # 08: lbu  t2, 0(t1)
    0x04200e13, # 0c: addi t3, x0, 0x42
    0x02ee0463, # 10: beq  t3, t2, +40 -> 0x38 (boot2_shutdown)
    # Boot #1: emit '1', CFI program byte 0x42 at 0(t1), return to read-array, then SRST COLD_REBOOT!
    0x03100393, # 14: addi t2, x0, 49 ('1')
    0x00728023, # 18: sb   t2, 0(t0)
    0x04000393, # 1c: addi t2, x0, 0x40     (CFI word/byte program cmd)
    0x00730023, # 20: sb   t2, 0(t1)
    0x01c30023, # 24: sb   t3, 0(t1)        (write 0x42)
    0x0ff00393, # 28: addi t2, x0, 0xff     (CFI read-array cmd)
    0x00730023, # 2c: sb   t2, 0(t1)
    0x535258b7, # 30: lui  a7, 0x53525
    0x35488893, # 34: addi a7, a7, 0x354    (SRST)  <-- wait: jump target below is 0x44!
]
# Let's compute exact branch offset cleanly:
prog = [
    0x100002b7, # 0x00: lui  t0, 0x10000 (UART)
    0x20000337, # 0x04: lui  t1, 0x20000 (PFlash0)
    0x00034383, # 0x08: lbu  t2, 0(t1)
    0x04200e13, # 0x0c: addi t3, x0, 0x42
    0x027e0c63, # 0x10: beq  t3(x28), t2(x7), +56 -> 0x48 (boot2)
    0x03100393, # 0x14: addi t2, x0, 49 ('1')
    0x00728023, # 0x18: sb   t2, 0(t0)
    0x04000393, # 0x1c: addi t2, x0, 0x40 (CFI program)
    0x00732023, # 0x20: sw   t2, 0(t1)
    0x01c32023, # 0x24: sw   t3, 0(t1)    (program 0x42)
    0x0ff00393, # 0x28: addi t2, x0, 0xff (CFI read-array)
    0x00732023, # 0x2c: sw   t2, 0(t1)
    0x535258b7, # 0x30: lui  a7, 0x53525
    0x35488893, # 0x34: addi a7, a7, 0x354 (SRST)
    0x00000813, # 0x38: addi a6, x0, 0
    0x00100513, # 0x3c: addi a0, x0, 1 (COLD_REBOOT)
    0x00000593, # 0x40: addi a1, x0, 0
    0x00000073, # 0x44: ecall
    # 0x48: boot2
    0x03200393, # 0x48: addi t2, x0, 50 ('2')
    0x00728023, # 0x4c: sb   t2, 0(t0)
    0x535258b7, # 0x50: lui  a7, 0x53525
    0x35488893, # 0x54: addi a7, a7, 0x354 (SRST)
    0x00000813, # 0x58: addi a6, x0, 0
    0x00000513, # 0x5c: addi a0, x0, 0 (SHUTDOWN)
    0x00000593, # 0x60: addi a1, x0, 0
    0x00000073, # 0x64: ecall
]
hdr = bytearray(64)
struct.pack_into("<I", hdr, 0x00, 0x0400006F)
struct.pack_into("<Q", hdr, 0x08, 0x200000)
struct.pack_into("<Q", hdr, 0x10, 4096)
hdr[0x38:0x3C] = b"RSC\x05"
reb_kern = os.path.join(tmp, "reboot_cycle.Image")
with open(reb_kern, "wb") as f:
    f.write(bytes(hdr) + b"".join(struct.pack("<I", w) for w in prog))

res = subprocess.run(
    [cli, "--no-interactive", "--harts", "4", "--pflash", pf_path, "--kernel", reb_kern, "--trace"],
    capture_output=True, text=True, timeout=10
)
assert res.returncode == 0 and res.stdout == "12", (
    f"CLI live reboot failed: rc={res.returncode} stdout={res.stdout!r} stderr={res.stderr!r}"
)
assert "resetting VM (cycle #1)" in res.stderr, f"Missing reboot trace message: {res.stderr!r}"
PYW13
echo "CLI_WAVE13_LIVE_REBOOT_CYCLE_OK"
echo "CLI_SMOKE_TEST_OK"
