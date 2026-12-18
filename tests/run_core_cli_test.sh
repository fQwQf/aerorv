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
out2=$("$cli" --raw --base 0x80000000 --pflash "$tmp/pf.bin" --rtc --fwcfg --virtio-console --virtio-net --virtio-gpu --virtio-input --virtio-sound --virtio-scsi --scsi-drive "$tmp/raw.img" --oc-bridge --gfx --pci --bochs-display --xhci --ac97 --hda --sb16 "$tmp/smoke.bin")
allrc=$?
set -e
[ "$savrc" -eq 7 ] && [ "$loadrc" -eq 7 ] && [ "$allrc" -eq 7 ] || { echo "CLI snapshot/device rc: $savrc/$loadrc/$allrc" >&2; exit 1; }
printf '%s' "$out2" | grep -q '^CLI-OK$' || { echo "CLI all-device output mismatch: $out2" >&2; exit 1; }
# Verify the pure-C FDT builder path exposed by ocriscv-cli.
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
for needle in (b'riscv-virtio,ocriscv', b'riscv,cboz-block-size', b'pci@30000000', b'cpu@3', b'riscv,isa'):
    assert needle in b, needle
assert b'_zicboz' in b
print('CLI_DTB_TEST_OK')
PY
echo "CLI_SMOKE_TEST_OK"
