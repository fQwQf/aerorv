#!/bin/sh
# Cross-compile the real AArch64 JIT + native runtime for Apple Silicon (Mach-O arm64)
# using clang's arm64-apple-macos11 target and minimal system-header stubs, then
# verify that the MAP_JIT / pthread_jit_write_protect_np / sys_icache_invalidate /
# sysctlbyname code paths were actually emitted.
set -eu
cd "$(dirname "$0")/.."
CC=${MACOS_CC:-clang}
if ! command -v "$CC" >/dev/null 2>&1; then
    echo "SKIP: $CC not installed; skipping Mach-O arm64 cross-compile HAL check"
    exit 0
fi
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
res_inc="$("$CC" -print-resource-dir)/include"
INC_DIRS="-Iinclude -Isrc -Isrc/host -Isrc/vm -Isrc/guest/riscv64 -Isrc/guest/loongarch64 -Isrc/sbi -Isrc/bus -Isrc/boards -Isrc/devices/virtio -Isrc/devices/pci -Isrc/devices/soc -Isrc/devices/ipc -Isrc/backends"
COMMON="--target=arm64-apple-macos11 -O2 -std=c11 -ffreestanding -nostdinc -isystem tests/macos_stub_include -isystem $res_inc $INC_DIRS"
# shellcheck disable=SC2086
"$CC" $COMMON -c src/aerovm_jit.c -o "$tmp/jit.o"
# shellcheck disable=SC2086
"$CC" $COMMON -c src/aerovm_core.c -o "$tmp/native.o"

cc_path=$(readlink -f "$(command -v "$CC")")
cc_dir=$(dirname "$cc_path")
OBJDUMP=$(command -v llvm-objdump || true)
NM=$(command -v llvm-nm || true)
if [ -z "$NM" ] && [ -x "$cc_dir/llvm-nm" ]; then NM="$cc_dir/llvm-nm"; fi
if [ -z "$OBJDUMP" ] && [ -x "$cc_dir/llvm-objdump" ]; then OBJDUMP="$cc_dir/llvm-objdump"; fi
[ -n "$NM" ] && [ -n "$OBJDUMP" ] || { echo "SKIP: llvm-nm/llvm-objdump not installed" >&2; exit 0; }

"$OBJDUMP" -f "$tmp/jit.o" 2>/dev/null | grep -q 'file format mach-o arm64' || { echo "jit.o is not Mach-O arm64" >&2; exit 1; }
"$OBJDUMP" -f "$tmp/native.o" 2>/dev/null | grep -q 'file format mach-o arm64' || { echo "native.o is not Mach-O arm64" >&2; exit 1; }
"$NM" -u "$tmp/jit.o" > "$tmp/jit.undef"
"$NM" -u "$tmp/native.o" > "$tmp/native.undef"
grep -qE '(^|[[:space:]])_mmap$' "$tmp/jit.undef"
grep -qE '(^|[[:space:]])_pthread_jit_write_protect_np$' "$tmp/jit.undef"
grep -qE '(^|[[:space:]])_sys_icache_invalidate$' "$tmp/jit.undef"
if grep -qE '(^|[[:space:]])_memfd_create$' "$tmp/jit.undef"; then
    echo "ERROR: Linux memfd_create path emitted for macOS target" >&2
    exit 1
fi
grep -qE '(^|[[:space:]])_sysctlbyname$' "$tmp/native.undef"
"$NM" --defined-only "$tmp/native.o" | grep -qE '(^|[[:space:]])_rv64_host_has_sha2$'
echo "MACOS_HAL_CROSS_COMPILE_OK (Mach-O arm64: MAP_JIT + W^X + icache + SHA2 detect)"
