# AeroVM

[简体中文](README_zh.md) | [Plugin SDK Guide](docs/PLUGIN_SDK_GUIDE.md) | [Performance Notes](PERFORMANCE_NOTES.md)

**AeroVM** is a featherweight (`763.3 KiB – 1.48 MiB`), zero-dependency pure-C11 **Multi-ISA (`RISC-V RV64GCV+Svadu` & `LoongArch64 LA64 v1.10`)** cross-architecture JIT Virtual Machine Monitor (VMM) and ratified **RISC-V SBI v3.0** Supervisor Execution Environment (SEE).

It compiles in ~3 seconds with nothing beyond a standard C11 compiler and libc (`libc`, `libm`, `libpthread`, `libdl` — **zero** third-party libraries at compile time), boots unmodified RV64 Linux 6.12 to an interactive shell in **~580 ms** (**>4x** faster than `qemu-system-riscv64` TCG on x86-64) with **0.0% multi-ISA overhead**, natively JIT-compiles both **RISC-V 64** and **LoongArch64** guests into host `x86-64` / `AArch64` machine code, and ships with a complete daily-use QEMU replacement suite in a single self-contained binary.

## Highlights

- **Zero-Overhead Multi-ISA Architecture (`RISC-V 64` & `LoongArch64`)**:
  - **RISC-V (`--arch riscv64`)**: Full `RV64IMAFDCV` (`GCV`, `VLEN=128`) + `Zicsr`, `Zifencei`, `Zba/Zbb/Zbc/Zbs`, `Zicbom/Zicboz`, `Zicond`, `Sstc`, `Svpbmt`, and hardware `Svadu` across `Sv39/Sv48/Sv57`, paired with a Two-Tier ratified **RISC-V SBI v3.0 (`0x03000000`)** built-in SEE (**99.996%** zero-VM-exit Tier-1 hit rate).
  - **LoongArch64 (`--arch loongarch64`, auto-detected from `EM_LOONGARCH` ELF64 & `0x6264` PE/EFI `Image`)**: Full `LA64` v1.10 user & privileged architecture (`PLV0..PLV3`, 32 GPRs, 32 FPRs, `$fcc0..$fcc7`, `CRMD..DMW0..3`, `CPUCFG`, `IOCSR` SMP IPI/mailbox, 10 MHz Stable Counter & countdown timer IRQ 11), `DMW` + 64-entry unified `MTLB` + `PWCL`/`PWCH` multi-level `PGDL`/`PGDH` HPTW + software `TLBRENTRY`/`LDDIR`/`LDPTE`/`TLBFILL` refill, New-World UEFI (`DEVICE_TREE_GUID` + `LINUX_EFI_MEMMAP_GUID`) & FDT Linux boot, and Pass-1 native host JIT lowering.
  - **Zero Cross-ISA Penalty**: `aerovm_cpu_t` preserves 100% of RV64 hot-field offsets unchanged; both ISAs share AeroVM's 1-branch 4-context 3-bank SoftMMU, lock-free 64 KiB sparse RAM, Pass-1.5 Super-Ops, direct TB chaining, and native `x86-64` / `AArch64` (`MAP_JIT`) codegen backends with zero per-instruction ISA branches.
- **Daily-Use QEMU Workflow Parity (Zero Compile-Time Dependencies)**:
  - **Networking**: Built-in user-mode NAT/DHCP/DNS + inbound TCP/UDP port forwarding (`--hostfwd tcp::2222-:22`) and Linux `/dev/net/tun` L2 `TAP` bridging (`--net-tap tap0`).
  - **Host Directory Passthrough**: Zero-daemon in-process **VirtIO-FS** (FUSE 7.31, `mount -t virtiofs tag /mnt` without `virtiofsd` or root) and **VirtIO-9P** (`9P2000.L`) with path-traversal sandboxing.
  - **Multi-ISA Source-Level GDB Debugging**: Built-in GDB RSP server (`-s` / `--gdb :1234`, `-S`) serving `<architecture>riscv:rv64</architecture>` or `<architecture>loongarch64</architecture>` XML target descriptions automatically, breakpoints, SMC-safe memory R/W, and exact 1-instruction `stepi` with active JIT.
  - **Display, Input & Audio**: Built-in RFB 3.8 **VNC server** (`--vnc :0`) and dynamic runtime-`dlopen` **SDL2** desktop window & 48 kHz stereo audio (`--display sdl`).
- **Zero-Recompile Hardware & JIT Plugin SDK (`include/aerovm_plugin.h`)**:
  - Instantiate custom boards from `.dtb` or `.board` manifests (`-M boards/loongson-3a5000.board`, `-M boards/starfive-jh7110.board`, `--board-dtb`) and load `.so`/`.dylib`/`.dll` plugins (`--plugin`) without recompiling AeroVM.

## Build & Quickstart

```bash
# Build pure-C11 standalone multi-ISA VMM (requires only gcc/clang + standard libc)
make -j$(nproc)

# Run full RISC-V + LoongArch64 conformance, JIT differential parity & QEMU-parity test suites
make test
```

### Multi-ISA Workflows

| Workflow | `AeroVM` Command | Notes |
| :--- | :--- | :--- |
| **Auto-Detected RV64 or LA64 ELF / Kernel** | `./build/aerovm --kernel vmlinux --drive rootfs.ext4` | Auto-detects `EM_RISCV (243)`, `EM_LOONGARCH (258)`, RV64 `Image`, and LA64 `0x6264` EFI `Image` |
| **Loongson-3A5000 Board + VirtIO-FS** | `./build/aerovm -M boards/loongson-3a5000.board --kernel vmlinux.efi --virtio-fs ./src:hostshare` | Boots 4-core LA64 New-World Linux with UEFI System Table + FDT v17 |
| **RV64 Linux + SSH Forward + VNC** | `./build/aerovm --kernel Image --drive rootfs.ext4 --virtio-net --hostfwd tcp::2222-:22 --fb 1024x768 --vnc :0` | Connect via `ssh -p 2222 root@127.0.0.1` and VNC `:5900` |
| **GDB Remote Debugging (RV64 or LA64)** | `./build/aerovm --kernel vmlinux -s -S` | Automatically serves `riscv:rv64` or `loongarch64` GDB XML target |
| **Custom SoC via `.dtb` + `.so` Plugin** | `./build/aerovm --plugin ./my_soc.so --board-dtb ./my_board.dtb --kernel Image` | Zero VMM recompilation; see `examples/soc_plugin_template/` |

## Binary Footprint (Single Multi-ISA Binary vs. QEMU)

Measured on x86-64 Linux (`strip -s`, zero external shared libraries beyond glibc `libc`/`libm`/`libpthread`/`libdl`; each single `aerovm*` binary includes **both** `RISC-V 64` and `LoongArch64`):

| Build Target | Command | Stripped Multi-ISA Binary | LA64 Delta vs. Single-ISA | Size vs. Single `qemu-system-riscv64` (`14.57 MiB`) | Profile Scope |
| :--- | :--- | ---: | ---: | ---: | :--- |
| **Full QEMU-Parity (`-O3`)** | `make` | **1,515.3 KiB** (`1.48 MiB`) | `+140.0 KiB` | **9.8x smaller** (`18.9x` vs RV64+LA64 QEMU pair) | RV64 + LA64 JIT, all VirtIO/PCIe/xHCI/Audio/GPU devices, VNC, `dlopen` SDL2, GDB RSP, H.264/Opus |
| **Full QEMU-Parity (`-Os`)** | `make full-size` | **943.3 KiB** | `+96.0 KiB` | **15.8x smaller** (`30.3x` vs RV64+LA64 QEMU pair) | Identical 100% full multi-ISA & GUI/VNC/GDB feature set, size-optimized (`965,936` bytes) |
| **Minimal Server VMM (`-O3`)** | `make minimal` | **1,255.3 KiB** (`1.23 MiB`) | `+140.0 KiB` | **11.9x smaller** (`22.8x` vs RV64+LA64 QEMU pair) | Headless Multi-ISA Server VMM (`-DAEROVM_MINIMAL`): RV64 + LA64 JIT, SBI v3.0, VirtIO-Blk/Net/Console/FS/9P, `hostfwd`/TAP, GDB RSP, Plugins, Snapshots |
| **Tiny Server VMM (`-Os`)** | `make minimal-size` | **763.3 KiB** | `+92.0 KiB` | **19.5x smaller** (`37.5x` vs RV64+LA64 QEMU pair) | Size-optimized Headless Multi-ISA Server VMM (`781,600` bytes) |

## Repository Layout

```text
aerovm/
├── include/
│   ├── aerovm.h              # Full Multi-ISA VM, board, device, FDT, snapshot & debug C11 API
│   └── aerovm_plugin.h       # Zero-recompile single-header SoC / SBI / JIT Plugin SDK
├── cli/
│   └── aerovm-cli.c          # Standalone CLI frontend (builds `aerovm`)
├── src/
│   ├── host/                 # Layer 0: Portable OS/compiler, cacheline, atomic, clock & bit/float primitives
│   ├── vm/                   # Layer 1: ISA-agnostic 1-branch SoftMMU, SMP QSBR/SMC/RFENCE, sparse RAM & snapshots
│   ├── guest/riscv64/        # Layer 2: Symmetric RV64GCV + Sv39/48/57 + Privileged M/S/U guest frontend
│   ├── guest/loongarch64/    # Layer 2: Symmetric LA64 v1.10 + DMW/STLB/MTLB/HPTW + Pass-1 JIT guest frontend
│   ├── jit/                  # x86-64 & AArch64 native JIT backends, Pass-1.5 Super-Ops & loop idioms
│   ├── sbi/                  # Modular Two-Tier Ratified RISC-V SBI v3.0 SEE subsystem
│   ├── bus/                  # Per-VM O(log N) MMIO bus, PLIC, CLINT & PCIe ECAM host bridge
│   ├── boards/               # Built-in/manifest/DTB board loader, RV64/LA64 FDT builder, UEFI/EFI & GDB RSP
│   ├── devices/              # VirtIO (Blk/Net/Console/FS/9P/GPU/Input/Sound/SCSI), PCI/xHCI/HDA, SoC, IPC
│   └── backends/             # Disk formats (raw/qcow2/vhdx/vmdk/vdi/iso), NAT/hostfwd/TAP, VNC & SDL2
├── boards/                   # External board manifests (Loongson-3A5000, StarFive JH7110, SpacemiT K1)
├── examples/
│   └── soc_plugin_template/  # Out-of-tree single-header custom SoC + DTB plugin template
└── tests/                    # Automated conformance tests (RV64, LoongArch64, SBI v3.0, JIT parity, QEMU parity)
```

## Origin, Credits & License

**AeroVM** originated from the pure-C11 native execution engine initially developed inside [**`opencomputers-riscv`**](https://github.com/Lone-Air/opencomputers-riscv), created by [**Lone-Air**](https://github.com/Lone-Air), and evolved into a standalone, zero-dependency multi-architecture (`RISC-V` & `LoongArch64`) JIT VMM preserving the full dual-author Git commit lineage.

Released under the [MIT License](LICENSE) (`Copyright (c) 2026 Lone-Air and AeroVM contributors`).

### Graphical Desktop Quickstart & Clean Exit Shortcuts

- **One-click XFCE4 Desktop Image**: Run `python3 tools/build_desktop_vm.py` to build an Alpine Linux 3.21 XFCE4 graphical image under `gui_vm/`, then launch with `--fb 1280x800 --display sdl` (or `--vnc :0`).
- **Clean Exit Paths**: Run `poweroff` inside the guest; click the SDL2 window close button `[X]` or press **`Ctrl+Alt+Q`**; or press **`Ctrl-A x`** (`Ctrl-A h` for help), **`Ctrl-]`**, or **`3x Ctrl-C`** (within 1s) in the terminal.
