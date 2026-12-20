# AeroRV

[简体中文](README_zh.md) | [Plugin SDK Guide](docs/PLUGIN_SDK_GUIDE.md) | [Submodule Integration](docs/SUBMODULE_INTEGRATION.md) | [Performance Notes](PERFORMANCE_NOTES.md)

**AeroRV** is a featherweight (`531 KiB – 1.27 MiB`), zero-dependency pure-C11 **RV64GCV + Svadu** cross-architecture JIT Virtual Machine Monitor (VMM) and ratified **RISC-V SBI v3.0** Supervisor Execution Environment (SEE).

It compiles in ~3 seconds with nothing beyond a standard C11 compiler and libc (`libc`, `libm`, `libpthread`, `libdl` — **zero** third-party libraries at compile time), boots unmodified Linux 6.12 to an interactive shell in **574 ms** (**4.57x** faster than `qemu-system-riscv64` TCG on x86-64), and ships with a complete daily-use QEMU replacement workflow: inbound TCP/UDP `hostfwd` & Linux `TAP` networking, zero-daemon in-process `VirtIO-FS` & `VirtIO-9P` host directory sharing, a `riscv:rv64` GDB Remote Serial Protocol stub, a built-in RFB 3.8 VNC server, dynamic runtime `dlopen` `SDL2` desktop window/audio output, and a zero-recompile `.dtb` / `.board` / `.so` SoC & JIT plugin SDK.

## Highlights

- **Cross-Architecture Native JIT (`x86-64` & `AArch64` + Apple Silicon `MAP_JIT`)**:
  - Full `RV64IMAFDCV` (`GCV`, `VLEN=128`) + `Zicsr`, `Zifencei`, `Zba/Zbb/Zbc/Zbs`, `Zicbom/Zicboz`, `Zicond`, `Sstc`, `Svpbmt`, and hardware `Svadu` (`PTE A/D` updating) across `Sv39/Sv48/Sv57`.
  - Superblock Pass-1 tracer, pluggable Pass-1.5 dataflow & macro-fusion pipeline, inline 1-branch SoftMMU TLB loop cache, SIMD RVV emission, and 16-idiom memory/crypto/string loop accelerators.
- **Ratified Two-Tier RISC-V SBI v3.0 (`0x03000000`) Built-In SEE**:
  - Boot Linux `Image` / `vmlinux` ELF64 directly in S-mode with zero external OpenSBI binary (`--kernel`), or run full M-mode firmware (`OpenSBI` / `RustSBI` / `TianoCore EDK II` dual-PFlash UEFI).
  - **99.996%** of Linux runtime SBI traps (`TIME`, `IPI`, `RFENCE`) execute on the zero-VM-exit Tier-1 fast path; full SBI v3.0 extensions (`BASE`, `TIME`, `IPI`, `RFENCE`, `HSM`, `SRST`, `PMU`, `DBCN`, `SUSP`, `CPPC`, `FWFT`, `DBTR`, `SSE`) + dynamic custom SBI EID plugin registration.
- **Daily-Use `qemu-system-riscv64` Workflow Parity (Zero Compile-Time Dependencies)**:
  - **Networking**: Built-in SLIRP-style user NAT + DHCP + DNS + inbound TCP/UDP port forwarding (`--hostfwd tcp::2222-:22`), plus raw L2 Linux `/dev/net/tun` `TAP` bridging (`--net-tap tap0`).
  - **Host Directory Passthrough**: Zero-daemon in-process **VirtIO-FS** (Device ID 26, FUSE 7.31, `mount -t virtiofs tag /mnt` without `virtiofsd` or root) and **VirtIO-9P** (`9P2000.L`, Device ID 9) with automatic FDT injection and path-traversal sandboxing.
  - **Source-Level GDB Debugging**: Built-in `riscv:rv64` GDB RSP server (`-s` / `--gdb :1234`, `-S` / `--freeze`) exporting XML target descriptions (GPRs, FP64 FPRs, privilege level, M/S CSRs), side-effect-free Sv39/48/57 virtual/physical memory R/W with JIT SMC cache invalidation, `Z0`/`Z1` breakpoints, exact 1-instruction single-stepping (`stepi`) with active JIT, async `Ctrl-C`, and multi-hart threads.
  - **Display, Input & Audio**: Zero-dependency built-in RFB 3.8 **VNC server** (`--vnc :0`) with dirty-rectangle streaming and X11 keysym/pointer forwarding to `VirtIO-Input`, plus optional runtime-`dlopen` **SDL2** native desktop window & 48 kHz stereo audio (`--display sdl`) covering `VirtIO-GPU`, `Bochs VGA`, and linear framebuffer.
- **Zero-Recompile Hardware & JIT Extensibility (`include/ocriscv_plugin.h`)**:
  - Instantiate custom SoC memory maps, CPUs, and MMIO peripherals directly from `.dtb` or `.board` manifests (`--board-dtb`, `-M`), and load external `.so`/`.dylib`/`.dll` plugins (`--plugin`) adding MMIO/DMA peripherals, custom instructions, custom CSRs, SBI extensions, and custom JIT optimization passes without recompiling AeroRV.

## 3-Second Build & Quickstart

```bash
# Build pure-C11 standalone VMM (requires only gcc/clang + standard libc)
make -j$(nproc)

# Run full test suite (Core API, SBI v3.0, Plugin SDK, QEMU-parity I/O, JIT differential parity)
make test
```

### Common Workflows (QEMU to AeroRV Cheat Sheet)

| Workflow | `AeroRV` Command | Notes |
| :--- | :--- | :--- |
| **Direct Linux Kernel + Rootfs + SSH Forward** | `./build/aerorv --kernel Image --drive rootfs.ext4 --virtio-net --hostfwd tcp::2222-:22` | Boots directly via built-in SBI v3.0 + auto-generated FDT v17 |
| **Zero-Daemon Host Folder Share (VirtIO-FS)** | `./build/aerorv --kernel Image --drive rootfs.ext4 --virtio-fs ./workspace:hostshare` | Inside guest: `mount -t virtiofs hostshare /mnt` (no `virtiofsd` needed) |
| **VirtIO-9P Host Folder Share (`9P2000.L`)** | `./build/aerorv --kernel Image --drive rootfs.ext4 --9p ./workspace:host9p,ro` | Inside guest: `mount -t 9p -o trans=virtio,ro host9p /mnt` |
| **GDB Kernel / Firmware Debugging** | `./build/aerorv --kernel vmlinux -s -S` | Connect via `riscv64-unknown-elf-gdb vmlinux -ex "target remote :1234"` |
| **Graphical Desktop over Built-In VNC** | `./build/aerorv --kernel Image --drive desktop.qcow2 --virtio-gpu --virtio-input --vnc :0` | Connect any VNC viewer to `127.0.0.1:5900` |
| **Native SDL2 Desktop + 48 kHz Audio** | `./build/aerorv --kernel Image --drive desktop.img --virtio-gpu --virtio-input --virtio-sound --display sdl` | Dynamically `dlopen`s system `libSDL2-2.0.so.0` at runtime |
| **M-Mode Firmware (RustSBI / OpenSBI / UEFI)** | `./build/aerorv --edk2 --pflash0 RISCV_VIRT_CODE.fd.gz --pflash1 RISCV_VIRT_VARS.fd` | Or load flat M-mode firmware at `0x80000000` via `--raw fw_jump.bin` |
| **Custom SoC via `.dtb` + `.so` Plugin** | `./build/aerorv --plugin ./my_soc.so --board-dtb ./my_board.dtb --kernel Image` | Zero VMM recompilation; see `examples/soc_plugin_template/` |

## Binary Footprint vs. `qemu-system-riscv64`

Measured on x86-64 Linux (`strip -s`, ~78.8k LoC pure C11, zero external shared libraries beyond glibc `libc`/`libm`/`libpthread`/`libdl`):

| Build Target | Command | Stripped Binary | Runtime Shared Libs | Size vs. QEMU (`14.57 MiB`) | Profile Scope |
| :--- | :--- | ---: | ---: | ---: | :--- |
| **Full QEMU-Parity (`-O3`)** | `make` | **1,303.2 KiB** (`1.27 MiB`) | 4 glibc libs (`0` 3rd-party) | **11.5x smaller** | All devices: VirtIO-Blk/Net/Console/FS/9P/GPU/Input/Sound/SCSI, PCIe, xHCI USB, HDA/AC97/SB16, VNC, `dlopen` SDL2, GDB RSP, H.264/Opus |
| **Full QEMU-Parity (`-Os`)** | `make full-size` | **703.2 KiB** | 4 glibc libs (`0` 3rd-party) | **21.2x smaller** | Identical 100% full device & GUI/VNC/GDB feature set, size-optimized |
| **Minimal Server VMM (`-O3`)** | `make minimal` | **963.1 KiB** | 4 glibc libs (`0` 3rd-party) | **15.5x smaller** | Headless Linux Server VMM (`-DOCRISCV_MINIMAL`): RV64GCV+Svadu JIT, SBI v3.0, VirtIO-Blk/Net/Console/FS/9P, `hostfwd`/TAP, GDB RSP, Plugins, Snapshots |
| **Tiny Server VMM (`-Os`)** | `make minimal-size` | **531.2 KiB** | 4 glibc libs (`0` 3rd-party) | **28.1x smaller** | Size-optimized Headless Linux Server VMM (`543,904` bytes) |
| `qemu-system-riscv64` | distro pkg | `14,922.4 KiB` (`14.57 MiB`) | 51 libs (`30.54 MiB`) + `113 KiB` OpenSBI | `1.0x` baseline | System baseline |

## Linux 6.12.120 Full-Stack Performance vs. QEMU TCG

4-round ABBA interleaved median on x86-64 (Intel Xeon Platinum 8481C, 1 hart, 256 MiB RAM, Linux 6.12.120-0-lts + ext4 VirtIO-Block rootfs + Python 3.12 + SQLite + OpenSSL/SHA-256):

| Workload Stage | `AeroRV` (`-O3`) | `qemu-system-riscv64` (TCG) | Speedup |
| :--- | ---: | ---: | ---: |
| **Linux 6.12 Boot to Shell (`BOOT_SHELL`)** | **574.00 ms** | `2,621.24 ms` | **4.57x faster** |
| **32 MiB VirtIO-Block Sync I/O (`DISK_32M`)** | **213.58 ms** | `1,388.50 ms` | **6.50x faster** |
| **Python 3.12 1M Loop (`PY_1M`)** | **570.86 ms** | `1,971.69 ms` | **3.45x faster** |
| **SQLite Transactional Queries (`SQLITE`)** | **181.21 ms** | `601.09 ms` | **3.32x faster** |
| **50x SHA-256 Hashing (`SHA256_50`)** | **789.88 ms** | `2,531.50 ms` | **3.20x faster** |
| **C FP64 Kernel (`C_FP64`)** | **145.58 ms** | `511.46 ms` | **3.51x faster** |
| **Total Boot + Userspace Suite (`TOTAL_STD`)** | **2,645.48 ms** | `9,942.99 ms` | **3.76x faster** |

## Repository Layout

```text
aerorv/
├── include/
│   ├── aerorv.h              # Umbrella C11 embedder & plugin header
│   ├── ocriscv.h             # Full VM, board, device, FDT, snapshot & debug C API
│   └── ocriscv_plugin.h      # Zero-recompile single-header SoC / SBI / JIT Plugin SDK
├── cli/
│   └── ocriscv-cli.c         # Standalone CLI frontend (builds `aerorv`)
├── src/
│   ├── core/                 # RV64GCV+Svadu CPU state, Sv39/48/57 MMU, SoftMMU & interpreter
│   ├── jit/                  # x86-64 & AArch64 native JIT, Pass-1/1.5 pipeline & loop idioms
│   ├── sbi/                  # Modular Two-Tier Ratified RISC-V SBI v3.0 SEE subsystem
│   ├── bus/                  # Per-VM O(log N) MMIO bus, PLIC, CLINT & PCIe ECAM host bridge
│   ├── boards/               # Built-in/manifest/DTB board loader, FDT v17 builder, UEFI & GDB RSP
│   ├── devices/              # VirtIO (Blk/Net/Console/FS/9P/GPU/Input/Sound/SCSI), PCI/xHCI/HDA, SoC
│   ├── backends/             # Disk formats (raw/qcow2/vhdx/vmdk/vdi/iso), NAT/hostfwd/TAP, VNC & SDL2
│   └── jni/                  # Optional JNI bridge (compiled only via `make jni` / submodule builds)
├── boards/                   # Declarative external board manifests (StarFive JH7110, SpacemiT K1)
├── examples/
│   └── soc_plugin_template/  # Out-of-tree single-header custom SoC + DTB plugin template
├── docs/
│   ├── PLUGIN_SDK_GUIDE.md   # Hardware & JIT Plugin SDK developer guide
│   └── SUBMODULE_INTEGRATION.md
└── tests/                    # Automated conformance tests (SBI v3.0, JIT parity, QEMU parity, plugins)
```

## Origin, Credits & License

**AeroRV** originated as the pure-C11 native execution engine inside [**`opencomputers-riscv`**](https://github.com/Lone-Air/opencomputers-riscv), created by [**Lone-Air**](https://github.com/Lone-Air), and was modularized and expanded into a standalone zero-dependency cross-architecture RISC-V VMM while retaining 100% drop-in Git Submodule compatibility (`make jni` / `make linux` / `make windows`) with the upstream Minecraft OpenComputers mod.

Released under the [MIT License](LICENSE) (`Copyright (c) 2026 Lone-Air and AeroRV contributors`).
