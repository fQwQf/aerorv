# JIT optimization scope and measurements

This change set keeps only optimizations with measured positive results on the
available Linux AArch64 host and a real Linux x86_64 host (AMD Ryzen 7 7840H);
x86-64 changes are also verified under `qemu-x86_64`.

## Landed

## Non-Intrusive Headless Linux Server VMM Profile (`-DOCRISCV_MINIMAL`, `0014`)

Optional size-trimmed server VMM targets (`make minimal` & `make minimal-size`, `0014`):
- **Zero Impact on Default Full Build**: `make all`, `make core`, `make cli`, `make test-core`,
  `make test-jit`, and `make check-macos-hal` remain 100% unchanged (`ocriscv-cli` stripped =
  `1,260,576` B / `1,231.0 KiB`, `libocriscv.so` stripped = `1,602,888` B / `1,565.3 KiB`).
- **Clean Peripheral & Codec Pruning (`MINIMAL_PLATFORM_SRC` + `-DOCRISCV_MINIMAL`)**:
  - Excludes 25 optional multimedia/GUI/PCI/audio/OC source & header files (`19,435` SLOC):
    built-in H.264 & Opus codecs (`ocriscv_h264.c`, `ocriscv_opus.c`, `h264_neon.h`), OpenComputers
    bridge/GUI (`devices/oc/*`), PCIe/USB/Bochs/AC97/HDA (`bus/ocriscv_pci.c`, `devices/pci/*`),
    desktop VirtIO (`virtio_gpu`, `virtio_input`, `virtio_sound`, `virtio_scsi`), `framebuffer`,
    `sb16`, `audio_channel`, and `optical_archive`; also replaces the 64 KiB `.rodata` zero page in
    `snap_page_is_zero` under `OCRISCV_MINIMAL` with an alignment-safe 64-bit word scan.
  - Preserves 100% of headless Linux Server VMM capabilities (`81` C/H files, `45,121` SLOC):
    full `RV64IMAFDCV` + `Zba/Zbb/Zbs/Zicond/Zicbom/Zicboz` CPU + `Sv39/48/57` + hardware `Svadu`,
    full Native Host JIT (`x86_64`/`AArch64` + 9 Pass-1.5 passes + 5 idioms + dynamic backend ABI),
    full Two-Tier ratified RISC-V SBI v3.0, PLIC, CLINT, 16550A UART, Goldfish RTC, Syscon, `fw_cfg`,
    Dual PFlash (EDK II UEFI), SoC DMA, `VirtIO-Block` (`raw`/`QCOW2`/`VHDX`/`VMDK`/`VDI`/`ISO9660`/`GPT`/`zlib`),
    `VirtIO-Net` (user-mode TCP/IP stack), `VirtIO-Console`, FDT v17 builder/parser, `.board`/`.dtb`
    auto-discovery, `.so`/`.dll` plugin SDK, and VM snapshot save/load.
- **Measured x86-64 Binary Footprint & Linux 6.12.120 Benchmark Parity**:
  - `make minimal` (`-O3`, contiguous core/JIT `.text` + `--gc-sections` on platform TUs):
    `ocriscv-cli-minimal` = `962,648` B raw / `916,448` B stripped (`895.0 KiB` / `0.87 MiB`, `-27.3%`);
    `libocriscv-minimal.so` = `987,400` B stripped (`964.3 KiB`, `-38.4%`); 4-round ABBA Linux 6.12
    `ALL_BENCH` = `-1.15%` faster than Full (`3042.20 ms` vs `3077.51 ms`), clean `-j4` build `15.67 s`.
  - `make minimal-size` (`-Os -ffunction-sections -fdata-sections -fno-unwind-tables` + `-Wl,--gc-sections`):
    `ocriscv-cli-tiny` = `552,128` B raw / `498,672` B stripped (`487.0 KiB` / `0.48 MiB`, `-60.4%`,
    **`30.6x` smaller** than `qemu-system-riscv64`'s `14,922.4 KiB`); `libocriscv-tiny.so` = `540,944` B
    stripped (`528.3 KiB`, `-66.3%`); steady-state JIT compute on Linux 6.12 (`PY_1M`, `SHA256_50`,
    `DISK_32M`, `C_INT_MEM`, `C_FP64`) matches `-O3` within `-3.1%..+0.0%` (`ALL_BENCH` `+3.09%`),
    clean `-j4` build `10.65 s`.

## Modular Two-Tier Pure-C11 RISC-V SBI v3.0 Subsystem & Hardware Svadu Fast-Path (`0013`)

Architecture & ratified RISC-V SBI v3.0 compliance (`0013`):
- **Eliminated 3-Way SBI Fragmentation into Dedicated `native/src/sbi/` Subsystem**: Replaced the
  215-line monolithic SBI block in `native/src/boards/ocriscv_control.c` and partial C fast-path in
  `native/src/core/core_jit_helpers.h` with a cohesive two-tier pure-C11 architecture:
  - `native/src/sbi/sbi_spec.h`: Ratified RISC-V SBI v3.0 (`0x03000000`) constants, all 15 standard
    error codes (`0..-14`), and per-hart `rv64_sbi_hart_state_t` appended at the tail of `rv64_cpu_t`
    (preserving all hot JIT offsets).
  - `native/src/sbi/sbi_fastpath.h`: Unified **Tier-1 Hart-Local Zero-VM-Exit** inline fast-path
    (`rv64_sbi_try_fast_ecall`) shared identically by Native Host JIT (`x86_64` / `aarch64`) and
    Pure-C Interpreter (`run_slice_internal`). Services `BASE (0x10, FID 0..6)`, `TIME (0x54494D45)`,
    `Legacy SET_TIMER (0x00)` & `CLEAR_IPI (0x03)` (preserving `a1`), `PMU (0x00504D55, FID 0..8 incl.
    4 KiB snapshot shmem & SBI v3.0 batch sbi_pmu_event_get_info)`, `FWFT (0x46574654, FID 0..1:
    MISALIGNED_EXC_DELEG, hardware Svadu PTE_AD_HW_UPDATING, and LOCK)`, and `STA (0x00535441, 64B
    aligned struct sbi_sta_struct)` completely in-place without VM-exit loop unwinds, MTTCG mutex
    acquisitions, or JNI transitions.
  - `native/src/sbi/ocriscv_sbi.h` & `ocriscv_sbi.c`: Decoupled **Tier-2 Platform/Cross-Hart**
    dispatcher via `ocriscv_sbi_platform_ops_t` covering `sPI`, `RFNC (FID 0..6)`, `HSM (FID 0..3 incl.
    retentive & non-retentive suspend preserving FWFT state/locks)`, `SRST`, `DBCN (FID 0..2 across
    DDR RAM, SRAM, BootROM & PFlash)`, `SUSP (SUSPEND_TO_RAM)`, Legacy `0x00..0x0F`, and dynamic
    plugin custom SBI extensions (`host->register_sbi_extension` / `ocriscv_register_sbi_extension`).
- **Hardware `Svadu` (`PTE_AD_HW_UPDATING`) & Conformance Bug Fixes**:
  - Wired `ctx->sbi.fwft_pte_ad_hw` into `mmu_walk_paged` slow path (`native/src/core/core_mmu.h`,
    zero cost on TLB/SoftMMU hit) to atomically update leaf `PTE.A` / `PTE.D` bits in physical RAM.
  - Fixed RV64 `DBCN` `a1 | (a2 << 32)` address corruption, Legacy `a1` clobbering, `hart_mask == 0`
    & `hart_mask_base == 0` edge cases, non-retentive resume `a0`/`a1` preservation, and standalone
    console input ring premature draining.
  - Added `"sbi_v3"` VM snapshot codec, `--supervisor` & `--sbi-impl-id` CLI flags, and `sbi_v3_conformance_test.c`
    verified across x86-64, `qemu-aarch64`, freestanding Clang RV64GC S-mode ELF, and Linux 6.12.120-0-lts
    (`dmesg`: `SBI specification v3.0 detected`, `TIME`, `IPI`, `RFNC`, `SRST`, `DBCN`, `HSM`, `SUSP`,
    `riscv-pmu-sbi: 8 firmware and 3 hardware counters`, `SBI PMU snapshot detected`; `24,969 / 24,970`
    = `99.996%` runtime SBI calls serviced in Tier-1 Zero-VM-Exit fast-path).
- **6-Round ABBA Head-to-Head Medians (`Commit 12 [7c46c83]` -> `Commit 13 [Modular SBI v3.0]`, 6-0 sweep)**:
  - `BOOT_SHELL` 568.54 ms -> 544.91 ms (-4.16%), `PY_20K` 320.38 ms -> 294.20 ms (-8.17%),
    `PY_1M` 532.48 ms -> 519.29 ms (-2.48%), `SQLITE` 191.68 ms -> 173.62 ms (-9.42%),
    `SHA256_50` 804.95 ms -> 784.12 ms (-2.59%), `DISK_32M` 213.46 ms -> 208.55 ms (-2.30%),
    `C_INT_MEM` 197.22 ms -> 191.43 ms (-2.94%), `TOTAL_STD` 2642.67 ms -> 2542.51 ms (-3.79%),
    `ALL_BENCH` 2972.13 ms -> 2871.02 ms (-3.40%).

## Zero-Overhead Pluggable JIT Pipeline, Unified Rewritable Micro-IR & Dynamic Host Backend ABI (`0012`)

Architecture & software-engineering separation (`0012`):
- **Unified In-Place Rewritable Micro-IR (`ocriscv_jit_superop_t` + `state[]`)**: Replaced 6 disjoint
  parallel Super-Op side arrays (`rot[]`, `notf[]`, `af[]`, `bf[]`, `extf[]`, `madd[]`) and triangular
  cross-pass pointer arguments (`rot_view`, `not_view`, `af_view`, `bf_view`) with a single 1-byte
  per-instruction state array (`NORMAL=0`, `DEAD_SKIP=1`, `LIVE_TEMP=2`, `SUPEROP_HEAD=3`) and a
  unified 16-byte `ocriscv_jit_superop_t sop[]` slot (`ROR`, `NOT_LOGIC`, `ADDR_ZEXT`, `BITFIELD_EXT`,
  `WIDTH_EXT`, `INT_MADD`, `ALU_IMM32`), allocated once per hart in L1-hot `jit->scratch_plan` (zero
  `6.7 KiB` per-TB stack frame probing and zero `sop[]` `memset`).
- **Trait-Gated Pluggable Pass-1.5 Pipeline (`native/src/jit/passes/`)**: Split monolithic
  `jit_opt_common.h` into 9 self-contained pass headers (`pass_s32_domain.h` [100],
  `pass_upper32_elision.h` [110], `pass_fuse_rotate.h` [200], `pass_fuse_not_logic.h` [210],
  `pass_fuse_scaled_addr.h` [220], `pass_fuse_bitfield.h` [230], `pass_fuse_width_ext.h` [240],
  `pass_fuse_int_madd.h` [250], `pass_load_burst.h` [300]) orchestrated by `jit_pass_manager.h`.
  `tb_traits` and `load_clobber_mask` are computed inline inside Pass-1's existing GPR/FPR scoring
  loop (removing an extra `O(count)` TB scan), while an adaptive devirtualized fast-path
  (`g_jit_passes_default_fastpath`) inlines and constant-folds the default pipeline with zero
  indirect calls and transparently switches to dynamic phase-sorted dispatch whenever CLI flags
  (`--jit-disable-pass`, `--jit-only-passes`) or external `.so`/`.dll` plugins (`host->register_jit_opt_pass`)
  customize passes.
- **Pluggable TB Loop & Macro-Idiom Registry (`native/src/jit/jit_idiom_registry.h`)**: Unified
  dual-backend prologue idiom recognition (`sha256-rounds`, `sha256-schedule`, `sha256-loadswap`,
  `batch-mem-loop`, `batch-byte-scan`) with 1-branch non-loop gating, CLI `--jit-list-idioms` /
  `--jit-disable-idiom` / `--jit-enable-idiom`, and external plugin idiom registration
  (`host->register_jit_idiom`, `host->jit_cpu_regs`, `host->jit_cpu_translate_ram`).
- **OS Executable-Memory HAL & Dynamic Host JIT Backend Plugin ABI (`native/src/jit/jit_os_mem.h` +
  `ocriscv_jit_backend_t`)**: Isolated Win32 `VirtualAlloc`, macOS Apple Silicon `MAP_JIT` + W^X
  `pthread_jit_write_protect_np` + `sys_icache_invalidate`, Linux AArch64 dual `memfd` RW/RX aliases,
  and POSIX `mmap` into `jit_os_mem.h`, and exposed `ocriscv_jit_backend_t` + `ocriscv_jit_core_abi_t`
  (`--jit-list-backends`, `--jit-backend=NAME|PATH.so[:NAME]`, `host->register_jit_backend`) with
  direct devirtualized calls on built-in backends and zero `rv64_jit_run` hot-path overhead.
- **Verification & Empirical Zero-Regression Benchmarks**:
  - Added standalone zero-link `native/tests/sample_jit_ext_plugin.c` (implementing `ext-fold-alu-imm`
    at phase 205, `ext-xor32-reduce-loop` across 4 KiB page boundaries, and dual-ISA x86-64/AArch64
    native-codegen backend `mini-native-jit`) and `native/tests/pluggable_jit_test.c` (pass-subset
    differential parity across all 9 passes individually, `"none"`, `"all"`, and random subsets),
    verified on both `x86-64` and `qemu-aarch64`, alongside `MACOS_HAL_CROSS_COMPILE_OK` and 275 JNI symbols.
  - Real Linux workload `--jit-stats` telemetry (`78,323` compiled TBs, `6,253,096,490` JIT steps):
    `upper32-elision` 21,862 invocations / 10,267 hits; `coalesce-load-burst` 42,057 invocations /
    26,627 hits; `fuse-width-ext` 9,680 / 3,179 hits; `fuse-bitfield` 18,895 / 778 hits;
    `fuse-scaled-addr` 9,680 / 319 hits; `fuse-rotate` 9,680 / 217 hits; `fuse-not-logic` 966 /
    193 hits; `batch-byte-scan` 7 loop matches.
  - 6-round ABBA head-to-head medians (`Commit 11 [aa8b612 Monolithic JIT]` -> `Commit 12 [Pluggable JIT]`):
    `BOOT_SHELL` 709.82 ms -> 607.19 ms (-14.46%; steady-state Rounds 4-6: 631.90 ms -> 602.90 ms, -4.59%),
    `SHA256_1` 22.35 ms -> 20.30 ms (-9.16%), `PY_20K` 366.48 ms -> 336.99 ms (-8.05%),
    `SQLITE` 213.56 ms -> 203.18 ms (-4.86%), `DISK_32M` 235.88 ms -> 227.24 ms (-3.66%),
    `C_INT_MEM` 214.63 ms -> 213.62 ms (-0.47%), `C_FP64` 159.45 ms -> 157.45 ms (-1.26%),
    `TOTAL_STD` 3052.56 ms -> 2861.02 ms (-6.27%), `ALL_BENCH` 3425.17 ms -> 3231.58 ms (-5.65%).
  - 6-round 3-way Latin-square medians (`1940c06` baseline -> `Commit 12` vs `QEMU 7.2.22`):
    `SHA256_1` 23.47 ms -> 20.37 ms (-13.21%, 2.46x QEMU), `PY_1M` 672.91 ms -> 585.62 ms
    (-12.97%, 3.09x QEMU), `SHA256_50` 1029.71 ms -> 870.42 ms (-15.47%, 2.62x QEMU),
    `DISK_32M` 240.45 ms -> 227.31 ms (-5.47%, 5.31x QEMU), `C_INT_MEM` 273.05 ms -> 215.55 ms
    (-21.06%, 1.28x QEMU), `C_FP64` 366.55 ms -> 160.35 ms (-56.25%, 2.99x QEMU),
    `ALL_BENCH` 3735.45 ms -> 3268.86 ms (-12.49%, 2.94x QEMU).

## Zero-Recompile Open-Closed Extensibility (`0010`)

Architecture & runtime extension surfaces (`0010`):
- Single-header ABI-versioned (`OCRISCV_PLUGIN_ABI_VERSION = 1`) dynamic plugin SDK
  (`native/include/ocriscv_plugin.h`) loaded via `dlopen`/`dlsym` on POSIX and
  `LoadLibraryA`/`GetProcAddress` on Win32 (`ocriscv_plugin_load`, `ocriscv_plugin_load_dir`,
  CLI `--plugin PATH[:ARGS]`, `--plugin-dir DIR`, and `OCRISCV_PLUGIN_PATH`). Plugins compile as
  standalone C11 shared libraries with zero link dependency on `libocriscv` and interact strictly
  through the `const ocriscv_host_api_t *host` vtable (registering `compatible` device driver
  factories, board presets, CPU ISA profiles, machine-init hooks, custom `0x0B/0x2B/0x5B/0x7B`
  instruction handlers, custom CSR handlers, owned MMIO peripherals, auxiliary physical memory
  regions, DMA physical memory accesses, PLIC IRQ levels, and FDT node property readers/writers).
- Runtime dynamic registries (`ocriscv_register_cpu_profile`, `ocriscv_register_board`,
  `ocriscv_register_driver`, `ocriscv_register_machine_init`) plus declarative `.board` manifest
  files (`ocriscv_load_board_manifest`, `ocriscv_load_board_file`, `ocriscv_load_board_dir`,
  external presets `native/boards/starfive-jh7110.board` and `native/boards/spacemit-k1.board`,
  direct `-M path/to/custom.board`, and lazy `OCRISCV_BOARD_PATH` / `boards/` auto-discovery that
  adds zero filesystem syscalls on built-in `-M virt` lookups).
- Bounds-checked FDT v17 `.dtb` reverse machine builder (`ocriscv_fdt_inspect_dtb`,
  `ocriscv_machine_apply_dtb_topology`, `ocriscv_machine_apply_dtb_devices`,
  `ocriscv_create_from_dtb`, CLI `--board-dtb PATH` and `-M foo.dtb`): parses hierarchical parent
  `#address-cells`/`#size-cells`, `/cpus/cpu@*` (`riscv,isa` with unknown vendor/hint token
  tolerance, `riscv,isa-extensions`, `mmu-type`), `/memory@*`, `mmio-sram`, `mtd-rom`, `/chosen`
  `bootargs`, `interrupts`/`interrupts-extended`, and NUL-separated `compatible` stringlists to
  instantiate multi-hart heterogeneous cores, RAM/SRAM/BootROM regions, and built-in or
  plugin-supplied `/soc` peripherals directly from a compiled Linux `.dtb` without recompiling.
- Zero hot-path performance tax verification (`ocriscv_jit.c`, `native/src/jit/**`,
  `core_softmmu.h`, `core_mmu.h`, `execute_insn32`, and `bus_find_device_locked` untouched):
  - 6-round ABBA head-to-head medians (`Commit 9 [555ec3c]` -> `Commit 10 [Zero-Recompile OCP]`):
    `SHA256_1` 18.42 ms -> 18.46 ms (+0.19%), `PY_1M` 552.25 ms -> 555.46 ms (+0.58%),
    `SQLITE` 195.02 ms -> 192.35 ms (-1.37%), `SHA256_50` 767.44 ms -> 771.43 ms (+0.52%),
    `DISK_32M` 213.31 ms -> 213.24 ms (-0.03%), `C_INT_MEM` 207.27 ms -> 206.59 ms (-0.33%),
    `C_FP64` 153.50 ms -> 153.66 ms (+0.10%), `BOOT_SHELL` 571.65 ms -> 576.74 ms (+0.89%),
    `ALL_BENCH` 2976.75 ms -> 3028.21 ms (+1.73%, neutral within host run-to-run variance).
  - 6-round 3-way Latin-square A/B + QEMU medians (`1940c06` baseline -> `Commit 10` vs
    `QEMU 7.2.22`): `SHA256_1` 21.89 ms -> 20.02 ms (-8.53%, 2.47x QEMU), `PY_1M` 642.08 ms ->
    571.81 ms (-10.94%, 3.08x QEMU), `SHA256_50` 944.18 ms -> 790.97 ms (-16.23%, 2.80x QEMU),
    `C_INT_MEM` 262.58 ms -> 212.11 ms (-19.22%, 1.28x QEMU), `C_FP64` 356.05 ms -> 156.28 ms
    (-56.11%, 3.02x QEMU), `ALL_BENCH` 3520.73 ms -> 3126.30 ms (-11.20%, 2.98x QEMU).

## Subsystem Modularization, Hardware Extensibility & JIT Bottleneck Elimination

Subsystem modularization & hardware extensibility (`0005..0008`):
- Reorganized `native/src/` into layered subsystems (`core/` with 10 modular `core_*.h` units
  reducing `ocriscv_native.c` from 10,497 to ~1,045 LOC, `jit/`, `bus/`, `boards/`,
  `devices/{virtio,pci,soc,oc}/`, `backends/`, and `jni/`).
- Replaced the global spinlocked platform list with a per-VM `O(log N)` interval-pruned MMIO bus
  (`prefix_max_end` + LIFO overlay scanning), added `.emit_fdt`/`.save_state`/`.load_state` hooks
  on `ocriscv_device_ops_t`, `ocriscv_host_region_t`, and the `ocriscv_soc_dma` peripheral.
- Added runtime `ocriscv_isa_config_t` & 7 CPU profiles (`rv64gcv`, `max`, `sifive-u74`,
  `thead-c906`, `thead-c910`, `rv64imac`, `mcu-m`) with zero-overhead Pass-1 JIT gating, `Zicond`
  (`czero.eqz`/`czero.nez` in interpreter + x86-64/AArch64 JIT), generalized `Sv39`/`Sv48`/`Sv57`
  page-table walking, `Sstc` `stimecmp`, T-Head vendor CSRs, custom `0x0B/0x2B/0x5B/0x7B` ops/CSRs,
  4 SoftMMU/JIT-accelerated auxiliary physical memory slots (`SRAM` + XIP `BootROM`), and 5 board
  descriptors (`virt`, `sifive-u`, `thead-soc`, `duo-hetero`, `minimal-mcu`).

Targeted JIT & dispatcher bottleneck elimination (`0009`):
- In-place 32-bit word (`0x1B`/`0x3B`) GPR codegen on x86-64 (`ADDIW`, `SLLIW`, `SRLIW`, `SRAIW`,
  `RORIW`, `SEXT.W`, `ADDW`, `SUBW`, `NEGW`, `MULW`, BMI2 `SLLW`/`SRLW`/`SRAW`, and `rot`/`bf`
  Super-Ops directly on pinned `R9D..R15D` without `EAX` round-trips), plus cross-ISA `MOVSXD`/`SXTW`
  omission whenever bit 31 is provably zero (`SRLIW` with `shamt >= 1`, `CLZW`, `CTZW`, `CPOPW`).
- Provably sound 1-branch aligned SoftMMU loop site check `(va & (-4096 | (width - 1))) == cached_tag`
  with `RV_JIT_MEM_CACHE_INVALID_TAG = 0x800ULL` on both x86-64 (8 insns / 2 branches -> 3 insns /
  1 branch, expanded to 6 loop slots) and AArch64 (single bitmask-immediate `and`), plus x86-64
  hot-loop scalar store site caching (`SB`/`SH`/`SW`/`SD`/`FSW`/`FSD`) preserving exact `LR/SC`
  reservation and SMC code-page guards via `softmmu_w_fast`.
- Inline `ctx->jit_l1_cache` lookup & `JMP rel32` self-patching inside x86-64 `chain_exit_same_off`,
  unified `O(1)` `l1_match` chain patching in `rv64_jit_run`, alias-safe `chain_l1_cross_off`
  assembly trampoline redirect for `!can_cross` cross-page branches after `CSRW satp` switches,
  exact 64-bit VPN (`uint64_t[8192]`) L1 page filter, and per-ASID `SFENCE.VMA x0, asid` L1
  preservation via `satp_cache` retirement (keeping other ASIDs warm without bumping `va_gen`).
- 6-round Latin-square A/B + QEMU medians (x86-64 Linux `6.12.120-0-lts` + Alpine 3.21 `ext4`,
  `1940c06` baseline -> Commit 9 HEAD vs QEMU 7.2.22):
  - `BOOT_SHELL`: 505.64 ms -> 528.42 ms (+4.51%, 3.88x QEMU [2052.76 ms])
  - `SHA256_1`: 19.95 ms -> 18.12 ms (-9.18%, 2.56x QEMU [46.32 ms])
  - `PY_20K`: 283.26 ms -> 294.60 ms (+4.00%, 1.82x QEMU [536.70 ms])
  - `PY_1M`: 598.33 ms -> 517.15 ms (-13.57%, 3.11x QEMU [1608.05 ms])
  - `SQLITE`: 175.76 ms -> 178.26 ms (+1.42%, 2.44x QEMU [435.70 ms])
  - `SHA256_50`: 902.80 ms -> 727.09 ms (-19.46%, 2.69x QEMU [1955.49 ms])
  - `DISK_32M`: 215.47 ms -> 200.19 ms (-7.09%, 5.54x QEMU [1109.99 ms])
  - `APP_STD`: 2195.96 ms -> 1934.61 ms (-11.90%, 3.02x QEMU [5845.19 ms])
  - `TOTAL_STD`: 2723.97 ms -> 2459.40 ms (-9.71%, 3.21x QEMU [7886.02 ms])
  - `C_INT_MEM`: 254.94 ms -> 192.15 ms (-24.63%, 1.33x QEMU [255.92 ms])
  - `C_FP64`: 345.69 ms -> 151.62 ms (-56.14%, 2.96x QEMU [449.18 ms])
  - `ALL_BENCH`: 3312.24 ms -> 2796.43 ms (-15.57%, 3.07x QEMU [8571.47 ms])

## Modular JIT Refactoring & Cross-ISA Optimization Unification

Architecture & software-engineering layout:
- Decoupled Minecraft/Forge JNI bindings (`native/src/jni/ocriscv_jni_{cpu,platform}.h`)
  from the pure-C11 core (`native/src/ocriscv_native.c`, 15,877 -> 10,497 LOC) and
  restored freestanding `arm64-apple-macos11` `MAP_JIT` HAL stubs (`native/tests/macos_stub_include/`).
- Unified dual-backend Batch/SIMD loop pattern matchers (`native/src/jit/batch/jit_batch_match.h`),
  page-safe execution kernels (`jit_batch_exec.h`), and vector abstractions (`simd_x64.h`, `simd_a64.h`),
  adding uniform-byte `memset` fast paths and a dual-backend `strlen`/`memchr` byte-scan accelerator.
- Split `native/src/ocriscv_jit.c` (9,744 -> ~2,510 LOC) into shared Pass-1 frontend + dispatcher,
  capability-driven Pass-1.5 optimizer (`native/src/jit/jit_ir.h`, `jit_opt_common.h` with single-pass
  instruction trait gating), and isolated ISA backends (`native/src/jit/arch/x86_64/` and `aarch64/`).
- Bridged previously AArch64-only optimizations onto x86-64 and enhanced codegen:
  - Shared `upper32` narrow 64-bit `ADD/SUB/AND/OR/XOR/MUL` sign-extension elimination + windowed
    non-adjacent `ROR`, BMI1 `ANDN`, `LEA` SIB 32-bit zero-extended scaled addressing (`k=0..3`),
    `BITFIELD_EXTRACT`, and arbitrary `1..32`-bit zero-extension Super-Ops.
  - Unified Pass-1 forward conditional branch superblock tracing (`mid_br_stubs` on x86-64 with
    iter-0 `mstatus.FS` parity), expanded SysV AMD64 volatile FP pins (`XMM3..XMM10`, 3 -> 8 slots),
    contiguous same-base multi-load burst coalescing (`jit_find_load_bursts` + `jit_emit_load_burst`),
    hot-loop per-load-site SoftMMU `(tag, addend)` caching, and partial `jit_ctx_t` header-only zeroing.
- 6-round Latin-square A/B + QEMU medians (x86-64 Linux `6.12.120-0-lts` + Alpine 3.21 `ext4`, `1940c06` -> HEAD vs QEMU):
  - `BOOT_SHELL`: 581.42 ms -> 599.56 ms (+3.12%, 3.29x QEMU)
  - `SHA256_1`: 23.64 ms -> 22.49 ms (-4.88%, 2.29x QEMU)
  - `PY_20K`: 329.41 ms -> 333.05 ms (+1.10%, 2.74x QEMU)
  - `PY_1M`: 674.27 ms -> 586.14 ms (-13.07%, 3.09x QEMU)
  - `SQLITE`: 201.28 ms -> 202.99 ms (+0.85%, 2.45x QEMU)
  - `SHA256_50`: 978.73 ms -> 933.26 ms (-4.65%, 2.4x QEMU)
  - `DISK_32M`: 240.03 ms -> 224.25 ms (-6.58%, 5.46x QEMU)
  - `APP_STD`: 2454.25 ms -> 2306.11 ms (-6.04%, 2.93x QEMU)
  - `TOTAL_STD`: 3028.86 ms -> 2910.19 ms (-3.92%, 2.99x QEMU)
  - `C_INT_MEM`: 275.58 ms -> 235.9 ms (-14.40%, 1.18x QEMU)
  - `C_FP64`: 363.55 ms -> 159.13 ms (-56.23%, 3.02x QEMU)

Portability / correctness hardening:
- AArch64 `x18` pinning is now compile-time gated off for Android (`__ANDROID__`)
  and all non-Linux AArch64 ABIs, leaving 18 pinned slots there while standard
  Linux keeps the 19-slot configuration.
- macOS Apple Silicon A64 JIT HAL: `a64_map` uses a single `MAP_JIT` mapping
  (`MAP_PRIVATE|MAP_ANON|MAP_JIT`), code publication uses
  `sys_icache_invalidate`, and the dispatcher brackets `enter_fn` with
  `pthread_jit_write_protect_np(1/0)` so compiled code executes with W^X
  protection and compiles with writes enabled. SHA-2 host detection now uses
  `sysctlbyname("hw.optional.armv8_2_sha2")` on Apple and `getauxval(AT_HWCAP)`
  on Linux (also enabling the existing A64 SHA helper parity tests on Linux);
  `NativeLoader` recognizes a `macos-aarch64` dylib resource with clean
  pure-Java fallback when absent. Linux code paths are unchanged.
- Added a cross-hart LR/SC differential test: hart 0 takes an LR reservation,
  hart 1 performs an ordinary fast-path store, and hart 0's SC must fail via
  the host atomic CAS even though its local reservation flag remained set.

x86-64 (verified on a real AMD Ryzen 7 7840H host and under `qemu-x86_64`):
- Native SHA-NI accelerators for the same guest SHA-256 round/schedule/loadswap
  loops recognized on AArch64, runtime-gated by CPUID (SSSE3 + SSE4.1 + SHA-NI).
  SHA-256 round/schedule cores use `sha256rnds2/msg1/msg2`; the x86 JIT emits a
  TB-prologue helper call before pinned register allocation, preserving exact
  budget accounting for full/partial rounds and chaining to the loop exit.
  Real-host DiskBoot A/B (4 alternating rounds, medians, previous x86 build ->
  SHA-NI): single `sha256sum /bin/busybox` 39.4ms -> 35.8ms (-9.1%); 50-file
  direct args 1280.7ms -> 1045.5ms (-18.4%); 50 separate invocations
  1476.0ms -> 1240.2ms (-16.0%); Python 1M squares neutral within host noise.
  Guest SHA digests and `fallback=0` verified.
- SATP ASID + multi-context SoftMMU caching also verified on the real x86 host:
  previous baseline -> ASID/context-ring build medians single 42.1ms -> 39.8ms
  (-5.5%), loop50 1493.5ms -> 1482.6ms (-0.7%), py1m 806.1ms -> 801.9ms,
  boot 257.9ms -> 255.4ms, direct50 neutral. No x86-64 regression.

- x86-64 dynamic return/indirect-call acceleration + A64 FENCE tuning:
  - Dynamic `RET` (`jalr x0,0(ra)`) sites on x86-64 now emit an inline
    SATP-tagged L1 VA-cache probe (each return site gets its own host PC instead
    of all returns sharing the dispatcher indirect branch), while non-call
    indirect JALR jumps keep the compact shared dispatcher.
  - Call-like dynamic JALR sites (`rd != 0`) use a per-site monomorphic inline
    cache in `ctx->jit_icache`: inline tag/VA/flags check + direct TB jump on
    hit; misses jump to a new shared `ic_miss_off` trampoline that performs the
    L1 lookup, fills the slot, updates `cur_va_page` and tails to the TB. This
    mirrors the A64 per-site IC while keeping per-TB code growth small.
  - AArch64 `FENCE` now emits the matching `dmb ishld` for pure
    `fence r,r`, `dmb ishst` for pure `fence w,w`, full `dmb ish` for
    mixed/IO ordering, and no data barrier for single-hart coherent `FENCE.I`;
    x86 TSO still emits `mfence` only for SMP store->load fences.
  - Native directed `jit_parity` now runs a dynamic guest function-pointer
    call/ret loop across budget chunks 1/3/7/64/full with a target-switch
    (IC miss/fill), plus FENCE pred/succ variants, on both A64 and x86 hosts.
  - Real x86-64 DiskBoot 6-round alternating A/B (`control` -> final build,
    medians): boot 249.0ms -> 252.7ms; single 30.8ms -> 31.1ms; direct50
    865.1ms -> 862.5ms; loop50 1036.9ms -> 1033.8ms; true50 162.3ms -> 161.4ms;
    py1m 803.9ms -> 771.9ms (-4.0%, consistent in every round). Boot/single
    deltas are within this host's run-to-run noise range (earlier 4-round
    alternating run was boot 252.4->251.2ms, single 32.1->32.5ms); the return/
    call-heavy Python workload shows a clear positive gain with no consistent
    regression elsewhere.
  - Verification: A64/x86 `make test-jit` parity + dynamic call/ret/fence tests
    pass; A64 and x86 48-test JUnit sets pass; 132-symbol Linux JNI parity OK.

- x86-64 read SoftMMU base moved out of the permanent R13 pin: load paths load
  `ctx->softmmu_r_active` into scratch R8 (the shared refill trampoline already
  returns the direct host pointer on refill), freeing R13 as an 8th dynamic GPR
  cache slot for loop/straight-line TBs. Trampoline entry/helper-reload now load
  only `ctx->softmmu_w_fast`. Real-host 6-round A/B vs previous build was
  neutral within noise: boot 256.6ms -> 255.8ms, single 31.7ms -> 31.5ms,
  direct50 864.7ms -> 866.9ms, loop50 1040.8ms -> 1038.9ms, true50 158.3ms ->
  158.1ms, py1m 799.6ms -> 800.3ms; x86 parity and 50 JUnit tests pass.
- Inline `CSR_TIME` pure reads on x86-64 even with CLINT ticking: call the
  CLINT-flushing `rv64_jit_helper_rdtime_at` mid-TB (preserving guest pinned
  slots via the helper-call trampoline) instead of exiting through
  `rv64_jit_helper_csr`. Native helper profiling over boot/single/direct50/py1m
  showed 300,910 CSR 0xc01 helper exits removed; real-host A/B medians
  (4 alternating rounds, previous -> new): boot 255.8ms -> 251.0ms (-1.9%),
  single 32.0ms -> 31.2ms (-2.5%), direct50 884.1ms -> 869.3ms (-1.7%), py1m
  791.7ms -> 781.3ms (-1.3%), loop50 neutral.
- Multi-instruction budget-tail TB cache ported to x86-64: when the remaining
  slice budget is smaller than the next full TB, x86 now caches a partial TB
  covering up to `min(budget, RV_JIT_MAX_TB_INSNS)` instructions in the
  dedicated 16K-entry / 8 MiB tail cache instead of single-stepping one
  1-instruction TB per step. Real-host DiskBoot A/B (4 alternating rounds,
  medians, SHA-NI build -> SHA-NI+tail cache): boot 258.5ms -> 249.6ms;
  single 35.0ms -> 33.1ms; 50-file direct args 1039.9ms -> 869.5ms (-16.4%);
  50 separate invocations 1247.2ms -> 1046.7ms (-16.1%); Python 1M squares
  802.5ms -> 787.8ms (-1.8%). Guest digests and fallback=0 verified.

Core / tooling architecture:
- Pure-C full platform device foundation and standalone Linux boot client:
  - Added `ocriscv_device_t` MMIO device-bus API to `libocriscv`
    (`native/src/ocriscv_platform.c`) with device registration, reset/tick
    fan-out and MMIO dispatch integrated into the pure-C control loop.
  - Added pure-C implementations and public APIs for UART16550
    (`ocriscv_uart.c`, FIFO/IRQ/loopback/query tracking), SiFive Syscon,
    CLINT, Goldfish RTC (`ocriscv_basic_dev.c`), QEMU fw_cfg MMIO/DMA,
    linear 32bpp framebuffer with dirty tiles/present callback
    (`ocriscv_framebuffer.c`), and VirtIO-MMIO v2 block device with file/memory
    backends (`ocriscv_virtio_block.c`).
  - Extended the control loop with device-bus dispatch, full single-hart Host
    SBI handling (legacy console/timer/IPI/fence/shutdown, BASE/TIME/sPI/RFNC/
    HSM/SRST/DBCN/PMU probes), WFI timer-advance wait, and Syscon shutdown/reboot.
  - Added pure-C Linux/A20OS boot loader (`ocriscv_boot.c`): raw RISC-V Image
    and ELF64 loading, initrd placement, FDT generation at top-of-RAM, RV64GCV
    supervisor CSR setup and ISO9660 `/boot/Image` extraction.
  - `ocriscv-cli` now creates the same platform device set with `--iso/--kernel/
    --initrd/--drive/--fb/--rtc/--fwcfg`, boots A20OS directly from
    `A20OS-Disk.iso` + `A20OS.img` with no JVM, reaches the A20OS shell prompt
    (`a20os:~#`), mounts the ext4 root via VirtIO block, and can dump
    `--fb-out` PPM images.
  - Added `native/tests/platform_test.c` covering UART IRQ/IRQ-disable, CLINT
    registers/SBI timer, RTC alarm IRQ, fw_cfg selector/file directory/DMA,
    framebuffer dirty/present and VirtIO block IN/OUT/IRQ; all C core/CLI tests
    pass.

- FDT construction, PLIC dispatch and the main control loop are now pure C in
  `libocriscv`:
  - `native/src/ocriscv_fdt.c` implements the complete QEMU-virt FDT v17
    builder (all legacy/EDK2/PCI/VirtIO/Sound/SB16/framebuffer/CPU-map nodes,
    64-byte rng-seed, ISA string including `_zicboz`, coherent
    `riscv,cboz-block-size=64`) behind `ocriscv_fdt_build()`; `ocriscv-cli
    --dtb PATH` emits it directly. Java `DeviceTreeBuilder.build(Config)`
    delegates to the thin `NativeCpuBridge.buildFdt` binding when the native
    library is available (pure-Java builder retained as fallback). Fixed-seed
    C and Java outputs are byte-length/header identical and tree-identical
    ignoring only `rng-seed`.
  - `native/src/ocriscv_plic.c` implements the full 63-source, 2-context-per-hart
    QEMU-virt PLIC core (priorities/enables/thresholds, unsigned priority
    arbitration, pending/claimed/level semantics, byte/word/dword MMIO,
    claim/complete re-assert, state version, export/import/NBT-compatible
    snapshot, reset) behind `ocriscv_plic_*` APIs. Java `PlicDevice` is a thin
    JNI binding that only synchronizes `MEIP`/`SEIP` into attached `CsrFile`s
    and invokes `HartWakeListener`s, with the pure-Java implementation retained
    as fallback when no native library is loaded.
  - `native/src/ocriscv_control.c` provides the pure C platform control loop
    (`ocriscv_control_create/reset/run`) covering reset initialization, sparse
    CLINT time, UART16550 MMIO/TX callback, PLIC MMIO and pending-MIP dispatch,
    Syscon finisher shutdown, SBI console/legacy timer ecalls, M-mode ECALL exit
    codes and unhandled-trap reporting. `ocriscv-cli` now parses/loads ELF/flat
    images and then runs entirely through this C control loop, with no duplicate
    loop/device logic in the CLI.
  - Tests: `make test-core` (`core_api_test.c` + `run_core_cli_test.sh`) covers
    C FDT headers/nodes/properties, multi-hart PLIC arbitration/claim/complete/
    save-restore/MMIO merge semantics, control-loop PLIC->MIP dispatch plus UART
    capture, and CLI `--dtb` output; JUnit `NativeControlPlaneTest` verifies
    C-vs-Java FDT tree equality, native PLIC dispatch/MIP sync/listener/NBT
    restore, and `VirtPlatformTest` (12 FDT/PLIC/end-to-end tests) passes.
    Combined local AArch64 JUnit run of NativeControlPlaneTest +
    VirtPlatformTest + NativeCpuParityTest + MttcgSmpTest: 48/48 pass.
    Real x86_64 host: NativeControlPlaneTest + MttcgSmpTest pass (3/3);
    JNI export parity between Linux AArch64 and x86_64: 132 symbols OK.
  - x86_64 `DiskBoot` A/B (`views` -> `control`, 1 alternating round after the
    change): boot 259.7ms -> 250.0ms; single 33.7ms -> 30.7ms; direct50
    838.8ms -> 878.0ms; loop50 1009.7ms -> 1048.3ms; true50 160.4ms -> 164.3ms;
    py1m 804.9ms -> 806.7ms. Workloads are within host noise (control-plane
    changes run outside guest JIT loops); boot did not regress.
  - macOS MAP_JIT compile verification: `make check-macos-hal` actually
    cross-compiles `src/ocriscv_jit.c` and `src/ocriscv_native.c`
    (`-DOCRISCV_NO_JNI`) with `clang --target=arm64-apple-macos11` against
    minimal system-header stubs (`tests/macos_stub_include`) into Mach-O arm64
    objects, and asserts the emitted undefined symbols include `_mmap`,
    `_pthread_jit_write_protect_np`, `_sys_icache_invalidate`, `_sysctlbyname`,
    defined `_rv64_host_has_sha2`, and no Linux `_memfd_create`. Runtime
    execution on physical Apple Silicon remains dependent on macOS/CI hardware,
    but the actual Apple compile path is now build-verified.
- Pure C core library split (`make core` builds `native/build/libocriscv.a` and
  `libocriscv.so` with `-DOCRISCV_NO_JNI`; no JVM/JNI dependency, verified zero
  `Java_*` exports) and a standalone `ocriscv-cli` (`make cli`) that loads
  flat binaries or ELF64 RISC-V PT_LOAD segments, runs with the optimizing JIT
  by default (`--no-jit` for the C interpreter), maps UART16550 MMIO for console
  output, and handles M-mode ECALL exit codes. `native/include/ocriscv.h`
  exposes lifecycle, sparse RAM, register/PC/privilege, CLINT/slice execution,
  MMIO completion and JIT controls as a stable C API. `make test-core` runs a
  C API loop/MMIO test plus raw/ELF and JIT/interpreter CLI smoke tests; passes
  on both the AArch64 host and the real x86_64 host. JNI bridge functions remain
  compile-gated so the full plugin library still builds the same core and
  existing Java/JNI behavior is unchanged.

JNI / Java session:
- Lightweight Java state views: `NativeExecutionSession` now binds each hart's
  `RiscVCpu`, `FpUnit`, `VectorUnit`, and `CsrFile` directly to the native
  `rv64_cpu_t` register/FPR/vector arrays and contiguous `jni_csrs` shadow via
  `LongBuffer` views. Register/FP/vector getters/setters (`getReg`, `setReg`,
  `FpUnit.getRawReg`, `VectorUnit.getRawLong`, etc.) and CSR readers/writers
  operate on native memory in direct mode; boot-only initial attach copies Java
  fallback state once, then `runHartBatch` performs no register/CSR array or
  `LongBuffer.put/get` transfers and no `packCpuState`/`setRegsFromNative`/
  `CsrFile.setFromNative` copies. Native wrappers now apply Java CSR shadow
  edits at direct slice entry, pack native CSR fields after every slice and
  after every state-mutating JNI helper (MMIO completion, ECALL PC advance,
  MIP updates, reset), and keep CLINT/outMeta direct buffers zero-copy. The
  legacy array fallback was removed from the session (views are required; a
  missing-view native binary fails cleanly at construction). Added a JUnit
  consistency test and standalone equivalent covering push -> native run ->
  direct Java view read/write without pull/push copies, NBT serialization via
  views, and native JTAG/shadow refresh; x86_64 A/B vs pre-view build:
  boot 253.5ms -> 248.2ms, single 31.3 -> 31.0ms, direct50 876.3 -> 850.1ms,
  loop50 1053.7 -> 1033.0ms, true50 161.0 -> 155.9ms, py1m 804.6 -> 803.6ms.
  A64/x86 parity, core/CLI, and 50 JUnit tests pass on both hosts.
- Zero-copy DirectByteBuffer state and slice handoff: native hart state is the
  single source of truth (`rv64_cpu_t.regs/fregs/vregs` plus a contiguous
  `jni_csrs[33]` CSR mirror). `NativeExecutionSession` binds DirectByteBuffers
  to those native arrays and the CSR mirror, writes register/vector/CSR state
  directly into native memory before a slice, and reads native memory directly
  after a slice; `runHartSliceDirect`/`runSliceDirect` accept direct ByteBuffers
  for the 6-long CLINT parameters and 14-long out-meta result so those per-slice
  JNI array copies are removed too. Low-level legacy array JNI methods remain
  importable for compatibility, while `NativeExecutionSession` requires direct
  views. A new JUnit test cross-checks direct views against the legacy snapshot
  and runs a slice through the direct path. Real x86-64
  host A/B (4 rounds, medians, prior build -> direct-buffer build): single
  33.3ms -> 31.1ms (-6.6%), direct50 865.9ms -> 852.4ms (-1.6%), loop50
  1039.2ms -> 1037.0ms, py1m 778.3ms -> 777.4ms, true50 unchanged; boot-only
  8-round A/B 251.0ms vs 251.6ms (neutral within noise). Real-host JUnit 50
  tests and x86 parity pass; A64 50 tests and parity pass.

Cross-hart hardening (SMP):
- Machine-wide QSBR reclamation barrier for JIT code/TB-pool reuse: `rv64_jit_flush` now brackets body teardown with `rv64_jit_qsbr_begin/end`. A reclaiming hart increments a machine epoch, sets `RV_EXIT_FLAG_JIT_QSBR` on every peer, and waits until each peer has either reached a slice/TB quiescent boundary (`in_slice == 0 && jit_in_run == 0`) or reported the new epoch after leaving compiled code. Readers gate at `rv64_jit_run` entry/loop and `run_hart_slice_core` entry; `rv64_process_async_flags` exits JIT/slice on the QSBR flag, and `rv64_jit_qsbr_enter` reports the epoch while waiting for the reclaim gate to clear. Concurrent reclaimers serialize safely (report/wait rather than deadlock), and the writer clears all QSBR flags/active state on release. The barrier covers both explicit flushes and TB-pool/code-cache full eviction inside compilation.
- x86_64 runtime rel32 patch cache-line safety: placeholder emitters (`emit_jmp_rel32_placeholder`, `emit_jcc_rel32_placeholder`) pad with NOPs before the opcode whenever the 4-byte displacement field would straddle a 64-byte cache line; `jit_set_chain` defensively refuses a crossing patch (leaving the safe original exit block) instead of writing a torn immediate. The chain-exit return-address offset invariant (patch field 19 bytes before return) is preserved by padding before the JMP opcode. `rv64_jit_rel32_alignment_selftest` validates every starting offset 0..63 for JMP/JCC placeholders and compiles/runs as part of x86 parity.
- Added pthread-based concurrent QSBR/reclamation parity test (`check_qsbr_reclaim`): a peer hart runs a long JIT self-loop while the main hart flushes its TB cache, verifying the peer is forced to a quiescent exit, flags/gates clear, the peer resumes correctly, and a forced TB-pool-full eviction path triggers the same barrier under an active peer. Core/CLI tests, A64/x86 parity (including the new test), 50 JUnit tests pass on both AArch64 and real x86_64.

AArch64:
- Zicboz support: `cbo.zero` (funct12=0x004, funct3=2) zeroes the aligned
  64-byte cache block via architectural store translation, invalidates matching
  LR/SC reservations, and notifies SMC so zeroed code pages invalidate JIT TBs;
  non-RAM targets raise a store access fault. The interpreter and both JITs
  execute it through a precise C helper. DeviceTreeBuilder now advertises
  `_zicboz` in the CPU ISA string and `riscv,cboz-block-size = 64` under
  `/cpus`; FDT tests were updated and a raw/JIT parity test verifies aligned
  block zeroing (including unaligned-address alignment down) and bounds.
- memcpy/memset loop pattern recognition: shared self-loop matcher detects
  the common RISC-V byte/word/half/double `memset` (`sb/sh/sw/sd; addi ptr;
  addi count,-1; bne`) and forward `memcpy` (`lbu/lhu/lwu/ld; sb/sh/sw/sd;
  addi src; addi dst; addi count,-1; bne`) loops. Both A64 and x86 TB prologues
  call a native helper (`rv64_jit_mem_loop`) that validates translations/RAM/
  no-code-pages/no-overlap/no-reservation, processes up to 4096 iterations per
  batch with exact register updates, returns negative retired steps on partial
  budget batches so the normal TB guard/scalar path takes over, and performs
  page-chunk host fills/copies. Differential parity covers byte memset and
  memcpy loops across partial 1200-step slices and exact final registers/memory.
  Real x86_64 4-round A/B was within host noise (boot 254.6->257.0ms, single
  31.2->30.6ms, direct50 861.7->871.4ms, loop50 1048.2->1039.6ms, py1m
  803.0->796.1ms); x86/A64 parity, core/CLI tests and 50 JUnit tests pass.
- A64 ANDI+BEQ/BNE zero-test fusion: a single-bit mask emits an architectural
  ANDI plus TBZ/TBNZ directly on the source; other A64-encodable masks use ANDS
  flags plus a conditional branch, removing the compare instruction while still
  materializing rd for exact architectural state. Differential parity covers
  single-bit/multi-bit masks, taken/not-taken paths, and rd liveness. 4-round
  host A/B was host-noise dominated with no clear gain; retained with parity and
  no regression risk (x86_64 unaffected).
- A64 RET inline L1 lookup verified with a repeated call/return differential
  test (`retloop`) exercising the inline SATP-tagged L1 lookup path; SMP FENCE.I
  now exits the TB after `dmb ish` (without chain patching) so the dispatcher
  drains pending cross-hart SMC invalidation.
- SMP LR/SC hardening: a machine-wide reservation mask tracks all harts with
  active reservations and the shared `softmmu_w_fast` write view points at the
  empty/invalid table whenever any reservation is active, forcing stores on all
  harts through the precise slow path. `rv64_softmmu_fill_w` refuses to cache
  writes during an active reservation, and C/helper invalidation now clears any
  hart's overlapping reservation (including same-value ABA stores). SMP JIT
  LR/SC instructions execute through the precise C helper so reservation
  invalidation is coherent; single-hart paths remain inline. A cross-hart parity
  test now verifies a same-value store still breaks the peer's reservation and
  forces SC to fail. x86_64 trampoline/reloads load `softmmu_w_fast` directly;
  TB pool flush clears descriptor valid bits. Real x86_64 8-round A/B vs the
  pre-change build: boot 254.5ms -> 255.1ms (neutral), single 31.9ms -> 31.5ms,
  direct50 862.5ms -> 855.7ms, loop50 1038.4ms -> 1032.3ms, true50 161.3ms ->
  157.4ms, py1m 782.1ms -> 784.1ms (within noise). A64/x86 parity, core/CLI
  tests and 50 JUnit tests pass.
- Adaptive Tier-0/Tier-1 compilation window: a cold compile is probed with a
  48-instruction window; a TB that ends naturally within the window is compiled
  once normally (no wasted promotion), while a TB truncated by the window is
  emitted as a lightweight Tier-0 block (skips multi-pass S32/upper-32/rotate/
  NOT-fusion analyses, caps dynamic pins at 8, uses basic shift/ALU fusions).
  Its prologue increments a per-TB heat counter and, at 8 hot entries, exits
  with the TB entry PC in `jit_tier_va`; the dispatcher recompiles the full
  255-instruction Tier-1 block, patches the old Tier-0 entry after its BTI pad
  with a direct branch to the new code (preserving chained calls/returns and
  avoiding any O(32K) L1/IC scans), and recovers a stale L1 budget-tail entry
  only when zero-progress execution occurs. A dedicated parity test builds a
  63-instruction loop, verifies Tier-0 48-insn creation, promotion to a >48-insn
  Tier-1 block, exact result/PC, and budget accounting. Clean DiskBoot A/B
  (8 alternating rounds, medians baseline -> tiered): boot 336.5ms -> 331.4ms
  (host-noise dominated), single 31.1ms -> 31.1ms, direct50 803.8ms -> 802.3ms,
  loop50 1088.0ms -> 1092.3ms, true50 246.5ms -> 232.7ms, py1m 807.6ms ->
  801.2ms; hot paths are neutral within host noise with no regression, so
  Tier-0 is limited to actually-truncated cold windows rather than all TBs.
- Multi-context SoftMMU + SATP ASID support (in `rv64_cpu_t` / `CsrFile` /
  x86 SATP inline): preserve the 16-bit satp.ASID field, cache 4 recent satp
  contexts x 3 privilege/SUM banks, and issue ASID-targeted SFENCE.VMA
  invalidation. Instrumented DiskBoot workload: SoftMMU fills fell from
  142,259/89,195 (read/write) to 58,395/47,253 and full TLB/SoftMMU flushes
  4,266 -> 330; guest logs `ASID mask=0xffff bits=16`. A/B medians were
  neutral-to-positive (boot 329->327ms, single 33.1->31.3ms, direct50
  829->827ms, loop50/py1m within host noise); no x86 regression.
- AArch64 privileged CSR inline paths: all SSTATUS write/modify forms with exact
  WARL/SD recomputation, FFLAGS/FRM/FCSR read/write, and SATP read/write with
  mode/ASID preservation; CSRRCI SSTATUS falls back for non-SIE bits. Profiling
  showed ~258k SSTATUS, ~32k FCSR and ~1.5k SATP helper exits per benchmark
  workload removed; A/B medians: boot -3%, single -1.6%, direct50 -1.1%,
  py1m -0.9%, loop50 neutral.
- Native SHA-256 hot-loop accelerators (AArch64 Linux with host HWCAP_SHA2
  for the compression/schedule paths, runtime-gated so non-SHA2 hosts keep
  scalar translation): the translator verifies the exact guest round-loop,
  message-schedule-loop, and big-endian input load/byte-swap-loop instruction
  patterns (including called byte-swap helper bytes) before emitting a call to
  native helpers. The round loop runs 4 rounds at a time with ARMv8
  `sha256h/sha256h2` (`vsha256hq_u32`/`vsha256h2q_u32`) plus a scalar tail for
  the last round's exact architectural temps; the schedule loop uses
  `vsha256su0q_u32`/`vsha256su1q_u32`; the input loop uses `__builtin_bswap32`
  (`rev w`). Helpers validate/translate guest RAM pages through SoftMMU, reject
  MMIO/non-RAM/code pages/reservations/unaligned or non-canonical S32 states,
  preserve exact guest temporary registers, process partial budgets by
  returning a negative step count so the scalar loop resumes for the remainder,
  and exit through the normal chainable TB exit path. Saves large fractions of
  the scalar round/schedule/load-loop work while preserving exact digest and
  instruction accounting.
- Multi-instruction budget-tail TB cache (AArch64): when the remaining slice
  budget is smaller than the next full TB, the dispatcher now caches/compiles a
  partial TB of up to 128 guest instructions keyed by `(physical PC, flags,
  limit)` in an enlarged 16K-entry / 8 MiB tail-code cache instead of
  single-stepping one 1-instruction TB per remaining instruction. A64 partial
  tail TBs keep chainable same-page exits (ratcheting to full/suffix TBs) and
  may use self-loop compilation so loops consume their remaining budget in one
  dispatch; cross-page exits remain unlinked. This removed most of the
  per-8192-step slice tail dispatcher round trips while preserving exact
  instruction accounting. x86-64 now uses the same multi-instruction tail cache
(see the x86-64 section above).
- A64 hot CSR inlining: pure reads of `CSR_TIME` (including the accelerated
  CLINT-ticking harness) call a new mid-TB helper that first flushes pending
  step/CLINT accounting to the current instruction, avoiding a full TB exit and
  dispatcher round trip; `CSRRCI sstatus` (non-zero immediate, notably clearing
  SIE) updates the native `mstatus` and returns the exact masked old value
  inline. Profiling boot+single+direct50 dropped CSR helper calls from ~897K to
  ~214K and dispatcher iterations from ~12.0M to ~2.9M (partial-tail cache also
  contributing), and removed ~680K helper exits.
- A64 pending-chain patch L1 fast path: encode a cross-page marker in bit 15 of
  the L1 entry's `insn_count`, and when a same-page direct-branch patch target
  is already present in the L1 VA cache patch it directly without re-walking
  fetch translation or the physical TB hash table.
- Java/native per-slice state synchronization overhead:
  - A64 native register-file dirty flags (`state_dirty` FP/vector bits in
    `outMeta[13]`, guarded by a valid bit so older/other-architecture native
    libraries still trigger full pulls) let `runBatch` skip FP/vector JNI array
    transfers and Java loops when the guest did not touch FP/vector state; all
    FP/vector write paths (JIT inline/helper, slow loads, MMIO completion,
    interpreter loads/FMA/vector) mark the corresponding dirty bit.
  - Bulk native-snapshot application (`RiscVCpu.setRegsFromNative`,
    `FpUnit.setRawRegs`, `VectorUnit.setRawLongs`, `CsrFile.setFromNative`
    preserving every WARL mask) and a generation-counter Java `Mmu.flushTlb()`
    replace per-field loops and the 256-entry fill on every pull.
  - CLINT/PLIC state versions avoid redundant per-batch CLINT/PLIC tick/push
    operations when no external state changed, while preserving full syncs on
    external changes, MMIO, SMP/atomic-MIP and push/reset paths. CLINT packs all
    native slice parameters in one synchronized call and merges the common
    single-hart native mtime result without recomputing already-correct CSR
    pending bits; the fast path falls back to exact `syncMtimeFromNative` on
    backwards time or external CLINT changes.
  - `runHartBatch` acquires the handle-guard read lock once per batch instead of
    per slice/pull/MIP push (MMIO/syscall paths remain reentrant/guarded).
- Zba upper-32 liveness correctness fix: `SH{1,2,3}ADD.UW`/`ADD.UW` produce full
  64-bit results and consume the full upper half of `rs2`; `ZEXT.H` is a not a
  sign-extending W producer. Both A64 and x86-64 backward upper-32 analyzers now
  model these separately, fixing multi-instruction TB mismatches exposed by
  partial-tail/cached TBs (x86-64 parity regression test now passes).
- Direct-to-pinned-register loads (no scratch->slot `mov`), dead `JAL x0`
  link-address add removal, zero-displacement base-register VA reuse (also
  applied to vector memory helpers), and NOT(temp)+AND/OR/XOR fusion into
  `bic`/`orn`/`eon`. Windowed rotate detection now also sees through
  intervening instructions already folded to ROR combines.
- Lazy W-op sign-extension for straight-line, fully-pinned integer loop TBs:
  a conservative forward S32-domain analysis identifies registers whose
  architectural value is sign-extended low-32; W results consumed only by
  low-32 operations keep zero-extended upper halves in the hot loop, and the
  precise slow/trap memory helpers emit cold-path `sxtw` fixups for all
  S32-domain registers. Conservative fallbacks materialize sources for
  non-S32 bitwise mixes and disable low-only narrowing for non-recoverable
  64-bit arithmetic/MUL variants.
- SoftMMU fast-path tag loads (`ldr` on single-hart, `ldp` tag+addend), `cbnz` guards.
- Register-offset host memory operands `[addend, va]` remove the per-load/store
  `add host, addend, va`; byte accesses use the page TAG mask directly instead of
  a redundant `mov`. Cold refills save VA in `jit_mem_va` and convert the C host
  pointer back to the table addend.
- Zero-copy VirtIO block file I/O: Linux `FileBlockBackend` requests now call native
  `preadv`/`pwritev` directly against sparse 64 KiB guest RAM page pointers as
  iovec segments (no intermediate Java `byte[]` copy), with a small path-keyed fd
  cache, SMC notification on disk->RAM writes, and Java fallback for non-Linux
  builds and non-file backends.
- Bounded 2 MiB superpage slot prefill in the shared SoftMMU fill path: an S-mode
  level-1 Sv39 walk installs the 16 4 KiB entries backed by the active 64 KiB host
  RAM slot (reads; single-hart writes with per-page SMC `SLOW_BIT` guard). This
  reduces repeated Sv39 walks without the 512-entry full-superpage table pollution
  that previously regressed.
- Dynamic per-loop pinning up to 14 guest GPRs (extended to 19 total slots below), with paired `ldp/stp` context spills.
- Reclaimed host `x18` as a 15th volatile guest GPR pin (loop TBs), with
  `x18` included in helper-call spill/reload and trampoline `x18/x30` save/restore;
  non-loop TBs keep the 7 callee-saved pin slots.

- Barrel-shifter shift+ALU fusion, 3-insn rotate fusion to `ror`, direct immediate
  shifts, LUI+ADDIW folding, AUIPC+JALR direct chaining, logical bitmask immediates/MVN,
  and backward `need_upper32` analysis to omit redundant `sxtw`.
- 19-slot A64 register pinning for loop and hot straight-line TBs: the 15-slot
  loop set plus caller-saved `x7..x9` and `x30` (excluded only on TBs containing
  RV64A atomics, which use `x7..x9` as scratch), with paired LDP/STP spills and
  pin reload around helper calls.
- Windowed rotate detection over interleaved pure ALU instructions (up to five
  instructions between shifts and four after), keeping live-out shift temporaries
  when required, plus fusion across intervening already-folded ROR combines.
- Backward upper-32 analysis extended to narrow 64-bit add/sub/logical/MUL results
  consumed only as low 32-bit values, allowing more omitted `sxtw`/`movsxd`.
- A64 reservation fast-store view (`softmmu_w_fast`): normal stores load either
  the active write table or the shared invalid-tag empty table, removing the
  per-store `res_valid` check. LR/SC, traps, privilege changes, CPU reset and JNI
  state restore keep the view in sync; reservation miss/slow paths still execute
  through the precise store helper.
- High-frequency SBI timer calls (legacy EID 0 and TIME fid 0, when a CLINT is
  present) are handled in the C ecall helper, syncing `stimecmp`/armed state to
  the C + Java CLINT and re-checking interrupts without a Java VM exit.
- Fast polled 16550 UART MMIO path: LSR reads return `0x60` natively while no RX
  byte is pending, and safe THR writes append to a native TX ring drained into the
  Java `Uart16550Device` at batch end (falling back to Java for DLAB, loopback,
  TX-IRQ, or pending RX). This removes two MMIO VM exits per console byte.
- VirtIO flush overlap: native Linux `fdatasync` on a private descriptor plus a
  single-thread daemon worker publishes the used entry/status/IRQ under the
  device monitor; guest notify drains wait for the in-flight flush, reset/detach
  bump a generation to drop stale completions, and instruction-driven CLINT time
  is held while the host flush is pending so accelerated-clock harnesses preserve
  synchronous virtual-time semantics and cannot spuriously time out.
- Persistent guest PC in host `x21` across chained/indirect TB transitions.
- Larger A64 TBs (255 insns), non-loop pinning threshold.
- Batched, minimal-range D-cache clean / I-cache invalidate per JIT entry.
- Per-call-site monomorphic inline cache for call-like JALR (returns keep L1 lookup).
- Per-TB cold sections for helper slow exits and memory miss/refill/slow stubs
  (hot memory path falls through on TLB hit).
- Native C-level SBI BASE query bypass.

Shared / x86-64:
- Backward upper-32 analysis omitting redundant `movsxd` after 32-bit ops.
- Rotate macro-op fusion to a single `ror` on x86-64.
- Native SBI BASE bypass is shared.

## Verification and measurements

- AArch64 `make -C native test-jit`: 196608 random instructions + directed fusion,
  SXTW, logical-immediate, control-flow, inline-cache, cold-memory, all signed/
  unsigned load/store widths, Sv39 2 MiB prefilled-slot tests, isolated-RAM
  LR/SC reservation invalidation tests (ordinary store same/different granule,
  W/D), and five loop modes covering aligned/misaligned/page-crossing loads,
  mixed load/store, lazy-sxtw S32/non-S32 bitwise mixes, trapping crossing
  stores, and RAM parity checks pass.
- x86-64 parity + directed tests (including the new atomic reservation test)
  pass under `qemu-x86_64`; JNI symbol parity between linux-aarch64 and
  linux-x86_64 libraries passes (101 symbols).
- Real x86_64 host verification (AMD Ryzen 7 7840H, Debian 13, gcc 14): native
  parity/C SR tests, 46 JUnit tests, and DiskBoot benchmark digests pass.
- JUnit suite (52 tests incl. SMP, bitmanip/vector/CPU parity, direct VirtIO
  file/RAM iovec parity, and native flush + async virtual-time-hold test): OK.
- Guest async-flush stress: 10/10 fresh-disk `dd` 4 MiB + `sync` + poweroff rounds
  passed with `POWER_OFF`; reboot on the same disk verified persisted SHA-256 and
  `sha256sum -c` pass.
- Full A20OS guest boot + busybox sha256, python3, sqlite3 demo answers correct.
- A64 earlier optimization set (median, original baseline -> HEAD before this
  change): boot 0.413s -> 0.375s; sha10 0.418s -> 0.354s; pybig 0.340s -> 0.303s;
  sqlite5 1.833s -> 1.532s.
- A64 memory-operand/slot-prefill incremental A/B (guest compute-heavy benchmark,
  median baseline -> new): py1m 0.9407s -> 0.9071s (-3.6%, all 3 new runs below
  all 3 baseline runs); sha50 1.6600s -> 1.6497s (-0.6%); boot neutral within host
  noise. In a full OS task A/B run sha256 median improved 0.0454s -> 0.0443s while
  boot/sqlite were within run-to-run noise.
- A64 x18 extra pin A/B (4 rounds, median baseline -> x18 pin): boot 0.3318s ->
  0.3306s; sha256 0.04438s -> 0.04411s; python 0.20896s -> 0.20879s; sqlite
  0.35372s -> 0.34645s; py1m 0.92821s -> 0.91388s.
- Zero-copy VirtIO block A/B (4 rounds, pre-x18 baseline -> x18+native iovec):
  boot 0.3346s -> 0.3341s; sha256 0.04371s -> 0.04279s (-2.1%); python
  0.20788s -> 0.19642s (-5.5%); sqlite 0.34479s -> 0.35021s (within host noise).
  Isolated x18 -> x18+native-iovec A/B (3 rounds, median) was small/neutral:
  boot 0.32836s -> 0.33201s; sha256 0.04270s -> 0.04252s; python 0.20069s ->
  0.20204s; sqlite 0.34863s -> 0.34774s; 32 MiB guest disk write+read 0.05034s ->
  0.05002s.
- SoftMMU fill counter sample over one guest benchmark session with S-mode slot
  prefill disabled -> enabled: read fills 113,439 -> 107,375 (-5.3%), write fills
  86,623 -> 75,122 (-13.3%).
- A64 short-board A/B (`perf-f780140` tasks, 3 alternating rounds, f780140 ->
  final dev, median): sha256 0.04592s -> 0.04486s (-2.3%); python 0.22622s ->
  0.21726s (-4.0%); sqlite 0.71759s -> 0.66536s (-7.3%); py1m 0.96711s ->
  0.84762s (-12.4%); sha50 2.07594s -> 1.67489s (-19.3%); disk32 2.39483s ->
  1.59641s (-33.3%). Boot was host-noisy in that run; a separate 5-round
  boot-only A/B measured median 1.169s -> 1.099s (-6.0%).
- SBI timer bypass reduced sha50 VM exits by roughly half (measured 50.7k ->
  27.3k); the profile workload including 50 console SHA lines dropped total
  VM exits 47,427 -> 16,947 once the fast UART MMIO path was enabled, and the
  console-output task improved 1.823s -> 1.565s.
- SHA-focused incremental A/B (previous HEAD f706991 -> lazy-sxtw/Stage-A,
  12 runs across 2 boots, `sha256sum` over 50 copies of busybox on tmpfs,
  median): 1.2087s -> 1.1715s (-3.1%; host run-to-run noise is several percent).
  Cumulative full-suite 3-round medians vs the original f780140 baseline:
  sha50 2.6869s -> 1.6008s (-40.4%); disk32 2.1325s -> 1.5721s (-26.3%);
  sha256 0.0460s -> 0.0429s (-6.7%); py1m 1.1138s -> 0.8860s (-20.5%);
  boot ~1.120s -> 1.104s (host-noise dominated).
- SHA-256 native-accelerator incremental A/B vs previous HEAD 6ae9d9b
  (`perf-dev` DiskBoot, 2 alternating boots, 3 repeats of each command per boot;
  host wall medians): single `sha256sum /bin/busybox` 45.9ms -> 39.0ms (-15.0%);
  50-file direct args 1191.3ms -> 946.6ms (-20.5%); 50-file single-process
  pipeline 1112.5ms -> 860.8ms (-22.6%); 50 separate invocations loop
  1559.5ms -> 1282.4ms (-17.8%); non-SHA `busybox true` x50 remained within host
  noise (268.6ms -> 246.4ms). Guest digests for `/bin/busybox` and the 50-copy
  pipeline matched expected SHA-256 values, and `fallback=0` on all runs.
- SHA native helper differential tests cover 1..64 round-loop counts, partial
  budgets, cross-page windows, non-canonical/unaligned fallback, 1..48 schedule
  counts with partial budgets, and 1..16 input byte-swap words with exact
  temporary-register parity; A64 and x86-64 parity suites and 52 JUnit tests
  pass.
- Final remaining-bottleneck round incremental A/B vs previous HEAD 745287e
  (AArch64 `DiskBoot`, 8192-step slices, 2 variants alternating across 3 boots;
  host wall medians, boot heavily host-noise-dominated): single
  `sha256sum /bin/busybox` 38.0ms -> 33.5ms (-11.8%); 50-file direct args
  (one `sha256sum` with 50 paths) 1056.2ms -> 820.0ms (-22.4%); 50 separate
  invocations loop 1437.1ms -> 1142.9ms (-20.5%); non-SHA `busybox true` x50
  277.8ms -> 265.9ms (within host noise; earlier no-input rounds ~250ms);
  Python 1M squares 909.6ms -> 828.6ms (-8.9%). Harness-side
  `System.in.available()` accounts for ~250ms of a direct50 run on this host
  (measured via temporary DiskBoot instrumentation), so emulator-library gains
  are larger than the wall-clock deltas. Guest SHA digests, persistence across
  reboot (`saved.bin` SHA and SQLite count 1->2), and `fallback=0` verified.
- Native/budget-tail profiling (boot+single+direct50): L1 jump-cache dispatcher
  iterations ~12.0M -> ~2.9M; `budget < TB` single-step iterations ~8.7M ->
  ~0.73M; `rv64_jit_helper_csr` calls ~897K -> ~214K; Java pull profile
  ~171ms -> ~53ms; JIT compile count ~170K -> ~65K. These counts are
  deterministic instrumentation observations, while wall-clock benefit was
  confirmed by alternating A/B above.
- Verification for this round: AArch64 `make test-jit` (196608 random + directed
  + SHA + tail/chain tests) passes; x86-64 parity under `qemu-x86_64` passes
  (including the fixed Zba `.uw` multi-instruction case); JUnit suite 52 tests
  passes (CPU/SMP/vector/bitmanip/PFlash/VirtIO native I/O), JNI symbol parity
  101 symbols OK; x86-64 runtime microbenchmarks (ALU and mixed load/store,
  whole-budget and 8192-step chunks) show no consistent regression (changes
  within qemu-x86_64 noise; A64-specific new paths are compile-gated out on
  x86-64).
- x86-64 runtime microbenchmarks under `qemu-x86_64` (200M guest insns):
  rotate+word 0.0331s (baseline 0.0332s); word-chain 0.2099s (baseline 0.2099s);
  mixed ALU+memory 0.1661s (baseline 0.1664s): no regression. New SBI timer and
  fast UART paths are shared C/SlowMMU paths and pass the x86-64 JIT parity suite.

## Evaluated and reverted (measured regression or no gain)

- x86-64 inline per-site L1 JALR lookup probe: py1m ~-1% but direct50
  ~+1% and larger TBs; not a consistent obvious gain, reverted.
- x86-64 direct-ABI SHA helper call (bypassing the generic helper-call
  trampoline): within noise across single/direct50/loop50/py1m; reverted.
- x86-64 TB window 96 -> 127 instructions: py1m/single regressed ~1-1.5%;
  kept the 96-instruction cap.
- x86-64 SSSE3-vectorized SHA loadswap copy: no consistent A/B gain and
  py1m/single noise; reverted.
- AArch64 ALU + zero-test branch fusion into ADDS/ANDS: neutral A/B; reverted.
- AArch64 TB window 255 -> 128 instructions: boot/direct50 not consistently
  better; kept 255.
- AArch64 SHA helper redundant pre-call GPR sync removal: neutral within host
  noise; reverted.
- A64 rotate+XOR folding into shifted-register `eor ..., ror #k` for lazy S32
  loops: isolated SHA round-loop microbenchmark regressed ~15% (35.1ms ->
  40.5ms) despite fewer instructions, due higher latency/port pressure on the
  shifted-ROR critical path; reverted.
- A64 conditional-branch fallthrough trace inlining (forward same-page branches
  with cold side-exit stubs): full SHA/loop workloads regressed ~25%, as static
  fallthrough selection often traced the cold path in UBSan-guarded guest
  kernel code; reverted.
- Java-side lazy vector-state sync skip experiment (skipping vector JNI/Java
  copy when vstate CSRs are zero): no obvious consistent timing gain and
  whole-register vector edge cases would need explicit dirty tracking; not
  landed.
- Unconditional Tier-0 compilation of every TB (window 48, full-speed or cheap
  Tier-0) followed by hotness promotion: extra upgrade compile/code and the
  prologue heat check on all hot paths regressed whole workloads by ~10-25%;
  reverted in favor of the conditional cold-window design above.
- Hotness-gated Tier-0 interpreter / Tier-1 JIT: per-instruction C interpreter cost
  exceeded saved compile cost in this single-pass JIT; 1-10% slower, reverted.
- Persistent static ABI GPR pinning (4 globals, minimal sp/ra, and persistent
  x18-sp-across-TBs variants): displaced hot loop pins / added spill overhead and
  sync stores; 1-4% slower, reverted. Per-TB dynamic pinning (now up to 19 slots,
  including x7..x9/x30) is retained instead.
- Return-site inline cache: mostly polymorphic returns, overhead on miss; reverted
  (call-like JALR inline cache retained).
- Per-loop single-entry SoftMMU load cache (tag/addend in spare host registers):
  removed lookup instructions on hits but added alignment/miss branches; A/B on
  sha50 showed no consistent gain and mixed load/store loops regressed ~3%.
  Reverted in favor of the lazy-sxtw and direct-address work above.
- Sv39 512-entry full-superpage SoftMMU prefill into the 4096-entry direct-mapped
  table: heavy collisions caused repeated refills; 15-25% slower, reverted. The
  retained replacement is the bounded 16-entry (64 KiB host slot) prefill above.
- A64 per-TB inline and shared-generated superpage refill helpers in memory miss
  stubs: per-TB stubs bloated TBs (10-25% slower); shared helpers still added
  off-path call overhead on all misses without net gain on this host. Reverted in
  favor of the bounded C-level slot prefill.
- Single-hart SBI RFNC bypass: no measurable gain and skipped Java-side TLB state;
  reverted (BASE and timer bypass retained).

## Scope exclusions (per user criterion)

User criterion: omit an item from this pass only if measurements show no obvious
positive gain or it causes an x86-64 regression; otherwise it is not omitted.
Applied per item:

- Host `mmap` Fastmem: excluded under this criterion. After the register-offset
  memory and superpage-slot work, the SoftMMU hit path is already a compact tag +
  addend table lookup; adding an avoidable-range check for a host linear fast
  window costs as much as that lookup. Full signal/guard-page Fastmem would
  require replacing Java sparse 64 KiB RAM/export/import semantics and precise
  SIGSEGV recovery for guest page faults/MMIO/SMC, with no demonstrated net gain
  on this host and substantial x86-64 correctness risk.
- Full software return-address stack / RSB: evaluated a 1024-entry direct-mapped
  return-target cache (96% hit rate in a py1m trace). The call/ret microbenchmark
  improved only ~1.5% (0.08429s -> 0.08299s); full guest A/B showed no consistent
  obvious gain and occasional regression from cache-clear / lookup overhead.
  Excluded under the criterion; full shadow-stack push/pop adds more per-call
  overhead than the measured return lookup benefit.
- Full bidirectional split-buffer hot/cold layout: implemented and measured.
  py1m regressed ~1.2%, sha50 improved ~2.5%, boot was neutral; net result was
  not a consistent obvious gain, so excluded under the criterion (per-TB cold
  sections for helper/memory slow exits remain in place).
- High-frequency SBI timer bypass was initially excluded on the earlier short
  py1m sample, then re-measured on sha50 where ~24k legacy set_timer ecalls per
  run were observed; it is now retained (CLINT-backed legacy EID 0/TIME fid 0
  only), while SBI RFNC bypass remains excluded.
- Hotness-gated Tier-0 interpreter / Tier-1 JIT: measured 1-10% slower because
  per-instruction C interpreter cost exceeded saved JIT compilation; excluded.
- Full multi-register static ABI pinning: persistent static sp/ra and global
  register variants measured 1-4% slower; excluded under the criterion. The
  per-loop dynamic 19-slot pinning (including volatile x7..x9/x30) is retained.

Remaining deferred architectural notes (not required for this criterion pass):
- Full split-buffer for system/FP/vector inline stubs (per-TB helper/memory cold
  sections already out-of-line).

## Pure-C platform/host-services parity pass

The pure-C `libocriscv` core now implements the Minecraft mod's device and host-service
surface independently of the JVM and Minecraft:

- Devices: UART16550, Syscon, CLINT, Goldfish RTC, fw_cfg, framebuffer, PFlash CFI01
  (sparse pages + JIT mirror), VirtIO-MMIO block/console/net/input/GPU/sound/SCSI/OC
  bridge/Gfx channel, VirtIO-PCI modern block, Bochs VBE display, GfxAccel 2D accelerator,
  PCIe ECAM host bridge, AC'97/HDA/SB16 audio, USB UAC1 audio + USB BOT mass storage, and
  xHCI 1.0 host controller with isochronous/bulk/control transfers.
- Host services: SVHD sparse backend; raw/gzip/qcow2/vhd/vhdx/vmdk/vdi image readers with
  CRC32C validation and DEFLATE; zlib stored compressor/full inflater; ISO9660 listing/read;
  IMA-ADPCM; H.264 + Opus; audio ring mixer; VT100/ANSI terminal state; OCDA optical archive;
  UEFI PE32+ relocation loader, FAT12/16/32 ESP reader with VFAT LFN, GPT/MBR/El Torito
  scanner, UEFI NVRAM sparse tri-state snapshot codec; ARP/IPv4/ICMP/DHCP/DNS + UDP/TCP
  forwarding-hook user-mode network stack; RAM/CPU snapshot export/import/file APIs.
- Standalone client: `native/build/ocriscv-cli` exposes every device (`--pflash`,
  `--virtio-*`, `--pci`, `--bochs-display`, `--xhci`, `--ac97`, `--hda`, `--sb16`, ...),
  auto-detects all disk image formats on `--drive`/`--scsi-drive`/`--virtio-pci-blk`,
  supports `--snapshot-save/--snapshot-load`, `--disk-info`, and `--iso-list`.
- Java integration: `com.ocriscv.platform.NativePlatformBridge` exposes the C host services
  through JNI (19 platform entry points + Syscon device) with graceful Java fallback;
  `ImaAdpcmCodec`, `VirtualDiskImageFactory`/`NativeDiskImageReader` and `SysconDevice` route
  through the native core when the library is loaded.

Verification (no JIT translation or hot-path code changed in this pass):
- AArch64 Linux: `make -C native test-core` -> `PLATFORM_TEST_OK`, `CLI_DTB_TEST_OK`,
  `CLI_SMOKE_TEST_OK`; `make -C native test-jit` -> JIT differential parity OK.
- x86-64 Linux (tailscale host): clean rebuild of tests, `test-core` and `test-jit` both pass;
  `make verify-aarch64` reports Linux JNI symbol parity OK (159 symbols across both .so files).
- Standalone JNI harness on AArch64 exercised ADPCM encode/decode/encode-into, disk
  probe/open/read/close, format-name mapping, and Syscon device lifecycle.

### Additional pure-C parity additions (second pass)

- **ScreenT4 Stream V3**: pure-C tile codec (`ocriscv_screen_stream_encode/decode/validate`) with
  zlib-wrapped 32x32 tile ops (COPY_RECT, SOLID, PALETTE4/8, XOR delta, raw RGB24, RGB565) and
  chunk slicing; tested on keyframes, P-frames, all six ops, malformed streams and pixel equality.
- **GPT repair**: pure-C `ocriscv_gpt_repair_after_download()` with CRC32 validation, primary/backup
  GPT relocation and protective-MBR update/synthesis; tested including primary recovery from backup.
- **Network host backend**: POSIX socket backend for the pure-C user-mode stack (getaddrinfo DNS,
  UDP NAT sockets, TCP proxy with handshake/data/ACK); tested with localhost UDP echo, DNS and TCP
  connections; `ocriscv-cli --virtio-net` attaches it by default.
- **USB HID**: pure-C boot keyboard and absolute tablet (descriptors, HID class requests, LED state,
  report queues, coalesced tablet moves); xHCI now exposes default keyboard/tablet on ports 1/2.
- **Java native routing**: `GoldfishRtcDevice` (external-time RTC core + state/NBT bridge),
  `Pe32PlusLoader` (native inspect/load when the RAM has a native machine handle), plus JNI
  wrappers for zlib, terminal, ScreenT4 stream, network stack and GPT repair in
  `NativePlatformBridge` (Linux JNI symbol parity now 194 exports).
- Verification: AArch64 `test-core` and x86-64 remote clean `test-core`/`test-jit` pass; JNI symbol
  parity verified across both Linux `.so` files; standalone Java JNI harness verified expanded
  bridge methods (ADPCM, disk image handle, Syscon, terminal, ScreenT4 stream, zlib, network stack state).

### Third parity pass (SMP, UART/fw_cfg/RTC/PE Java routing)

- Pure-C control loop now schedules up to 8 harts round-robin with per-hart CLINT
  timer/IPI views, WFI-aware idle selection, per-hart MMIO completion/SBI handling, and
  Host SBI HSM start into Supervisor mode (a0=hartid, a1=opaque), verified by a 2-hart
  spin-loop test and an SBI HSM start test.
- Added block-backend ISO9660 list/read API, C UART host-TX/query/state export-import APIs,
  and fw_cfg state accessors.
- Java thin routing extended to `Uart16550Device`, `QemuFwCfgMmioDevice`, `GoldfishRtcDevice`,
  `SysconDevice`, `Pe32PlusLoader`, `ImaAdpcmCodec`, and disk image factory/readers; all keep
  Java fallbacks when native is unavailable.
- Validation: AArch64 `test-core` passes; x86-64 clean rebuild `test-core` + `test-jit` pass;
  Linux JNI symbol parity OK (232 symbols); standalone Java harness verifies UART, RTC, ADPCM,
  disk image and Syscon native paths.

### Fourth parity pass (pure-C DEFLATE compressor + UEFI NVRAM Java routing)

- Added `ocriscv_zlib_compress()`: a pure-C fixed-Huffman LZ77 DEFLATE compressor
  (hash-chain matcher, lazy stored-block fallback for incompressible payloads), paired
  with the existing stored/fixed/dynamic RFC1951 inflater. `ocriscv_zlib_compress_stored()`
  remains unchanged for callers/tests that expect raw stored streams.
- Added `ocriscv_uefi_nvram_encode_sparse()` / `ocriscv_uefi_nvram_decode_sparse()` so
  independent C clients and JNI share the exact tri-state sparse NVRAM format without
  materializing a 32 MiB flash image. `ocriscv_uefi_nvram_encode()` now uses the pure-C
  compressed encoder; decode validates header/geometry/CRC32/DEFLATE/sentinel/`_FVH`
  before atomically loading pages.
- Added JNI `nativeNvramEncode`/`nativeNvramDecode` in `NativePlatformBridge`.
  `UefiNvramStore.encodeSparseBytes`/`decodeSparseBytes` now route through the pure-C
  codec when native is available, retaining the Java codec as fallback and preserving
  async/atomic file writes and corrupt-file quarantine recovery in Java.
- Verification:
  - AArch64 Linux: `make -C native test-core` -> `PLATFORM_TEST_OK`, `CLI_DTB_TEST_OK`,
    `CLI_SMOKE_TEST_OK`, `Core/CLI tests OK`; `make -C native test-jit` -> reflect/JIT
    differential parity + directed tests OK (including the SFENCE fixmap remap test).
  - x86-64 Linux (tailscale host): clean rebuild of tests; `test-core` and `test-jit` pass.
  - Linux JNI symbol parity OK (234 symbols across both `.so` files).
  - Standalone Java JNI harness on AArch64 verified native->Java and Java->native
    DEFLATE/NVRAM interoperability (native 683 B vs Java 700 B on the fixture), sparse
    round-trip CRC equality, atomic save/load, and corrupt-file quarantine recovery.

### Fifth parity pass (pure-C Linux Image/ELF/initrd/FDT boot routing)

- Added JNI `nativeBootLinux` in `NativePlatformBridge`, exposing the pure-C
  `ocriscv_boot_linux_image()` core to the Java mod. The C loader validates RISC-V
  ELF64 machine/segments (now rejecting non-RV64 ELF and out-of-RAM PT_LOAD segments),
  loads Linux `Image` or ELF64 kernels, places optional initrd and generated FDT,
  applies an optional 64-byte `/chosen/rng-seed`, and resets hart 0 into Supervisor
  mode with Host SBI state (`a0=0`, `a1=dtb`).
- Added `DeviceTreeBuilder.buildLinuxBootConfig()` / `nativeFlags()` and a `Config.rngSeed`
  field so the legacy thread-default Linux boot configuration maps identically to the
  native FDT flags and passes a fresh random seed through the C boot path.
- `LinuxBootLoader.loadLinux()` now routes kernel/initrd/FDT loading through the pure-C
  core whenever guest RAM is native-backed, retaining the original Java loader as the
  fallback for pure-Java mode and retrying Java on native rejection.
- Verification:
  - Added C `test_linux_boot()` covering Linux `Image` + initrd + FDT bootargs/rng-seed,
    ELF64 PT_LOAD entry translation/BSS zeroing, and malformed ELF rejection.
  - AArch64 `make -C native test-core` and `test-jit` pass; x86-64 remote clean
    `test-core` and `test-jit` pass; Linux JNI symbol parity OK (235 symbols).
  - Standalone Java JNI harness on both AArch64 and x86-64 verified the actual
    `LinuxBootLoader` native path (thread-default FDT flags, initrd/FDT placement,
    native kernel/initrd RAM contents, Supervisor CSRs/registers, and DTB nodes).

### Sixth parity pass (GPT repair Mode A Java routing)

- Added JNI `nativeGptRepairBackend` with a synchronous Java `BlockBackend` callback
  adapter invoking the pure-C `ocriscv_gpt_repair_after_download()` core directly on
  the live backend (no full-disk copy), and a `NativePlatformBridge.gptRepairBackend()`
  wrapper. C GPT parsing now also rejects oversized partition-entry tables before
  unsigned LBA subtraction.
- `GptImageRepair.repairAfterDownload()` (Mode A) routes through the C core when native
  is available and maps the result fields/summary back to `RepairResult`; it falls back
  to the original Java implementation on unavailable native or pure-Java mode. Mode B
  (`autoHealIfSafeOnOpen`) kept its Java non-destructive guard in that pass (routed to
  pure C in the Mode B extension below).
- Verification:
  - Local AArch64 and remote x86-64 `test-core` / `test-jit` pass; JNI symbol parity OK
    (236 symbols).
  - Standalone Java differential harness on both AArch64 and x86-64 ran identical disk
    fixtures with native enabled vs disabled and verified identical `RepairResult`
    flags/geometry and byte-for-byte written sectors for 128-entry and 8-entry GPT
    relocation, corrupt-Primary backup recovery, missing-PMBR synthesis, and MBR-only
    no-op cases.


### GPT repair Mode B extension

- Added pure-C `ocriscv_gpt_auto_heal_on_open()` implementing the non-destructive open-time
  guard: O(1) healthy fast path, power-of-two backup probing, pre-write all-zero check on
  `[newBackupTblLba .. diskLastLba]`, primary-only repair preserving a valid smaller Backup
  `LastUsableLBA`, and protective-MBR update/synthesis. Added JNI
  `nativeGptAutoHealBackend` + `NativePlatformBridge.gptAutoHealBackend()`.
- `GptImageRepair.autoHealIfSafeOnOpen()` now routes through the C core when native is
  available, preserves the `SparseDiskBlockBackend.flushAsync()`/`flush()` behavior, and
  falls back to Java otherwise.
- Verification: local AArch64 and remote x86-64 `test-core`/`test-jit` pass; standalone Java
  differential harness passes Mode A + Mode B cases (4G-in-8G heal, corrupt-primary 4G
  power-of-two recovery, dirty-EOF refusal, PMBR-only synthesis, healthy no-op, MBR-only
  no-op) with byte-identical disk output vs the Java fallback on both architectures.

### Seventh parity pass (FAT ESP reader + firmware media scanner Java routing)

- Fixed pure-C FAT parity gaps: FAT32 root directory cluster lookup, VFAT LFN
  UTF-8/surrogate decoding and sequence clearing, NTRes short-name lowercase flags,
  and added public `ocriscv_fat_stat()`.
- Added callback-backed JNI FAT APIs (`nativeFatProbeBackend`, `nativeFatStatBackend`,
  `nativeFatListBackend`, `nativeFatReadFileBackend`) that open the live Java
  `BlockBackend` transiently through the pure-C `ocriscv_fat_*` core with no native
  handle leak. `FatEspReader.open/exists/listDirectory/readFile` route through C when
  available and preserve the exact Java limit/error/fallback behavior.
- Fixed pure-C firmware scanner parity: bounds-checked El Torito FAT size probe,
  boot-entry numbering across BIOS/EFI catalog sections, and GPT-ESP fallback image
  length. Added JNI `nativeFirmwareScanBackend` + `NativePlatformBridge.firmwareScanBackend()`;
  `ElToritoGptScanner.scan()` maps full partition/ESP/GUID/signature metadata from C,
  deduplicates duplicate-range El Torito/GPT entries like Java, and keeps Java fallback.
- Verification:
  - Local AArch64 and remote x86-64 `test-core` / `test-jit` pass; Linux JNI symbol
    parity verified across both `.so` files.
  - Standalone Java differential harness on both AArch64 and x86-64 verified native vs
    Java fallback equivalence for FAT12/16/32 with nested directories/LFN/binary files,
    max-size errors, and scanner fixtures (hybrid ISO+GPT+El Torito, BIOS section before
    EFI section, 5 GiB GPT/MBR partition offsets, empty disk, multi-entry GPT).

### Eighth parity pass (Bochs/VBE PCI display device Java routing)

- Extended the pure-C Bochs display core for standalone (bus/framebuffer-optional)
  use with public MMIO read/write, preferred-resolution update, reset, EDID copy, and
  full register-state export/import APIs (`ocriscv_bochs_state_t`), preserving the
  attached PCI-bus/framebuffer behavior used by the CLI.
- Added JNI Bochs APIs in `NativePlatformBridge`; `BochsDisplayPciDevice` now delegates
  its EDID/DISPI/VGA/QEXT BAR2 register state, mode-set detection, EDID generation,
  clamping, reset and snapshot state to the pure-C core while Java retains PCI config
  space, framebuffer/native-VRAM sync, and mode-listener orchestration (with fallback).
- Verification: local AArch64 and remote x86-64 `test-core`/`test-jit` pass; standalone
  Java differential harness on both architectures matched native vs Java fallback across
  PCI identity/EDID checksum, GETCAPS readback, 16 MiB VRAM/64K bank, QEXT registers,
  800x600 mode-set + listener + framebuffer update, VGA blanking, virtual-size/offset
  clamping, NBT save/load round-trip, preferred EDID update and reset.

### Ninth parity pass (PFlash CFI01 Java device routing)

- Extended pure-C PFlash core with observer callbacks (`on_mode`/`on_bytes`/`on_fill`),
  full CFI state export/import (`ocriscv_pflash_state_t`), sparse page import, dirty
  generation helpers, raw byte read, and page classification; write-buffer commits coalesce
  contiguous entries exactly like the Java listener contract.
- Added JNI PFlash APIs and routed `PFlashCfi01Device` read/write CFI01 state machine,
  raw/page access, sparse load/template load, mirror listener callbacks, CRC32, dirty
  tracking, export/visit chunk traversal, reset and NBT state through the pure-C core,
  retaining the Java implementation as fallback. Native resources are released on
  EDK2 detach / finalization.
- Verification: local AArch64 and remote x86-64 `test-core`/`test-jit` pass; standalone
  Java differential harness on both architectures matched native vs Java fallback across
  CFI01 ID/CFI/read-array/status, lock/program/bitwise-AND, contiguous 32-word buffered
  write + coalesced listener callback, sector erase/fill event, 64 KiB export/visit,
  mid-buffer NBT save/load completion, tri-state sparse load/classify/CRC, read-only
  protection, SharedReadOnlyImage template devices, dirty generation guards and markDirty.

### AArch64 CoreMark/Dhrystone P0-P3 optimization pass

- P0 A64 hot-loop instruction fusion (`jit_a64_translate.h`):
  - Address generation: `SLLI 32; SRLI (32-k); ADD base` (including
    interleaved independent pure-ALU chains) becomes one A64 extended-register
    `ADD Xd, Xbase, Windex, UXTW #k`; liveness/alias checks protect traps and
    architectural visibility, `Rn=31`/SP is avoided for guest `x0` bases, and the
    producer `SXTW` is dropped when only `low32(index)` is consumed and the W
    result is overwritten before any observation.
  - Bitfield extraction: right shift (`SRAI/SRLI/SRAIW/SRLIW`) plus `ANDI`
    low-mask (`2^w-1`) becomes a single `UBFX` emitted at the shift position
    (still before any interleaved source rewrite), with dead-temp checks and
    exclusion of the existing ANDI+branch zero-test path.
  - Multiply-add: `MULW+ADDW` / `MUL+ADD` becomes `MADD` when the product temp
    is dead after the add; W sign extension is preserved via `SXTW` when live
    and skipped when unobserved.
- P1 SoftMMU repeated-address/page access (`jit_a64_translate.h`,
  `jit_a64_emit.h`, `jit_a64_atomic.h`):
  - Added a per-TB last-page scalar load cache in spare callee-saved registers
    (`x22..x29`; single-hart loop TBs only, non-tier0). The expected page tag is
    derived from the existing page+width-crossing check; cache hits bypass the
    SoftMMU table load chain (`softmmu_r_active` -> index -> tag/addend), while
    normal hits/cold refills update the cache. Every memory cold stub and AMO
    invalidates the tag so zero-page allocation, PTE/SMC/slow-bit/MMIO/refill
    transitions remain exact. A previous adjacent load/store tag-index reuse
    variant was measured ~1.8% slower on the list loop and was replaced.
  - Added `check_load_page_cache` covering zero-page allocation, store-driven
    invalidation, repeated same-page hits and budget-tail TBs.
- P2 state-machine branches / short TB overhead (`ocriscv_jit.c`,
  `jit_a64_emit.h`, `jit_a64_translate.h`):
  - Forward conditional branches during Pass 1 now continue tracing their
    fall-through path in the same TB; the taken path is an out-of-line
    chainable exit with a per-branch dirty snapshot. Backward branches and
    unconditional/terminating instructions still end the TB. `RV_JIT_A64_TRACE_MAX_INSNS`
    bounds traced blocks to 32 instructions to limit cold compile/code bloat.
  - Zero-compare conditional branches emit `CBZ/CBNZ` instead of `CMP+B.cond`;
    terminal branches favor fall-through layout; `a64_analyze_upper32` treats
    conditional branches as full-state observation barriers for SXTW elision.
  - Non-loop pinning threshold raised 3 -> 6 to cut short-TB register
    spill/reload overhead (score 3 from a branch-only operand no longer pins).
  - All A64 JALR sites (including returns) now use per-site monomorphic inline
    cache slots in `ctx->jit_icache`; otherwise `RET` used the shared hashed L1
    lookup path.
  - Extended `check_directed` to follow real control flow, added forward-branch
    trace/CBZ directed coverage, and kept the existing fusion/SXTW/mem-width tests.
  - Evaluated branch-trace cold-compile tradeoff: with trace bound 32, Linux
    boot marker measured ~0.311 s vs ~0.293 s pre-optimization on this host
    (the uncapped trace was ~0.333 s); CoreMark/Dhrystone/hot-loop gains below
    remain.
- P3 ASID TLB flush (`ocriscv_native.h`, `ocriscv_native.c`):
  - Added per-hart `tlb_asid_gen[65536]`, an `asid_gen` stamp on each TLB
    entry, and 8 KiB per-ASID superpage presence bits. TLB hits, superpage
    prefills and fetch superpage recording validate the stamp; `SFENCE.VMA x0,asid`
    bumps the generation in O(1) (full flush on generation wrap), and only full
    flushes when that ASID has a live superpage range. SoftMMU matching-ASID
    context flush/sync semantics are retained.
  - `check_asid_generation` covers independent ASIDs, ASID reuse, per-VA ASID
    invalidation, 32-bit generation wrap and 2 MiB superpage fallback.
  - SFENCE microbenchmark (pinned core 6, 1M/5M/50k/5M samples, ns/op):
    all-pages 100.9/101.8, one-page 10.86/10.86, ASID-all **88.2/90.8**
    (was ~1705), ASID-one-page 10.27/10.27.

Verification:
- AArch64: `make -C native test-core` -> `PLATFORM_TEST_OK`,
  `CLI_DTB_TEST_OK`, `CLI_SMOKE_TEST_OK`, `Core/CLI tests OK`;
  `make -C native test-jit` -> 196608-instruction differential parity and all
  directed fusion/SXTW/mem-width/superpage/SHA/SFENCE/ASID/page-cache tests pass.
  Linux boot + loops cpio and Alpine CoreMark/Dhrystone ram.cpio complete with
  poweroff, CoreMark validation CRCs and Dhrystone final-value checks.
- x86_64 (remote tailscale amd64 host, clean HEAD source): `test-core` and
  `test-jit` pass; shared P3 TLB code compiles/validates without regressions.
- Rebuilt packaged Linux JNI libraries from clean committed HEAD for
  `linux-aarch64` and `linux-x86_64`; symbol parity verified (275 Java_ symbols).

Benchmarks (standalone C CLI, AArch64 Qualcomm Oryon host, pinned core 6,
Linux 6.18.68 guest, 1 vCPU / 512 MiB, same image/cpio as the baseline report):

| Metric | Pre-optimization | Final | Change | QEMU TCG | Final vs QEMU |
|---|---:|---:|---:|---:|---:|
| CoreMark iterations/s (100k) | 5,080 | **6,666.7** (15.000 s) | **+31.2%** | 3,926 | **1.70×** |
| Dhrystones/s (20M) | 6,325,000 | **7,004,271** (2.8554 s) | **+10.7%** | 2,976,000 | **2.35×** |
| Matrix loop | 224.43 ms | **201.9 ms** | +11.2% | 210.31 ms | **1.04×** |
| Linked-list loop | 611.63 ms | **315.2 ms** | +94.1% | 622.72 ms | **1.98×** |
| Byte-string loop | 439.32 ms | **227.8 ms** | +92.9% | 621.50 ms | **2.73×** |

(Relative to the SFENCE-only "optimized" table 5,110 / 6,122,000, the final
throughput gains are +30.5% CoreMark and +14.4% Dhrystone.)

### Follow-up A64 hot-loop pass (per-site page caches + shift-pair extension fusion)

- Per-load-site page cache (`jit_a64_emit.h`, `jit_a64_translate.h`,
  `jit_a64_atomic.h`, `jit_a64_vector.h`):
  - Extended the loop page cache from one shared callee-saved pair to up to
    four independent per-load-site slots. After guest pinning, free host
    registers (including caller-saved registers not used by guest pins) are
    assigned as tag/addend pairs; `call()` invalidates caller-saved tag
    registers after any C helper, and all memory cold stubs/AMOs invalidate all
    slots before refill/allocation.
  - Cached-load misses now branch to out-of-line per-site table-lookup stubs,
    keeping the hot cache-hit path as tag check + addend move + load (no
    unconditional skip branch).
  - Fixed a latent refill-path bug from the first page-cache pass: the C refill
    helper clobbers x2, so the cold resume path now recomputes the expected
    page tag from the preserved VA (x1) before updating the site cache.
- Shift-pair extension fusion (`a64_find_ext_fuses`):
  - `SLLIW/SLLI k` followed by a matching `SRAIW/SRAI` or `SRLIW/SRLI k`
    (including interleaved pure-ALU instructions and in-place destinations)
    becomes a single `SBFX`/`UBFX` low-bit extension; source/temp liveness,
    alias and observation checks are enforced.
  - Added `extfuse` directed parity coverage; the page-cache test continues to
    cover zero-page allocation, store invalidation, multiple load sites and
    refill resume. Evaluated an additional zext+shift address-chain pass but
    reverted it after measuring no gain.
- Verification: local AArch64 `test-core` and `test-jit` pass; remote clean
  x86_64 `test-core` and `test-jit` pass; Linux aarch64/x86_64 JNI libraries
  rebuilt from clean HEAD with 275-symbol parity. Linux loops cpio and
  CoreMark/Dhrystone ram.cpio pass validation and poweroff.
- Benchmarks (same AArch64 Oryon host, pinned core 6; 3 official runs for
  CoreMark/Dhrystone, 6 loop samples over 2 process runs):
  - CoreMark (100k): median **14.560 s / 6,868.1 iter/s** (runs
    14.629/14.5549/14.560 s), +3.0% vs previous 15.000 s, **+35.2%** vs the
    original 5,080 iter/s baseline and **1.75×** QEMU TCG.
  - Dhrystone (20M): median **2.8574 s / 6,999,370 runs/s**, +10.7% vs original
    6,325,000 baseline and **2.35×** QEMU TCG.
  - Matrix/bitfield loop: median **186.5 ms** (was 201.9 ms in the previous
    pass, 224.43 ms originally, 210.31 ms QEMU) -> 1.13× vs QEMU.
  - Linked-list loop: median **315.7 ms**; byte-string loop: **227.0 ms**
    (QEMU 622.72 ms / 621.50 ms).

### x86_64 follow-up pass

- Shift-pair extension fusion (`x64_find_ext_fuses` in `ocriscv_jit.c`):
  - The x86_64 backend now fuses `SLLI/SLLIW k` followed by matching
    `SRLI/SRLIW/SRAI/SRAIW k` into a single `MOVSX/MOVZX/MOVSXD/MOV` for
    common 8/16/32-bit widths, including interleaved pure-ALU instructions and
    in-place destinations; source/temp liveness and rotate-fusion exclusion
    are checked so lazy constants and `zf_reg` state stay coherent.
- ASID-aware SFENCE on x86_64: the JIT's deferred SFENCE metadata now carries
  the rs2 register index just like A64, so x86_64 also uses the shared
  per-ASID TLB generation counters for `SFENCE.VMA` ASID flushes (including
  generation wrap and superpage fallback).
- Verification: remote tailscale x86_64 `test-core`/`test-jit` pass; the
  directed `extfuse` and ASID SFENCE fixmap tests run on both architectures.
  Packaged Linux aarch64/x86_64 JNI libraries are rebuilt from clean HEAD with
  275-symbol parity.
- x86_64 benchmark (Ryzen 7 7840H remote host, pinned core 6, 4 alternating
  runs, same Alpine Image/ram.cpio):
  - CoreMark (100k): base median **10.0033 s / 9,996.7 iter/s** -> new
    **9.7484 s / 10,258.1 iter/s** (**+2.6%**).
  - Dhrystone (20M): base **1.9081 s / 10,481,631 runs/s** -> new
    **1.9104 s / 10,469,012 runs/s** (neutral, -0.1%).
