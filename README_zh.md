# AeroVM

[English](README.md) | [插件 SDK 开发指南](docs/PLUGIN_SDK_GUIDE.md) | [性能调优笔记](PERFORMANCE_NOTES.md)

**AeroVM** 是一个超轻量级（剥离符号后单二进制同时支持双架构仅 **`783.3 KiB – 1.50 MiB`**）、零外部编译依赖的纯 C11 **多指令集（`RISC-V RV64GCV+Svadu` 与 `LoongArch64 LA64 v1.10`）跨架构原生 JIT 虚拟机监控器（VMM）** 与 **RISC-V SBI v3.0 标准执行环境（SEE）**。

只需标准 C11 编译器即可在 3 秒内完成全量编译（零第三方编译期依赖）。AeroVM 通过无中间层开销的共享单分支 `SoftMMU` 与统一宿主寄存器分配原生后端（`x86-64` / `AArch64` `MAP_JIT`），在不引入 **0.0%** RISC-V 热路径损耗的前提下实现了 `LoongArch64` 原生 JIT 与完整特权架构支持，并通过分层零侵入模块化设计提供 `--bios` 外部 M 态固件链、QEMU 命令行直通兼容层、陷阱期 RISC-V Semihosting、双架构 GDB 特权 CSR 导出与零链接 `.so` SoC 插件生态。

## 核心架构特性

- **零跨架构与模块化损耗的双指令集引擎（`RISC-V 64` + `LoongArch64`）**：
  - **RISC-V（`--arch riscv64`）**：完整支持 `RV64IMAFDCV`（`GCV`, `VLEN=128`）、`Zba/Zbb/Zbc/Zbs`、`Zicbom/Zicboz`、`Zicond`、`Sstc`、`Svpbmt` 与硬件 **`Svadu`**（`Sv39/Sv48/Sv57`）；既可使用内置双层 **RISC-V SBI v3.0（`0x03000000`）** 快路径固件，也可通过 `--bios` 直接引导 **RustSBI** / **OpenSBI**（`fw_dynamic` / `fw_jump`）与 **U-Boot SPL** 真实 M 态固件。
  - **LoongArch64（`--arch loongarch64`，支持 `EM_LOONGARCH (258)` ELF64 与 `0x6264` PE/EFI Linux `Image` 自动识别）**：完整实现 `LA64` v1.10 非特权与特权级架构（`PLV0..PLV3`、32 个 GPR、32 个 FPR、8 个条件标志 `$fcc0..$fcc7`、全套 CSR、`CPUCFG`、`IOCSR` 多核 IPI 与信箱、10 MHz 恒定频率计时器与内部倒计时定时器中断 IRQ 11）、`DMW0..3` + 64 项统一 `MTLB` + `PWCL`/`PWCH` 硬件多级页表遍历（`HPTW`）+ 软件 `TLBRENTRY`/`LDDIR`/`LDPTE`/`TLBFILL` 重填异常、新世界 UEFI + FDT Linux 引导协议与原生 Pass-1 JIT。
  - **核心热路径严格冻结（0.0% 性能回归）**：`aerovm_cpu_t` 热区字段偏移由编译期 `_Static_assert` 锁定（确保 x86-64 `[rbx + disp8]` 短偏移寻址不变）；冷启动编排（`--bios` / `--load` / QEMU CLI 转换）、陷阱慢路径（Semihosting / GDB CSR XML）与动态 `.so` 插件对 JIT 稳态执行零侵入，`make check-budget` 自动门禁校验体积与符号边界。
- **开箱即用的日常 QEMU 替代体验（零编译期第三方依赖）**：
  - **`qemu-system-{riscv64,loongarch64}` 命令行直通兼容**：原生识别 `-machine`、`-cpu`、`-m`、`-smp`、`-nographic`、`-bios`、`-kernel`、`-initrd`、`-append`、`-dtb`、`-drive`、`-device loader,file=...,addr=...`、`-netdev user,hostfwd=...`、`-gdb` 与 `-semihosting-config`（支持软链接 `argv[0]` 自动选择架构）。
  - **网络与共享文件系统**：内置用户态 NAT/DHCP/DNS 与 TCP/UDP 端口转发（`--hostfwd`）、Linux 二层 `TAP` 网桥（`--net-tap`）、免 `virtiofsd` 进程内 **VirtIO-FS**（FUSE 7.31）与 **VirtIO-9P**（`9P2000.L`）。
  - **多架构源码级 GDB（含特权 CSR）与 Semihosting**：内置 GDB RSP 服务端（`-s` / `-S`），自动导出 `riscv-csr.xml` 与 `loongarch-csr.xml` 特权控制状态寄存器描述（支持 `p $satp`、`p $crmd`、`p $eentry`），并提供仅在 `EBREAK` 陷阱退出的零 JIT 侵入 **RISC-V Semihosting**（`--semihosting`）。
  - **显示、输入与音频**：零依赖内置 RFB 3.8 **VNC 服务端**（`--vnc :0`）与运行时动态 `dlopen` **SDL2 原生窗口与 48 kHz 音频**（`--display sdl`）。
- **零重编译硬件与 JIT 插件 SDK（`include/aerovm_plugin.h`）**：
  - 支持从 `.dtb` 或 `.board` 清单直接实例化板级拓扑（如 `-M boards/loongson-3a5000.board`、`-M boards/starfive-jh7110.board`、`-M boards/milkv-duo.board`），并通过 `--plugin` 按需加载如 `build/plugins/xthead_cv1800b.so`（玄铁 C906 `th.*` 自定义指令集 + CV1800B 外设）等独立动态插件。

## 快速编译与验证

```bash
# 纯 C11 编译主程序与可选独立 SoC 插件（仅需 gcc/clang 与标准 C 库）
make -j$(nproc) all plugins

# 运行全套自动化测试（双架构 JIT 差分、MMU/TLBR、模块化特性、核心零耦合与二进制体积门禁）
make test
```

### 常用多架构启动命令速查

| 使用场景 | `AeroVM` 启动命令 | 说明 |
| :--- | :--- | :--- |
| **自动识别运行 RV64 或 LA64 ELF / 内核** | `./build/aerovm --kernel vmlinux --drive rootfs.ext4` | 自动识别 `EM_RISCV (243)`、`EM_LOONGARCH (258)`、RV64 `Image` 与 LA64 `0x6264` EFI `Image` |
| **引导 RustSBI / OpenSBI M 态固件链** | `./build/aerovm --bios rustsbi-qemu.bin --kernel os.bin` | M 态启动固件（自动构造 `a2 = &fw_dynamic_info`）并移交 S 态 `ecall` 给客户机固件 |
| **软链接无缝替代 `qemu-system-riscv64`** | `ln -s $PWD/build/aerovm qemu-system-riscv64 && ./qemu-system-riscv64 -machine virt -nographic -m 256M -bios fw_jump.elf -kernel Image` | 免改 `cargo runner`、RustSBI CI 与 OS 大赛评测脚本直接运行 |
| **裸机 / 单元测试 Semihosting 运行** | `./build/aerovm --semihosting firmware_test.elf` | 零 JIT 热路径侵入的陷阱前后看 Semihosting（支持主机文件读写与精确退出码透传） |
| **Milk-V Duo (`CV1800B` / 玄铁 `C906`) 插件** | `./build/aerovm --plugin build/plugins/xthead_cv1800b.so -M boards/milkv-duo.board --kernel fw.elf` | 主程序零膨胀，按需加载 `0x0B` `th.*` 算术/位域/Cache 指令、厂商 CSR 与看门狗 |
| **龙芯 3A5000 板级清单 + VirtIO-FS 共享** | `./build/aerovm -M boards/loongson-3a5000.board --kernel vmlinux.efi --virtio-fs ./src:hostshare` | 自动构建新世界 UEFI System Table + LoongArch64 FDT v17 引导 4 核 LA64 系统 |
| **多架构 GDB 特权级远程调试** | `./build/aerovm --kernel vmlinux -s -S` | 自动匹配导出 `riscv-csr.xml` 或 `loongarch-csr.xml` 全套特权 CSR 与 GPR/FPR |
| **一键构建并启动 XFCE4 桌面系统** | `python3 tools/build_desktop_vm.py && ./build/aerovm --harts 4 --ram 0x80000000 --rtc --virtio-net --virtio-fs .:host --kernel gui_vm/Image --initrd gui_vm/initramfs.cpio --drive gui_vm/desktop.ext4 --bootargs "console=tty0 console=ttyS0,115200 rdinit=/init" --fb 1280x800 --display sdl` | 自动构建 Alpine XFCE4 桌面镜像并挂载当前目录到 `/mnt/host` |

> **交互退出快捷键**：在客户机内执行 `poweroff`；或在 SDL2 桌面窗口点击右上角关闭按钮 `[X]` / 按 **`Ctrl+Alt+Q`**；或在终端按 **`Ctrl-A x`**（QEMU 风格，`Ctrl-A h` 查看帮助）、**`Ctrl-]`** 或 **1 秒内连按 3 次 `Ctrl-C`** 即可安全退出。

## 单二进制双架构体积实测（对比 QEMU）

x86-64 Linux 实测数据（`strip -s` 后由 `make check-budget` 自动校验，运行时仅链接 `libc`/`libm`/`libpthread`/`libdl` 4 个系统基础库；**单个 `aerovm*` 可执行文件同时内置 `RISC-V 64` 与 `LoongArch64` 双架构支持**）：

| 构建档位 | 构建命令 | 双架构剥离后体积 | 相比单个 `qemu-system-riscv64` (`14.57 MiB`) | 包含能力范围 |
| :--- | :--- | ---: | ---: | :--- |
| **全功能 QEMU 对齐版 (`-O3`)** | `make` | **1,539.3 KiB** (`1.50 MiB`) | **小 9.7 倍**（相比 RV64+LA64 双 QEMU 小 **18.6 倍**） | RV64 + LA64 原生 JIT、`--bios` 固件链、QEMU CLI 兼容、Semihosting、GDB CSR XML、全套 VirtIO/PCIe/xHCI/音频/显示外设、VNC、`dlopen` SDL2 |
| **全功能紧凑版 (`-Os`)** | `make full-size` | **959.3 KiB** | **小 15.6 倍**（相比双 QEMU 小 **29.8 倍**） | **100% 保留全部双架构与设备/图形/VNC/GDB/Semihosting 能力**，体积优化编译（`982,344` 字节） |
| **无头服务器 VMM (`-O3`)** | `make minimal` | **1,275.3 KiB** (`1.25 MiB`) | **小 11.7 倍**（相比双 QEMU 小 **22.4 倍**） | `-DAEROVM_MINIMAL`：双架构 JIT、SBI v3.0 + `--bios`、QEMU CLI 兼容、Semihosting、VirtIO-Blk/Net/Console/FS/9P、GDB RSP、插件 SDK、快照 |
| **极简无头服务器 VMM (`-Os`)** | `make minimal-size` | **783.3 KiB** | **小 19.0 倍**（相比双 QEMU 小 **36.5 倍**） | 体积优先的双架构无头服务器 VMM（仅 `802,104` 字节） |

## 项目渊源、致谢与开源许可

**AeroVM** 脱胎于由 [**Lone-Air**](https://github.com/Lone-Air) 创立的 [**`opencomputers-riscv`**](https://github.com/Lone-Air/opencomputers-riscv) 仓库中的纯 C11 原生执行引擎（*Aero* 既代表百 KB 级的轻量化高速虚拟化，也致敬原作者 `Lone-Air` 中的 *Air*），完整保留了双作者 Git 提交历史，并演进为无历史包袱、支持 `RISC-V` 与 `LoongArch64` 的通用跨架构轻量级 VMM。

本项目基于 [MIT License](LICENSE) 开源发布（`Copyright (c) 2026 Lone-Air and AeroVM contributors`）。
