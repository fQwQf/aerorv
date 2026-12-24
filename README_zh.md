# AeroVM

[English](README.md) | [插件 SDK 开发指南](docs/PLUGIN_SDK_GUIDE.md) | [性能调优笔记](PERFORMANCE_NOTES.md)

**AeroVM** 是一个超轻量级（剥离符号后单二进制同时支持双架构仅 **`763.3 KiB – 1.48 MiB`**）、零外部编译依赖的纯 C11 **多指令集（`RISC-V RV64GCV+Svadu` 与 `LoongArch64 LA64 v1.10`）跨架构原生 JIT 虚拟机监控器（VMM）** 与 **RISC-V SBI v3.0 标准执行环境（SEE）**。

只需标准 C11 编译器即可在 3 秒内完成全量编译（零第三方编译期依赖）。AeroVM 通过无中间层开销的共享单分支 `SoftMMU` 与统一宿主寄存器分配原生后端（`x86-64` / `AArch64` `MAP_JIT`），在不引入 **0.0%** RISC-V 性能损耗的前提下实现了优雅的 `LoongArch64` 原生 JIT 与完整特权架构支持，并内置了日常替代 QEMU 所需的全套基础设施（`hostfwd`/TAP 网络、免守护进程 `VirtIO-FS`/`9P`、多架构自适应 GDB RSP、内置 VNC 与运行时 `dlopen` SDL2 桌面前端，以及零重编译 `.dtb`/`.board`/`.so` 插件 SDK）。

## 核心架构特性

- **零跨架构损耗的双指令集引擎（`RISC-V 64` + `LoongArch64`）**：
  - **RISC-V（`--arch riscv64`）**：完整支持 `RV64IMAFDCV`（`GCV`, `VLEN=128`）、`Zba/Zbb/Zbc/Zbs`、`Zicbom/Zicboz`、`Zicond`、`Sstc`、`Svpbmt` 与硬件 **`Svadu`**（`Sv39/Sv48/Sv57`），内置双层 **RISC-V SBI v3.0（`0x03000000`）** 固件层（**99.996%** 高频调用走零 VM-Exit Tier-1 快路径）。
  - **LoongArch64（`--arch loongarch64`，支持 `EM_LOONGARCH (258)` ELF64 与 `0x6264` PE/EFI Linux `Image` 自动识别）**：完整实现 `LA64` v1.10 非特权与特权级架构（`PLV0..PLV3`、32 个 GPR、32 个 FPR、8 个条件标志 `$fcc0..$fcc7`、全套 CSR、`CPUCFG`、`IOCSR` 多核 IPI 与信箱、10 MHz 恒定频率计时器与内部倒计时定时器中断 IRQ 11）、`DMW0..3` 直接映射窗口 + 64 项统一 `MTLB` + `PWCL`/`PWCH` 硬件多级页表遍历（`HPTW`）+ 软件 `TLBRENTRY`/`LDDIR`/`LDPTE`/`TLBFILL` 重填异常、新世界 UEFI 系统表（`DEVICE_TREE_GUID` + `LINUX_EFI_MEMMAP_GUID`）+ FDT Linux 引导协议，以及零堆分配 Pass-1 原生 JIT 前端映射。
  - **0.0% RISC-V 性能回归**：`aerovm_cpu_t` 严格保持所有 RV64 热路径字段字节偏移不变；双架构复用同一套 1-branch SoftMMU、无锁 64 KiB 稀疏内存页、Pass-1.5 Super-Ops 与直接块链接（Direct TB Chaining），RV64 JIT 生成码与执行热路径不增加任何一条跨架构判断指令。
- **开箱即用的日常 QEMU 替代体验（零编译期第三方依赖）**：
  - **网络与共享文件系统**：内置用户态 NAT/DHCP/DNS 与 TCP/UDP 端口转发（`--hostfwd`）、Linux 二层 `TAP` 网桥（`--net-tap`）、免 `virtiofsd` 进程内 **VirtIO-FS**（FUSE 7.31）与 **VirtIO-9P**（`9P2000.L`）。
  - **多架构源码级 GDB 远程调试**：内置 GDB RSP 服务端（`-s` / `-S`），根据当前虚拟机架构自动导出 `<architecture>riscv:rv64</architecture>` 或 `<architecture>loongarch64</architecture>` 目标 XML，支持断点、SMC 安全内存读写与开启 JIT 下的精确单步（`stepi`）。
  - **显示、输入与音频**：零依赖内置 RFB 3.8 **VNC 服务端**（`--vnc :0`）与运行时动态 `dlopen` **SDL2 原生窗口与 48 kHz 音频**（`--display sdl`）。
- **零重编译硬件与 JIT 插件 SDK（`include/aerovm_plugin.h`）**：
  - 支持从 `.dtb` 或 `.board` 清单直接实例化板级拓扑（如 `-M boards/loongson-3a5000.board`、`-M boards/starfive-jh7110.board`），并通过 `--plugin` 动态加载外部外设、自定义指令与 JIT Pass 插件。

## 快速编译与验证

```bash
# 纯 C11 编译（仅需 gcc/clang 与标准 C 库）
make -j$(nproc)

# 运行全套自动化测试（RV64 + LoongArch64 JIT 差分测试、MMU/TLBR/快照、Linux 引导协议、QEMU 对齐 I/O）
make test
```

### 常用多架构启动命令速查

| 使用场景 | `AeroVM` 启动命令 | 说明 |
| :--- | :--- | :--- |
| **自动识别运行 RV64 或 LA64 ELF / 内核** | `./build/aerovm --kernel vmlinux --drive rootfs.ext4` | 自动识别 `EM_RISCV (243)`、`EM_LOONGARCH (258)`、RV64 `Image` 与 LA64 `0x6264` EFI `Image` |
| **龙芯 3A5000 板级清单 + VirtIO-FS 共享** | `./build/aerovm -M boards/loongson-3a5000.board --kernel vmlinux.efi --virtio-fs ./src:hostshare` | 自动构建新世界 UEFI System Table + LoongArch64 FDT v17 引导 4 核 LA64 系统 |
| **RV64 Linux + SSH 转发 + 内置 VNC** | `./build/aerovm --kernel Image --drive rootfs.ext4 --virtio-net --hostfwd tcp::2222-:22 --fb 1024x768 --vnc :0` | 宿主机 `ssh -p 2222 root@127.0.0.1` 或 VNC 连接 `:5900` |
| **多架构 GDB 远程单步调试** | `./build/aerovm --kernel vmlinux -s -S` | 自动匹配 `riscv64-*-gdb` 或 `loongarch64-*-gdb` 目标寄存器 XML |
| **加载外部 `.dtb` 与 `.so` SoC 插件** | `./build/aerovm --plugin ./my_soc.so --board-dtb ./my_board.dtb --kernel Image` | 主程序零重编译；脚手架见 `examples/soc_plugin_template/` |
| **一键构建并启动 XFCE4 桌面系统** | `python3 tools/build_desktop_vm.py && ./build/aerovm --harts 4 --ram 0x80000000 --rtc --virtio-net --virtio-fs .:host --kernel gui_vm/Image --initrd gui_vm/initramfs.cpio --drive gui_vm/desktop.ext4 --bootargs "console=tty0 console=ttyS0,115200 rdinit=/init" --fb 1280x800 --display sdl` | 自动构建 Alpine XFCE4 桌面镜像并挂载当前目录到 `/mnt/host` |

> **交互退出快捷键**：在客户机内执行 `poweroff`；或在 SDL2 桌面窗口点击右上角关闭按钮 `[X]` / 按 **`Ctrl+Alt+Q`**；或在终端按 **`Ctrl-A x`**（QEMU 风格，`Ctrl-A h` 查看帮助）、**`Ctrl-]`** 或 **1 秒内连按 3 次 `Ctrl-C`** 即可安全退出。

## 单二进制双架构体积实测（对比 QEMU）

x86-64 Linux 实测数据（`strip -s` 后，运行时仅链接 `libc`/`libm`/`libpthread`/`libdl` 4 个系统基础库；**单个 `aerovm*` 可执行文件同时内置 `RISC-V 64` 与 `LoongArch64` 双架构支持**）：

| 构建档位 | 构建命令 | 双架构剥离后体积 | 新增 LA64 增量 | 相比单个 `qemu-system-riscv64` (`14.57 MiB`) | 包含能力范围 |
| :--- | :--- | ---: | ---: | ---: | :--- |
| **全功能 QEMU 对齐版 (`-O3`)** | `make` | **1,515.3 KiB** (`1.48 MiB`) | `+140.0 KiB` | **小 9.8 倍**（相比 RV64+LA64 双 QEMU 小 **18.9 倍**） | RV64 + LA64 原生 JIT、全套 VirtIO/PCIe/xHCI/音频/显示外设、VNC、`dlopen` SDL2、GDB RSP、H.264/Opus |
| **全功能紧凑版 (`-Os`)** | `make full-size` | **943.3 KiB** | `+96.0 KiB` | **小 15.8 倍**（相比双 QEMU 小 **30.3 倍**） | **100% 保留全部双架构与设备/图形/VNC/GDB 能力**，体积优化编译（`965,936` 字节） |
| **无头服务器 VMM (`-O3`)** | `make minimal` | **1,255.3 KiB** (`1.23 MiB`) | `+140.0 KiB` | **小 11.9 倍**（相比双 QEMU 小 **22.8 倍**） | `-DAEROVM_MINIMAL`：双架构 JIT、SBI v3.0、VirtIO-Blk/Net/Console/FS/9P、`hostfwd`/TAP、GDB RSP、插件 SDK、快照 |
| **极简无头服务器 VMM (`-Os`)** | `make minimal-size` | **763.3 KiB** | `+92.0 KiB` | **小 19.5 倍**（相比双 QEMU 小 **37.5 倍**） | 体积优先的双架构无头服务器 VMM（仅 `781,600` 字节） |

## 项目渊源、致谢与开源许可

**AeroVM** 脱胎于由 [**Lone-Air**](https://github.com/Lone-Air) 创立的 [**`opencomputers-riscv`**](https://github.com/Lone-Air/opencomputers-riscv) 仓库中的纯 C11 原生执行引擎（*Aero* 既代表百 KB 级的轻量化高速虚拟化，也致敬原作者 `Lone-Air` 中的 *Air*），完整保留了双作者 Git 提交历史，并演进为无历史包袱、支持 `RISC-V` 与 `LoongArch64` 的通用跨架构轻量级 VMM。

本项目基于 [MIT License](LICENSE) 开源发布（`Copyright (c) 2026 Lone-Air and AeroVM contributors`）。
