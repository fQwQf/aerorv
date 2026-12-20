# AeroRV

[English](README.md) | [插件 SDK 开发指南](docs/PLUGIN_SDK_GUIDE.md) | [原仓库 Submodule 接入指南](docs/SUBMODULE_INTEGRATION.md) | [性能调优笔记](PERFORMANCE_NOTES.md)

**AeroRV** 是一个超轻量级（剥离符号后仅 **`531 KiB – 1.27 MiB`**）、零外部编译依赖的纯 C11 **`RV64GCV + Svadu` 跨架构动态二进制翻译（JIT）虚拟机监控器（VMM）** 与 **RISC-V SBI v3.0 标准执行环境（SEE）**。

只需标准 C11 编译器即可在 3 秒内完成全量编译（不依赖 GLib、Pixman、 capstone、slirp 或任何第三方库）。在 x86-64 宿主机上，AeroRV 冷启动未经修改的 Linux 6.12 内核至交互式 Shell 仅需 **574 ms**（比 `qemu-system-riscv64` TCG 快 **4.57 倍**，全栈负载快 **3.76 倍**），并内置了日常替代 QEMU 所需的完整基础设施：TCP/UDP 端口转发（`hostfwd`）与 Linux `TAP` 网桥、免守护进程（无需 `virtiofsd` 与 root 权限）的进程内 **VirtIO-FS** 与 **VirtIO-9P** 宿主机目录直通、完整 `riscv:rv64` **GDB RSP 远程调试桩**、零依赖内置 **RFB 3.8 VNC 服务端**、运行时 `dlopen` **SDL2 原生桌面窗口与音频前端**，以及零重编译 `.dtb` / `.board` / `.so` 硬件与 JIT 插件 SDK。

## 核心架构特性

- **跨架构原生 JIT 引擎（`x86-64` 与 `AArch64`，支持 Apple Silicon `MAP_JIT`）**：
  - 完整支持 `RV64IMAFDCV`（`GCV`, `VLEN=128`）及 `Zicsr`、`Zifencei`、`Zba/Zbb/Zbc/Zbs`、`Zicbom/Zicboz`、`Zicond`、`Sstc`、`Svpbmt` 与硬件 **`Svadu`**（硬件自动更新页表 `A/D` 位），支持 `Sv39/Sv48/Sv57` 分页模式。
  - Pass-1 超块追踪、可插拔 Pass-1.5 数据流分析与宏指令融合、单分支内联 SoftMMU 循环快表、SIMD RVV 向量代码生成，以及 16 类访存/字符串/哈希热点循环加速器。
- **模块化双层 RISC-V SBI v3.0（`0x03000000`）内置固件层**：
  - 既可免外部 OpenSBI 镜像直接以 S-mode 引导 Linux `Image` / `vmlinux`（`--kernel`），也支持完整 M-mode 运行外部固件（`RustSBI`、`OpenSBI`、双 PFlash `TianoCore EDK II` UEFI 固件），方便进行固件级联合验证与 GDB 单步调试。
  - **99.996%** 的 Linux 运行期高频 SBI 调用（`TIME`、`IPI`、`RFENCE`）在零 VM-Exit 的 Tier-1 内联快路径完成；完整覆盖 SBI v3.0 标准扩展（`BASE`、`TIME`、`IPI`、`RFENCE`、`HSM`、`SRST`、`PMU`、`DBCN`、`SUSP`、`CPPC`、`FWFT`、`DBTR`、`SSE`）及动态插件自定义 SBI EID 注册接口。
- **开箱即用的日常 QEMU 替代体验（零编译期第三方依赖）**：
  - **网络**：内置用户态 NAT/DHCP/DNS 协议栈与入站 TCP/UDP 端口转发（`--hostfwd tcp::2222-:22`），同时支持 Linux `/dev/net/tun` 二层 `TAP` 网桥（`--net-tap tap0`）。
  - **宿主机目录直通 I/O**：进程内纯 C11 **VirtIO-FS**（Device ID 26, FUSE 7.31，无需外部 `virtiofsd` 守护进程或 root 权限）与 **VirtIO-9P**（`9P2000.L`, Device ID 9），自动注入 FDT 设备树并内置路径穿越沙箱保护。
  - **源码级 GDB 远程调试**：内置 `riscv:rv64` GDB RSP 服务端（`-s` / `--gdb :1234`, `-S` / `--freeze`），导出完整 XML 寄存器描述（GPR、FP64 FPR、特权级、M/S 态 CSR），支持无副作用的虚拟/物理内存读写（自动刷新 JIT SMC 缓存）、软硬件断点（`Z0`/`Z1`）、开启 JIT 下的精确单指令步进（`stepi`）、异步 `Ctrl-C` 中断与多核 Hart 线程切换。
  - **图形显示、键鼠输入与音频**：零依赖内置 RFB 3.8 **VNC 服务端**（`--vnc :0`，脏矩形增量推送 + X11 键鼠事件映射至 `VirtIO-Input`），以及运行时按需 `dlopen` 的 **SDL2 原生窗口与 48 kHz 立体声音频前端**（`--display sdl`，无 SDL2 头文件亦可编译）。
- **零重编译硬件与 JIT 插件扩展架构（`include/ocriscv_plugin.h`）**：
  - 支持直接从 `.dtb` 设备树或 `.board` 清单实例化自定义 SoC 拓扑（`--board-dtb`、`-M`），并通过 `--plugin` 动态加载外部 `.so`/`.dylib`/`.dll` 插件以扩展 MMIO/DMA 外设、自定义指令、自定义 CSR、自定义 SBI 扩展以及自定义 JIT Pass，无需重新编译主程序。

## 3 秒编译与快速上手

```bash
# 纯 C11 编译（仅需 gcc/clang 与标准 C 库，无需 JDK 或任何第三方开发包）
make -j$(nproc)

# 运行全套自动化一致性测试（核心 API、SBI v3.0、插件 SDK、QEMU 对齐 I/O、JIT 差分测试）
make test
```

### 日常场景命令对照表（QEMU 迁移速查）

| 使用场景 | `AeroRV` 启动命令 | 说明 |
| :--- | :--- | :--- |
| **直接启动 Linux 内核 + SSH 端口转发** | `./build/aerorv --kernel Image --drive rootfs.ext4 --virtio-net --hostfwd tcp::2222-:22` | 内置 SBI v3.0 + 自动生成 FDT v17，宿主机直接 `ssh -p 2222 root@127.0.0.1` |
| **免 `virtiofsd` 宿主机目录共享（VirtIO-FS）** | `./build/aerorv --kernel Image --drive rootfs.ext4 --virtio-fs ./workspace:hostshare` | 客户机内执行 `mount -t virtiofs hostshare /mnt` 即可读写 |
| **VirtIO-9P 目录共享（`9P2000.L`）** | `./build/aerorv --kernel Image --drive rootfs.ext4 --9p ./workspace:host9p,ro` | 客户机内执行 `mount -t 9p -o trans=virtio,ro host9p /mnt` |
| **GDB 调试内核 / 固件（RustSBI / OpenSBI）** | `./build/aerorv --kernel vmlinux -s -S` | 使用 `riscv64-unknown-elf-gdb vmlinux -ex "target remote :1234"` 连接 |
| **内置 VNC 图形桌面输出** | `./build/aerorv --kernel Image --drive desktop.qcow2 --virtio-gpu --virtio-input --vnc :0` | 任意 VNC 客户端连接 `127.0.0.1:5900` |
| **原生 SDL2 桌面窗口 + 48 kHz 音频** | `./build/aerorv --kernel Image --drive desktop.img --virtio-gpu --virtio-input --virtio-sound --display sdl` | 运行时动态 `dlopen` 宿主机的 `libSDL2-2.0.so.0` |
| **M-mode 固件启动（RustSBI / EDK II UEFI）** | `./build/aerorv --edk2 --pflash0 RISCV_VIRT_CODE.fd.gz --pflash1 RISCV_VIRT_VARS.fd` | 或使用 `--raw fw_jump.bin` 在 M-mode `0x80000000` 直接运行裸机固件 |
| **加载自定义 SoC `.dtb` 与 `.so` 外设插件** | `./build/aerorv --plugin ./my_soc.so --board-dtb ./my_board.dtb --kernel Image` | 主程序零重编译；完整模板见 `examples/soc_plugin_template/` |

## 二进制体积对比（对比 `qemu-system-riscv64`）

x86-64 Linux 实测数据（`strip -s` 后，约 7.88 万行纯 C11 源码，运行时仅链接 glibc 的 `libc`、`libm`、`libpthread`、`libdl` 4 个系统基础库）：

| 构建档位 | 构建命令 | 剥离后二进制体积 | 外部第三方动态库 | 相比 QEMU (`14.57 MiB`) | 包含能力范围 |
| :--- | :--- | ---: | ---: | ---: | :--- |
| **全功能 QEMU 对齐版 (`-O3`)** | `make` | **1,303.2 KiB** (`1.27 MiB`) | **0 个**（仅 4 个 glibc 基础库） | **小 11.5 倍** | 全套设备：VirtIO-Blk/Net/Console/FS/9P/GPU/Input/Sound/SCSI、PCIe、xHCI USB、HDA/AC97/SB16、VNC、`dlopen` SDL2、GDB RSP、H.264/Opus |
| **全功能紧凑版 (`-Os`)** | `make full-size` | **703.2 KiB** | **0 个** | **小 21.2 倍** | **100% 保留上述全部设备与图形/VNC/GDB 功能**，开启 `-Os --gc-sections` |
| **无头服务器 VMM (`-O3`)** | `make minimal` | **963.1 KiB** | **0 个** | **小 15.5 倍** | `-DOCRISCV_MINIMAL`：完整 RV64GCV+Svadu JIT、SBI v3.0、VirtIO-Blk/Net/Console/FS/9P、`hostfwd`/TAP、GDB RSP、插件 SDK、快照 |
| **极简无头服务器 VMM (`-Os`)** | `make minimal-size` | **531.2 KiB** | **0 个** | **小 28.1 倍** | 体积优先的无头 Linux 服务器 VMM（仅 `543,904` 字节） |
| `qemu-system-riscv64` | 发行版软件包 | `14,922.4 KiB` (`14.57 MiB`) | 51 个动态库（`30.54 MiB`）+ `113 KiB` OpenSBI | `1.0x` 基准 | 系统对照基准 |

## Linux 6.12.120 全栈实测性能（对比 QEMU TCG）

4 轮 ABBA 交替测试中位数（Intel Xeon Platinum 8481C，单核 Hart，256 MiB 内存，真实引导 Linux 6.12.120-0-lts 内核 + ext4 根文件系统 + Python 3.12 + SQLite + SHA-256）：

| 实测阶段 | `AeroRV` (`-O3`) | `qemu-system-riscv64` (TCG) | 加速比 |
| :--- | ---: | ---: | ---: |
| **Linux 6.12 冷启动至 Shell (`BOOT_SHELL`)** | **574.00 ms** | `2,621.24 ms` | **4.57x** |
| **32 MiB VirtIO-Block 同步落盘 (`DISK_32M`)** | **213.58 ms** | `1,388.50 ms` | **6.50x** |
| **Python 3.12 百万次循环 (`PY_1M`)** | **570.86 ms** | `1,971.69 ms` | **3.45x** |
| **SQLite 事务读写查询 (`SQLITE`)** | **181.21 ms** | `601.09 ms` | **3.32x** |
| **50 轮 SHA-256 校验 (`SHA256_50`)** | **789.88 ms** | `2,531.50 ms` | **3.20x** |
| **C 双精度浮点核心 (`C_FP64`)** | **145.58 ms** | `511.46 ms` | **3.51x** |
| **内核启动 + 用户态全流程总耗时 (`TOTAL_STD`)** | **2,645.48 ms** | `9,942.99 ms` | **3.76x** |

## 项目渊源、致谢与开源许可

**AeroRV** 脱胎于由 [**Lone-Air**](https://github.com/Lone-Air) 创立的 [**`opencomputers-riscv`**](https://github.com/Lone-Air/opencomputers-riscv) 项目中的纯 C11 原生执行引擎（*Aero* 既代表百 KB 级的轻量化高速虚拟化，也致敬原作者 `Lone-Air` 中的 *Air*）。本仓库通过 `git subtree` 完整保留了原始提交历史，并在解耦演进为独立跨平台 RISC-V VMM 的同时，100% 保留了对上游 Minecraft 模组仓库的 Git Submodule 无缝挂载兼容性（`make jni` / `make linux` / `make windows`）。

本项目基于 [MIT License](LICENSE) 开源发布（`Copyright (c) 2026 Lone-Air and AeroRV contributors`）。
