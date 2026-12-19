# OC-RISC-V 外部 SoC 外设与自定义指令动态插件开发指南（ABI v1）

本文档面向第三方 SoC 建模工程师、操作系统移植开发者与体系结构研究人员，系统说明如何在**不修改一行模拟器核心代码、不重新编译也不反向链接 `libocriscv`** 的前提下，使用单头文件 C11 插件 SDK（`ocriscv_plugin.h`）为 OC-RISC-V 扩展全新的 MMIO 外设、DMA 引擎、PLIC 中断源、快照序列化、设备树（FDT/DTB）自动绑定、CPU 核心 Profile、自定义 RISC-V 指令以及自定义 CSR。

## 1. 架构概览与生命周期

OC-RISC-V 的零重编译扩展架构遵循严格的**数据拓扑与行为逻辑分离原则**：

* **数据层（硬件拓扑描述）**：由外部声明式 `.board` 清单文件或标准 Linux 编译产物 `.dtb`（Flattened Device Tree v17）定义处理器核数、每核 ISA/MMU、DDR/SRAM/BootROM 物理地址映射以及 `/soc` 外设节点的基址、窗口大小、中断号与自定义属性。

* **行为层（动态共享库插件）**：外部插件仅需包含**单个完全自包含头文件 `ocriscv_plugin.h`**（不依赖任何其他内部头文件），编译为独立的 `.so`（Linux）、`.dylib`（macOS）或 `.dll`（Windows）。宿主机在启动时通过 `dlopen` / `LoadLibraryA` 加载插件，并将 `const ocriscv_host_api_t *host` 函数表指针注入插件唯一导出符号 `ocriscv_plugin_init`。

插件从加载到销毁的完整生命周期如下：

| 阶段 | 触发时机 | 插件回调入口 | 允许调用的 `host` 能力组 | 
| ----- | ----- | ----- | ----- | 
| **1. 插件装载期** | CLI 解析 `--plugin PATH[:ARGS]` 或扫描 `OCRISCV_PLUGIN_PATH` | `ocriscv_plugin_init(host, args)` | 校验 `abi_version`；调用 `register_driver`、`register_cpu_profile`、`register_board`、`register_machine_init`、`load_board_manifest` | 
| **2. 虚拟机初始化期** | `ocriscv_machine_t` 与 `ocriscv_plic_t` 创建完成 | `ocriscv_machine_init_fn(machine, plic, user)` | 调用 `register_custom_insn`、`register_custom_csr`、挂载全局辅助内存区或固定总线设备 | 
| **3. 拓扑探测期** | 解析 `--board-dtb` 的 `/soc` 节点或 `.board` 的 `device = ...` 条目 | `ocriscv_driver_probe_fn(ctx, driver_user)` | 通过 `fdt_prop_read_*` 或 `ctx->args` 读取硬件参数，分配设备实例上下文并调用 `add_owned_device` 挂载到 `O(log N)` MMIO 总线 | 
| **4. 客户机运行期** | 客户机执行 MMIO 读写、自定义指令/CSR 或时间片推进 | `dev->ops->read/write/tick/reset`、自定义指令与 CSR 回调 | 调用 `phys_read`/`phys_write` 发起跨 DDR/SRAM 的安全 DMA，调用 `set_irq_level` 驱动 PLIC 中断线，调用 `get_reg`/`set_reg` 读写通用寄存器 | 
| **5. FDT 导出与快照期** | 执行 `--dtb` 生成客户机设备树或保存/恢复快照 | `dev->ops->emit_fdt`、`save_state`、`load_state` | 调用 `fdt_begin_node`/`fdt_prop_*` 自描述生成设备树节点；序列化与反序列化外设寄存器状态 | 
| **6. 虚拟机销毁期** | `ocriscv_destroy(machine)` | `add_owned_device` 注册的 `destroy_fn(owner)` | 按注册逆序自动释放插件分配的外设结构体与宿主资源 | 

## 2. 脚手架工程目录结构

推荐将外部插件作为完全独立于模拟器源码树的工程维护（配套压缩包 `ocriscv-soc-plugin-template.zip` 及仓库内 `native/examples/soc_plugin_template/` 提供了可直接编译自检的完整脚手架）：

```
ocriscv-soc-plugin-template/
├── include/
│   └── ocriscv_plugin.h       # 完全自包含单头文件插件 SDK（ABI v1 函数表与类型定义）
├── src/
│   └── vendor_soc_plugin.c    # 参考实现：CRC32-DMA + 周期定时器外设 + 自定义核 + 自定义指令/CSR
├── boards/
│   └── vendor-demo.board      # 声明式板卡清单（挂载自定义核、128K SRAM 与插件外设）
├── dts/
│   └── vendor-demo.dts        # 标准 Linux 设备树源码（dtc 编译后供 --board-dtb 直接实例化）
├── tests/
│   └── gen_guest_smoke.py     # 生成裸机 RV64 自检固件（覆盖 CSR、Custom-0、SRAM DMA 与 UART 输出）
├── Makefile                   # Linux / macOS / MinGW 一键构建与端到端自检
├── CMakeLists.txt             # 跨平台 CMake 构建脚本（支持 GCC / Clang / MSVC）
└── README.md                  # 快速上手说明


```

## 3. `ocriscv_host_api_t`（ABI v1）接口速查表

插件**禁止**直接调用 `ocriscv_*` 链接符号，所有与宿主机引擎的交互均通过 `host->...` 函数指针完成，从而彻底消除 Windows PE/DLL 导入库依赖与 Unix `RTLD_LOCAL` 符号可见性问题。

### 3.1 全局注册接口（在 `ocriscv_plugin_init` 中调用）

| 函数指针成员 | 参数说明 | 用途与约定 | 
| ----- | ----- | ----- | 
| `host->register_driver(compatible, probe, user)` | `compatible`: 如 `"vendor,crc-timer-v1"` | 注册设备树 `compatible` 驱动工厂；后注册的插件驱动优先级高于内置同名驱动（支持热替换内置外设） | 
| `host->register_cpu_profile(&profile)` | `ocriscv_cpu_profile_t`（引擎内部深拷贝名称与描述） | 注册自定义处理器核 Profile，注册后可直接用于 `--cpu`、`.board` 的 `cpu =` 或异构 `hartN.cpu =` | 
| `host->register_board(&board)` | `ocriscv_board_desc_t` | 以 C 结构体方式注册新板卡预设 | 
| `host->load_board_manifest(text, &out_name)` | 内嵌 `.board` 文本字符串 | 在插件内部直接注册声明式板卡文本（含 `device =` 条目） | 
| `host->register_machine_init(fn, user)` | `fn(machine, plic, user)` | 注册每台虚拟机创建后的初始化钩子（常用于绑定自定义指令与自定义 CSR） | 

### 3.2 总线、物理内存与自定义指令/CSR 接口（在 `probe` 或 `machine_init` 中调用）

| 函数指针成员 | 参数说明 | 用途与约定 | 
| ----- | ----- | ----- | 
| `host->add_owned_device(m, &dev, destroy_fn, owner)` | `dev`: `ocriscv_device_t`（生命周期须与 `owner` 一致） | 将外设挂载到 `O(log N)` MMIO 总线并交由虚拟机托管析构（推荐首选，避免内存泄漏） | 
| `host->add_device(m, &dev)` | `dev`: 静态生命周期外设 | 挂载无需析构回调的静态外设 | 
| `host->add_memory_region(m, base, size, ro, name)` | `base`/`size` 须 4 KiB 对齐，最多 4 个辅助槽位 | 挂载经过 SoftMMU 与双端 JIT 直接加速的片上 `SRAM`（`ro=false`）或 XIP `BootROM`（`ro=true`） | 
| `host->register_custom_insn(m, slot, fn, user)` | `slot`: `0..3` 对应 `0x0B / 0x2B / 0x5B / 0x7B` | 注册 RISC-V 预留 `custom-0..3` 主操作码处理器，解释器与 x86-64/AArch64 JIT 均自动精确同步 PC 与寄存器 | 
| `host->register_custom_csr(m, read_fn, write_fn, user)` | 返回 `false` 时交回核心触发非法指令异常 | 拦截厂商自定义 CSR（如 `0x800..0x8FF`、`0x7C0..0x7FF`），支持按 `priv`（0=U, 1=S, 3=M）做权限检查 | 

### 3.3 运行期 DMA、中断与寄存器读写接口

| 函数指针成员 | 参数说明 | 用途与约定 | 
| ----- | ----- | ----- | 
| `host->phys_read(m, paddr, dst, len)` | 支持跨页读取主 DDR、辅助 SRAM 与 BootROM | 外设发起物理内存 DMA 读；若地址越界返回 `false` | 
| `host->phys_write(m, paddr, src, len)` | 自动清除对应物理页 LR/SC 原子预约并通知 JIT SMC 失效 | 外设发起物理内存 DMA 写；对只读 BootROM 或越界地址返回 `false` | 
| `host->set_irq_level(plic, irq, high)` | `irq`: `1..63`，`high`: `true` 置位 / `false` 撤除 | 驱动 PLIC 电平触发中断线（注意：`plic` 在纯 `--dtb` 离线导出模式下可能为 `NULL`，调用前须判空） | 
| `host->get_reg(m, hart, idx)` / `set_reg(...)` | `idx`: `0..31`（写入 `x0` 会被自动忽略） | 在自定义指令回调中读取 `rs1`/`rs2` 并写回 `rd` | 

### 3.4 设备树属性解析与自描述 FDT 导出接口

* **探测期读取 `.dtb` 节点属性**（在 `probe(ctx, user)` 中使用）：

  * `host->fdt_prop_read_u32(ctx, "vendor,seed", &val)`：自动将 FDT 大端序 32 位单元转换为主机字节序。

  * `host->fdt_prop_read_u64(ctx, "clock-frequency", &val64)`：支持 1-cell（32 位）或 2-cell（64 位）数值读取。

  * `host->fdt_prop_read_string(ctx, "label")`：安全校验 NUL 结尾后返回字符串指针。

  * `host->fdt_prop_find(ctx, "vendor,raw-table", &data, &len)`：读取任意二进制数组或布尔空属性。

* **导出期自描述生成 FDT 节点**（在 `dev->ops->emit_fdt(ctx, dev, w)` 中使用）：

  * 使用 `fdt_begin_node`、`fdt_prop_string`、`fdt_prop_reg`、`fdt_prop_plic_irq`、`fdt_prop_u32`、`fdt_end_node` 输出标准 `/soc` 子节点。实现该回调后，执行 `ocriscv-cli --plugin ... -M ... --dtb out.dtb` 或直接引导 Linux 内核时，插件外设会自动注入传递给客户机 Linux 的设备树中。

## 4. 开发详解：五步构建完整 SoC 外设与指令扩展

### 第一步：插件入口与 ABI 校验

每个插件源文件必须且只需导出一个 `ocriscv_plugin_init` 函数。务必在第一行校验 `host->abi_version == OCRISCV_PLUGIN_ABI_VERSION`：

```
#include "ocriscv_plugin.h"

OCRISCV_PLUGIN_EXPORT bool ocriscv_plugin_init(const ocriscv_host_api_t *host,
                                               const char *plugin_args) {
    if (host == NULL || host->abi_version != OCRISCV_PLUGIN_ABI_VERSION) {
        return false;
    }
    /* 保存 host 指针，解析可选的 --plugin foo.so:key=val 参数，并注册驱动/核心/钩子 */
    ...
    return true;
}


```

### 第二步：实现 MMIO 寄存器组、安全 DMA 与 PLIC 电平中断

实现 `ocriscv_device_ops_t` 时需注意三项硬件语义规范：

1. **访问位宽与偏移对齐**：`read(ctx, offset, width)` 与 `write(ctx, offset, width, value)` 中的 `offset` 是相对于 `dev.base` 的字节偏移（`0 .. dev.size - 1`），`width` 为 `1`、`2`、`4` 或 `8`。对于标准 32 位控制寄存器外设，若硬件仅支持 32 位字访问，应对 `width != 4` 做显式过滤或字节拼装。

2. **PLIC 电平中断协议**：OC-RISC-V 的 PLIC 遵循标准 RISC-V 电平触发（Level-Triggered）语义。外设在事件完成且中断使能位打开时置起 `IRQ_PEND` 状态位并调用 `host->set_irq_level(d->plic, d->irq, true)`；当客户机驱动在中断服务例程中向 `CTRL` 或 `INT_CLR` 写入确认位（`IRQ_ACK`）以及在 `.reset` 回调中，必须调用 `host->set_irq_level(d->plic, d->irq, false)` 拉低中断线，防止客户机 `PLIC complete` 后重复进入中断。

3. **分块物理 DMA**：避免在栈上分配超大缓冲区，建议以 `256`–`4096` 字节为分块窗口循环调用 `host->phys_read` 与 `host->phys_write`。`phys_write` 内部已自动处理 JIT 自修改代码（SMC）翻译块失效与跨核 `LR/SC` 预约清除，插件无需额外干预。

### 第三步：实现周期性时钟推进（`.tick`）与快照（`.save_state` / `.load_state`）

* **`.tick(ctx, now_ns)`**：主控循环会按单调递增的虚拟/实时纳秒时间戳 `now_ns` 周期调用所有已注册外设的 `.tick`。若外设无需后台定时任务（纯请求响应式加速器），将 `.tick` 设为 `NULL` 即可跳过轮询开销。

* **`.save_state(ctx, &out_data, &out_len)`**：使用 `malloc` 分配一段固定版本号与明确字段布局的 POD 快照缓冲区写入 `*out_data`（核心库在写盘完成后负责 `free(*out_data)`）；`.load_state` 校验长度与魔数后恢复寄存器状态即可无缝支持 `--snapshot-save` / `--snapshot-load`。

### 第四步：同时兼容 `.board` 清单与真实 `.dtb` 设备树属性

在 `probe(const ocriscv_driver_probe_ctx_t *ctx, void *user)` 中，推荐采用“FDT 属性优先，`.board` 参数兜底，默认值保底”的三级配置读取模式：

```
uint32_t seed = 0xFFFFFFFFU;
if (!host->fdt_prop_read_u32(ctx, "vendor,seed", &seed) && ctx->args != NULL) {
    const char *p = strstr(ctx->args, "seed=");
    if (p != NULL) seed = (uint32_t)strtoull(p + 5, NULL, 0);
}


```

这样同一个 `.so`/`.dll` 插件既能配合轻量级 `.board` 文件使用：

```
device = vendor,crc-timer-v1@0x10030000:0x1000:irq=28:seed=0xFFFFFFFF


```

也能直接读取由 `dtc` 编译的标准 Linux 设备树节点：

```
crc-timer@10030000 {
    compatible = "vendor,crc-timer-v1";
    reg = <0x00 0x10030000 0x00 0x00001000>;
    interrupt-parent = <&plic0>;
    interrupts = <28>;
    vendor,seed = <0xffffffff>;
};


```

### 第五步：自定义指令（`0x0B / 0x2B / 0x5B / 0x7B`）与自定义 CSR 的 JIT 协同机制

RISC-V 标准为厂商预留了四组 32 位主操作码槽位：

| `custom_slot` 编号 | RISC-V 规范名称 | `opcode[6:0]` 编码 | 典型用途 | 
| ----- | ----- | ----- | ----- | 
| `0` | `custom-0` | `0x0B` | 算术/密码学/位操作单周期标量扩展指令 | 
| `1` | `custom-1` | `0x2B` | 紧耦合协处理器/DSP 控制与累加指令 | 
| `2` | `custom-2` | `0x5B` | 自定义访存/预取/缓存管理指令 | 
| `3` | `custom-3` | `0x7B` | 向量/矩阵/NPU 张量微码触发指令 | 

* **JIT 透明性**：当某台机器注册了 `custom_slot` 后，x86-64 与 AArch64 JIT 会在遇到对应操作码时自动将寄存器状态同步回 `rv64_cpu_t` 并调用插件回调，无需关闭 JIT。

* **控制流跳转支持**：回调参数 `*io_next_pc` 默认已预设为 `pc + 4`；若实现的是自定义条件跳转指令，直接修改 `*io_next_pc` 为目标虚拟地址即可改变程序流；若指令编码非法或当前特权级不允许执行，返回 `false` 即可由核心自动触发精确的 `Illegal Instruction`（`cause = 2`，`tval = insn`）异常。

## 5. 跨平台独立编译与验证命令

### 5.1 各宿主操作系统一行编译命令

| 宿主平台 | 编译命令 | 
| ----- | ----- | 
| **Linux (GCC / Clang)** | `cc -std=c11 -O3 -Wall -Wextra -fPIC -shared -I./include src/vendor_soc_plugin.c -o build/vendor_soc_plugin.so` | 
| **macOS (Apple Silicon / Intel)** | `clang -std=c11 -O3 -Wall -Wextra -fPIC -dynamiclib -I./include src/vendor_soc_plugin.c -o build/vendor_soc_plugin.dylib` | 
| **Windows (MinGW-w64)** | `x86_64-w64-mingw32-gcc -std=c11 -O3 -Wall -Wextra -shared -I./include src/vendor_soc_plugin.c -o build/vendor_soc_plugin.dll` | 
| **Windows (MSVC `cl.exe`)** | `cl /O2 /LD /std:c11 /I include src\vendor_soc_plugin.c /Fe:build\vendor_soc_plugin.dll` | 

### 5.2 运行与调试命令清单

```
# 1. 检查插件注册的自定义 CPU 核心是否已被引擎识别
ocriscv-cli --plugin ./build/vendor_soc_plugin.so --list-cpus

# 2. 使用声明式 .board 清单启动裸机固件或 Linux 内核
ocriscv-cli --plugin ./build/vendor_soc_plugin.so \
            -M ./boards/vendor-demo.board \
            --raw ./build/guest_smoke.bin

# 3. 将插件外设自动导出为标准 DTB 并用 dtc 反编译检查节点结构
ocriscv-cli --plugin ./build/vendor_soc_plugin.so \
            -M ./boards/vendor-demo.board \
            --dtb ./build/exported.dtb
dtc -I dtb -O dts ./build/exported.dtb

# 4. 直接从 dtc 编译生成的 .dtb 反向实例化整机拓扑与插件外设
dtc -I dts -O dtb -o ./build/vendor-demo.dtb ./dts/vendor-demo.dts
ocriscv-cli --plugin ./build/vendor_soc_plugin.so \
            --board-dtb ./build/vendor-demo.dtb \
            --raw ./build/guest_smoke.bin


```

## 6. 常见问题排查清单

* **`ocriscv_plugin_load` 返回失败**：检查导出函数名是否为 `ocriscv_plugin_init`、是否添加了 `OCRISCV_PLUGIN_EXPORT` 宏（防止 `-fvisibility=hidden` 隐藏符号），以及 `host->abi_version` 是否匹配 `OCRISCV_PLUGIN_ABI_VERSION`（当前为 `1U`）。

* **`.dtb` 中的外设节点未被探测**：确认节点位于设备树中且包含 `compatible` 字符串与非零大小的 `reg` 属性；若父总线定义了非默认的 `#address-cells` / `#size-cells`，确保子节点的 `reg` 单元数量与父节点严格一致。

* **客户机收到一次中断后死循环重入 ISR**：检查外设在收到客户机写入的 `IRQ_ACK` 清除寄存器操作时是否调用了 `host->set_irq_level(d->plic, d->irq, false)` 将电平拉低。

* **自定义地址的 SRAM 性能低于预期**：通过 `host->add_memory_region`（或 `.board` 的 `sram =` / `.dtb` 的 `"mmio-sram"`）注册的 `4 KiB` 对齐内存区域会进入 SoftMMU 快表并由 JIT 直接内联访存；若地址或大小未按 `4 KiB` 对齐，引擎会自动回退为普通 MMIO 窗口访问。

## 7. 零损失可插拔 JIT 优化 Pass、循环习语与动态宿主机后端扩展

自第 12 次架构升级起，单头文件 `ocriscv_plugin.h`（ABI v1 第 5 能力组）进一步开放了 **JIT 编译管线全链路插件化接口**。第三方插件无需修改或重编译模拟器核心，即可动态注入新的 **Pass-1.5 微 IR 优化策略**、**TB 循环/宏习语原生加速器**，乃至按需加载全新的**宿主机原生代码生成（JIT Codegen）后端**。

### 7.1 三时域分离与“零性能损失”设计机制

为确保将每一项优化拆分为独立插件模块后不会引入任何运行期或编译期损耗，引擎严格隔离了三个执行时域并配以四项微架构保障：

1. **三时域解耦**：

   * **装载与配置期（Init-Time）**：插件通过 `host->register_jit_opt_pass`、`register_jit_idiom`、`register_jit_backend` 注册扩展，管理器仅在此时按 `phase_order` 预排序生成紧凑活跃表。

   * **翻译块编译期（TB Compile-Time）**：Pass-1 在统计寄存器热度的同一次循环内零额外扫描计算出 64 位特征掩码 `tb_traits` 与 `load_clobber_mask`；Pass-1.5 仅当 `(tb_traits & req_tb_traits) == req_tb_traits` 且宿主机后端支持 `req_target_caps` 时才唤醒对应 Pass。

   * **客户机执行期（Guest Execution-Time）**：所有优化均在编译期固化为原生宿主机器码与直接块间跳转（Direct TB Chaining），客户机热循环内**零虚表分发、零特征位检查（`0.00%` 执行期损耗）**。

2. **统一原地可重写微 IR（`state[]` + `ocriscv_jit_superop_t sop[]`）**：彻底取代早期按具体优化硬编码的多组平行侧表与三角交叉参数，所有内置及外部融合 Pass 共享每条指令 1 字节状态机（`NORMAL = 0`、`DEAD_SKIP = 1`、`LIVE_TEMP = 2`、`SUPEROP_HEAD = 3`）与统一 16 字节 `sop[]` 槽位（仅按需惰性清零 `state[0..count-1]`，永不对 `sop[]` 做整块 `memset`）。

3. **每核 L1 热缓存 `scratch_plan`**：微 IR 计划缓冲区常驻于每个 Hart 独占的 `rv64_jit_state_t` 堆结构中，消除了每次编译 TB 时 `6.7 KiB` 的栈帧探测与 `.rodata` 冷页读取。

4. **自适应去虚拟化内联快路径**：当默认 9 项内置 Pass、5 项内置习语与内置宿主后端处于未修改状态时，编译管线自动走编译期常量折叠的 `static inline` 直接内联路径（零函数指针间接调用）；一旦 CLI 开关（如 `--jit-disable-pass`）或外部 `.so`/`.dll` 插件修改了管线，自动无缝切换至动态排序表分发。

### 7.2 扩展接口速查表（`ocriscv_host_api_t` 第 5 组）

| 函数指针成员 | 参数说明 | 用途与调用时机 | 
| ----- | ----- | ----- | 
| `host->register_jit_opt_pass(&pass)` | `ocriscv_jit_opt_pass_t`（含 `phase_order`、`req_tb_traits`、`req_target_caps`、`run`） | 在 `ocriscv_plugin_init` 中注册 Pass-1.5 微 IR 优化 Pass；按 `phase_order` 自动插入内置阶段（`100..300`）之间 | 
| `host->register_jit_idiom(&idiom)` | `ocriscv_jit_idiom_t`（含 `match`、`exec`、`loop_only`、`req_host_caps`） | 注册 TB 循环或非循环宏习语原生 C/SIMD 加速器；外部插件习语优先于内置通用内存习语匹配 | 
| `host->register_jit_backend(&backend)` | `ocriscv_jit_backend_t`（含 `init_hart`、`compile_tb`、`patch_chain`） | 注册新的宿主机原生机器码 JIT 后端（如 `riscv64`、`loongarch64` 或定制分层后端） | 
| `host->select_jit_backend(name)` | 后端名称（如 `"mini-native-jit"` 或 `"auto"`） | 切换后续新建虚拟机的活跃 JIT 代码生成后端 | 
| `host->get_jit_core_abi()` | 返回 `const ocriscv_jit_core_abi_t *` | 获取 `rv64_cpu_t` 关键字段偏移、`run_opt_passes`、`match_idiom`、`os_publish_code`（跨平台 W^X 与 I-Cache 刷新 HAL）及 `step_guest_insn` 回退执行器 | 
| `host->jit_cpu_regs(cpu_ctx)` | 返回 `uint64_t[32]` 通用寄存器数组基址 | 供外部习语加速器的 `exec` 函数直接批量读写客户机寄存器 | 
| `host->jit_cpu_translate_ram(cpu_ctx, va, is_write, &page_rem)` | 返回当前 `4 KiB` 物理页对应的宿主机指针及页内剩余字节数 | 供外部习语加速器在 Sv39/Sv48/Sv57 或物理模式下跨页安全执行 SIMD/批量访存（自动维护 Dirty 位、SMC 失效与 LR/SC 预约清除） | 

### 7.3 实战一：像插件一样编写零损失 Pass-1.5 指令融合优化

下面展示如何编写一个在 `phase_order = 205` 运行的外部常量折叠融合 Pass（参考完整示例 `native/tests/sample_jit_ext_plugin.c`）：它将连续同寄存器的 `ADDI / ADDIW / XORI / ORI / ANDI` 折叠为单条 32 位立即数超指令 `OCRISCV_JIT_SOP_ALU_IMM32`，突破 RISC-V 12 位立即数限制：

```
#include "ocriscv_plugin.h"
#include <string.h>

static uint32_t my_fold_alu_imm_run(ocriscv_jit_opt_ctx_t *ctx, void *user) {
    (void)user;
    const ocriscv_jit_insn_t *insns = ctx->insns;
    ocriscv_jit_opt_plan_t *plan = ctx->plan;
    uint32_t hits = 0U;

    for (uint32_t i = 0U; i + 1U < ctx->count; ++i) {
        if (plan->has_state && plan->state[i] != OCRISCV_JIT_IR_NORMAL) continue;
        const ocriscv_jit_insn_t *a = &insns[i];
        const ocriscv_jit_insn_t *b = &insns[i + 1U];
        /* 匹配两条连续 ADDI rd, rd, imm12 (rd != x0) */
        if (a->ikind != OCRISCV_IKIND_INLINE || b->ikind != OCRISCV_IKIND_INLINE) continue;
        if (a->opcode != 0x13U || b->opcode != 0x13U || a->f3 != 0U || b->f3 != 0U) continue;
        if (a->rd == 0U || a->rd != a->rs1 || b->rd != a->rd || b->rs1 != a->rd) continue;
        if (plan->has_state && plan->state[i + 1U] != OCRISCV_JIT_IR_NORMAL) continue;

        int64_t sum = (int64_t)((int32_t)a->insn >> 20) + (int64_t)((int32_t)b->insn >> 20);
        if (sum < -2147483648LL || sum > 2147483647LL) continue;

        if (!plan->has_state) {
            memset(plan->state, 0, ctx->count);
            plan->has_state = true;
        }
        plan->state[i] = OCRISCV_JIT_IR_DEAD_SKIP;          /* 消去前序指令 */
        plan->state[i + 1U] = OCRISCV_JIT_IR_SUPEROP_HEAD;  /* 原地改写为 Super-Op */
        memset(&plan->sop[i + 1U], 0, sizeof(plan->sop[i + 1U]));
        plan->sop[i + 1U].kind   = OCRISCV_JIT_SOP_ALU_IMM32;
        plan->sop[i + 1U].dst    = a->rd;
        plan->sop[i + 1U].src0   = a->rs1;
        plan->sop[i + 1U].imm0   = 0U; /* ADD */
        plan->sop[i + 1U].simm32 = (int32_t)sum;
        plan->has_any_superop    = true;
        hits++;
    }
    return hits;
}

```

在 `ocriscv_plugin_init` 中通过 `req_tb_traits = OCRISCV_JIT_TRAIT_ALU_IMM2 | OCRISCV_JIT_TRAIT_LEN_GE_2` 与 `req_target_caps = OCRISCV_JIT_CAP_ALU_IMM32` 注册后，不含两条以上立即数算术指令的 TB 在编译期只需 1 条按位与即可跳过该 Pass，而内置 x86-64 与 AArch64 后端均会自动将 `OCRISCV_JIT_SOP_ALU_IMM32` 降级为单条宿主原生指令。

### 7.4 实战二：注册 TB 循环习语加速器与动态宿主机 JIT 后端

* **TB 循环习语（`ocriscv_jit_idiom_t`）**：实现 `.match` 在编译期识别目标循环指令序列并返回循环退出地址 `*out_exit_pc` 与自定义紧凑元数据 `*out_meta`；实现 `.exec(cpu_ctx, budget, meta)` 在运行期通过 `host->jit_cpu_translate_ram` 以页为单位直接获取宿主机内存指针执行原生批处理。若循环跑完返回正消耗步数 `+steps`（JIT 自动直跳链接至 `exit_pc`），若因剩余时间片 `budget` 不足或遇到 MMIO 页提前退出则返回 `-steps`（停留在循环起始 PC 继续精确执行）。

* **动态宿主机 JIT 后端（`ocriscv_jit_backend_t`）**：操作系统可执行内存映射与 W^X 保护已剥离至独立 HAL（`jit_os_mem.h`），外部后端只需向 `arena->write_base` 发射宿主机机器码，调用 `core_abi->run_opt_passes` 复用全部内置与第三方 Pass-1.5 优化，并在生成完毕后调用 `core_abi->os_publish_code(arena, start_off, len)` 完成跨平台双视图同步与 I-Cache 失效。

### 7.5 JIT 管线内省、消融开关与遥测 CLI 命令

```
# 1. 列出所有内置与插件注册的 Pass-1.5 优化策略、TB 习语及宿主 JIT 后端
ocriscv-cli --plugin ./build/jit_ext_plugin.so --jit-list-passes
ocriscv-cli --plugin ./build/jit_ext_plugin.so --jit-list-idioms
ocriscv-cli --plugin ./build/jit_ext_plugin.so --jit-list-backends

# 2. 逐项开关或仅启用指定 Pass 子集进行精细性能归因与差分消融测试
ocriscv-cli --jit-disable-pass=fuse-rotate,coalesce-load-burst --jit-stats app.elf
ocriscv-cli --jit-only-passes=upper32-elision,fuse-width-ext --jit-stats app.elf
ocriscv-cli --jit-only-passes=none app.elf

# 3. 动态加载外部 .so/.dll 作为活跃宿主机 JIT 代码生成后端并输出命中统计
ocriscv-cli --jit-backend=./build/jit_ext_plugin.so:mini-native-jit --jit-stats app.elf

```

## 8. 可插拔 RISC-V SBI v3.0 固件与厂商扩展（Custom SBI Extension ABI）

内置 Host-SBI 已完整对齐 **RISC-V SBI v3.0 正式批准规范**（Spec Version `0x03000000`，覆盖 `BASE`、`TIME`、`sPI`、`RFNC`、`HSM`、`SRST`、`PMU v3.0`、`DBCN`、`SUSP`、`STA`、`FWFT` 含硬件 `Svadu` 页表 A/D 自动更新及 Legacy `0x00..0x08`）。外部插件无需改动核心源码，即可通过 `ocriscv_host_api_t` 第 6 组接口在实验段（`0x08000000..0x08FFFFFF`）、厂商段（`0x09000000..0x09FFFFFF`）或固件段（`0x0A000000..0x0AFFFFFF`）注册自定义 SBI 扩展：

```c
static uint64_t my_sbi_probe(ocriscv_machine_t *m, uint32_t eid, void *user) {
    (void)m; (void)user;
    return (eid == 0x0A000042U) ? 0x30042ULL : 0ULL; /* Tier-1 BASE.probe_ext 直接返回非零探测值 */
}

static int64_t my_sbi_handle(ocriscv_machine_t *m, uint32_t hart,
                             uint32_t eid, uint32_t fid,
                             const uint64_t args[6], uint64_t *out_value, void *user) {
    (void)m; (void)hart; (void)eid; (void)user;
    if (fid == 0U) {
        *out_value = args[0] * args[1] + args[2];
        return 0LL; /* SBI_SUCCESS */
    }
    return -2LL; /* SBI_ERR_NOT_SUPPORTED */
}

/* 在 ocriscv_plugin_init 中注册： */
if (host->struct_size >= offsetof(ocriscv_host_api_t, register_sbi_extension) + sizeof(void *) &&
    host->register_sbi_extension != NULL) {
    ocriscv_sbi_ext_t ext = {
        .name      = "ext-sbi-fw-calc",
        .eid_start = 0x0A000042U,
        .eid_end   = 0x0A000042U,
        .probe     = my_sbi_probe,
        .handle    = my_sbi_handle,
        .user      = NULL,
    };
    host->register_sbi_extension(&ext);
}
```

配套 CLI 验证与遥测选项：

```bash
# 以 S-mode 直接引导裸机 ELF/--raw 固件（自动启用内置 Host-SBI v3.0），自定义 Implementation ID 并输出 Tier-1/Tier-2 统计
ocriscv-cli --supervisor --sbi-impl-id=12 --plugin ./build/jit_ext_plugin.so --jit-stats firmware_s_mode.elf
```
