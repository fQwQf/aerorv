# OC-RISC-V External SoC Peripheral & Custom ISA Plugin Template

This directory is a self-contained, zero-link C11 scaffold for building external hardware & ISA plugins against `ocriscv_plugin.h` (ABI v1) without modifying or recompiling `libocriscv` / `ocriscv-cli`.

## Included Components

- `src/vendor_soc_plugin.c`: Reference C11 plugin implementing:
  - Custom CPU profile `vendor-rv64-core` (`RV64GCV + Zba/Zbb/Zbs + Zicond + Sstc`)
  - MMIO + IEEE 802.3 CRC-32 DMA + nanosecond timer peripheral (`compatible = "vendor,crc-timer-v1"`) with PLIC IRQ assertion/deassertion, `.emit_fdt`, and `.save_state` / `.load_state` VM snapshots
  - Custom-0 (`0x0B`) hardware `bitrev32 + XOR` instruction and custom CSR `0x810`
- `boards/vendor-demo.board`: Declarative board manifest mounting 128 KiB SRAM (`0x08000000`) and `vendor,crc-timer-v1@0x10030000:0x1000:irq=28`
- `dts/vendor-demo.dts`: Standard Linux Devicetree Source (`.dts`) for direct `--board-dtb` machine instantiation
- `tests/gen_guest_smoke.py`: Self-verifying RV64 bare-metal test binary generator

## Quick Start

```bash
# Build the standalone shared library (.so / .dylib / .dll)
make

# Run end-to-end verification against ocriscv-cli (tests both .board and dtc .dtb modes)
make test OCRISCV_CLI=/path/to/ocriscv-cli
```
