/*
 * AeroVM — Modular Public C11 Umbrella Header
 *
 * Sub-headers (each independently includable):
 *   - aerovm/types.h    : Architecture enums, slice exit codes & core types
 *   - aerovm/devices.h  : Platform bus, PLIC/LIOINTC, VirtIO, PCIe, USB & backends
 *   - aerovm/board.h    : FDT builder, VM execution controller, GDB RSP, VNC & SDL2
 *   - aerovm/vm.h       : Multi-ISA VM lifecycle, RAM, ISA profiles & pluggable JIT/SBI
 *   - aerovm/snapshot.h : AEVMSNP1 v2 deterministic VM snapshot container API
 */
#ifndef AEROVM_H
#define AEROVM_H

#include "aerovm/types.h"
#include "aerovm/devices.h"
#include "aerovm/board.h"
#include "aerovm/vm.h"
#include "aerovm/snapshot.h"

#endif /* AEROVM_H */
