/*
 * AeroVM Core Execution & Multi-ISA VM Composition Unit
 *
 * Layered strictly bottom-up with zero-cost cross-module static inline specialization:
 *   Layer 0 (src/host/)          : OS, atomic, cacheline, clock & bit/float primitives
 *   Layer 1 (src/vm/)            : ISA-agnostic SoftMMU, SMP QSBR/SMC/RFENCE, RAM & snapshots
 *   Layer 2 (src/guest/riscv64/) : Symmetric RISC-V 64 (RV64GCV + Sv39/48/57 + Privileged)
 *   Layer 2 (src/guest/loongarch64/): Symmetric LoongArch64 (LA64 v1.10 + DMW/STLB/MTLB/HPTW)
 */
#include "host/host_platform.h"
#include "aerovm_core.h"
#include "aerovm_jit.h"
#include "aerovm.h"
#include "backends/aerovm_block_internal.h"

#include <stdio.h>
#include <stdlib.h>
#if !defined(_WIN32)
#include <sys/mman.h>
#endif

typedef struct aerovm_snap_codec {
    char *name;
    void *user;
    aerovm_snapshot_save_fn save;
    aerovm_snapshot_load_fn load;
    struct aerovm_snap_codec *next;
} aerovm_snap_codec_t;

struct aerovm_machine {
    aerovm_vm_core_t *m;
    aerovm_snap_codec_t *snap_codecs;
    void *platform_bus;
};

/* Lock-free seqlock snapshot of machine-wide live monotonic 10 MHz mtime (zero torn reads!). */
static bool rv_read_machine_live_mtime(const aerovm_vm_core_t *m, uint64_t *out_mtime) {
    if (m == NULL || __atomic_load_n(&m->mtime_live_wallclock, __ATOMIC_ACQUIRE) == 0U) {
        return false;
    }
    uint64_t anchor_ns;
    uint64_t anchor_val;
    for (;;) {
        uint32_t s1 = __atomic_load_n(&m->mtime_anchor_seq, __ATOMIC_ACQUIRE);
        if (RV_UNLIKELY((s1 & 1U) != 0U)) {
            continue;
        }
        if (RV_UNLIKELY(__atomic_load_n(&m->mtime_live_wallclock, __ATOMIC_RELAXED) == 0U)) {
            return false;
        }
        anchor_ns = __atomic_load_n(&m->mtime_anchor_ns, __ATOMIC_RELAXED);
        anchor_val = __atomic_load_n(&m->mtime_anchor_val, __ATOMIC_RELAXED);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        uint32_t s2 = __atomic_load_n(&m->mtime_anchor_seq, __ATOMIC_RELAXED);
        if (RV_LIKELY(s1 == s2)) {
            break;
        }
    }
    uint64_t now_ns = rv_host_monotonic_ns();
    uint64_t delta_ns = (now_ns >= anchor_ns) ? (now_ns - anchor_ns) : 0ULL;
    *out_mtime = anchor_val + (delta_ns / 100ULL);
    return true;
}


/* --- Layer 1 & Layer 2: VM Memory Substrate & Symmetric Guest Frontends --- */
#include "guest/riscv64/rv64_isa_profiles.h"
#include "vm/vm_softmmu.h"
#include "vm/vm_smp_sync.h"
#include "vm/vm_apertures.h"
#include "vm/vm_softmmu_fill.h"
#include "guest/riscv64/rv64_csr.h"
#include "guest/riscv64/rv64_mmu.h"
#include "guest/riscv64/rv64_fp.h"
#include "guest/riscv64/rv64_interp.h"
#include "guest/riscv64/rv64_rvv.h"
#include "guest/riscv64/rv64_jit_helpers.h"
#include "guest/loongarch64/la64_mmu.h"
#include "guest/loongarch64/la64_cpu.h"
#include "vm/vm_api.h"
#include "vm/vm_snapshot.h"
