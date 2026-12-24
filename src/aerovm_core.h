#ifndef AEROVM_CORE_H
#define AEROVM_CORE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "sbi/sbi_spec.h"
#include "guest/loongarch64/la64_defs.h"

#ifndef AEROVM_CACHELINE_ALIGNED
#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L && !defined(__cplusplus)
#define AEROVM_CACHELINE_ALIGNED _Alignas(64)
#elif defined(__GNUC__) || defined(__clang__)
#define AEROVM_CACHELINE_ALIGNED __attribute__((aligned(64)))
#else
#define AEROVM_CACHELINE_ALIGNED
#endif
#endif

#ifndef AEROVM_ISA_TYPES_DEFINED
#define AEROVM_ISA_TYPES_DEFINED

/* Configurable RISC-V ISA extension bitmask (aerovm_isa_config_t::ext_mask) */
#define AEROVM_EXT_I          (1ULL << 0)
#define AEROVM_EXT_M          (1ULL << 1)
#define AEROVM_EXT_A          (1ULL << 2)
#define AEROVM_EXT_F          (1ULL << 3)
#define AEROVM_EXT_D          (1ULL << 4)
#define AEROVM_EXT_C          (1ULL << 5)
#define AEROVM_EXT_V          (1ULL << 6)
#define AEROVM_EXT_ZICSR      (1ULL << 7)
#define AEROVM_EXT_ZIFENCEI   (1ULL << 8)
#define AEROVM_EXT_ZBA        (1ULL << 9)
#define AEROVM_EXT_ZBB        (1ULL << 10)
#define AEROVM_EXT_ZBS        (1ULL << 11)
#define AEROVM_EXT_ZICBOZ     (1ULL << 12)
#define AEROVM_EXT_ZICOND     (1ULL << 13)
#define AEROVM_EXT_SSTC       (1ULL << 14)
#define AEROVM_EXT_SVINVAL    (1ULL << 15)
#define AEROVM_EXT_XTHEAD     (1ULL << 16)

#define AEROVM_EXT_G (AEROVM_EXT_I | AEROVM_EXT_M | AEROVM_EXT_A | AEROVM_EXT_F | \
                       AEROVM_EXT_D | AEROVM_EXT_ZICSR | AEROVM_EXT_ZIFENCEI)
#define AEROVM_EXT_RV64GCV_DEFAULT (AEROVM_EXT_G | AEROVM_EXT_C | AEROVM_EXT_V | \
                                     AEROVM_EXT_ZBA | AEROVM_EXT_ZBB | AEROVM_EXT_ZBS | \
                                     AEROVM_EXT_ZICBOZ | AEROVM_EXT_ZICOND)
#define AEROVM_EXT_MAX (AEROVM_EXT_RV64GCV_DEFAULT | AEROVM_EXT_SSTC | AEROVM_EXT_SVINVAL)

/* Privilege mode flags (aerovm_isa_config_t::priv_mask) */
#define AEROVM_PRIV_M   (1U << 0)
#define AEROVM_PRIV_S   (1U << 1)
#define AEROVM_PRIV_U   (1U << 2)
#define AEROVM_PRIV_MSU (AEROVM_PRIV_M | AEROVM_PRIV_S | AEROVM_PRIV_U)

/* Virtual-memory translation modes (aerovm_isa_config_t::mmu_modes) */
#define AEROVM_MMU_BARE (1U << 0)
#define AEROVM_MMU_SV39 (1U << 1)
#define AEROVM_MMU_SV48 (1U << 2)
#define AEROVM_MMU_SV57 (1U << 3)

typedef struct aerovm_isa_config {
    uint64_t ext_mask;
    uint32_t priv_mask;
    uint32_t mmu_modes;
    uint16_t vlen_bits;
    uint16_t cbom_bytes;
    uint64_t mvendorid;
    uint64_t marchid;
    uint64_t mimpid;
} aerovm_isa_config_t;

typedef struct aerovm_cpu_profile {
    const char *name;
    const char *description;
    aerovm_isa_config_t isa;
} aerovm_cpu_profile_t;

typedef struct aerovm_machine aerovm_machine_t;
typedef bool (*aerovm_custom_insn_fn)(aerovm_machine_t *machine, uint32_t hart,
                                       uint32_t insn, void *user, uint64_t *io_next_pc);
typedef bool (*aerovm_custom_csr_read_fn)(aerovm_machine_t *machine, uint32_t hart,
                                           uint32_t csr, int priv, void *user, uint64_t *out_value);
typedef bool (*aerovm_custom_csr_write_fn)(aerovm_machine_t *machine, uint32_t hart,
                                            uint32_t csr, int priv, uint64_t value, void *user);

#endif /* AEROVM_ISA_TYPES_DEFINED */

#ifndef AEROVM_EBREAK_HOOK_DEFINED
#define AEROVM_EBREAK_HOOK_DEFINED
enum {
    AEROVM_EBREAK_PASSTHROUGH = 0, /* Deliver normal architectural breakpoint trap */
    AEROVM_EBREAK_HANDLED     = 1, /* Handled in-place (hook updated regs/pc; retire & continue) */
    AEROVM_EBREAK_HALT        = 2  /* Handled & request immediate slice/VM stop */
};
typedef int (*aerovm_ebreak_hook_fn)(aerovm_machine_t *machine, uint32_t hart,
                                      uint64_t pc, void *user);
#endif /* AEROVM_EBREAK_HOOK_DEFINED */


#ifdef __cplusplus
extern "C" {
#endif

/* Privilege levels */
#define RV_PRIV_U 0
#define RV_PRIV_S 1
#define RV_PRIV_M 3

/* Exit codes returned in outMeta[0] and as runSlice() return value */
#define RV_EXIT_BUDGET         0
#define RV_EXIT_ECALL          1
#define RV_EXIT_SBI_ECALL      2
#define RV_EXIT_WFI            3
#define RV_EXIT_UNHANDLED_TRAP 4
#define RV_EXIT_MMIO_READ      5
#define RV_EXIT_MMIO_WRITE     6

/* CSR sync array length */
#define RV_CSR_ARRAY_LEN 33

/* RVV 1.0 Vector Extension geometry (VLEN = 128 bits, ELEN = 64 bits) */
#define RV_VLEN        128U
#define RV_VLENB       16U
#define RV_VREG_LONGS  64U
#define RV_VTYPE_VILL  0x8000000000000000ULL

/* Zicboz cache-block size advertised by the platform FDT. */
#define RV_ZICBOZ_BLOCK_SIZE 64U

/* QEMU MTTCG Multi-Core SMP limits & states (pure C11, Linux .so & Windows MinGW .dll identical) */
#define RV_MAX_HARTS                64U
#define RV_HART_STATE_STOPPED       0U
#define RV_HART_STATE_START_PENDING 1U
#define RV_HART_STATE_STARTED       2U
#define RV_HART_STATE_SUSPENDED     3U

/* Async cross-hart exit flags (atomic bitmask in aerovm_cpu_t.async_exit_flags) */
#define RV_EXIT_FLAG_IRQ        (1U << 0)
#define RV_EXIT_FLAG_SMC        (1U << 1)
#define RV_EXIT_FLAG_RFENCE     (1U << 2)
#define RV_EXIT_FLAG_PAUSE      (1U << 3)
#define RV_EXIT_FLAG_STOP       (1U << 4)
#define RV_EXIT_FLAG_VRAM_FLUSH (1U << 5)
#define RV_EXIT_FLAG_JIT_QSBR   (1U << 6)
#define RV_EXIT_FLAG_PLE        (1U << 7)

/* Remote fence request bits (aerovm_cpu_t.rfence_mask) */
#define RV_RFENCE_FENCE_I        (1U << 0)
#define RV_RFENCE_SFENCE_VMA_ALL (1U << 1)
#define RV_RFENCE_SFENCE_VMA_VA  (1U << 2)

/* Per-hart SMC invalidation ring capacity & mark-code-page sentinel bit */
#define RV_SMC_RING_SIZE          1024U
#define RV_SMC_RING_MARK_CODE_BIT 0x80000000U

/* Sparse RAM geometry (64 KiB backing pages) */
#define RV_RAM_PAGE_SHIFT 16
#define RV_RAM_PAGE_SIZE  (1U << RV_RAM_PAGE_SHIFT)
#define RV_RAM_PAGE_MASK  (RV_RAM_PAGE_SIZE - 1U)

/* Sparse PFlash read-array mirror geometry (2 slots, 64 KiB chunks) */
#define RV_MAX_PFLASH_SLOTS   2U
#define RV_PFLASH_CHUNK_SHIFT 16
#define RV_PFLASH_CHUNK_SIZE  (1U << RV_PFLASH_CHUNK_SHIFT)
#define RV_PFLASH_CHUNK_MASK  (RV_PFLASH_CHUNK_SIZE - 1U)
#define RV_PFLASH_MAX_BYTES   (128ULL * 1024ULL * 1024ULL)

/* Sv39 TLB geometry (4096-entry direct-mapped, epoch-tagged for O(1) flush) */
#define RV_TLB_SIZE      4096
#define RV_TLB_MASK      (RV_TLB_SIZE - 1)
#define RV_TLB_MAX_SUPER 512
#define RV_SUPER_2M_MASK (~0x1FFULL)
#define RV_TLB_ASID_COUNT 65536U
#define RV_TLB_SUPER_ASID_BYTES (RV_TLB_ASID_COUNT / 8U)

static inline uint32_t rv64_super_2m_bloom_idx(uint64_t vpn) {
    uint64_t v2m = vpn >> 9;
    return (uint32_t)((v2m ^ (v2m >> 12) ^ (v2m >> 24)) & 4095ULL);
}

/* QEMU-style SoftMMU geometry (3 banks: U-mode, S(SUM=0)/Bare, S(SUM=1)) */
#define RV_SOFTMMU_BANKS    3U
#define RV_SOFTMMU_CONTEXTS 8U
#define RV_PA_CHUNK_HASH(pa) ((uint32_t)((((uint64_t)(pa) >> 12) ^ ((uint64_t)(pa) >> 18) ^ ((uint64_t)(pa) >> 24)) & 63ULL))
#define RV_SOFTMMU_SIZE     4096U
#define RV_SOFTMMU_MASK     (RV_SOFTMMU_SIZE - 1U)
#define RV_SOFTMMU_SLOW_BIT 1ULL
#define RV_SOFTMMU_INVALID  1ULL

/* Trap exception causes */
#define RV_CAUSE_INSN_MISALIGNED    0ULL
#define RV_CAUSE_INSN_ACCESS_FAULT  1ULL
#define RV_CAUSE_ILLEGAL_INSN       2ULL
#define RV_CAUSE_BREAKPOINT         3ULL
#define RV_CAUSE_LOAD_MISALIGNED    4ULL
#define RV_CAUSE_LOAD_ACCESS_FAULT  5ULL
#define RV_CAUSE_STORE_MISALIGNED   6ULL
#define RV_CAUSE_STORE_ACCESS_FAULT 7ULL
#define RV_CAUSE_ECALL_U            8ULL
#define RV_CAUSE_ECALL_S            9ULL
#define RV_CAUSE_ECALL_M            11ULL
#define RV_CAUSE_INSN_PAGE_FAULT    12ULL
#define RV_CAUSE_LOAD_PAGE_FAULT    13ULL
#define RV_CAUSE_STORE_PAGE_FAULT   15ULL

/* Interrupt causes */
#define RV_INTERRUPT_BIT (1ULL << 63)
#define RV_IRQ_S_SOFT    1ULL
#define RV_IRQ_M_SOFT    3ULL
#define RV_IRQ_S_TIMER   5ULL
#define RV_IRQ_M_TIMER   7ULL
#define RV_IRQ_S_EXT     9ULL
#define RV_IRQ_M_EXT     11ULL

/* CSR addresses */
#define RV_CSR_FFLAGS        0x001
#define RV_CSR_FRM           0x002
#define RV_CSR_FCSR          0x003
#define RV_CSR_VSTART        0x008
#define RV_CSR_VXSAT         0x009
#define RV_CSR_VXRM          0x00A
#define RV_CSR_VCSR          0x00F

#define RV_CSR_SSTATUS       0x100
#define RV_CSR_SIE           0x104
#define RV_CSR_STVEC         0x105
#define RV_CSR_SCOUNTEREN    0x106
#define RV_CSR_SENVCFG       0x10A
#define RV_CSR_SSCRATCH      0x140
#define RV_CSR_SEPC          0x141
#define RV_CSR_SCAUSE        0x142
#define RV_CSR_STVAL         0x143
#define RV_CSR_SIP           0x144
#define RV_CSR_SATP          0x180

#define RV_CSR_MSTATUS       0x300
#define RV_CSR_MISA          0x301
#define RV_CSR_MEDELEG       0x302
#define RV_CSR_MIDELEG       0x303
#define RV_CSR_MIE           0x304
#define RV_CSR_MTVEC         0x305
#define RV_CSR_MCOUNTEREN    0x306
#define RV_CSR_MENVCFG       0x30A
#define RV_CSR_MCOUNTINHIBIT 0x320
#define RV_CSR_MSCRATCH      0x340
#define RV_CSR_MEPC          0x341
#define RV_CSR_MCAUSE        0x342
#define RV_CSR_MTVAL         0x343
#define RV_CSR_MIP           0x344

#define RV_CSR_PMPCFG0       0x3A0
#define RV_CSR_PMPCFG3       0x3A3
#define RV_CSR_PMPADDR0      0x3B0
#define RV_CSR_PMPADDR15     0x3BF

#define RV_CSR_MCYCLE        0xB00
#define RV_CSR_MINSTRET      0xB02

#define RV_CSR_CYCLE         0xC00
#define RV_CSR_TIME          0xC01
#define RV_CSR_INSTRET       0xC02
#define RV_CSR_VL            0xC20
#define RV_CSR_VTYPE         0xC21
#define RV_CSR_VLENB         0xC22

#define RV_CSR_MVENDORID     0xF11
#define RV_CSR_MARCHID       0xF12
#define RV_CSR_MIMPID        0xF13
#define RV_CSR_MHARTID       0xF14
#define RV_CSR_MCONFIGPTR    0xF15

/* MISA constants */
#define RV_MISA_RV64IMAC ((2ULL << 62) | (1ULL << 0) | (1ULL << 2) | (1ULL << 8) | (1ULL << 12))
#define RV_MISA_RV64GC   ((2ULL << 62) | (1ULL << 0) | (1ULL << 2) | (1ULL << 3) | (1ULL << 5) | \
                          (1ULL << 8) | (1ULL << 12) | (1ULL << 18) | (1ULL << 20))
#define RV_MISA_RV64GCV  (RV_MISA_RV64GC | (1ULL << 21))

/* mstatus / sstatus bits */
#define RV_MSTATUS_SIE         (1ULL << 1)
#define RV_MSTATUS_MIE         (1ULL << 3)
#define RV_MSTATUS_SPIE        (1ULL << 5)
#define RV_MSTATUS_MPIE        (1ULL << 7)
#define RV_MSTATUS_SPP         (1ULL << 8)
#define RV_MSTATUS_VS_SHIFT    9
#define RV_MSTATUS_VS_MASK     (3ULL << 9)
#define RV_MSTATUS_VS_OFF      0ULL
#define RV_MSTATUS_VS_INITIAL  (1ULL << 9)
#define RV_MSTATUS_VS_CLEAN    (2ULL << 9)
#define RV_MSTATUS_VS_DIRTY    (3ULL << 9)
#define RV_MSTATUS_MPP_SHIFT   11
#define RV_MSTATUS_MPP_MASK    (3ULL << 11)
#define RV_MSTATUS_MPP_MACHINE (3ULL << 11)
#define RV_MSTATUS_FS_SHIFT    13
#define RV_MSTATUS_FS_MASK     (3ULL << 13)
#define RV_MSTATUS_FS_OFF      0ULL
#define RV_MSTATUS_FS_INITIAL  (1ULL << 13)
#define RV_MSTATUS_FS_CLEAN    (2ULL << 13)
#define RV_MSTATUS_FS_DIRTY    (3ULL << 13)
#define RV_MSTATUS_MPRV        (1ULL << 17)
#define RV_MSTATUS_SUM         (1ULL << 18)
#define RV_MSTATUS_MXR         (1ULL << 19)
#define RV_MSTATUS_TVM         (1ULL << 20)
#define RV_MSTATUS_TW          (1ULL << 21)
#define RV_MSTATUS_TSR         (1ULL << 22)
#define RV_MSTATUS_UXL_64      (2ULL << 32)
#define RV_MSTATUS_SXL_64      (2ULL << 34)
#define RV_MSTATUS_SD          (1ULL << 63)

#define RV_MSTATUS_WRITE_MASK \
    (RV_MSTATUS_SIE | RV_MSTATUS_MIE | RV_MSTATUS_SPIE | RV_MSTATUS_MPIE | \
     RV_MSTATUS_SPP | RV_MSTATUS_VS_MASK | RV_MSTATUS_MPP_MASK | RV_MSTATUS_FS_MASK | RV_MSTATUS_MPRV | \
     RV_MSTATUS_SUM | RV_MSTATUS_MXR | RV_MSTATUS_TVM | RV_MSTATUS_TW | RV_MSTATUS_TSR)

#define RV_SSTATUS_WRITE_MASK \
    (RV_MSTATUS_SIE | RV_MSTATUS_SPIE | RV_MSTATUS_SPP | RV_MSTATUS_VS_MASK | RV_MSTATUS_FS_MASK | \
     RV_MSTATUS_SUM | RV_MSTATUS_MXR)

#define RV_SSTATUS_READ_MASK \
    (RV_SSTATUS_WRITE_MASK | RV_MSTATUS_UXL_64 | RV_MSTATUS_SD)

#define RV_DEFAULT_MSTATUS \
    (RV_MSTATUS_MPP_MACHINE | RV_MSTATUS_FS_INITIAL | RV_MSTATUS_UXL_64 | RV_MSTATUS_SXL_64)

/* Interrupt pending / enable masks */
#define RV_MIP_SSIP (1ULL << 1)
#define RV_MIP_MSIP (1ULL << 3)
#define RV_MIP_STIP (1ULL << 5)
#define RV_MIP_MTIP (1ULL << 7)
#define RV_MIP_SEIP (1ULL << 9)
#define RV_MIP_MEIP (1ULL << 11)

#define RV_MIP_S_MASK   (RV_MIP_SSIP | RV_MIP_STIP | RV_MIP_SEIP)
#define RV_MIP_ALL_MASK (RV_MIP_SSIP | RV_MIP_MSIP | RV_MIP_STIP | RV_MIP_MTIP | RV_MIP_SEIP | RV_MIP_MEIP)

/* Sv39 PTE flags */
#define RV_SATP_MODE_BARE 0
#define RV_SATP_MODE_SV39 8
#define RV_SATP_MODE_SV48 9
#define RV_SATP_MODE_SV57 10
#define RV_CSR_STIMECMP   0x14D

static inline bool rv64_satp_mode_is_paged(uint32_t mode) {
    return mode >= RV_SATP_MODE_SV39 && mode <= RV_SATP_MODE_SV57;
}
#define RV_PTE_V (1ULL << 0)
#define RV_PTE_R (1ULL << 1)
#define RV_PTE_W (1ULL << 2)
#define RV_PTE_X (1ULL << 3)
#define RV_PTE_U (1ULL << 4)
#define RV_PTE_G (1ULL << 5)
#define RV_PTE_A (1ULL << 6)
#define RV_PTE_D (1ULL << 7)
#define RV_PTE_RESERVED_MASK 0xFFC0000000000000ULL
#define RV_PPN_MASK          0x00000FFFFFFFFFFFULL
#define RV_SATP_ASID_MASK    0x0FFFF00000000000ULL

/* FP flags and NaN constants */
#define RV_FP_FLAG_NX (1U << 0)
#define RV_FP_FLAG_UF (1U << 1)
#define RV_FP_FLAG_OF (1U << 2)
#define RV_FP_FLAG_DZ (1U << 3)
#define RV_FP_FLAG_NV (1U << 4)

#define RV_CANONICAL_NAN_F 0x7FC00000U
#define RV_CANONICAL_NAN_D 0x7FF8000000000000ULL
#define RV_NAN_BOX_MASK    0xFFFFFFFF00000000ULL
#define RV_SIGN_MASK_F     0x80000000U
#define RV_SIGN_MASK_D     0x8000000000000000ULL

typedef struct rv64_softmmu_entry {
    uint64_t tag;     /* (va & ~0xFFFULL) | flags (bit 0 = RV_SOFTMMU_SLOW_BIT; invalid = 1ULL) */
    intptr_t addend;  /* (intptr_t)((uintptr_t)host_page - (uintptr_t)(va & ~0xFFFULL)) */
} rv64_softmmu_entry_t;

typedef struct rv64_tlb_entry {
    uint64_t satp;
    uint64_t vpn;
    uint64_t ppn;
    uint8_t *host_page; /* Direct pointer to 4 KiB slice in RAM page, or NULL if unallocated/non-RAM/partial */
    uint32_t ram_page_4k; /* Physical 4 KiB RAM page index when host_page != NULL */
    uint32_t epoch;       /* Must match ctx->tlb_epoch for valid entry (O(1) flush!) */
    uint8_t flags;
    uint8_t level; /* 0=4KiB, 1=2MiB megapage, 2=1GiB gigapage */
    uint8_t _pad[2];
    uint32_t asid_gen; /* per-ASID generation when installed */
} rv64_tlb_entry_t;

/* Per-address-space SoftMMU cache set: one recent satp context (3 privilege/SUM
 * banks each). Context switches reuse warm tables instead of flushing them. */
typedef struct rv64_softmmu_ctx {
    rv64_softmmu_entry_t *r[RV_SOFTMMU_BANKS];
    rv64_softmmu_entry_t *w[RV_SOFTMMU_BANKS];
    uint64_t *r_pa[RV_SOFTMMU_BANKS];
    uint64_t *w_pa[RV_SOFTMMU_BANKS];
    uint64_t *w_pa_chunk[RV_SOFTMMU_BANKS];
    uint64_t r_dirty[RV_SOFTMMU_BANKS];
    uint64_t w_dirty[RV_SOFTMMU_BANKS];
    uint64_t bank_satp[RV_SOFTMMU_BANKS];
    uint8_t bank_mxr[RV_SOFTMMU_BANKS];
    uint8_t bank_is_sv39[RV_SOFTMMU_BANKS];
    uint8_t r_has_zero[RV_SOFTMMU_BANKS];
    uint8_t valid;
    uint8_t bank_alloc_mask;
    uint8_t _pad[2];
    uint64_t satp;
    uint64_t lru;
} rv64_softmmu_ctx_t;

struct rv64_l1_entry;
struct rv64_jit_state;
struct aerovm_cpu;

typedef struct rv64_clint_live {
    bool     has_clint;
    bool     sbi_timer_armed;
    int      msip;
    uint32_t clint_accum;
    uint64_t mtime;
    uint64_t mtimecmp;
    uint64_t stimecmp;
    uint64_t ticks_per_256;
    int64_t  jit_budget_base;
} rv64_clint_live_t;

typedef struct rv64_pflash_slot {
    uint64_t  base;
    uint64_t  size;
    uint8_t **chunks_64k;   /* NULL chunk = uniform default_fill[chunkIdx] (0x00 or 0xFF) */
    uint8_t  *default_fill; /* num_chunks bytes (0x00 or 0xFF when chunk is NULL) */
    uint32_t  num_chunks;
    uint8_t   array_mode;   /* 1 = fast-path read & XIP; 0 = CFI query/ID/status -> MMIO_READ exit */
    uint8_t   _pad0;
    uint64_t  has_jit_tb;   /* 64-hart bitmask if any JIT TB was compiled from this slot */
} rv64_pflash_slot_t;

#define RV_MAX_AUX_MEM_SLOTS 4U

typedef struct rv64_aux_mem_slot {
    uint64_t base;
    uint64_t size;
    uint8_t *data;
    uint8_t  read_only;
    uint8_t  _pad0[7];
    uint64_t has_jit_tb;
    char     name[32];
} rv64_aux_mem_slot_t;

typedef struct rv64_hart_sync_slot {
    AEROVM_CACHELINE_ALIGNED uint64_t jit_qs_epoch;
    uint64_t _pad[7];
} rv64_hart_sync_slot_t;

/*
 * Shared MTTCG machine state across 1..RV_MAX_HARTS harts.
 * Owned by the native handle returned from NativeCpuBridge.create / createMachine.
 */
typedef struct aerovm_vm_core {
    uint32_t num_harts;
    uint32_t _pad0;
    struct aerovm_cpu *harts[RV_MAX_HARTS];

    /* Lock-free CAS sparse 64 KiB paged physical RAM */
    uint64_t ram_base;
    uint64_t ram_size;
    uint32_t page_count;
    uint32_t _ram_pad;
    uint8_t **pages;

    /* Shared linear 32bpp VRAM aperture (primary + optional alias) with QEMU dirty-page tracking */
    uint64_t vram_base;
    uint64_t vram_alias_base;
    uint64_t vram_size;
    uint32_t *vram_pixels;
    uint32_t vram_w;
    uint32_t vram_h;
    uint32_t vram_scanout_pixels;
    uint32_t vram_tiles_x;
    uint32_t vram_tiles_y;
    uint64_t vram_w_recip_mul;     /* ceil(2^40 / vram_w) for exact division-free y = (idx * mul) >> 40 */
    uint64_t vram_dirty_tiles[64];
    uint64_t vram_dirty_pages[64]; /* 4,096 bits = 16 MiB of 4 KiB pages (QEMU VGA dirty-page tracking) */
    uint32_t vram_dirty_page_count;
    uint32_t vram_w_flush_gen;     /* Monotonic generation bumped on drain/reconfigure for cross-hart coherence */
    uint8_t  vram_has_writes;
    uint8_t  vram_softmmu_mapped_w;
    uint8_t  _vram_pad[2];

    /* Sparse 64 KiB PFlash0/PFlash1 read-array mirror slots (zero VM-exit read & XIP) */
    rv64_pflash_slot_t pflash[RV_MAX_PFLASH_SLOTS];

    /* Shared per-4KiB physical RAM page 64-hart SMC & LR/LL reservation counters */
    uint64_t *smc_code_page_4k;
    uint64_t *smp_res_page_4k;
    uint64_t *smp_w_slot_4k;
    uint32_t  smc_code_page_4k_len;
    uint32_t  smc_notify_lock;
    uint32_t  config_lock;
    uint8_t   is_overcommit;
    uint8_t   _smp_cfg_pad[7];
    struct rv64_jit_state *smp_shared_jit;
    AEROVM_CACHELINE_ALIGNED uint32_t smp_jit_lock;

    /* Shared monotonic 10 MHz CLINT state (64B cacheline-isolated from config & locks) */
    AEROVM_CACHELINE_ALIGNED uint64_t mtime_anchor_ns;
    uint64_t mtime_anchor_val;
    uint32_t mtime_live_wallclock;
    uint32_t mtime_anchor_seq;
    /* Nonzero while an asynchronous host I/O op is pending: freeze instruction-driven CLINT
     * time so accelerated-clock harnesses cannot hit guest I/O timeouts while work overlaps. */
    uint32_t io_time_hold;
    uint32_t clint_msip[RV_MAX_HARTS];
    uint64_t clint_mtimecmp[RV_MAX_HARTS];
    uint64_t clint_stimecmp[RV_MAX_HARTS];
    uint8_t  clint_sbi_timer_armed[RV_MAX_HARTS];

    /* Fast polled-16550 MMIO path (64B cacheline-isolated) */
    AEROVM_CACHELINE_ALIGNED uint64_t fast_uart_base;
    uint8_t *fast_uart_tx_ring;
    uint32_t fast_uart_tx_cap;
    uint32_t fast_uart_tx_head;
    uint32_t fast_uart_tx_tail;
    uint32_t fast_uart_tx_count;
    uint32_t fast_uart_tx_lock;
    uint32_t fast_uart_tx_enabled;
    uint32_t fast_uart_rx_pending;
    void (*fast_uart_flush_fn)(void *ctx);
    void (*fast_uart_unbind_fn)(void *ctx);
    void *fast_uart_ctx;

    /* Cross-hart split LR/LL reservation active counter & MTTCG wake hooks (64B cacheline-isolated). */
    AEROVM_CACHELINE_ALIGNED uint32_t smp_res_active_count;
    uint32_t smp_res_lock;
    uint32_t smp_res_mask;
    uint32_t mttcg_active;
    void (*on_hart_wake)(void *user, uint32_t target_hart);
    void *on_hart_wake_user;

    /* Machine-wide JIT QSBR reclamation barrier (each hart's epoch on its own 64B cache line!). */
    AEROVM_CACHELINE_ALIGNED uint32_t jit_qsbr_lock;
    uint32_t jit_qsbr_active;
    uint64_t jit_qsbr_epoch;
    rv64_hart_sync_slot_t hart_sync[RV_MAX_HARTS];

    /* Optional copy-on-write file-backed RAM mapping installed by fast snapshot load.
     * Mapped pages are never passed to free(); ram_resize_m materializes them first. */
    uint8_t *ram_cow_base;
    size_t ram_cow_len;

    /* Public wrapper handle & user-extensible custom opcode / CSR hooks */
    aerovm_machine_t *public_handle;
    aerovm_custom_insn_fn custom_insn[4];
    void *custom_insn_user[4];
    uint8_t custom_insn_mask;
    aerovm_custom_csr_read_fn custom_csr_read;
    aerovm_custom_csr_write_fn custom_csr_write;
    void *custom_csr_user;

    /* Auxiliary physical memory slots (BootROM / Tightly-Coupled SRAM / L2-LIM) */
    uint32_t aux_mem_count;
    rv64_aux_mem_slot_t aux_mem[RV_MAX_AUX_MEM_SLOTS];

    /* Ratified RISC-V SBI v3.0 SEE Implementation Identity */
    uint64_t sbi_impl_id;
    uint64_t sbi_impl_version;
    uint8_t  sbi_impl_id_set;
    uint8_t  _sbi_id_pad[7];
    uint32_t arch;
    uint8_t  qsbr_reclaimed;
    uint8_t  la64_split_ram;
    uint8_t  _arch_pad[2];

    /* Machine-wide LoongArch64 256-source EXTIOI + EXTIOI_VIRT (64-core routing) */
    uint32_t extioi_lock;
    uint32_t extioi_virt_features;
    uint32_t extioi_virt_config;
    uint32_t _extioi_pad;
    uint32_t extioi_nodetype[8];
    uint32_t extioi_ipmap[2];
    uint32_t extioi_en[8];
    uint32_t extioi_bounce[8];
    uint32_t extioi_isr[8];
    uint32_t extioi_irq_levels[8];
    uint32_t extioi_coreisr[RV_MAX_HARTS][8];
    uint8_t  extioi_coremap[256];
    uint8_t  extioi_sw_coremap[256];
    uint8_t  extioi_sw_ipmap[8];

    /* Optional cold trap-time EBREAK callback (NULL by default; zero steady-state JIT cost) */
    aerovm_ebreak_hook_fn ebreak_hook;
    void                 *ebreak_hook_user;
} aerovm_vm_core_t;

#define RV_FAST_UART_RING_SIZE 131072U

/* Native register-file dirty flags (AArch64 selective state pull). */
#define RV_STATE_DIRTY_FP    1U
#define RV_STATE_DIRTY_VEC   2U
#define RV_STATE_DIRTY_VALID 0x80000000U

typedef struct aerovm_cpu {
    /* Integer and floating-point register files (regs MUST stay at offset 0!) */
    uint64_t regs[32];
    uint64_t fregs[32];

    /* Architectural execution state */
    uint64_t pc;
    uint64_t cur_va_page; /* Active 4 KiB VA page base (va & ~0xFFFULL) for VA-independent TBs */
    int32_t privilege;
    int32_t host_sbi_enabled;
    int32_t res_valid;
    uint64_t res_addr;
    uint64_t lr_res_val; /* Snapshot value loaded by LR.{W,D} for lockless host-atomic SC CAS */
    int32_t pending_ecall_len;

    /* Per-hart identity & MTTCG async control (near struct start for compact RBX+disp in JIT!) */
    uint32_t hart_id;
    uint32_t num_harts;
    uint32_t hart_state;
    uint32_t async_exit_flags;
    uint32_t in_slice;
    uint32_t jit_in_run;   /* 1 while hart is inside rv64_jit_run (QSBR active reader) */
    aerovm_vm_core_t *machine;

    /* CSRs */
    uint64_t mstatus;
    uint64_t misa;
    uint64_t medeleg;
    uint64_t mideleg;
    uint64_t mie;
    uint64_t mtvec;
    uint64_t mcounteren;
    uint64_t mscratch;
    uint64_t mepc;
    uint64_t mcause;
    uint64_t mtval;
    uint64_t mip;
    uint64_t mcycle;
    uint64_t minstret;

    uint64_t stvec;
    uint64_t scounteren;
    uint64_t sscratch;
    uint64_t sepc;
    uint64_t scause;
    uint64_t stval;
    uint64_t satp;

    uint32_t fcsr;
    uint64_t time_value;
    uint32_t clint_insn_accum;
    uint8_t  mtime_live_wallclock;
    uint8_t  ple_yield_hint;
    uint8_t  ple_spin_cnt;
    uint8_t  _mtime_pad[1];
    uint64_t mtime_anchor_ns;
    uint64_t mtime_anchor_val;

    /* Hot SoftMMU & TCG-JIT v4 pointers (kept near struct start for compact RBX+disp addressing!) */
    rv64_softmmu_entry_t *softmmu_r_active;
    rv64_softmmu_entry_t *softmmu_w_active;
    rv64_softmmu_entry_t *softmmu_w_fast; /* A64 fast-store view: empty table while reservation active */
    const rv64_softmmu_entry_t *softmmu_empty;
    uint64_t *softmmu_r_pa_active;
    uint64_t *softmmu_w_pa_active;
    uint64_t jit_l1_tag;
    uint64_t jit_mem_va;
    struct rv64_l1_entry *jit_l1_cache;
    struct rv64_l1_entry *jit_icache;
    uint8_t *jit_ic_page_dirty;
    uint32_t jit_last_patch_off;
    uint32_t jit_last_patch_flags;
    uint32_t jit_last_patch_pa_page;
    uint8_t jit_last_patch_is_cross;
    uint8_t jit_need_interp;
    uint8_t jit_flags_dirty;
    uint8_t jit_check_irq;      /* 0=none, 1=check mip&mie, 2=also re-clamp CLINT */
    uint8_t jit_sfence_pending; /* low bits: 0=none, 1=all VAs, 2=one VA; upper bits: rs2 index */
    uint8_t jit_satp_changed;   /* 1 when CSRW satp executed inline */
    uint8_t jit_clint_ticking;  /* 1 when ticks_per_256 > 0 during runSlice */
    uint8_t jit_exit_code;      /* 0=normal, else RV_EXIT_ECALL/SBI_ECALL/WFI/UNHANDLED_TRAP/MMIO_READ/MMIO_WRITE */
    uint64_t jit_sfence_va;
    uint8_t softmmu_fault_pending; /* 1 when rv64_softmmu_fill_r/w already walked Sv39 and trapped */
    uint8_t _softmmu_fault_pad[7];
    uint64_t softmmu_fault_cause;
    uint64_t softmmu_fault_tval;
    uint32_t state_dirty;
    uint32_t _state_dirty_pad;
    uint64_t jit_tier_va;      /* Nonzero: Tier-0 hot-exit requested Tier-1 compile */
    rv64_clint_live_t *jit_clint_live;

    /* Pending MMIO handoff state */
    int32_t mmio_pending;
    int32_t mmio_is_write;
    int32_t mmio_rd;
    int32_t mmio_is_fp;
    int32_t mmio_is_signed;
    int32_t mmio_width;
    uint64_t mmio_next_pc;
    uint64_t mmio_va;
    uint64_t mmio_phys_addr;
    uint64_t mmio_write_val;

    /* Unhandled trap state (from completeMmio fault when mtvec/stvec == 0, or synchronous trap) */
    int32_t unhandled_trap_pending;
    uint64_t last_trap_cause;
    uint64_t last_trap_tval;

    /* RVV 1.0 vector register file & vector CSRs (VLEN = 128, 32 x 16 bytes = 64 x u64) */
    uint64_t vregs[RV_VREG_LONGS];
    uint64_t vstart;
    uint64_t vl;
    uint64_t vtype;
    uint32_t vcsr;
    uint32_t _vcsr_pad;

    /* Per-hart cross-hart SMC invalidation mailbox & SBI RFENCE mailbox */
    uint32_t vram_w_seen_gen;
    uint32_t smc_lock;
    uint32_t smc_inv_ring[RV_SMC_RING_SIZE];
    uint32_t smc_inv_count;
    uint8_t  smc_flush_all;
    uint8_t  _smc_ring_pad[3];
    uint64_t smc_req_seq;
    uint64_t smc_ack_seq;

    uint32_t rfence_lock;
    uint32_t rfence_mask;
    uint64_t rfence_va;
    uint64_t rfence_size;
    uint64_t rfence_req_seq;
    uint64_t rfence_ack_seq;

    /* SoftMMU multi-context bank ring (heap-allocated on hart create) */
    rv64_softmmu_ctx_t softmmu_ctx[RV_SOFTMMU_CONTEXTS];
    uint32_t softmmu_ctx_cur;
    uint32_t _softmmu_ctx_pad;
    uint64_t softmmu_ctx_lru;
    uint8_t softmmu_initialized;
    uint16_t softmmu_valid_mask;
    uint32_t fused_res_valid;
    uint64_t fused_res_addr;
    uint64_t fused_res_val;

    /* Private QEMU TCG-style JIT state (lazily initialized on first execution!) */
    int32_t jit_enabled;
    int32_t jit_failed;
    struct rv64_jit_state *jit;
    uint64_t jit_exec_steps;
    uint64_t jit_fallback_steps;
    uint64_t jit_vm_exit_steps;

    /* 4096-entry epoch-tagged direct-mapped Sv39 TLB + cached superpage range tracker */
    uint32_t tlb_epoch;
    uint32_t tlb_super_cnt;
    uint64_t tlb_super_base[RV_TLB_MAX_SUPER];
    uint64_t tlb_super_mask[RV_TLB_MAX_SUPER];
    uint64_t tlb_super_bloom[64];
    uint8_t  tlb_has_non_2m_super;
    uint8_t  has_nonglobal_high_exec;
    uint8_t  _tlb_super_pad[6];
    uint64_t jit_l1_tag_low;
    uint64_t jit_l1_tag_high;
    rv64_tlb_entry_t tlb[RV_TLB_SIZE];


    /* Per-ASID TLB generation counters (O(1) SFENCE.VMA ASID invalidation) and
     * superpage ASID presence bits (conservative full-flush fallback). */
    uint32_t tlb_asid_gen[RV_TLB_ASID_COUNT];
    uint8_t  tlb_super_asid_bits[RV_TLB_SUPER_ASID_BYTES];

    /* Runtime configurable ISA profile & optional vendor CSR bank (kept at tail so hot JIT offsets stay disp8/compact!) */
    aerovm_isa_config_t isa;
    uint8_t  isa_customized;
    uint8_t  _isa_pad[7];
    uint64_t thead_mxstatus;
    uint64_t thead_mhcr;
    uint64_t thead_mcor;
    uint64_t thead_mhpmcr;
    uint64_t thead_mhint;
    uint64_t thead_sxstatus;
    uint64_t thead_shcr;
    uint64_t thead_scer;

    /* Per-hart Ratified RISC-V SBI v3.0 Runtime State (PMU, FWFT, STA) */
    rv64_sbi_hart_state_t sbi;

    /* Per-hart SMP reservation lock & tracked 4 KiB RAM page index (kept at tail so
     * 100% of hot RV64 register/CSR/SoftMMU/JIT disp8 field offsets remain identical!) */
    uint32_t res_lock;
    uint32_t res_page_4k;

    /* Modular multi-ISA selector & LoongArch64 architectural state */
    uint32_t arch;
    uint8_t  qsbr_reclaimed;
    uint8_t  _arch_pad[3];
    aerovm_la64_state_t la64;
} aerovm_cpu_t;

/* Shared internal helpers exported from aerovm_core.c for aerovm_jit.c */
bool rv64_expand_compressed(uint32_t insn16, uint32_t *out_insn);
bool rv64_mmu_translate_fetch(aerovm_cpu_t *ctx, uint64_t va, uint64_t *out_pa, uint8_t **out_host_page);
bool rv64_mmu_translate_fetch_ex(aerovm_cpu_t *ctx, uint64_t va, uint64_t *out_pa,
                                 uint8_t **out_host_page, uint64_t *trap_cause, uint64_t *trap_tval);
uint8_t *rv64_softmmu_fill_r(aerovm_cpu_t *ctx, uint64_t va, uint64_t expected_tag);
uint8_t *rv64_softmmu_fill_w(aerovm_cpu_t *ctx, uint64_t va, uint64_t expected_tag_and_flags);
void rv64_softmmu_sync_active(aerovm_cpu_t *ctx);
void rv64_softmmu_flush_all(aerovm_cpu_t *ctx);
void rv64_softmmu_invalidate_vram_w(aerovm_cpu_t *ctx);
void rv64_softmmu_on_satp_change(aerovm_cpu_t *ctx);
void rv64_softmmu_mark_code_page(aerovm_cpu_t *ctx, uint32_t ram_page_4k);
const uint8_t *rv64_pflash_resolve_read_page(const aerovm_cpu_t *ctx, uint64_t pa_page,
                                             uint32_t *out_slot, uint32_t *out_page_4k);
void rv64_tlb_flush_all(aerovm_cpu_t *ctx);
bool rv64_tlb_flush_va(aerovm_cpu_t *ctx, uint64_t va);
void rv64_tlb_flush_asid(aerovm_cpu_t *ctx, uint64_t asid);
bool rv64_tlb_flush_va_asid(aerovm_cpu_t *ctx, uint64_t va, uint64_t asid);
void rv64_clint_flush_steps(aerovm_cpu_t *ctx, int64_t current_r12);
int  rv64_jit_handle_trap_raw(aerovm_cpu_t *ctx, uint64_t cause, uint64_t tval);
bool rv64_process_async_flags(aerovm_cpu_t *ctx);
void rv64_jit_qsbr_enter(aerovm_cpu_t *ctx);
void rv64_jit_qsbr_begin(aerovm_cpu_t *ctx);
void rv64_jit_qsbr_end(aerovm_cpu_t *ctx);
void rv64_smc_notify_write_page(aerovm_cpu_t *writer_ctx, aerovm_vm_core_t *m, uint32_t page_4k);
void rv64_smc_notify_code_page_cross_hart(aerovm_cpu_t *compiler_ctx, uint32_t page_4k);
uint64_t rv64_mip_load_atomic(const aerovm_cpu_t *ctx);
void rv64_mip_update_atomic(aerovm_cpu_t *ctx, uint64_t set_bits, uint64_t clear_bits);
void rv64_jit_helper_smp_lr_arm(aerovm_cpu_t *ctx, uint64_t pa, uint64_t val);
uint64_t rv64_jit_helper_smp_sc_exec(aerovm_cpu_t *ctx, uint64_t pa, uint64_t store_val, uint64_t host_ptr_and_width);
void rv64_jit_helper_smp_clear_res(aerovm_cpu_t *ctx);
void rv64_jit_helper_smp_inval_remote_res(aerovm_cpu_t *ctx, uint64_t pa, uint64_t width);

/* TCG Zero-Fallback typed C runtime helpers (<= 4 scalar integer args for SysV + Win64 ABI!) */
int64_t rv64_jit_helper_ld_slow(aerovm_cpu_t *ctx, uint64_t insn, uint64_t insn_len, uint64_t retired_before);
int64_t rv64_jit_helper_st_slow(aerovm_cpu_t *ctx, uint64_t insn, uint64_t insn_len, uint64_t retired_before);
int64_t rv64_jit_helper_amo_slow(aerovm_cpu_t *ctx, uint64_t insn, uint64_t insn_len, uint64_t retired_before);
int64_t rv64_jit_helper_trap(aerovm_cpu_t *ctx, uint64_t cause, uint64_t tval, uint64_t retired_before);
int64_t rv64_jit_helper_ecall(aerovm_cpu_t *ctx, uint64_t insn_len, uint64_t retired_before, uint64_t r12_tb_start);
int64_t rv64_jit_helper_wfi(aerovm_cpu_t *ctx, uint64_t insn_len, uint64_t retired_before, uint64_t r12_tb_start);
int64_t rv64_jit_helper_custom_insn(aerovm_cpu_t *ctx, uint64_t insn64, uint64_t packed_len_ret, uint64_t r12_tb_start);
#if defined(__aarch64__)
int64_t rv64_jit_helper_priv(aerovm_cpu_t *ctx, uint64_t insn, uint64_t len, uint64_t retired);
#endif
int64_t rv64_jit_helper_csr(aerovm_cpu_t *ctx, uint64_t insn, uint64_t packed_len_ret, uint64_t r12_tb_start);
int64_t rv64_jit_helper_fp_mid(aerovm_cpu_t *ctx, uint64_t insn);
int64_t aerovm_la64_jit_helper_fcmp_d(aerovm_cpu_t *ctx, uint64_t insn64);
int64_t aerovm_la64_jit_helper_fp_conv(aerovm_cpu_t *ctx, uint64_t insn64);
int64_t rv64_jit_helper_cbo_zero(aerovm_cpu_t *ctx, uint64_t insn, uint64_t packed_len_ret, uint64_t r12_tb_start);
int64_t rv64_jit_helper_vec(aerovm_cpu_t *ctx, uint64_t insn, uint64_t packed_len_ret, uint64_t r12_tb_start);
int64_t rv64_jit_helper_vec_slow(aerovm_cpu_t *ctx, uint64_t insn, uint64_t insn_len, uint64_t retired_before);
int64_t rv64_jit_helper_vec_mid(aerovm_cpu_t *ctx, uint64_t insn);
uint64_t rv64_jit_helper_rdtime(aerovm_cpu_t *ctx);
uint64_t rv64_jit_helper_rdtime_at(aerovm_cpu_t *ctx, uint64_t r12_at_insn);
bool rv64_host_has_sha2(void);
int64_t rv64_jit_sha256_rounds(aerovm_cpu_t *ctx, uint64_t budget, uint64_t tb_count);
int64_t rv64_jit_sha256_schedule(aerovm_cpu_t *ctx, uint64_t budget, uint64_t tb_count);
int64_t rv64_jit_sha256_loadswap(aerovm_cpu_t *ctx, uint64_t budget, uint64_t tb_count, uint64_t tb_pc);
int64_t rv64_jit_mem_loop(aerovm_cpu_t *ctx, uint64_t budget, uint64_t meta);
int64_t rv64_jit_byte_scan_loop(aerovm_cpu_t *ctx, uint64_t budget, uint64_t meta);
int64_t rv64_jit_unrolled_memcpy_loop(aerovm_cpu_t *ctx, uint64_t budget, uint64_t meta);
int64_t rv64_jit_prefix_cmp_loop(aerovm_cpu_t *ctx, uint64_t budget, uint64_t meta);
const uint8_t *rv64_aux_mem_resolve_exec_page(aerovm_cpu_t *ctx, uint64_t pa_page_base, uint32_t *out_slot, uint32_t *out_page_4k);
const uint8_t *rv64_ram_host_page_ro(const aerovm_cpu_t *ctx, uint64_t pa_page_base);
int rv64_jit_step_guest_insn(aerovm_cpu_t *ctx, uint32_t insn, uint64_t pc, uint8_t len);
uint8_t *rv64_jit_translate_ram(aerovm_cpu_t *ctx, uint64_t guest_va, bool is_write, uint32_t *out_page_rem);

/* Internal cross-TU bridges for modular SBI v3.0 subsystem (`native/src/sbi/`) */
uint64_t aerovm_sbi_probe_custom_internal(const aerovm_machine_t *machine, uint64_t eid);
bool aerovm_phys_range_valid_internal(const aerovm_machine_t *machine, uint64_t pa, uint64_t len, bool need_write);
bool aerovm_phys_read_ro_internal(const aerovm_machine_t *machine, uint64_t pa, void *dst, size_t len);
void aerovm_sbi_record_pmu_fw_internal(aerovm_machine_t *machine, uint32_t hart, uint32_t fw_event_code);
void aerovm_sbi_resume_non_retentive_internal(aerovm_machine_t *machine, uint32_t hart,
                                               uint64_t resume_addr, uint64_t opaque);
void aerovm_sbi_service_local_internal(aerovm_machine_t *machine, uint32_t hart,
                                        uint64_t eid, uint64_t fid,
                                        int64_t *out_err, uint64_t *out_val);
void aerovm_sbi_count_slowpath_internal(aerovm_machine_t *machine, uint32_t hart);

#ifndef RV_LIKELY
#if defined(__GNUC__) || defined(__clang__)
#define RV_LIKELY(x)   __builtin_expect(!!(x), 1)
#define RV_UNLIKELY(x) __builtin_expect(!!(x), 0)
#else
#define RV_LIKELY(x)   (x)
#define RV_UNLIKELY(x) (x)
#endif
#endif
#ifndef AEROVM_LA64_LOW_RAM_LIMIT
#define AEROVM_LA64_LOW_RAM_LIMIT 0x10000000ULL
#endif
#ifndef AEROVM_LA64_HIGH_RAM_BASE
#define AEROVM_LA64_HIGH_RAM_BASE 0x90000000ULL
#endif

static inline void ram_refresh_split_layout_m(aerovm_vm_core_t *m) {
    if (m == NULL) return;
    m->la64_split_ram = (m->arch == (uint32_t)AEROVM_ARCH_LOONGARCH64 &&
                         m->ram_base < AEROVM_LA64_LOW_RAM_LIMIT &&
                         m->ram_size > (AEROVM_LA64_LOW_RAM_LIMIT - m->ram_base))
                            ? 1U
                            : 0U;
}

static inline bool ram_gpa_to_offset_m(const aerovm_vm_core_t *m, uint64_t phys_addr,
                                       uint64_t width, uint64_t *out_offset) {
    if (RV_UNLIKELY(m == NULL || m->ram_size == 0ULL || width > m->ram_size)) {
        return false;
    }
    if (RV_LIKELY(m->la64_split_ram == 0U)) {
        uint64_t offset = phys_addr - m->ram_base;
        if (offset <= m->ram_size - width) {
            if (out_offset != NULL) *out_offset = offset;
            return true;
        }
        return false;
    }
    uint64_t low_sz = AEROVM_LA64_LOW_RAM_LIMIT - m->ram_base;
    if (phys_addr >= m->ram_base && phys_addr < AEROVM_LA64_LOW_RAM_LIMIT) {
        uint64_t off = phys_addr - m->ram_base;
        if (width <= low_sz && off <= low_sz - width) {
            if (out_offset != NULL) *out_offset = off;
            return true;
        }
        return false;
    }
    if (phys_addr >= AEROVM_LA64_HIGH_RAM_BASE) {
        uint64_t high_sz = m->ram_size - low_sz;
        uint64_t high_off = phys_addr - AEROVM_LA64_HIGH_RAM_BASE;
        if (width <= high_sz && high_off <= high_sz - width) {
            if (out_offset != NULL) *out_offset = low_sz + high_off;
            return true;
        }
    }
    return false;
}

static inline uint64_t ram_offset_to_gpa_m(const aerovm_vm_core_t *m, uint64_t ram_off) {
    if (RV_LIKELY(m->la64_split_ram == 0U)) {
        return m->ram_base + ram_off;
    }
    uint64_t low_sz = AEROVM_LA64_LOW_RAM_LIMIT - m->ram_base;
    if (ram_off < low_sz) {
        return m->ram_base + ram_off;
    }
    return AEROVM_LA64_HIGH_RAM_BASE + (ram_off - low_sz);
}

static inline uint64_t ram_gpa_offset_fast_m(const aerovm_vm_core_t *m, uint64_t phys_addr) {
    if (RV_LIKELY(m->la64_split_ram == 0U)) {
        return phys_addr - m->ram_base;
    }
    if (phys_addr < AEROVM_LA64_LOW_RAM_LIMIT) {
        return phys_addr - m->ram_base;
    }
    return (AEROVM_LA64_LOW_RAM_LIMIT - m->ram_base) + (phys_addr - AEROVM_LA64_HIGH_RAM_BASE);
}

static inline void aerovm_note_state_dirty(aerovm_cpu_t *ctx, uint32_t mask) {
#if RV_JIT_A64
    ctx->state_dirty |= mask;
#else
    (void)ctx;
    (void)mask;
#endif
}

static inline void aerovm_reset_state_dirty(aerovm_cpu_t *ctx, uint32_t mask) {
#if RV_JIT_A64
    ctx->state_dirty = mask;
#else
    (void)ctx;
    (void)mask;
#endif
}

#ifdef __cplusplus
}
#endif

#endif /* AEROVM_CORE_H */
