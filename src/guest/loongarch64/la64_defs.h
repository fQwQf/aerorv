/*
 * AeroVM — Modular LoongArch64 (LA64 v1.10) Architectural State, CSRs & TLB
 *
 * Clean multi-ISA design principles:
 *   1. Zero-overhead separation: all existing RV64 fields in `aerovm_cpu_t`
 *      keep identical byte offsets so RV64 JIT & interpreter performance is
 *      100.0% unaffected (`0.0%` regression).
 *   2. Shared SoftMMU & Host JIT Backends: LoongArch64 reuses AeroVM's
 *      1-branch 4-context 3-bank SoftMMU, lock-free 64 KiB sparse RAM,
 *      cross-hart SMC invalidation, and native x86-64 / AArch64 JIT backends.
 */
#ifndef AEROVM_LA64_H
#define AEROVM_LA64_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifndef AEROVM_ARCH_TYPES_DEFINED
#define AEROVM_ARCH_TYPES_DEFINED
typedef enum aerovm_arch {
    AEROVM_ARCH_RISCV64     = 0,
    AEROVM_ARCH_LOONGARCH64 = 1
} aerovm_arch_t;
#endif /* AEROVM_ARCH_TYPES_DEFINED */

/* 48-bit physical address space (PALEN = 48, VALEN = 48) */
#define LA64_PHYS_MASK          0x0000FFFFFFFFFFFFULL
#define LA64_STLB_SETS          256U
#define LA64_STLB_WAYS          8U
#define LA64_STLB_ENTRIES       (LA64_STLB_SETS * LA64_STLB_WAYS) /* 2048 entries (arch idx 0..2047) */
#define LA64_MTLB_ENTRIES       64U                                /* 64 entries (arch idx 2048..2111) */
#define LA64_TLB_ENTRIES        (LA64_STLB_ENTRIES + LA64_MTLB_ENTRIES) /* 2112 total dual-page entries */

/* Privilege levels (PLV0 = kernel / highest, PLV3 = user / lowest) */
#define LA64_PLV0               0U
#define LA64_PLV1               1U
#define LA64_PLV2               2U
#define LA64_PLV3               3U

/* Architectural CSR numbers (LoongArch Reference Manual Vol. 1 Section 7) */
#define LA64_CSR_CRMD           0x000U
#define LA64_CSR_PRMD           0x001U
#define LA64_CSR_EUEN           0x002U
#define LA64_CSR_MISC           0x003U
#define LA64_CSR_ECFG           0x004U
#define LA64_CSR_ESTAT          0x005U
#define LA64_CSR_ERA            0x006U
#define LA64_CSR_BADV           0x007U
#define LA64_CSR_BADI           0x008U
#define LA64_CSR_EENTRY         0x00CU
#define LA64_CSR_TLBIDX         0x010U
#define LA64_CSR_TLBEHI         0x011U
#define LA64_CSR_TLBELO0        0x012U
#define LA64_CSR_TLBELO1        0x013U
#define LA64_CSR_ASID           0x018U
#define LA64_CSR_PGDL           0x019U
#define LA64_CSR_PGDH           0x01AU
#define LA64_CSR_PGD            0x01BU
#define LA64_CSR_PWCL           0x01CU
#define LA64_CSR_PWCH           0x01DU
#define LA64_CSR_STLBPS         0x01EU
#define LA64_CSR_RVACFG         0x01FU
#define LA64_CSR_CPUID          0x020U
#define LA64_CSR_PRCFG1         0x021U
#define LA64_CSR_PRCFG2         0x022U
#define LA64_CSR_PRCFG3         0x023U
#define LA64_CSR_SAVE0          0x030U
#define LA64_CSR_SAVE1          0x031U
#define LA64_CSR_SAVE2          0x032U
#define LA64_CSR_SAVE3          0x033U
#define LA64_CSR_SAVE4          0x034U
#define LA64_CSR_SAVE5          0x035U
#define LA64_CSR_SAVE6          0x036U
#define LA64_CSR_SAVE7          0x037U
#define LA64_CSR_TID            0x040U
#define LA64_CSR_TCFG           0x041U
#define LA64_CSR_TVAL           0x042U
#define LA64_CSR_CNTC           0x043U
#define LA64_CSR_TICLR          0x044U
#define LA64_CSR_LLBCTL         0x060U
#define LA64_CSR_IMPCTL1        0x080U
#define LA64_CSR_IMPCTL2        0x081U
#define LA64_CSR_TLBRENTRY      0x088U
#define LA64_CSR_TLBRBADV       0x089U
#define LA64_CSR_TLBRERA        0x08AU
#define LA64_CSR_TLBRSAVE       0x08BU
#define LA64_CSR_TLBRELO0       0x08CU
#define LA64_CSR_TLBRELO1       0x08DU
#define LA64_CSR_TLBREHI        0x08EU
#define LA64_CSR_TLBRPRMD       0x08FU
#define LA64_CSR_MERRCTL        0x090U
#define LA64_CSR_MERRINFO1      0x091U
#define LA64_CSR_MERRINFO2      0x092U
#define LA64_CSR_MERRBADV       0x093U
#define LA64_CSR_MERRERA        0x094U
#define LA64_CSR_MERRSAVE       0x095U
#define LA64_CSR_CTAG           0x098U
#define LA64_CSR_DMW0           0x180U
#define LA64_CSR_DMW1           0x181U
#define LA64_CSR_DMW2           0x182U
#define LA64_CSR_DMW3           0x183U
#define LA64_CSR_PERFCTRL0      0x200U
#define LA64_CSR_PERFCNTR0      0x201U
#define LA64_CSR_PERFCTRL1      0x202U
#define LA64_CSR_PERFCNTR1      0x203U
#define LA64_CSR_PERFCTRL2      0x204U
#define LA64_CSR_PERFCNTR2      0x205U
#define LA64_CSR_PERFCTRL3      0x206U
#define LA64_CSR_PERFCNTR3      0x207U
#define LA64_CSR_MWPC           0x300U
#define LA64_CSR_MWPS           0x301U
#define LA64_CSR_FWPC           0x380U
#define LA64_CSR_FWPS           0x381U

/* CRMD / PRMD / EUEN / ECFG / ESTAT / TCFG / TLBIDX / TLBELO bits */
#define LA64_CRMD_PLV_MASK      0x3ULL
#define LA64_CRMD_IE            (1ULL << 2)
#define LA64_CRMD_DA            (1ULL << 3)
#define LA64_CRMD_PG            (1ULL << 4)
#define LA64_CRMD_DATF_MASK     (3ULL << 5)
#define LA64_CRMD_DATM_MASK     (3ULL << 7)
#define LA64_CRMD_WE            (1ULL << 9)
#define LA64_CRMD_WRITE_MASK    0x3FFULL

#define LA64_PRMD_PPLV_MASK     0x3ULL
#define LA64_PRMD_PIE           (1ULL << 2)
#define LA64_PRMD_PWE           (1ULL << 3)

#define LA64_EUEN_FPE           (1ULL << 0)
#define LA64_EUEN_SXE           (1ULL << 1)
#define LA64_EUEN_ASXE          (1ULL << 2)
#define LA64_EUEN_BTE           (1ULL << 3)

#define LA64_ECFG_LIE_MASK      0x1BFFULL /* bits 0..9, 11..12 */
#define LA64_ECFG_VS_SHIFT      16U
#define LA64_ECFG_VS_MASK       (7ULL << 16)

#define LA64_ESTAT_IS_SWI_MASK  0x3ULL
#define LA64_ESTAT_IS_HWI0      (1ULL << 2)
#define LA64_ESTAT_IS_TI        (1ULL << 11)
#define LA64_ESTAT_IS_IPI       (1ULL << 12)
#define LA64_ESTAT_IS_MASK      0x1FFFULL
#define LA64_ESTAT_ECODE_SHIFT  16U
#define LA64_ESTAT_ESUB_SHIFT   22U

#define LA64_TLBIDX_IDX_MASK    0xFFFULL
#define LA64_TLBIDX_PS_SHIFT    24U
#define LA64_TLBIDX_PS_MASK     (0x3FULL << 24)
#define LA64_TLBIDX_NE          (1ULL << 31)

#define LA64_TLBELO_V           (1ULL << 0)
#define LA64_TLBELO_D           (1ULL << 1)
#define LA64_TLBELO_PLV_SHIFT   2U
#define LA64_TLBELO_PLV_MASK    (3ULL << 2)
#define LA64_TLBELO_MAT_SHIFT   4U
#define LA64_TLBELO_G           (1ULL << 6)
#define LA64_TLBELO_HUGE        (1ULL << 6) /* in directory PTE */
#define LA64_TLBELO_P           (1ULL << 7)
#define LA64_TLBELO_W           (1ULL << 8)
#define LA64_TLBELO_HGLOBAL     (1ULL << 12) /* in huge directory PTE */
#define LA64_TLBELO_PPN_SHIFT   12U
#define LA64_TLBELO_PPN_MASK    0x0000FFFFFFFFF000ULL
#define LA64_TLBELO_NR          (1ULL << 61)
#define LA64_TLBELO_NX          (1ULL << 62)
#define LA64_TLBELO_RPLV        (1ULL << 63)

#define LA64_TCFG_EN            (1ULL << 0)
#define LA64_TCFG_PERIODIC      (1ULL << 1)
#define LA64_TCFG_INITVAL_MASK  0x0000FFFFFFFFFFFCULL

#define LA64_PWCH_HPTW_EN       (1ULL << 24)

/* Exception Ecode & EsubCode (packed as `ecode | (esub << 8)` in internal trap cause) */
#define LA64_EXCCODE_INT        0x00U
#define LA64_EXCCODE_PIL        0x01U /* Page Invalid for Load */
#define LA64_EXCCODE_PIS        0x02U /* Page Invalid for Store */
#define LA64_EXCCODE_PIF        0x03U /* Page Invalid for Fetch */
#define LA64_EXCCODE_PME        0x04U /* Page Modified Exception */
#define LA64_EXCCODE_PNR        0x05U /* Page Non-Readable */
#define LA64_EXCCODE_PNX        0x06U /* Page Non-Executable */
#define LA64_EXCCODE_PPI        0x07U /* Page Privilege Illegal */
#define LA64_EXCCODE_ADE        0x08U /* Address Error (sub 0=ADEF, sub 1=ADEM) */
#define LA64_EXCCODE_ALE        0x09U /* Address Alignment Exception */
#define LA64_EXCCODE_BCE        0x0AU /* Bound Check Exception */
#define LA64_EXCCODE_SYS        0x0BU /* Syscall */
#define LA64_EXCCODE_BRK        0x0CU /* Breakpoint */
#define LA64_EXCCODE_INE        0x0DU /* Instruction Non-defined */
#define LA64_EXCCODE_IPE        0x0EU /* Instruction Privilege Error */
#define LA64_EXCCODE_FPD        0x0FU /* Floating-Point Disabled */
#define LA64_EXCCODE_FPE        0x12U /* Floating-Point Exception */
#define LA64_EXCCODE_TLBR       0x3FU /* TLB Refill Exception */

#define LA64_PACK_CAUSE(ecode, esub) ((uint64_t)(ecode) | ((uint64_t)(esub) << 8))
#define LA64_CAUSE_ADEF         LA64_PACK_CAUSE(LA64_EXCCODE_ADE, 0U)
#define LA64_CAUSE_ADEM         LA64_PACK_CAUSE(LA64_EXCCODE_ADE, 1U)

/* Distinct TB flag bit marking LoongArch64 compiled translation blocks */
#ifndef TB_FLAG_SV39
#define TB_FLAG_SV39            (1U << 7)
#define TB_FLAG_FP_ON           (1U << 8)
#define TB_FLAG_FRM_SHIFT       9U
#define TB_FLAG_TIME_OK         (1U << 12)
#define TB_FLAG_CLINT_TICK      (1U << 17)
#endif
#ifndef TB_FLAG_TIME_OK
#define TB_FLAG_TIME_OK         (1U << 12)
#endif
#define TB_FLAG_LA64            (1U << 18)
_Static_assert(((uint64_t)TB_FLAG_LA64 << 12) <= 0xFFFFFFFFULL,
               "TB_FLAG_LA64 must fit in 20-bit x86-64 chain-exit packed flags");

typedef struct la64_tlb_entry {
    uint64_t vppn;    /* Virtual pair page number (VA & ~((1ULL << (ps + 1)) - 1ULL)) */
    uint64_t lo[2];   /* Even/odd physical page entries (TLBELO0 / TLBELO1 format) */
    uint16_t asid;    /* 10-bit ASID */
    uint8_t  ps;      /* Page size log2 (12=4K, 14=16K, 21=2M, 30=1G) */
    uint8_t  g;       /* Global bit (lo0.G & lo1.G) */
    uint8_t  e;       /* Entry exists / valid */
    uint8_t  _pad[3];
} la64_tlb_entry_t;

typedef struct aerovm_la64_state {
    uint64_t crmd;
    uint64_t prmd;
    uint64_t euen;
    uint64_t misc;
    uint64_t ecfg;
    uint64_t estat;
    uint64_t era;
    uint64_t badv;
    uint64_t badi;
    uint64_t eentry;
    uint64_t tlbidx;
    uint64_t tlbehi;
    uint64_t tlbelo0;
    uint64_t tlbelo1;
    uint64_t asid;
    uint64_t pgdl;
    uint64_t pgdh;
    uint64_t pwcl;
    uint64_t pwch;
    uint64_t stlbps;
    uint64_t rvacfg;
    uint64_t cpuid;
    uint64_t prcfg1;
    uint64_t prcfg2;
    uint64_t prcfg3;
    uint64_t save[8];
    uint64_t tid;
    uint64_t tcfg;
    uint64_t cntc;
    uint64_t llbctl;
    uint64_t impctl1;
    uint64_t impctl2;
    uint64_t tlbrentry;
    uint64_t tlbrbadv;
    uint64_t tlbrera;
    uint64_t tlbrsave;
    uint64_t tlbrelo0;
    uint64_t tlbrelo1;
    uint64_t tlbrehi;
    uint64_t tlbrprmd;
    uint64_t merrctl;
    uint64_t merrinfo1;
    uint64_t merrinfo2;
    uint64_t merrbadv;
    uint64_t merrera;
    uint64_t merrsave;
    uint64_t ctag;
    uint64_t dmw[4];
    uint64_t perfctrl[4];
    uint64_t perfcntr[4];

    /* Monotonic 10 MHz internal countdown timer state (IRQ 11) */
    uint64_t timer_deadline;
    uint64_t timer_period;
    uint8_t  timer_active;
    uint8_t  in_tlbr;   /* 1 while inside TLB refill exception before ERTN */
    uint8_t  fcc;          /* 8 1-bit FP condition flags $fcc0..$fcc7 */
    uint8_t  has_nonglobal_high_tlb; /* 1 if any valid G=0 high-half TLB entry is installed */
    uint32_t fcsr0;
    uint32_t cpucfg[0x14]; /* Cached CPUCFG words 0x00..0x13 for inline JIT reads */

    /* Per-core IOCSR IPI, mailbox, MISC_FUNC, SC.Q pair & EXTIOI HWI summary */
    uint32_t ipi_status;
    uint32_t ipi_enable;
    uint64_t mailbuf[4];
    uint64_t iocsr_misc_func;
    uint64_t scq_val_hi;      /* High 64-bit snapshot at [pa+8] captured by 16B-aligned LL.D */
    uint8_t  scq_valid;       /* 1 if current reservation is 16B-aligned LL.D eligible for SC.Q */
    uint8_t  extioi_hwi_mask; /* Active EXTIOI HWI0..HWI7 summary bits for this core */
    uint8_t  _la64_ext_pad[6];
    uint32_t extioi_en[8];
    uint32_t extioi_bounce[8];
    uint32_t extioi_isr[8];
    uint8_t  extioi_nodemap[32];
    uint8_t  extioi_route[256];

    /* Architectural 2048-entry 8-way STLB (256 sets) + 64-entry fully-associative MTLB */
    uint32_t tlb_fill_cursor;
    uint32_t stlb_noncanon_count;
    uint64_t mtlb_valid_mask;
    uint64_t stlb_set_valid[4]; /* 256-bit non-empty set bitmap for O(1) lookup & invalidation */
    la64_tlb_entry_t tlb[LA64_TLB_ENTRIES];
} aerovm_la64_state_t;

struct aerovm_cpu;

/* Cross-TU LoongArch64 helpers exported from aerovm_core.c for aerovm_jit.c */
uint64_t aerovm_la64_mmu_context_key(const struct aerovm_cpu *ctx);
uint64_t aerovm_la64_kernel_mmu_key(const struct aerovm_cpu *ctx);
uint32_t aerovm_la64_jit_compute_flags(const struct aerovm_cpu *ctx);
bool     aerovm_la64_jit_irq_ready(struct aerovm_cpu *ctx, uint8_t irq_mode);
int64_t  aerovm_la64_jit_helper_fcmp_d(struct aerovm_cpu *ctx, uint64_t insn64);

#endif /* AEROVM_LA64_H */
