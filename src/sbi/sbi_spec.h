/*
 * OC-RISC-V Ratified RISC-V SBI v3.0 Specification Definitions & Runtime State
 *
 * Implements the ratified RISC-V Supervisor Binary Interface Specification v3.0
 * (ratified July 2025, riscv-non-isa/riscv-sbi-doc):
 *   - Chapter 3 : Binary Encoding (signed 32-bit EID/FID, error codes 0..-14,
 *                 hart_mask/hart_mask_base validation, 2*XLEN physical shmem)
 *   - Chapter 4 : Base Extension (EID 0x10, FID 0..6)
 *   - Chapter 5 : Legacy Extensions (EIDs 0x00..0x08, preserving a1)
 *   - Chapter 6 : Timer Extension (EID 0x54494D45 "TIME", FID 0)
 *   - Chapter 7 : IPI Extension (EID 0x00735049 "sPI", FID 0)
 *   - Chapter 8 : RFENCE Extension (EID 0x52464E43 "RFNC", FID 0..6)
 *   - Chapter 9 : Hart State Management Extension (EID 0x0048534D "HSM", FID 0..3)
 *   - Chapter 10: System Reset Extension (EID 0x53525354 "SRST", FID 0)
 *   - Chapter 11: Performance Monitoring Unit Extension (EID 0x00504D55 "PMU", FID 0..8)
 *   - Chapter 12: Debug Console Extension (EID 0x4442434E "DBCN", FID 0..2)
 *   - Chapter 13: System Suspend Extension (EID 0x53555350 "SUSP", FID 0)
 *   - Chapter 16: Steal-Time Accounting Extension (EID 0x00535441 "STA", FID 0)
 *   - Chapter 18: Firmware Features Extension (EID 0x46574654 "FWFT", FID 0..1)
 *   - Chapters 21-22: Experimental / Vendor / Firmware Specific Extension Spaces
 */
#ifndef OCRISCV_SBI_SPEC_H
#define OCRISCV_SBI_SPEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. SBI Specification Version & Implementation Identity
 * ========================================================================== */

#define OCRISCV_SBI_SPEC_VERSION_1_0   0x01000000ULL
#define OCRISCV_SBI_SPEC_VERSION_2_0   0x02000000ULL
#define OCRISCV_SBI_SPEC_VERSION_3_0   0x03000000ULL
#define OCRISCV_SBI_SPEC_VERSION       OCRISCV_SBI_SPEC_VERSION_3_0

#define OCRISCV_SBI_IMPL_ID_DEFAULT    0x4F435256ULL /* "OCRV" (configurable via API/CLI) */
#define OCRISCV_SBI_IMPL_VERSION_3_0   0x00030000ULL

/* ============================================================================
 * 2. Standard SBI v3.0 Error Codes (Table 1, binary-encoding.adoc)
 * ========================================================================== */

#define OCRISCV_SBI_SUCCESS                (0LL)
#define OCRISCV_SBI_ERR_FAILED             (-1LL)
#define OCRISCV_SBI_ERR_NOT_SUPPORTED      (-2LL)
#define OCRISCV_SBI_ERR_INVALID_PARAM      (-3LL)
#define OCRISCV_SBI_ERR_DENIED             (-4LL)
#define OCRISCV_SBI_ERR_INVALID_ADDRESS    (-5LL)
#define OCRISCV_SBI_ERR_ALREADY_AVAILABLE  (-6LL)
#define OCRISCV_SBI_ERR_ALREADY_STARTED    (-7LL)
#define OCRISCV_SBI_ERR_ALREADY_STOPPED    (-8LL)
#define OCRISCV_SBI_ERR_NO_SHMEM           (-9LL)
#define OCRISCV_SBI_ERR_INVALID_STATE      (-10LL)
#define OCRISCV_SBI_ERR_BAD_RANGE          (-11LL)
#define OCRISCV_SBI_ERR_TIMEOUT            (-12LL)
#define OCRISCV_SBI_ERR_IO                 (-13LL)
#define OCRISCV_SBI_ERR_DENIED_LOCKED      (-14LL)

/* ============================================================================
 * 3. Extension IDs (EIDs) & Function IDs (FIDs)
 * ========================================================================== */

/* Legacy Extensions (v0.1, EIDs 0x00..0x0F) */
#define OCRISCV_SBI_EID_LEGACY_SET_TIMER              0x00ULL
#define OCRISCV_SBI_EID_LEGACY_CONSOLE_PUTCHAR        0x01ULL
#define OCRISCV_SBI_EID_LEGACY_CONSOLE_GETCHAR        0x02ULL
#define OCRISCV_SBI_EID_LEGACY_CLEAR_IPI              0x03ULL
#define OCRISCV_SBI_EID_LEGACY_SEND_IPI               0x04ULL
#define OCRISCV_SBI_EID_LEGACY_REMOTE_FENCE_I         0x05ULL
#define OCRISCV_SBI_EID_LEGACY_REMOTE_SFENCE_VMA      0x06ULL
#define OCRISCV_SBI_EID_LEGACY_REMOTE_SFENCE_VMA_ASID 0x07ULL
#define OCRISCV_SBI_EID_LEGACY_SHUTDOWN               0x08ULL
#define OCRISCV_SBI_EID_LEGACY_MAX                    0x0FULL

/* Ratified Standard Extensions (v0.2 .. v3.0) */
#define OCRISCV_SBI_EID_BASE   0x00000010ULL
#define OCRISCV_SBI_EID_TIME   0x54494D45ULL /* "TIME" */
#define OCRISCV_SBI_EID_SPI    0x00735049ULL /* "sPI"  */
#define OCRISCV_SBI_EID_RFNC   0x52464E43ULL /* "RFNC" */
#define OCRISCV_SBI_EID_HSM    0x0048534DULL /* "HSM"  */
#define OCRISCV_SBI_EID_SRST   0x53525354ULL /* "SRST" */
#define OCRISCV_SBI_EID_PMU    0x00504D55ULL /* "PMU"  */
#define OCRISCV_SBI_EID_DBCN   0x4442434EULL /* "DBCN" */
#define OCRISCV_SBI_EID_SUSP   0x53555350ULL /* "SUSP" */
#define OCRISCV_SBI_EID_CPPC   0x43505043ULL /* "CPPC" */
#define OCRISCV_SBI_EID_NACL   0x4E41434CULL /* "NACL" */
#define OCRISCV_SBI_EID_STA    0x00535441ULL /* "STA"  */
#define OCRISCV_SBI_EID_SSE    0x00535345ULL /* "SSE"  */
#define OCRISCV_SBI_EID_FWFT   0x46574654ULL /* "FWFT" */
#define OCRISCV_SBI_EID_DBTR   0x44425452ULL /* "DBTR" */
#define OCRISCV_SBI_EID_MPXY   0x4D505859ULL /* "MPXY" */

/* Experimental / Vendor / Firmware Extension Ranges */
#define OCRISCV_SBI_EID_EXP_START    0x08000000ULL
#define OCRISCV_SBI_EID_EXP_END      0x08FFFFFFULL
#define OCRISCV_SBI_EID_VENDOR_START 0x09000000ULL
#define OCRISCV_SBI_EID_VENDOR_END   0x09FFFFFFULL
#define OCRISCV_SBI_EID_FW_START     0x0A000000ULL
#define OCRISCV_SBI_EID_FW_END       0x0AFFFFFFULL

/* Base Extension FIDs */
#define OCRISCV_SBI_BASE_GET_SPEC_VERSION 0ULL
#define OCRISCV_SBI_BASE_GET_IMPL_ID      1ULL
#define OCRISCV_SBI_BASE_GET_IMPL_VERSION 2ULL
#define OCRISCV_SBI_BASE_PROBE_EXT        3ULL
#define OCRISCV_SBI_BASE_GET_MVENDORID    4ULL
#define OCRISCV_SBI_BASE_GET_MARCHID      5ULL
#define OCRISCV_SBI_BASE_GET_MIMPID       6ULL

/* HSM States & Suspend Types (ext-hsm.adoc) */
#define OCRISCV_SBI_HSM_STATE_STARTED         0ULL
#define OCRISCV_SBI_HSM_STATE_STOPPED         1ULL
#define OCRISCV_SBI_HSM_STATE_START_PENDING   2ULL
#define OCRISCV_SBI_HSM_STATE_STOP_PENDING    3ULL
#define OCRISCV_SBI_HSM_STATE_SUSPENDED       4ULL
#define OCRISCV_SBI_HSM_STATE_SUSPEND_PENDING 5ULL
#define OCRISCV_SBI_HSM_STATE_RESUME_PENDING  6ULL

#define OCRISCV_SBI_HSM_SUSPEND_RET_DEFAULT     0x00000000ULL
#define OCRISCV_SBI_HSM_SUSPEND_NON_RET_DEFAULT 0x80000000ULL

/* SRST Types & Reasons (ext-sys-reset.adoc) */
#define OCRISCV_SBI_SRST_TYPE_SHUTDOWN       0ULL
#define OCRISCV_SBI_SRST_TYPE_COLD_REBOOT    1ULL
#define OCRISCV_SBI_SRST_TYPE_WARM_REBOOT    2ULL
#define OCRISCV_SBI_SRST_REASON_NONE         0ULL
#define OCRISCV_SBI_SRST_REASON_SYS_FAILURE  1ULL

/* DBCN FIDs (ext-debug-console.adoc) */
#define OCRISCV_SBI_DBCN_WRITE      0ULL
#define OCRISCV_SBI_DBCN_READ       1ULL
#define OCRISCV_SBI_DBCN_WRITE_BYTE 2ULL

/* SUSP Sleep Types (ext-sys-suspend.adoc) */
#define OCRISCV_SBI_SUSP_SLEEP_TYPE_RAM 0ULL

/* STA Shared Memory Layout (64 bytes, 64-byte aligned, ext-steal-time.adoc) */
#define OCRISCV_SBI_STA_SHMEM_SIZE  64ULL
#define OCRISCV_SBI_STA_SHMEM_ALIGN 64ULL

/* FWFT FIDs, Features & Flags (ext-firmware-features.adoc, SBI v3.0) */
#define OCRISCV_SBI_FWFT_SET 0ULL
#define OCRISCV_SBI_FWFT_GET 1ULL

#define OCRISCV_SBI_FWFT_MISALIGNED_EXC_DELEG  0x00000000ULL
#define OCRISCV_SBI_FWFT_LANDING_PAD           0x00000001ULL
#define OCRISCV_SBI_FWFT_SHADOW_STACK          0x00000002ULL
#define OCRISCV_SBI_FWFT_DOUBLE_TRAP           0x00000003ULL
#define OCRISCV_SBI_FWFT_PTE_AD_HW_UPDATING    0x00000004ULL
#define OCRISCV_SBI_FWFT_POINTER_MASKING_PMLEN 0x00000005ULL

#define OCRISCV_SBI_FWFT_FLAG_LOCK (1ULL << 0)

/* PMU FIDs, Counters, Events & Flags (ext-pmu.adoc, SBI v3.0) */
#define OCRISCV_SBI_PMU_NUM_COUNTERS        0ULL
#define OCRISCV_SBI_PMU_COUNTER_GET_INFO    1ULL
#define OCRISCV_SBI_PMU_COUNTER_CFG_MATCH   2ULL
#define OCRISCV_SBI_PMU_COUNTER_START       3ULL
#define OCRISCV_SBI_PMU_COUNTER_STOP        4ULL
#define OCRISCV_SBI_PMU_COUNTER_FW_READ     5ULL
#define OCRISCV_SBI_PMU_COUNTER_FW_READ_HI  6ULL
#define OCRISCV_SBI_PMU_SNAPSHOT_SET_SHMEM  7ULL
#define OCRISCV_SBI_PMU_EVENT_GET_INFO      8ULL /* Ratified in SBI v3.0 */

#define OCRISCV_SBI_PMU_HW_CTR_CYCLE   0U
#define OCRISCV_SBI_PMU_HW_CTR_TIME    1U
#define OCRISCV_SBI_PMU_HW_CTR_INSTRET 2U
#define OCRISCV_SBI_PMU_HW_CTR_COUNT   3U
#define OCRISCV_SBI_PMU_FW_CTR_COUNT   8U
#define OCRISCV_SBI_PMU_TOTAL_CTRS     (OCRISCV_SBI_PMU_HW_CTR_COUNT + OCRISCV_SBI_PMU_FW_CTR_COUNT)

#define OCRISCV_SBI_PMU_EVENT_TYPE_HW       0ULL
#define OCRISCV_SBI_PMU_EVENT_TYPE_HW_CACHE 1ULL
#define OCRISCV_SBI_PMU_EVENT_TYPE_HW_RAW   2ULL
#define OCRISCV_SBI_PMU_EVENT_TYPE_HW_RAW2  3ULL
#define OCRISCV_SBI_PMU_EVENT_TYPE_FW       15ULL

/* Ratified Hardware General Event Codes (Table 2, ext-pmu.adoc) */
#define OCRISCV_SBI_PMU_HW_NO_EVENT         0U
#define OCRISCV_SBI_PMU_HW_CPU_CYCLES       1U
#define OCRISCV_SBI_PMU_HW_INSTRUCTIONS     2U
#define OCRISCV_SBI_PMU_HW_BUS_CYCLES       7U
#define OCRISCV_SBI_PMU_HW_REF_CPU_CYCLES   10U

/* Ratified Firmware Event Codes (Table 6, ext-pmu.adoc) */
#define OCRISCV_SBI_PMU_FW_MISALIGNED_LOAD           0U
#define OCRISCV_SBI_PMU_FW_MISALIGNED_STORE          1U
#define OCRISCV_SBI_PMU_FW_ACCESS_LOAD               2U
#define OCRISCV_SBI_PMU_FW_ACCESS_STORE              3U
#define OCRISCV_SBI_PMU_FW_ILLEGAL_INSN              4U
#define OCRISCV_SBI_PMU_FW_SET_TIMER                 5U
#define OCRISCV_SBI_PMU_FW_IPI_SENT                  6U
#define OCRISCV_SBI_PMU_FW_IPI_RECEIVED              7U
#define OCRISCV_SBI_PMU_FW_FENCE_I_SENT              8U
#define OCRISCV_SBI_PMU_FW_FENCE_I_RECEIVED          9U
#define OCRISCV_SBI_PMU_FW_SFENCE_VMA_SENT           10U
#define OCRISCV_SBI_PMU_FW_SFENCE_VMA_RECEIVED       11U
#define OCRISCV_SBI_PMU_FW_SFENCE_VMA_ASID_SENT      12U
#define OCRISCV_SBI_PMU_FW_SFENCE_VMA_ASID_RECEIVED  13U
#define OCRISCV_SBI_PMU_FW_HFENCE_GVMA_SENT          14U
#define OCRISCV_SBI_PMU_FW_HFENCE_GVMA_RECEIVED      15U
#define OCRISCV_SBI_PMU_FW_HFENCE_GVMA_VMID_SENT     16U
#define OCRISCV_SBI_PMU_FW_HFENCE_GVMA_VMID_RECEIVED 17U
#define OCRISCV_SBI_PMU_FW_HFENCE_VVMA_SENT          18U
#define OCRISCV_SBI_PMU_FW_HFENCE_VVMA_RECEIVED      19U
#define OCRISCV_SBI_PMU_FW_HFENCE_VVMA_ASID_SENT     20U
#define OCRISCV_SBI_PMU_FW_HFENCE_VVMA_ASID_RECEIVED 21U
#define OCRISCV_SBI_PMU_FW_EVENT_MAX                 22U

#define OCRISCV_SBI_PMU_CFG_FLAG_SKIP_MATCH  (1ULL << 0)
#define OCRISCV_SBI_PMU_CFG_FLAG_CLEAR_VALUE (1ULL << 1)
#define OCRISCV_SBI_PMU_CFG_FLAG_AUTO_START  (1ULL << 2)
#define OCRISCV_SBI_PMU_CFG_VALID_MASK       0xFFULL

#define OCRISCV_SBI_PMU_START_SET_INIT_VALUE (1ULL << 0)
#define OCRISCV_SBI_PMU_START_INIT_SNAPSHOT  (1ULL << 1)
#define OCRISCV_SBI_PMU_START_VALID_MASK     0x03ULL

#define OCRISCV_SBI_PMU_STOP_FLAG_RESET      (1ULL << 0)
#define OCRISCV_SBI_PMU_STOP_TAKE_SNAPSHOT   (1ULL << 1)
#define OCRISCV_SBI_PMU_STOP_VALID_MASK      0x03ULL

/* ============================================================================
 * 4. Per-Hart SBI v3.0 Runtime State (Appended at Tail of rv64_cpu_t)
 * ========================================================================== */

typedef struct rv64_sbi_hart_state {
    /* PMU per-hart counters (3 HW + 8 FW = 11 counters) */
    uint32_t pmu_event_idx[OCRISCV_SBI_PMU_TOTAL_CTRS];
    uint64_t pmu_event_data[OCRISCV_SBI_PMU_TOTAL_CTRS];
    uint64_t pmu_value[OCRISCV_SBI_PMU_TOTAL_CTRS];
    uint64_t pmu_initial[OCRISCV_SBI_PMU_TOTAL_CTRS];
    uint64_t pmu_start_raw[OCRISCV_SBI_PMU_HW_CTR_COUNT];
    uint8_t  pmu_inhibit[OCRISCV_SBI_PMU_TOTAL_CTRS];
    uint8_t  pmu_fw_active_count; /* 1-byte zero-cost gate when no FW counter is started */
    uint16_t pmu_configured_mask;
    uint16_t pmu_started_mask;
    uint64_t pmu_shmem_pa;        /* ~0ULL when disabled, else 4096-aligned physical base */

    /* FWFT per-hart local features & lock bitmask */
    uint8_t  fwft_misaligned_deleg; /* Feature 0: 1 = delegate misaligned load/store to S-mode */
    uint8_t  fwft_pte_ad_hw;        /* Feature 4: 1 = hardware updates PTE A/D bits (Svadu) */
    uint16_t _fwft_pad;
    uint32_t fwft_lock_mask;        /* Bit f = feature f locked until hart reset */

    /* STA per-hart steal-time accounting shared memory */
    uint64_t sta_shmem_pa;          /* ~0ULL when disabled, else 64-aligned physical base */
    uint32_t sta_sequence;
    uint32_t _sta_pad;

    /* Execution telemetry */
    uint64_t fastpath_calls;
    uint64_t slowpath_calls;
} rv64_sbi_hart_state_t;

#ifdef __cplusplus
}
#endif

#endif /* OCRISCV_SBI_SPEC_H */
