/*
 * OC-RISC-V Tier-1 Hart-Local Zero-VM-Exit SBI v3.0 Fast-Path
 *
 * Shared identically by the Native JIT (`rv64_jit_helper_ecall`) and Pure-C
 * Interpreter (`run_slice_internal`). Executes all hart-local ratified SBI v3.0
 * calls completely in-place in C without unwinding the CPU execution loop,
 * acquiring platform locks, or crossing JNI boundaries:
 *   - Signed 32-bit EID / FID validation (Chapter 3, binary-encoding.adoc)
 *   - BASE (0x10, FID 0..6)
 *   - TIME (0x54494D45, FID 0) & Legacy SET_TIMER (0x00)
 *   - Legacy CLEAR_IPI (0x03)
 *   - PMU  (0x00504D55, FID 0..8 incl. v2.0 snapshot shmem & v3.0 event_get_info)
 *   - FWFT (0x46574654, FID 0..1: MISALIGNED_EXC_DELEG & PTE_AD_HW_UPDATING + LOCK)
 *   - STA  (0x00535441, FID 0: 64-byte aligned sbi_sta_struct shmem)
 */
#ifndef OCRISCV_SBI_FASTPATH_H
#define OCRISCV_SBI_FASTPATH_H

#include "sbi_spec.h"

/* Initialize / reset per-hart SBI v3.0 runtime state.
 * Per ext-firmware-features.adoc §18.1:
 *   - Upon hart or system reset (`preserve_fwft == false`), FWFT local features
 *     and locks reset to their default reset values.
 *   - Across non-retentive suspend (`preserve_fwft == true`), FWFT feature values
 *     and locks are retained and restored on the resuming hart. */
static inline void rv64_sbi_hart_reset(rv64_cpu_t *ctx, bool preserve_fwft) {
    if (ctx == NULL) return;
    uint8_t saved_misalign = ctx->sbi.fwft_misaligned_deleg;
    uint8_t saved_ad = ctx->sbi.fwft_pte_ad_hw;
    uint32_t saved_lock = ctx->sbi.fwft_lock_mask;
    uint64_t saved_fast = ctx->sbi.fastpath_calls;
    uint64_t saved_slow = ctx->sbi.slowpath_calls;

    memset(&ctx->sbi, 0, sizeof(ctx->sbi));
    ctx->sbi.pmu_shmem_pa = ~0ULL;
    ctx->sbi.sta_shmem_pa = ~0ULL;
    ctx->sbi.fastpath_calls = saved_fast;
    ctx->sbi.slowpath_calls = saved_slow;

    if (preserve_fwft) {
        ctx->sbi.fwft_misaligned_deleg = saved_misalign;
        ctx->sbi.fwft_pte_ad_hw = saved_ad;
        ctx->sbi.fwft_lock_mask = saved_lock;
    } else {
        /* Default S-mode medeleg (0xB1FF) delegates misaligned load/store (bits 4 & 6);
         * default PTE A/D updating is 0 (Svade fault-on-clear) per Table 3 of FWFT spec. */
        ctx->sbi.fwft_misaligned_deleg = 1U;
        ctx->sbi.fwft_pte_ad_hw = 0U;
        ctx->sbi.fwft_lock_mask = 0U;
    }
}

/* Zero-overhead 1-branch PMU firmware event recorder */
RV_INLINE void rv64_sbi_record_pmu_fw_event(rv64_cpu_t *ctx, uint32_t fw_event_code) {
    if (RV_LIKELY(ctx == NULL || ctx->sbi.pmu_fw_active_count == 0U)) return;
    if (fw_event_code >= OCRISCV_SBI_PMU_FW_EVENT_MAX) return;
    const uint32_t want_idx = ((uint32_t)OCRISCV_SBI_PMU_EVENT_TYPE_FW << 16) | fw_event_code;
    uint16_t active_fw = (uint16_t)(ctx->sbi.pmu_started_mask >> OCRISCV_SBI_PMU_HW_CTR_COUNT);
    for (uint32_t c = OCRISCV_SBI_PMU_HW_CTR_COUNT; active_fw != 0U && c < OCRISCV_SBI_PMU_TOTAL_CTRS; ++c, active_fw >>= 1) {
        if ((active_fw & 1U) != 0U && ctx->sbi.pmu_event_idx[c] == want_idx) {
            ctx->sbi.pmu_value[c]++;
        }
    }
}

/* Validate and access physical memory (RAM, auxiliary SRAM/BootROM, or PFlash on reads)
 * according to SBI v3.0 Shared Memory Physical Address Range requirements. */
static bool rv64_sbi_phys_check_range_m(const rv64_machine_t *m, uint64_t pa, uint64_t len, bool need_write) {
    if (m == NULL) return false;
    if (len == 0ULL) {
        if (ram_in_bounds_m(m, pa, 0ULL)) return true;
    } else {
        if (pa + len < pa) return false; /* 64-bit wraparound overflow */
        if (ram_in_bounds_m(m, pa, len)) return true;
    }
    const rv64_aux_mem_slot_t *asl = aux_mem_find_const_m(m, pa, (len == 0ULL) ? 1ULL : len);
    if (asl != NULL) {
        return !need_write || !asl->read_only;
    }
    if (!need_write) {
        /* Allow read-only SBI shared buffers (e.g. UEFI EDK II DBCN strings) in PFlash XIP slots */
        for (uint32_t s = 0U; s < RV_MAX_PFLASH_SLOTS; ++s) {
            const rv64_pflash_slot_t *pf = &m->pflash[s];
            if ((pf->array_mode == 0U || pf->chunks_64k == NULL) || pf->size == 0ULL) continue;
            uint64_t check_len = (len == 0ULL) ? 1ULL : len;
            if (pa >= pf->base && check_len <= pf->size && (pa - pf->base) <= (pf->size - check_len)) {
                return true;
            }
        }
    }
    return false;
}

static bool rv64_sbi_phys_read_m(rv64_cpu_t *ctx, uint64_t pa, void *dst, size_t len) {
    if (ctx == NULL || ctx->machine == NULL) return false;
    rv64_machine_t *m = ctx->machine;
    if (len == 0U) return rv64_sbi_phys_check_range_m(m, pa, 0ULL, false);
    if (dst == NULL || !rv64_sbi_phys_check_range_m(m, pa, (uint64_t)len, false)) return false;

    uint8_t *out = (uint8_t *)dst;
    if (ram_in_bounds_m(m, pa, (uint64_t)len)) {
        uint64_t off = pa - m->ram_base;
        size_t rem = len;
        while (rem > 0U) {
            uint32_t pidx = (uint32_t)(off >> RV_RAM_PAGE_SHIFT);
            uint32_t poff = (uint32_t)(off & RV_RAM_PAGE_MASK);
            uint32_t plen = ram_page_length_m(m, pidx);
            size_t chunk = (size_t)(plen - poff);
            if (chunk > rem) chunk = rem;
            const uint8_t *pg = __atomic_load_n(&m->pages[pidx], __ATOMIC_ACQUIRE);
            if (pg != NULL) memcpy(out, pg + poff, chunk);
            else memset(out, 0, chunk);
            out += chunk;
            off += (uint64_t)chunk;
            rem -= chunk;
        }
        return true;
    }
    const rv64_aux_mem_slot_t *asl = aux_mem_find_const_m(m, pa, (uint64_t)len);
    if (asl != NULL) {
        memcpy(out, asl->data + (pa - asl->base), len);
        return true;
    }
    for (uint32_t s = 0U; s < RV_MAX_PFLASH_SLOTS; ++s) {
        const rv64_pflash_slot_t *pf = &m->pflash[s];
        if ((pf->array_mode == 0U || pf->chunks_64k == NULL) || pf->size == 0ULL) continue;
        if (pa >= pf->base && (uint64_t)len <= pf->size && (pa - pf->base) <= (pf->size - (uint64_t)len)) {
            uint64_t off = pa - pf->base;
            size_t rem = len;
            while (rem > 0U) {
                uint32_t cidx = (uint32_t)(off >> RV_PFLASH_CHUNK_SHIFT);
                uint32_t coff = (uint32_t)(off & RV_PFLASH_CHUNK_MASK);
                size_t chunk = RV_PFLASH_CHUNK_SIZE - coff;
                if (chunk > rem) chunk = rem;
                const uint8_t *ch = __atomic_load_n(&pf->chunks_64k[cidx], __ATOMIC_ACQUIRE);
                if (ch != NULL) memcpy(out, ch + coff, chunk);
                else memset(out, pf->default_fill[cidx], chunk);
                out += chunk;
                off += (uint64_t)chunk;
                rem -= chunk;
            }
            return true;
        }
    }
    return false;
}

static bool rv64_sbi_phys_write_m(rv64_cpu_t *ctx, uint64_t pa, const void *src, size_t len) {
    if (ctx == NULL || ctx->machine == NULL) return false;
    rv64_machine_t *m = ctx->machine;
    if (len == 0U) return rv64_sbi_phys_check_range_m(m, pa, 0ULL, true);
    if (src == NULL || !rv64_sbi_phys_check_range_m(m, pa, (uint64_t)len, true)) return false;

    const uint8_t *in = (const uint8_t *)src;
    if (ram_in_bounds_m(m, pa, (uint64_t)len)) {
        uint64_t off = pa - m->ram_base;
        size_t rem = len;
        while (rem > 0U) {
            uint32_t pidx = (uint32_t)(off >> RV_RAM_PAGE_SHIFT);
            uint32_t poff = (uint32_t)(off & RV_RAM_PAGE_MASK);
            uint32_t plen = ram_page_length_m(m, pidx);
            size_t chunk = (size_t)(plen - poff);
            if (chunk > rem) chunk = rem;
            uint8_t *pg = ram_get_or_alloc_page_m(m, ctx, pidx);
            if (pg == NULL) return false;
            memcpy(pg + poff, in, chunk);
            /* Notify SMC tracking if written physical 4 KiB page holds compiled TBs */
            uint32_t p4k_start = (uint32_t)((off) >> 12);
            uint32_t p4k_end = (uint32_t)((off + chunk - 1U) >> 12);
            for (uint32_t p4 = p4k_start; p4 <= p4k_end; ++p4) {
                if (m->smc_code_page_4k != NULL && p4 < m->smc_code_page_4k_len &&
                    __atomic_load_n(&m->smc_code_page_4k[p4], __ATOMIC_RELAXED) != 0U) {
                    rv64_smc_notify_write_page(ctx, m, p4);
                }
            }
            in += chunk;
            off += (uint64_t)chunk;
            rem -= chunk;
        }
        return true;
    }
    rv64_aux_mem_slot_t *asl = aux_mem_find_m(m, pa, (uint64_t)len);
    if (asl != NULL && !asl->read_only) {
        memcpy(asl->data + (pa - asl->base), in, len);
        if (__atomic_load_n(&asl->has_jit_tb, __ATOMIC_RELAXED) != 0U) {
            aux_mem_flush_jit_m(m, asl);
        }
        return true;
    }
    return false;
}

/* Built-in + dynamically registered custom SBI extension probe */
static inline uint64_t rv64_sbi_probe_ext_m(const rv64_machine_t *m, uint64_t eid) {
    /* Binary encoding §3.1: EIDs are signed 32-bit integers; negative or out-of-s32 values are invalid */
    int64_t seid = (int64_t)eid;
    if (seid < 0LL || seid > 0x7FFFFFFFLL) return 0ULL;
    if (eid <= OCRISCV_SBI_EID_LEGACY_SHUTDOWN) return 1ULL;
    switch (eid) {
        case OCRISCV_SBI_EID_BASE:
        case OCRISCV_SBI_EID_TIME:
        case OCRISCV_SBI_EID_SPI:
        case OCRISCV_SBI_EID_RFNC:
        case OCRISCV_SBI_EID_HSM:
        case OCRISCV_SBI_EID_SRST:
        case OCRISCV_SBI_EID_PMU:
        case OCRISCV_SBI_EID_DBCN:
        case OCRISCV_SBI_EID_SUSP:
        case OCRISCV_SBI_EID_STA:
        case OCRISCV_SBI_EID_FWFT:
            return 1ULL;
        default:
            break;
    }
    if (m != NULL && m->public_handle != NULL) {
        return ocriscv_sbi_probe_custom_internal(m->public_handle, eid);
    }
    return 0ULL;
}

/* ============================================================================
 * PMU Extension (EID 0x00504D55, FID 0..8, SBI v3.0) Helpers
 * ========================================================================== */

static inline bool rv64_sbi_pmu_mask_valid(uint64_t base, uint64_t mask) {
    if (mask == 0ULL || base >= OCRISCV_SBI_PMU_TOTAL_CTRS) return false;
    uint32_t max_bits = OCRISCV_SBI_PMU_TOTAL_CTRS - (uint32_t)base;
    if (max_bits < 64U && (mask >> max_bits) != 0ULL) return false;
    return true;
}

static inline int rv64_sbi_pmu_event_hw_counter(uint32_t event_idx, uint64_t event_data, bool *out_is_fw) {
    *out_is_fw = false;
    if ((event_idx & ~0xFFFFFU) != 0U) return -1;
    uint32_t type = (event_idx >> 16) & 0xFU;
    uint32_t code = event_idx & 0xFFFFU;
    if (type == (uint32_t)OCRISCV_SBI_PMU_EVENT_TYPE_HW) {
        if (event_data != 0ULL) return -1;
        if (code == OCRISCV_SBI_PMU_HW_CPU_CYCLES ||
            code == OCRISCV_SBI_PMU_HW_BUS_CYCLES ||
            code == OCRISCV_SBI_PMU_HW_REF_CPU_CYCLES) {
            return (int)OCRISCV_SBI_PMU_HW_CTR_CYCLE;
        }
        if (code == OCRISCV_SBI_PMU_HW_INSTRUCTIONS) {
            return (int)OCRISCV_SBI_PMU_HW_CTR_INSTRET;
        }
        return -1;
    }
    if (type == (uint32_t)OCRISCV_SBI_PMU_EVENT_TYPE_FW) {
        if (code < OCRISCV_SBI_PMU_FW_EVENT_MAX && event_data == 0ULL) {
            *out_is_fw = true;
            return (int)OCRISCV_SBI_PMU_HW_CTR_COUNT;
        }
        return -1;
    }
    return -1;
}

static inline uint64_t rv64_sbi_pmu_read_hw_raw(const rv64_cpu_t *ctx, uint32_t idx) {
    if (idx == OCRISCV_SBI_PMU_HW_CTR_CYCLE) return ctx->mcycle;
    if (idx == OCRISCV_SBI_PMU_HW_CTR_INSTRET) return ctx->minstret;
    if (idx == OCRISCV_SBI_PMU_HW_CTR_TIME) {
        if (ctx->jit_clint_live != NULL && ctx->jit_clint_live->has_clint) {
            return ctx->jit_clint_live->mtime;
        }
        return ctx->time_value;
    }
    return 0ULL;
}

static inline void rv64_sbi_pmu_write_hw_raw(rv64_cpu_t *ctx, uint32_t idx, uint64_t val) {
    if (idx == OCRISCV_SBI_PMU_HW_CTR_CYCLE) ctx->mcycle = val;
    else if (idx == OCRISCV_SBI_PMU_HW_CTR_INSTRET) ctx->minstret = val;
}

static inline void rv64_sbi_pmu_set_started(rv64_sbi_hart_state_t *s, uint32_t idx, bool started) {
    uint16_t bit = (uint16_t)(1U << idx);
    bool was = (s->pmu_started_mask & bit) != 0U;
    if (was == started) return;
    if (started) {
        s->pmu_started_mask |= bit;
        if (idx >= OCRISCV_SBI_PMU_HW_CTR_COUNT) s->pmu_fw_active_count++;
    } else {
        s->pmu_started_mask = (uint16_t)(s->pmu_started_mask & ~bit);
        if (idx >= OCRISCV_SBI_PMU_HW_CTR_COUNT && s->pmu_fw_active_count > 0U) s->pmu_fw_active_count--;
    }
}

static inline uint64_t rv64_sbi_pmu_read_counter_val(const rv64_cpu_t *ctx, uint32_t idx) {
    const rv64_sbi_hart_state_t *s = &ctx->sbi;
    if (idx >= OCRISCV_SBI_PMU_HW_CTR_COUNT) return s->pmu_value[idx];
    if ((s->pmu_started_mask & (uint16_t)(1U << idx)) == 0U) return s->pmu_value[idx];
    uint64_t raw = rv64_sbi_pmu_read_hw_raw(ctx, idx);
    return s->pmu_initial[idx] + (raw - s->pmu_start_raw[idx]);
}

static void rv64_sbi_handle_pmu_fast(rv64_cpu_t *ctx, uint64_t fid,
                                     int64_t *out_err, uint64_t *out_val) {
    rv64_sbi_hart_state_t *s = &ctx->sbi;
    const uint64_t a0 = ctx->regs[10];
    const uint64_t a1 = ctx->regs[11];
    const uint64_t a2 = ctx->regs[12];
    const uint64_t a3 = ctx->regs[13];
    const uint64_t a4 = ctx->regs[14];
    *out_err = OCRISCV_SBI_SUCCESS;
    *out_val = 0ULL;

    switch (fid) {
        case OCRISCV_SBI_PMU_NUM_COUNTERS:
            *out_val = OCRISCV_SBI_PMU_TOTAL_CTRS;
            return;

        case OCRISCV_SBI_PMU_COUNTER_GET_INFO:
            if (a0 >= OCRISCV_SBI_PMU_TOTAL_CTRS) {
                *out_err = OCRISCV_SBI_ERR_INVALID_PARAM;
                return;
            }
            if (a0 == OCRISCV_SBI_PMU_HW_CTR_CYCLE) *out_val = 0xC00ULL | (63ULL << 12);
            else if (a0 == OCRISCV_SBI_PMU_HW_CTR_TIME) *out_val = 0xC01ULL | (63ULL << 12);
            else if (a0 == OCRISCV_SBI_PMU_HW_CTR_INSTRET) *out_val = 0xC02ULL | (63ULL << 12);
            else *out_val = (1ULL << 63) | (63ULL << 12);
            return;

        case OCRISCV_SBI_PMU_COUNTER_CFG_MATCH: {
            if (!rv64_sbi_pmu_mask_valid(a0, a1) || (a2 & ~OCRISCV_SBI_PMU_CFG_VALID_MASK) != 0ULL) {
                *out_err = OCRISCV_SBI_ERR_INVALID_PARAM;
                return;
            }
            if ((a3 & ~0xFFFFFULL) != 0ULL) {
                *out_err = OCRISCV_SBI_ERR_NOT_SUPPORTED;
                return;
            }
            bool is_fw = false;
            int req_hw = rv64_sbi_pmu_event_hw_counter((uint32_t)a3, a4, &is_fw);
            if (req_hw < 0) {
                /* Check firmware invalid event_data vs unsupported event */
                uint32_t etype = ((uint32_t)a3 >> 16) & 0xFU;
                uint32_t ecode = (uint32_t)a3 & 0xFFFFU;
                if (etype == (uint32_t)OCRISCV_SBI_PMU_EVENT_TYPE_FW &&
                    ecode < OCRISCV_SBI_PMU_FW_EVENT_MAX && a4 != 0ULL) {
                    *out_err = OCRISCV_SBI_ERR_INVALID_PARAM;
                } else {
                    *out_err = OCRISCV_SBI_ERR_NOT_SUPPORTED;
                }
                return;
            }
            uint16_t sel_mask = (uint16_t)((a1 << (uint32_t)a0) & ((1U << OCRISCV_SBI_PMU_TOTAL_CTRS) - 1U));
            int chosen = -1;
            bool matched_existing = false;
            if ((a2 & OCRISCV_SBI_PMU_CFG_FLAG_SKIP_MATCH) == 0ULL) {
                for (uint32_t i = 0U; i < OCRISCV_SBI_PMU_TOTAL_CTRS; ++i) {
                    uint16_t bit = (uint16_t)(1U << i);
                    if ((sel_mask & bit) == 0U) continue;
                    if ((s->pmu_configured_mask & bit) == 0U || (s->pmu_started_mask & bit) != 0U) continue;
                    if (is_fw && i < OCRISCV_SBI_PMU_HW_CTR_COUNT) continue;
                    if (!is_fw && (int)i != req_hw) continue;
                    if (s->pmu_event_idx[i] == (uint32_t)a3 && s->pmu_event_data[i] == a4) {
                        chosen = (int)i;
                        matched_existing = true;
                        break;
                    }
                }
            }
            if (chosen < 0) {
                if (is_fw) {
                    /* First pass: free & unstarted firmware counter; second pass (SKIP_MATCH): any unstarted FW counter */
                    for (uint32_t i = OCRISCV_SBI_PMU_HW_CTR_COUNT; i < OCRISCV_SBI_PMU_TOTAL_CTRS; ++i) {
                        uint16_t bit = (uint16_t)(1U << i);
                        if ((sel_mask & bit) != 0U && (s->pmu_configured_mask & bit) == 0U &&
                            (s->pmu_started_mask & bit) == 0U) {
                            chosen = (int)i;
                            break;
                        }
                    }
                    if (chosen < 0 && (a2 & OCRISCV_SBI_PMU_CFG_FLAG_SKIP_MATCH) != 0ULL) {
                        for (uint32_t i = OCRISCV_SBI_PMU_HW_CTR_COUNT; i < OCRISCV_SBI_PMU_TOTAL_CTRS; ++i) {
                            uint16_t bit = (uint16_t)(1U << i);
                            if ((sel_mask & bit) != 0U && (s->pmu_started_mask & bit) == 0U) {
                                chosen = (int)i;
                                break;
                            }
                        }
                    }
                } else {
                    uint16_t bit = (uint16_t)(1U << (uint32_t)req_hw);
                    if ((sel_mask & bit) != 0U && (s->pmu_started_mask & bit) == 0U &&
                        ((s->pmu_configured_mask & bit) == 0U ||
                         (a2 & OCRISCV_SBI_PMU_CFG_FLAG_SKIP_MATCH) != 0ULL)) {
                        chosen = req_hw;
                    }
                }
            }
            if (chosen < 0) {
                *out_err = OCRISCV_SBI_ERR_NOT_SUPPORTED;
                return;
            }
            uint32_t cidx = (uint32_t)chosen;
            s->pmu_inhibit[cidx] = (uint8_t)(a2 & 0xF8ULL);
            if (!matched_existing) {
                s->pmu_event_idx[cidx] = (uint32_t)a3;
                s->pmu_event_data[cidx] = a4;
                s->pmu_configured_mask |= (uint16_t)(1U << cidx);
                rv64_sbi_pmu_set_started(s, cidx, false);
            }
            if ((a2 & OCRISCV_SBI_PMU_CFG_FLAG_CLEAR_VALUE) != 0ULL) {
                s->pmu_value[cidx] = 0ULL;
                s->pmu_initial[cidx] = 0ULL;
                if (cidx < OCRISCV_SBI_PMU_HW_CTR_COUNT) {
                    rv64_sbi_pmu_write_hw_raw(ctx, cidx, 0ULL);
                    s->pmu_start_raw[cidx] = rv64_sbi_pmu_read_hw_raw(ctx, cidx);
                }
            }
            if ((a2 & OCRISCV_SBI_PMU_CFG_FLAG_AUTO_START) != 0ULL) {
                if (cidx < OCRISCV_SBI_PMU_HW_CTR_COUNT) {
                    s->pmu_initial[cidx] = s->pmu_value[cidx];
                    s->pmu_start_raw[cidx] = rv64_sbi_pmu_read_hw_raw(ctx, cidx);
                }
                rv64_sbi_pmu_set_started(s, cidx, true);
            }
            *out_val = (uint64_t)cidx;
            return;
        }

        case OCRISCV_SBI_PMU_COUNTER_START: {
            if (!rv64_sbi_pmu_mask_valid(a0, a1) || (a2 & ~OCRISCV_SBI_PMU_START_VALID_MASK) != 0ULL) {
                *out_err = OCRISCV_SBI_ERR_INVALID_PARAM;
                return;
            }
            bool set_init = (a2 & OCRISCV_SBI_PMU_START_SET_INIT_VALUE) != 0ULL;
            bool init_snap = (a2 & OCRISCV_SBI_PMU_START_INIT_SNAPSHOT) != 0ULL;
            if (set_init && init_snap) {
                /* Mutually exclusive per ext-pmu.adoc §11.7 */
                *out_err = OCRISCV_SBI_ERR_INVALID_PARAM;
                return;
            }
            if (init_snap && s->pmu_shmem_pa == ~0ULL) {
                *out_err = OCRISCV_SBI_ERR_NO_SHMEM;
                return;
            }
            uint16_t sel_mask = (uint16_t)((a1 << (uint32_t)a0) & ((1U << OCRISCV_SBI_PMU_TOTAL_CTRS) - 1U));
            if ((sel_mask & s->pmu_configured_mask) != sel_mask) {
                *out_err = OCRISCV_SBI_ERR_INVALID_PARAM;
                return;
            }
            bool any_already_started = false;
            for (uint32_t i = 0U; i < OCRISCV_SBI_PMU_TOTAL_CTRS; ++i) {
                uint16_t bit = (uint16_t)(1U << i);
                if ((sel_mask & bit) == 0U) continue;
                if ((s->pmu_started_mask & bit) != 0U) {
                    any_already_started = true;
                    continue;
                }
                uint64_t init_v = a3;
                if (init_snap) {
                    uint8_t raw8[8];
                    uint32_t rel = i - (uint32_t)a0;
                    if (!rv64_sbi_phys_read_m(ctx, s->pmu_shmem_pa + 8ULL + (uint64_t)rel * 8ULL, raw8, 8U)) {
                        *out_err = OCRISCV_SBI_ERR_INVALID_ADDRESS;
                        return;
                    }
                    init_v = read_le64(raw8);
                }
                if (i >= OCRISCV_SBI_PMU_HW_CTR_COUNT) {
                    if (set_init || init_snap) s->pmu_value[i] = init_v;
                } else {
                    if (set_init || init_snap) {
                        rv64_sbi_pmu_write_hw_raw(ctx, i, init_v);
                        s->pmu_initial[i] = init_v;
                    } else {
                        s->pmu_initial[i] = s->pmu_value[i];
                    }
                    s->pmu_start_raw[i] = rv64_sbi_pmu_read_hw_raw(ctx, i);
                }
                rv64_sbi_pmu_set_started(s, i, true);
            }
            if (any_already_started) *out_err = OCRISCV_SBI_ERR_ALREADY_STARTED;
            return;
        }

        case OCRISCV_SBI_PMU_COUNTER_STOP: {
            if (!rv64_sbi_pmu_mask_valid(a0, a1) || (a2 & ~OCRISCV_SBI_PMU_STOP_VALID_MASK) != 0ULL) {
                *out_err = OCRISCV_SBI_ERR_INVALID_PARAM;
                return;
            }
            bool do_reset = (a2 & OCRISCV_SBI_PMU_STOP_FLAG_RESET) != 0ULL;
            bool take_snap = (a2 & OCRISCV_SBI_PMU_STOP_TAKE_SNAPSHOT) != 0ULL;
            if (take_snap && s->pmu_shmem_pa == ~0ULL) {
                *out_err = OCRISCV_SBI_ERR_NO_SHMEM;
                return;
            }
            uint16_t sel_mask = (uint16_t)((a1 << (uint32_t)a0) & ((1U << OCRISCV_SBI_PMU_TOTAL_CTRS) - 1U));
            if ((sel_mask & s->pmu_configured_mask) != sel_mask) {
                *out_err = OCRISCV_SBI_ERR_INVALID_PARAM;
                return;
            }
            if (take_snap) {
                uint8_t zero8[8] = {0};
                if (!rv64_sbi_phys_write_m(ctx, s->pmu_shmem_pa, zero8, 8U)) {
                    *out_err = OCRISCV_SBI_ERR_INVALID_ADDRESS;
                    return;
                }
            }
            bool any_already_stopped = false;
            for (uint32_t i = 0U; i < OCRISCV_SBI_PMU_TOTAL_CTRS; ++i) {
                uint16_t bit = (uint16_t)(1U << i);
                if ((sel_mask & bit) == 0U) continue;
                bool was_started = (s->pmu_started_mask & bit) != 0U;
                if (!was_started && !do_reset) {
                    any_already_stopped = true;
                    continue;
                }
                if (was_started) {
                    s->pmu_value[i] = rv64_sbi_pmu_read_counter_val(ctx, i);
                    rv64_sbi_pmu_set_started(s, i, false);
                }
                if (take_snap) {
                    uint8_t raw8[8];
                    write_le64(raw8, s->pmu_value[i]);
                    uint32_t rel = i - (uint32_t)a0;
                    if (!rv64_sbi_phys_write_m(ctx, s->pmu_shmem_pa + 8ULL + (uint64_t)rel * 8ULL, raw8, 8U)) {
                        *out_err = OCRISCV_SBI_ERR_INVALID_ADDRESS;
                        return;
                    }
                }
                if (do_reset) {
                    s->pmu_value[i] = 0ULL;
                    s->pmu_initial[i] = 0ULL;
                    if (i < OCRISCV_SBI_PMU_HW_CTR_COUNT) s->pmu_start_raw[i] = 0ULL;
                    s->pmu_inhibit[i] = 0U;
                    s->pmu_event_idx[i] = 0U;
                    s->pmu_event_data[i] = 0ULL;
                    s->pmu_configured_mask = (uint16_t)(s->pmu_configured_mask & ~bit);
                }
            }
            if (any_already_stopped) *out_err = OCRISCV_SBI_ERR_ALREADY_STOPPED;
            return;
        }

        case OCRISCV_SBI_PMU_COUNTER_FW_READ:
            if (a0 < OCRISCV_SBI_PMU_HW_CTR_COUNT || a0 >= OCRISCV_SBI_PMU_TOTAL_CTRS) {
                *out_err = OCRISCV_SBI_ERR_INVALID_PARAM;
                return;
            }
            *out_val = s->pmu_value[(uint32_t)a0];
            return;

        case OCRISCV_SBI_PMU_COUNTER_FW_READ_HI:
            /* ext-pmu.adoc §11.10: validate counter_idx is a firmware counter, and
             * ALWAYS return 0 in sbiret.value on RV64 (or higher) systems! */
            if (a0 < OCRISCV_SBI_PMU_HW_CTR_COUNT || a0 >= OCRISCV_SBI_PMU_TOTAL_CTRS) {
                *out_err = OCRISCV_SBI_ERR_INVALID_PARAM;
                return;
            }
            *out_val = 0ULL;
            return;

        case OCRISCV_SBI_PMU_SNAPSHOT_SET_SHMEM:
            if (a2 != 0ULL) {
                *out_err = OCRISCV_SBI_ERR_INVALID_PARAM;
                return;
            }
            if (a0 == ~0ULL && a1 == ~0ULL) {
                s->pmu_shmem_pa = ~0ULL;
                return;
            }
            if ((a0 & 0xFFFULL) != 0ULL) {
                *out_err = OCRISCV_SBI_ERR_INVALID_PARAM;
                return;
            }
            if (a1 != 0ULL || !rv64_sbi_phys_check_range_m(ctx->machine, a0, 4096ULL, true)) {
                *out_err = OCRISCV_SBI_ERR_INVALID_ADDRESS;
                return;
            }
            s->pmu_shmem_pa = a0;
            return;

        case OCRISCV_SBI_PMU_EVENT_GET_INFO: { /* SBI v3.0 batch event discovery */
            if (a3 != 0ULL || (a0 & 0xFULL) != 0ULL) {
                *out_err = OCRISCV_SBI_ERR_INVALID_PARAM;
                return;
            }
            if (a2 == 0ULL) {
                if (a1 != 0ULL || !rv64_sbi_phys_check_range_m(ctx->machine, a0, 0ULL, true)) {
                    *out_err = OCRISCV_SBI_ERR_INVALID_ADDRESS;
                }
                return;
            }
            if (a1 != 0ULL || a2 > (1ULL << 22) ||
                !rv64_sbi_phys_check_range_m(ctx->machine, a0, a2 * 16ULL, true)) {
                *out_err = OCRISCV_SBI_ERR_INVALID_ADDRESS;
                return;
            }
            /* Pass 1: validate reserved bits [31:20] of every entry's event_idx word first */
            for (uint64_t idx = 0ULL; idx < a2; ++idx) {
                uint8_t entry[16];
                if (!rv64_sbi_phys_read_m(ctx, a0 + idx * 16ULL, entry, 16U)) {
                    *out_err = OCRISCV_SBI_ERR_INVALID_ADDRESS;
                    return;
                }
                uint32_t ev = read_le32(entry + 0U);
                if ((ev & ~0xFFFFFU) != 0U) {
                    *out_err = OCRISCV_SBI_ERR_INVALID_PARAM;
                    return;
                }
            }
            /* Pass 2: populate entire 32-bit output word (word 1) for each queried event */
            for (uint64_t idx = 0ULL; idx < a2; ++idx) {
                uint8_t entry[16];
                (void)rv64_sbi_phys_read_m(ctx, a0 + idx * 16ULL, entry, 16U);
                uint32_t ev = read_le32(entry + 0U);
                uint64_t edata = read_le64(entry + 8U);
                bool dummy_fw = false;
                uint32_t supported = (rv64_sbi_pmu_event_hw_counter(ev, edata, &dummy_fw) >= 0) ? 1U : 0U;
                uint8_t out_w[4];
                write_le32(out_w, supported);
                if (!rv64_sbi_phys_write_m(ctx, a0 + idx * 16ULL + 4ULL, out_w, 4U)) {
                    *out_err = OCRISCV_SBI_ERR_INVALID_ADDRESS;
                    return;
                }
            }
            return;
        }

        default:
            *out_err = OCRISCV_SBI_ERR_NOT_SUPPORTED;
            return;
    }
}

/* ============================================================================
 * FWFT Extension (EID 0x46574654, FID 0..1, Ratified SBI v3.0)
 * ========================================================================== */

static void rv64_sbi_handle_fwft_fast(rv64_cpu_t *ctx, uint64_t fid,
                                      int64_t *out_err, uint64_t *out_val) {
    rv64_sbi_hart_state_t *s = &ctx->sbi;
    const uint64_t feat64 = ctx->regs[10];
    const uint64_t val = ctx->regs[11];
    const uint64_t flags = ctx->regs[12];
    *out_err = OCRISCV_SBI_SUCCESS;
    *out_val = 0ULL;

    /* Feature parameter is uint32_t; values > UINT32_MAX are invalid */
    if ((feat64 >> 32) != 0ULL) {
        *out_err = OCRISCV_SBI_ERR_INVALID_PARAM;
        return;
    }
    uint32_t feat = (uint32_t)feat64;

    if (fid == OCRISCV_SBI_FWFT_GET) {
        if (feat == (uint32_t)OCRISCV_SBI_FWFT_MISALIGNED_EXC_DELEG) {
            *out_val = (uint64_t)(s->fwft_misaligned_deleg ? 1ULL : 0ULL);
        } else if (feat == (uint32_t)OCRISCV_SBI_FWFT_PTE_AD_HW_UPDATING) {
            *out_val = (uint64_t)(s->fwft_pte_ad_hw ? 1ULL : 0ULL);
        } else if (feat <= (uint32_t)OCRISCV_SBI_FWFT_POINTER_MASKING_PMLEN) {
            /* Defined architectural features without hardware support return NOT_SUPPORTED */
            *out_err = OCRISCV_SBI_ERR_NOT_SUPPORTED;
        } else {
            /* Reserved or unimplemented platform-specific features return DENIED (Table 6) */
            *out_err = OCRISCV_SBI_ERR_DENIED;
        }
        return;
    }

    if (fid == OCRISCV_SBI_FWFT_SET) {
        if (feat == (uint32_t)OCRISCV_SBI_FWFT_MISALIGNED_EXC_DELEG ||
            feat == (uint32_t)OCRISCV_SBI_FWFT_PTE_AD_HW_UPDATING) {
            if ((flags & ~OCRISCV_SBI_FWFT_FLAG_LOCK) != 0ULL || val > 1ULL) {
                *out_err = OCRISCV_SBI_ERR_INVALID_PARAM;
                return;
            }
            if ((s->fwft_lock_mask & (1U << feat)) != 0U) {
                *out_err = OCRISCV_SBI_ERR_DENIED_LOCKED;
                return;
            }
            if (feat == (uint32_t)OCRISCV_SBI_FWFT_MISALIGNED_EXC_DELEG) {
                s->fwft_misaligned_deleg = (uint8_t)val;
                const uint64_t mis_bits = (1ULL << RV_CAUSE_LOAD_MISALIGNED) |
                                          (1ULL << RV_CAUSE_STORE_MISALIGNED);
                if (val != 0ULL) ctx->medeleg |= mis_bits;
                else ctx->medeleg &= ~mis_bits;
            } else {
                uint8_t nv = (uint8_t)val;
                if (s->fwft_pte_ad_hw != nv) {
                    s->fwft_pte_ad_hw = nv;
                    tlb_flush(ctx);
                    rv64_softmmu_sync_active(ctx);
                }
            }
            if ((flags & OCRISCV_SBI_FWFT_FLAG_LOCK) != 0ULL) {
                s->fwft_lock_mask |= (1U << feat);
            }
            return;
        }
        if (feat <= (uint32_t)OCRISCV_SBI_FWFT_POINTER_MASKING_PMLEN) {
            *out_err = OCRISCV_SBI_ERR_NOT_SUPPORTED;
        } else {
            *out_err = OCRISCV_SBI_ERR_DENIED;
        }
        return;
    }

    *out_err = OCRISCV_SBI_ERR_NOT_SUPPORTED;
}

/* ============================================================================
 * STA Extension (EID 0x00535441, FID 0, Steal-Time Accounting)
 * ========================================================================== */

static void rv64_sbi_handle_sta_fast(rv64_cpu_t *ctx, uint64_t fid,
                                     int64_t *out_err, uint64_t *out_val) {
    *out_err = OCRISCV_SBI_SUCCESS;
    *out_val = 0ULL;
    if (fid != 0ULL) {
        *out_err = OCRISCV_SBI_ERR_NOT_SUPPORTED;
        return;
    }
    const uint64_t lo = ctx->regs[10];
    const uint64_t hi = ctx->regs[11];
    const uint64_t flags = ctx->regs[12];
    if (flags != 0ULL) {
        *out_err = OCRISCV_SBI_ERR_INVALID_PARAM;
        return;
    }
    if (lo == ~0ULL && hi == ~0ULL) {
        ctx->sbi.sta_shmem_pa = ~0ULL;
        return;
    }
    if ((lo & (OCRISCV_SBI_STA_SHMEM_ALIGN - 1ULL)) != 0ULL) {
        *out_err = OCRISCV_SBI_ERR_INVALID_PARAM;
        return;
    }
    if (hi != 0ULL || !rv64_sbi_phys_check_range_m(ctx->machine, lo, OCRISCV_SBI_STA_SHMEM_SIZE, true)) {
        *out_err = OCRISCV_SBI_ERR_INVALID_ADDRESS;
        return;
    }
    /* Initialize 64-byte struct sbi_sta_struct (even sequence, flags=0, steal=0, preempted=0) */
    uint8_t sta_buf[64];
    memset(sta_buf, 0, sizeof(sta_buf));
    ctx->sbi.sta_sequence = (ctx->sbi.sta_sequence + 2U) & ~1U;
    write_le32(sta_buf + 0U, ctx->sbi.sta_sequence);
    if (!rv64_sbi_phys_write_m(ctx, lo, sta_buf, sizeof(sta_buf))) {
        *out_err = OCRISCV_SBI_ERR_INVALID_ADDRESS;
        return;
    }
    ctx->sbi.sta_shmem_pa = lo;
}

/* ============================================================================
 * Unified Tier-1 Hart-Local Fast-Path Dispatcher
 * Returns true if the SBI ECALL was completely serviced in-place (with PC
 * advanced by `insn_len`), or false if Tier-2 platform dispatch is required.
 * ========================================================================== */

static inline bool rv64_sbi_try_fast_ecall(rv64_cpu_t *ctx, uint64_t insn_len,
                                           rv64_clint_live_t *clint,
                                           int64_t r12_after_ecall,
                                           bool is_jit) {
    /* In JNI mode (host_sbi_enabled == 1), bare-CPU parity tests pass clint == NULL
     * (!has_clint) and expect raw ECALL stops; in Pure-C SEE mode (host_sbi_enabled >= 2)
     * or real VM execution (has_clint), Tier-1 executes at full zero-exit speed. */
    if (ctx->host_sbi_enabled < 2 && (clint == NULL || !clint->has_clint)) {
        return false;
    }

    const uint64_t eid = ctx->regs[17];
    const uint64_t fid = ctx->regs[16];
    const int64_t seid = (int64_t)eid;
    const int64_t sfid = (int64_t)fid;

    /* Binary encoding §3.1: EIDs and modern FIDs are signed 32-bit integers */
    if (RV_UNLIKELY(seid < 0LL || seid > 0x7FFFFFFFLL)) {
        ctx->regs[10] = (uint64_t)OCRISCV_SBI_ERR_NOT_SUPPORTED;
        ctx->regs[11] = 0ULL;
        ctx->pc += insn_len;
        ctx->sbi.fastpath_calls++;
        return true;
    }
    if (RV_UNLIKELY(eid >= OCRISCV_SBI_EID_BASE && (sfid < 0LL || sfid > 0x7FFFFFFFLL))) {
        ctx->regs[10] = (uint64_t)OCRISCV_SBI_ERR_NOT_SUPPORTED;
        ctx->regs[11] = 0ULL;
        ctx->pc += insn_len;
        ctx->sbi.fastpath_calls++;
        return true;
    }

    /* 1. Base Extension (EID 0x10, FID 0..6) */
    if (eid == OCRISCV_SBI_EID_BASE) {
        int64_t err = OCRISCV_SBI_SUCCESS;
        uint64_t val = 0ULL;
        const rv64_machine_t *m = ctx->machine;
        switch (fid) {
            case OCRISCV_SBI_BASE_GET_SPEC_VERSION:
                val = OCRISCV_SBI_SPEC_VERSION;
                break;
            case OCRISCV_SBI_BASE_GET_IMPL_ID:
                val = (m != NULL && (m->sbi_impl_id != 0ULL || m->sbi_impl_id_set != 0U)) ? m->sbi_impl_id : OCRISCV_SBI_IMPL_ID_DEFAULT;
                break;
            case OCRISCV_SBI_BASE_GET_IMPL_VERSION:
                val = (m != NULL && m->sbi_impl_version != 0ULL) ? m->sbi_impl_version : OCRISCV_SBI_IMPL_VERSION_3_0;
                break;
            case OCRISCV_SBI_BASE_PROBE_EXT:
                val = rv64_sbi_probe_ext_m(m, ctx->regs[10]);
                break;
            case OCRISCV_SBI_BASE_GET_MVENDORID:
                val = ctx->isa.mvendorid;
                break;
            case OCRISCV_SBI_BASE_GET_MARCHID:
                val = ctx->isa.marchid;
                break;
            case OCRISCV_SBI_BASE_GET_MIMPID:
                val = ctx->isa.mimpid;
                break;
            default:
                err = OCRISCV_SBI_ERR_NOT_SUPPORTED;
                break;
        }
        ctx->regs[10] = (uint64_t)err;
        ctx->regs[11] = val;
        ctx->pc += insn_len;
        ctx->sbi.fastpath_calls++;
        return true;
    }

    /* 2. Timer Extension (EID 0x54494D45, FID 0) & Legacy SET_TIMER (EID 0x00) */
    if (eid == OCRISCV_SBI_EID_TIME || eid == OCRISCV_SBI_EID_LEGACY_SET_TIMER) {
        if (eid == OCRISCV_SBI_EID_TIME && fid != 0ULL) {
            ctx->regs[10] = (uint64_t)OCRISCV_SBI_ERR_NOT_SUPPORTED;
            ctx->regs[11] = 0ULL;
            ctx->pc += insn_len;
            ctx->sbi.fastpath_calls++;
            return true;
        }
        if (clint != NULL && clint->has_clint) {
            uint64_t target = ctx->regs[10];
            if (is_jit) {
                rv64_clint_flush_steps(ctx, r12_after_ecall);
            }
            ctx->regs[10] = 0ULL;
            if (eid == OCRISCV_SBI_EID_TIME) {
                ctx->regs[11] = 0ULL; /* Legacy 0x00 preserves a1! */
            }
            ctx->pc += insn_len;
            (void)rv64_clint_live_refresh_time(ctx, clint);
            clint->stimecmp = target;
            clint->sbi_timer_armed = true;
            clint_sync_to_cpu(ctx, clint->mtime, clint->mtimecmp,
                              clint->stimecmp, clint->sbi_timer_armed, clint->msip);
            if ((rv64_mip_load_atomic(ctx) & ctx->mie) != 0ULL) {
                ctx->jit_check_irq = 1U;
            }
            rv64_sbi_record_pmu_fw_event(ctx, OCRISCV_SBI_PMU_FW_SET_TIMER);
            ctx->sbi.fastpath_calls++;
            return true;
        }
        return false;
    }

    /* 3. Legacy CLEAR_IPI (EID 0x03) — preserves a1 */
    if (eid == OCRISCV_SBI_EID_LEGACY_CLEAR_IPI) {
        rv64_mip_update_atomic(ctx, 0ULL, RV_MIP_SSIP);
        ctx->regs[10] = 0ULL;
        ctx->pc += insn_len;
        ctx->sbi.fastpath_calls++;
        return true;
    }

    /* 4. PMU Extension (EID 0x00504D55, FID 0..8, SBI v3.0) */
    if (eid == OCRISCV_SBI_EID_PMU) {
        if (is_jit && (fid == OCRISCV_SBI_PMU_COUNTER_CFG_MATCH ||
                       fid == OCRISCV_SBI_PMU_COUNTER_START ||
                       fid == OCRISCV_SBI_PMU_COUNTER_STOP)) {
            rv64_clint_flush_steps(ctx, r12_after_ecall);
        }
        int64_t err = 0LL;
        uint64_t val = 0ULL;
        rv64_sbi_handle_pmu_fast(ctx, fid, &err, &val);
        ctx->regs[10] = (uint64_t)err;
        ctx->regs[11] = val;
        ctx->pc += insn_len;
        ctx->sbi.fastpath_calls++;
        return true;
    }

    /* 5. FWFT Extension (EID 0x46574654, FID 0..1, SBI v3.0) */
    if (eid == OCRISCV_SBI_EID_FWFT) {
        int64_t err = 0LL;
        uint64_t val = 0ULL;
        rv64_sbi_handle_fwft_fast(ctx, fid, &err, &val);
        ctx->regs[10] = (uint64_t)err;
        ctx->regs[11] = val;
        ctx->pc += insn_len;
        ctx->sbi.fastpath_calls++;
        return true;
    }

    /* 6. STA Extension (EID 0x00535441, FID 0, SBI v2.0/v3.0) */
    if (eid == OCRISCV_SBI_EID_STA) {
        int64_t err = 0LL;
        uint64_t val = 0ULL;
        rv64_sbi_handle_sta_fast(ctx, fid, &err, &val);
        ctx->regs[10] = (uint64_t)err;
        ctx->regs[11] = val;
        ctx->pc += insn_len;
        ctx->sbi.fastpath_calls++;
        return true;
    }

    return false;
}

#endif /* OCRISCV_SBI_FASTPATH_H */
