/*
 * AeroVM Tier-2 Platform & Cross-Hart SBI v3.0 Dispatcher (`aerovm_sbi.c`)
 *
 * Cleanly encapsulates all multi-hart, console I/O, system lifecycle, and
 * pluggable vendor/custom SBI extensions according to the ratified RISC-V
 * SBI v3.0 specification.
 */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

#include "aerovm_sbi.h"
#include "../aerovm_core.h"

#include <stdlib.h>
#include <string.h>

/* ============================================================================
 * 1. Global / Per-Machine Pluggable Custom SBI Extension Registry
 * ========================================================================== */

#define MAX_CUSTOM_SBI_EXTS 32U
static aerovm_sbi_ext_t g_custom_sbi_exts[MAX_CUSTOM_SBI_EXTS];
static size_t g_custom_sbi_ext_count = 0U;

bool aerovm_register_sbi_extension(const aerovm_sbi_ext_t *ext) {
    if (ext == NULL || ext->name == NULL || ext->name[0] == '\0' || ext->handle == NULL) {
        return false;
    }
    if (ext->eid_start > ext->eid_end || ext->eid_end > 0x7FFFFFFFULL) {
        return false;
    }
    /* Disallow overriding mandatory Base extension 0x10 */
    if (ext->eid_start <= AEROVM_SBI_EID_BASE && ext->eid_end >= AEROVM_SBI_EID_BASE) {
        return false;
    }
    for (size_t i = 0U; i < g_custom_sbi_ext_count; ++i) {
        if (strcmp(g_custom_sbi_exts[i].name, ext->name) == 0 ||
            (g_custom_sbi_exts[i].eid_start == ext->eid_start &&
             g_custom_sbi_exts[i].eid_end == ext->eid_end)) {
            g_custom_sbi_exts[i] = *ext;
            return true;
        }
    }
    if (g_custom_sbi_ext_count >= MAX_CUSTOM_SBI_EXTS) return false;
    g_custom_sbi_exts[g_custom_sbi_ext_count++] = *ext;
    return true;
}

size_t aerovm_sbi_extension_count(void) {
    return g_custom_sbi_ext_count;
}

const aerovm_sbi_ext_t *aerovm_sbi_extension_at(size_t index) {
    return (index < g_custom_sbi_ext_count) ? &g_custom_sbi_exts[index] : NULL;
}

uint64_t aerovm_sbi_probe_custom_internal(const aerovm_machine_t *machine, uint64_t eid) {
    if (eid > 0x7FFFFFFFULL) return 0ULL;
    uint32_t eid32 = (uint32_t)eid;
    for (size_t idx = g_custom_sbi_ext_count; idx > 0U; --idx) {
        const aerovm_sbi_ext_t *e = &g_custom_sbi_exts[idx - 1U];
        if (eid32 >= e->eid_start && eid32 <= e->eid_end) {
            if (e->probe != NULL) {
                return e->probe((aerovm_machine_t *)machine, eid32, e->user);
            }
            return 1ULL;
        }
    }
    return 0ULL;
}

uint64_t aerovm_sbi_probe_extension(const aerovm_machine_t *machine, uint64_t eid) {
    int64_t seid = (int64_t)eid;
    if (seid < 0LL || seid > 0x7FFFFFFFLL) return 0ULL;
    if (eid <= AEROVM_SBI_EID_LEGACY_SHUTDOWN) return 1ULL;
    switch (eid) {
        case AEROVM_SBI_EID_BASE:
        case AEROVM_SBI_EID_TIME:
        case AEROVM_SBI_EID_SPI:
        case AEROVM_SBI_EID_RFNC:
        case AEROVM_SBI_EID_HSM:
        case AEROVM_SBI_EID_SRST:
        case AEROVM_SBI_EID_PMU:
        case AEROVM_SBI_EID_DBCN:
        case AEROVM_SBI_EID_SUSP:
        case AEROVM_SBI_EID_STA:
        case AEROVM_SBI_EID_FWFT:
            return 1ULL;
        default:
            return aerovm_sbi_probe_custom_internal(machine, eid);
    }
}

/* ============================================================================
 * 2. Hart Mask & Physical Memory Conformance Helpers
 * ========================================================================== */

int64_t aerovm_sbi_resolve_hart_mask(uint64_t hart_mask, uint64_t hart_mask_base,
                                      uint32_t num_harts, uint64_t *out_selected_mask) {
    if (out_selected_mask != NULL) *out_selected_mask = 0ULL;
    if (num_harts == 0U) return AEROVM_SBI_ERR_INVALID_PARAM;

    if (hart_mask_base == ~0ULL) {
        if (out_selected_mask != NULL) {
            *out_selected_mask = (num_harts >= 64U) ? ~0ULL : ((1ULL << num_harts) - 1ULL);
        }
        return AEROVM_SBI_SUCCESS;
    }

    if (hart_mask == 0ULL) {
        return AEROVM_SBI_SUCCESS;
    }

    if (hart_mask_base >= (uint64_t)num_harts) {
        return AEROVM_SBI_ERR_INVALID_PARAM;
    }

    uint32_t max_valid_bits = num_harts - (uint32_t)hart_mask_base;
    if (max_valid_bits < 64U && (hart_mask >> max_valid_bits) != 0ULL) {
        return AEROVM_SBI_ERR_INVALID_PARAM;
    }

    if (out_selected_mask != NULL) {
        uint64_t sel = 0ULL;
        for (uint32_t b = 0U; b < max_valid_bits && b < 64U; ++b) {
            if (((hart_mask >> b) & 1ULL) != 0ULL) {
                uint32_t h = (uint32_t)hart_mask_base + b;
                if (h < 64U) sel |= (1ULL << h);
            }
        }
        *out_selected_mask = sel;
    }
    return AEROVM_SBI_SUCCESS;
}

static bool sbi_is_valid_exec_pa(const aerovm_machine_t *machine, uint32_t target_hart, uint64_t pa) {
    if (machine == NULL) return false;
    aerovm_isa_config_t isa;
    uint64_t align_mask = 3ULL;
    if (aerovm_get_hart_isa(machine, target_hart, &isa) && (isa.ext_mask & AEROVM_EXT_C) != 0ULL) {
        align_mask = 1ULL;
    }
    if ((pa & align_mask) != 0ULL) return false;
    return aerovm_phys_range_valid_internal(machine, pa, 2ULL, false);
}

static void sbi_record_pmu_to_mask(aerovm_machine_t *machine, uint32_t calling_hart,
                                   uint64_t selected_mask, uint32_t sent_ev, uint32_t recv_ev) {
    if (selected_mask == 0ULL) return;
    aerovm_sbi_record_pmu_fw_internal(machine, calling_hart, sent_ev);
    uint32_t nh = aerovm_num_harts(machine);
    for (uint32_t h = 0U; h < nh && h < 64U; ++h) {
        if ((selected_mask & (1ULL << h)) != 0ULL) {
            aerovm_sbi_record_pmu_fw_internal(machine, h, recv_ev);
        }
    }
}

/* ============================================================================
 * 3. Per-Extension Modular Handlers
 * ========================================================================== */

static aerovm_sbi_outcome_t sbi_handle_legacy(aerovm_machine_t *machine, uint32_t hart,
                                               uint64_t eid, uint64_t a0,
                                               const aerovm_sbi_platform_ops_t *ops,
                                               int64_t *out_a0, uint64_t *out_exit_val) {
    const uint64_t MIP_SSIP = (1ULL << 1);
    *out_a0 = AEROVM_SBI_SUCCESS;

    switch (eid) {
        case AEROVM_SBI_EID_LEGACY_SET_TIMER: {
            aerovm_clint_t *cl = (ops && ops->get_hart_clint) ? ops->get_hart_clint(ops->platform_user, hart) : NULL;
            if (cl != NULL) {
                cl->stimecmp = a0;
                cl->sbi_timer_armed = 1;
            }
            aerovm_sbi_record_pmu_fw_internal(machine, hart, AEROVM_SBI_PMU_FW_SET_TIMER);
            return AEROVM_SBI_OUTCOME_CONTINUE;
        }
        case AEROVM_SBI_EID_LEGACY_CONSOLE_PUTCHAR:
            if (ops && ops->console_putc) ops->console_putc(ops->platform_user, (uint8_t)(a0 & 0xFFULL));
            return AEROVM_SBI_OUTCOME_CONTINUE;

        case AEROVM_SBI_EID_LEGACY_CONSOLE_GETCHAR: {
            int ch = (ops && ops->console_getc) ? ops->console_getc(ops->platform_user) : -1;
            *out_a0 = (int64_t)ch;
            return AEROVM_SBI_OUTCOME_CONTINUE;
        }
        case AEROVM_SBI_EID_LEGACY_CLEAR_IPI:
            aerovm_update_mip_bits(machine, hart, 0ULL, MIP_SSIP);
            return AEROVM_SBI_OUTCOME_CONTINUE;

        case AEROVM_SBI_EID_LEGACY_SEND_IPI: {
            uint64_t mask = ~0ULL;
            if (a0 != 0ULL) {
                uint8_t b[8];
                if (!aerovm_phys_read_ro_internal(machine, a0, b, 8U)) {
                    *out_a0 = AEROVM_SBI_ERR_INVALID_ADDRESS;
                    return AEROVM_SBI_OUTCOME_CONTINUE;
                }
                mask = 0ULL;
                for (unsigned i = 0U; i < 8U; ++i) mask |= (uint64_t)b[i] << (8U * i);
            }
            uint32_t nh = aerovm_num_harts(machine);
            uint64_t sel = 0ULL;
            for (uint32_t h = 0U; h < nh && h < 64U; ++h) {
                if (((mask >> h) & 1ULL) != 0ULL) {
                    aerovm_update_mip_bits(machine, h, MIP_SSIP, 0ULL);
                    sel |= (1ULL << h);
                }
            }
            sbi_record_pmu_to_mask(machine, hart, sel,
                                   AEROVM_SBI_PMU_FW_IPI_SENT, AEROVM_SBI_PMU_FW_IPI_RECEIVED);
            return AEROVM_SBI_OUTCOME_CONTINUE;
        }
        case AEROVM_SBI_EID_LEGACY_REMOTE_FENCE_I:
        case AEROVM_SBI_EID_LEGACY_REMOTE_SFENCE_VMA:
        case AEROVM_SBI_EID_LEGACY_REMOTE_SFENCE_VMA_ASID: {
            uint64_t mask = ~0ULL;
            if (a0 != 0ULL) {
                uint8_t b[8];
                if (!aerovm_phys_read_ro_internal(machine, a0, b, 8U)) {
                    *out_a0 = AEROVM_SBI_ERR_INVALID_ADDRESS;
                    return AEROVM_SBI_OUTCOME_CONTINUE;
                }
                mask = 0ULL;
                for (unsigned i = 0U; i < 8U; ++i) mask |= (uint64_t)b[i] << (8U * i);
            }
            uint32_t nh = aerovm_num_harts(machine);
            uint64_t sel = 0ULL;
            for (uint32_t h = 0U; h < nh && h < 64U; ++h) {
                if (((mask >> h) & 1ULL) != 0ULL) sel |= (1ULL << h);
            }
            uint32_t rmask = AEROVM_RFENCE_SFENCE_VMA_ALL |
                             ((eid == AEROVM_SBI_EID_LEGACY_REMOTE_FENCE_I) ? AEROVM_RFENCE_FENCE_I : 0U);
            if (ops && ops->apply_rfence) {
                ops->apply_rfence(ops->platform_user, hart, sel, rmask, 0ULL, 0ULL);
            }
            uint32_t sev = (eid == AEROVM_SBI_EID_LEGACY_REMOTE_FENCE_I)
                               ? AEROVM_SBI_PMU_FW_FENCE_I_SENT
                               : (eid == AEROVM_SBI_EID_LEGACY_REMOTE_SFENCE_VMA
                                      ? AEROVM_SBI_PMU_FW_SFENCE_VMA_SENT
                                      : AEROVM_SBI_PMU_FW_SFENCE_VMA_ASID_SENT);
            sbi_record_pmu_to_mask(machine, hart, sel, sev, sev + 1U);
            return AEROVM_SBI_OUTCOME_CONTINUE;
        }
        case AEROVM_SBI_EID_LEGACY_SHUTDOWN:
            if (out_exit_val) *out_exit_val = 0ULL;
            return AEROVM_SBI_OUTCOME_SHUTDOWN;

        default:
            *out_a0 = AEROVM_SBI_ERR_NOT_SUPPORTED;
            return AEROVM_SBI_OUTCOME_CONTINUE;
    }
}

static void sbi_handle_rfnc(aerovm_machine_t *machine, uint32_t hart, uint64_t fid,
                            uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4,
                            const aerovm_sbi_platform_ops_t *ops,
                            int64_t *out_err) {
    if (fid > 6ULL) {
        *out_err = AEROVM_SBI_ERR_NOT_SUPPORTED;
        return;
    }
    uint32_t nh = aerovm_num_harts(machine);
    uint64_t selected = 0ULL;
    int64_t merr = aerovm_sbi_resolve_hart_mask(a0, a1, nh, &selected);
    if (merr != AEROVM_SBI_SUCCESS) {
        *out_err = merr;
        return;
    }
    if (fid >= 3ULL) {
        for (uint32_t h = 0U; h < nh && h < 64U; ++h) {
            if (selected != 0ULL && (selected & (1ULL << h)) == 0ULL) continue;
            uint64_t misa = aerovm_read_csr_debug(machine, h, 0x301U);
            if ((misa & (1ULL << 7)) == 0ULL) {
                *out_err = AEROVM_SBI_ERR_NOT_SUPPORTED;
                return;
            }
        }
    }
    if (fid >= 1ULL) {
        /* Validate address range [start_addr, start_addr + size):
         * (start_addr == 0 && size == 0) or size == ~0ULL flushes entire address space;
         * otherwise start_addr + size wraparound overflow returns SBI_ERR_INVALID_ADDRESS. */
        if (!(a2 == 0ULL && a3 == 0ULL) && a3 != ~0ULL) {
            if (a3 > 0ULL && (a2 + a3) < a2) {
                *out_err = AEROVM_SBI_ERR_INVALID_ADDRESS;
                return;
            }
        }
        /* Validate ASID width (16-bit max in RV64 Sv39/48/57) on FID 2 & FID 5 */
        if ((fid == 2ULL || fid == 5ULL) && (a4 >> 16) != 0ULL) {
            *out_err = AEROVM_SBI_ERR_INVALID_PARAM;
            return;
        }
    }

    uint32_t rmask;
    if (fid == 0ULL) {
        rmask = AEROVM_RFENCE_FENCE_I;
    } else if (!(a2 == 0ULL && a3 == 0ULL) && a3 != ~0ULL && a3 <= (64ULL * 4096ULL)) {
        rmask = AEROVM_RFENCE_SFENCE_VMA_VA;
    } else {
        rmask = AEROVM_RFENCE_SFENCE_VMA_ALL;
    }
    if (ops && ops->apply_rfence && selected != 0ULL) {
        ops->apply_rfence(ops->platform_user, hart, selected, rmask, a2, a3);
    }

    static const uint32_t k_sent_ev[7] = {
        AEROVM_SBI_PMU_FW_FENCE_I_SENT,
        AEROVM_SBI_PMU_FW_SFENCE_VMA_SENT,
        AEROVM_SBI_PMU_FW_SFENCE_VMA_ASID_SENT,
        AEROVM_SBI_PMU_FW_HFENCE_GVMA_VMID_SENT,
        AEROVM_SBI_PMU_FW_HFENCE_GVMA_SENT,
        AEROVM_SBI_PMU_FW_HFENCE_VVMA_ASID_SENT,
        AEROVM_SBI_PMU_FW_HFENCE_VVMA_SENT
    };
    sbi_record_pmu_to_mask(machine, hart, selected, k_sent_ev[fid], k_sent_ev[fid] + 1U);
    *out_err = AEROVM_SBI_SUCCESS;
}

static aerovm_sbi_outcome_t sbi_handle_hsm(aerovm_machine_t *machine, uint32_t hart, uint64_t fid,
                                            uint64_t a0, uint64_t a1, uint64_t a2,
                                            const aerovm_sbi_platform_ops_t *ops,
                                            int64_t *out_err, uint64_t *out_val,
                                            bool *out_skip_pc_advance,
                                            uint64_t *out_exit_val) {
    const uint64_t MIP_S_ALL = (1ULL << 1) | (1ULL << 5) | (1ULL << 9);
    const uint32_t nh = aerovm_num_harts(machine);
    *out_err = AEROVM_SBI_SUCCESS;
    *out_val = 0ULL;

    if (fid == 0ULL) { /* sbi_hart_start(hartid, start_addr, opaque) */
        if (a0 >= (uint64_t)nh) {
            *out_err = AEROVM_SBI_ERR_INVALID_PARAM;
            return AEROVM_SBI_OUTCOME_CONTINUE;
        }
        uint32_t target = (uint32_t)a0;
        aerovm_isa_config_t tisa;
        if (!aerovm_get_hart_isa(machine, target, &tisa) || (tisa.priv_mask & AEROVM_PRIV_S) == 0U) {
            *out_err = AEROVM_SBI_ERR_INVALID_PARAM;
            return AEROVM_SBI_OUTCOME_CONTINUE;
        }
        if (!sbi_is_valid_exec_pa(machine, target, a1)) {
            *out_err = AEROVM_SBI_ERR_INVALID_ADDRESS;
            return AEROVM_SBI_OUTCOME_CONTINUE;
        }
        int st = aerovm_get_hart_state(machine, target);
        if (st == 2 || st == 3) {
            *out_err = AEROVM_SBI_ERR_ALREADY_AVAILABLE;
            return AEROVM_SBI_OUTCOME_CONTINUE;
        }
        aerovm_boot_supervisor(machine, target, a1, a2);
        aerovm_set_reg(machine, target, 10U, (uint64_t)target); /* a0 = hartid */
        aerovm_set_reg(machine, target, 11U, a2);               /* a1 = opaque */
        aerovm_update_mip_bits(machine, target, 0ULL, MIP_S_ALL);
        aerovm_set_hart_state(machine, target, 2);
        if (ops && ops->on_hart_started) ops->on_hart_started(ops->platform_user, target);
        return AEROVM_SBI_OUTCOME_CONTINUE;
    }

    if (fid == 1ULL) { /* sbi_hart_stop() */
        aerovm_set_hart_state(machine, hart, 1);
        if (ops && ops->on_hart_stopped) ops->on_hart_stopped(ops->platform_user, hart);
        bool any_started = false;
        for (uint32_t h = 0U; h < nh; ++h) {
            if (aerovm_get_hart_state(machine, h) == 2) {
                any_started = true;
                break;
            }
        }
        if (!any_started) {
            if (out_exit_val) *out_exit_val = 0ULL;
            return AEROVM_SBI_OUTCOME_SHUTDOWN;
        }
        return AEROVM_SBI_OUTCOME_HART_STOP;
    }

    if (fid == 2ULL) { /* sbi_hart_get_status(hartid) */
        if (a0 >= (uint64_t)nh) {
            *out_err = AEROVM_SBI_ERR_INVALID_PARAM;
            return AEROVM_SBI_OUTCOME_CONTINUE;
        }
        int st = aerovm_get_hart_state(machine, (uint32_t)a0);
        if (st == 2) *out_val = AEROVM_SBI_HSM_STATE_STARTED;
        else if (st == 4) *out_val = AEROVM_SBI_HSM_STATE_SUSPENDED;
        else *out_val = AEROVM_SBI_HSM_STATE_STOPPED;
        return AEROVM_SBI_OUTCOME_CONTINUE;
    }

    if (fid == 3ULL) { /* sbi_hart_suspend(suspend_type, resume_addr, opaque) */
        uint64_t hi = a0 >> 32;
        if (hi != 0ULL && !(hi == 0xFFFFFFFFULL && (a0 & 0x80000000ULL) != 0ULL)) {
            *out_err = AEROVM_SBI_ERR_INVALID_PARAM;
            return AEROVM_SBI_OUTCOME_CONTINUE;
        }
        uint32_t stype = (uint32_t)a0;
        if (stype == (uint32_t)AEROVM_SBI_HSM_SUSPEND_RET_DEFAULT) {
            return AEROVM_SBI_OUTCOME_CONTINUE;
        }
        if (stype == (uint32_t)AEROVM_SBI_HSM_SUSPEND_NON_RET_DEFAULT) {
            if (!sbi_is_valid_exec_pa(machine, hart, a1)) {
                *out_err = AEROVM_SBI_ERR_INVALID_ADDRESS;
                return AEROVM_SBI_OUTCOME_CONTINUE;
            }
            aerovm_sbi_resume_non_retentive_internal(machine, hart, a1, a2);
            *out_skip_pc_advance = true;
            return AEROVM_SBI_OUTCOME_CONTINUE;
        }
        /* Reserved or unimplemented platform-specific suspend types -> INVALID_PARAM (Table 8) */
        *out_err = AEROVM_SBI_ERR_INVALID_PARAM;
        return AEROVM_SBI_OUTCOME_CONTINUE;
    }

    *out_err = AEROVM_SBI_ERR_NOT_SUPPORTED;
    return AEROVM_SBI_OUTCOME_CONTINUE;
}

static void sbi_handle_dbcn(aerovm_machine_t *machine, uint64_t fid,
                            uint64_t a0, uint64_t a1, uint64_t a2,
                            const aerovm_sbi_platform_ops_t *ops,
                            int64_t *out_err, uint64_t *out_val) {
    *out_err = AEROVM_SBI_SUCCESS;
    *out_val = 0ULL;

    if (fid == AEROVM_SBI_DBCN_WRITE) {
        if (a2 != 0ULL || !aerovm_phys_range_valid_internal(machine, a1, a0, false)) {
            *out_err = AEROVM_SBI_ERR_INVALID_ADDRESS;
            return;
        }
        if (a0 == 0ULL) return;
        uint8_t buf[1024];
        uint64_t written = 0ULL;
        while (written < a0) {
            size_t chunk = (size_t)((a0 - written) > sizeof(buf) ? sizeof(buf) : (a0 - written));
            if (!aerovm_phys_read_ro_internal(machine, a1 + written, buf, chunk)) {
                *out_err = AEROVM_SBI_ERR_INVALID_ADDRESS;
                *out_val = 0ULL;
                return;
            }
            if (ops && ops->console_putc) {
                for (size_t i = 0U; i < chunk; ++i) {
                    ops->console_putc(ops->platform_user, buf[i]);
                }
            }
            written += (uint64_t)chunk;
        }
        *out_val = written;
        return;
    }

    if (fid == AEROVM_SBI_DBCN_READ) {
        if (a2 != 0ULL || !aerovm_phys_range_valid_internal(machine, a1, a0, true)) {
            *out_err = AEROVM_SBI_ERR_INVALID_ADDRESS;
            return;
        }
        if (a0 == 0ULL || ops == NULL || ops->console_getc == NULL) return;
        uint8_t buf[512];
        uint64_t total_read = 0ULL;
        while (total_read < a0) {
            size_t cap = (size_t)((a0 - total_read) > sizeof(buf) ? sizeof(buf) : (a0 - total_read));
            size_t got = 0U;
            while (got < cap) {
                int ch = ops->console_getc(ops->platform_user);
                if (ch < 0) break;
                buf[got++] = (uint8_t)ch;
            }
            if (got == 0U) break;
            if (!aerovm_ram_write(machine, a1 + total_read, buf, got)) {
                *out_err = AEROVM_SBI_ERR_INVALID_ADDRESS;
                *out_val = 0ULL;
                return;
            }
            total_read += (uint64_t)got;
            if (got < cap) break;
        }
        *out_val = total_read;
        return;
    }

    if (fid == AEROVM_SBI_DBCN_WRITE_BYTE) {
        if (ops && ops->console_putc) {
            ops->console_putc(ops->platform_user, (uint8_t)(a0 & 0xFFULL));
        }
        return;
    }

    *out_err = AEROVM_SBI_ERR_NOT_SUPPORTED;
}

static void sbi_handle_susp(aerovm_machine_t *machine, uint32_t hart, uint64_t fid,
                            uint64_t a0, uint64_t a1, uint64_t a2,
                            int64_t *out_err, uint64_t *out_val,
                            bool *out_skip_pc_advance) {
    *out_err = AEROVM_SBI_SUCCESS;
    *out_val = 0ULL;
    if (fid != 0ULL) {
        *out_err = AEROVM_SBI_ERR_NOT_SUPPORTED;
        return;
    }
    /* ext-sys-suspend.adoc Table 1 & Table 3: only SUSPEND_TO_RAM (0) is supported;
     * reserved (0x1..0x7fffffff) or unimplemented platform sleep types return INVALID_PARAM. */
    uint64_t sleep_hi = a0 >> 32;
    if ((sleep_hi != 0ULL && !(sleep_hi == 0xFFFFFFFFULL && (a0 & 0x80000000ULL) != 0ULL)) ||
        (uint32_t)a0 != (uint32_t)AEROVM_SBI_SUSP_SLEEP_TYPE_RAM) {
        *out_err = AEROVM_SBI_ERR_INVALID_PARAM;
        return;
    }
    if (!sbi_is_valid_exec_pa(machine, hart, a1)) {
        *out_err = AEROVM_SBI_ERR_INVALID_ADDRESS;
        return;
    }
    /* Entry criterion: all harts other than the calling hart MUST be in HSM STOPPED state */
    uint32_t nh = aerovm_num_harts(machine);
    for (uint32_t h = 0U; h < nh; ++h) {
        if (h != hart && aerovm_get_hart_state(machine, h) == 2) {
            *out_err = AEROVM_SBI_ERR_DENIED;
            return;
        }
    }
    aerovm_sbi_resume_non_retentive_internal(machine, hart, a1, a2);
    *out_skip_pc_advance = true;
}

/* ============================================================================
 * 4. Top-Level Tier-2 Platform SBI Dispatcher
 * ========================================================================== */

aerovm_sbi_outcome_t aerovm_sbi_dispatch(aerovm_machine_t *machine, uint32_t hart,
                                           const aerovm_sbi_platform_ops_t *ops,
                                           uint64_t *out_exit_value) {
    if (out_exit_value != NULL) *out_exit_value = 0ULL;
    if (machine == NULL) return AEROVM_SBI_OUTCOME_CONTINUE;

    aerovm_sbi_count_slowpath_internal(machine, hart);

    const uint64_t eid = aerovm_get_reg(machine, hart, 17U);
    const uint64_t fid = aerovm_get_reg(machine, hart, 16U);
    const uint64_t a0  = aerovm_get_reg(machine, hart, 10U);
    const uint64_t a1  = aerovm_get_reg(machine, hart, 11U);
    const uint64_t a2  = aerovm_get_reg(machine, hart, 12U);
    const uint64_t a3  = aerovm_get_reg(machine, hart, 13U);
    const uint64_t a4  = aerovm_get_reg(machine, hart, 14U);
    const uint64_t a5  = aerovm_get_reg(machine, hart, 15U);

    /* Signed 32-bit EID / FID validation */
    const int64_t seid = (int64_t)eid;
    const int64_t sfid = (int64_t)fid;
    if (seid < 0LL || seid > 0x7FFFFFFFLL ||
        (eid >= AEROVM_SBI_EID_BASE && (sfid < 0LL || sfid > 0x7FFFFFFFLL))) {
        aerovm_set_reg(machine, hart, 10U, (uint64_t)AEROVM_SBI_ERR_NOT_SUPPORTED);
        aerovm_set_reg(machine, hart, 11U, 0ULL);
        aerovm_advance_pc_after_ecall(machine, hart);
        return AEROVM_SBI_OUTCOME_CONTINUE;
    }

    /* Legacy v0.1 Extensions (0x00..0x0F): return status in a0 and MUST preserve a1! */
    if (eid <= AEROVM_SBI_EID_LEGACY_MAX) {
        int64_t leg_ret = AEROVM_SBI_SUCCESS;
        aerovm_sbi_outcome_t outc = sbi_handle_legacy(machine, hart, eid, a0, ops, &leg_ret, out_exit_value);
        if (outc == AEROVM_SBI_OUTCOME_SHUTDOWN || outc == AEROVM_SBI_OUTCOME_REBOOT) {
            return outc;
        }
        aerovm_set_reg(machine, hart, 10U, (uint64_t)leg_ret);
        aerovm_advance_pc_after_ecall(machine, hart);
        return outc;
    }

    /* If a Tier-1 hart-local extension reached Tier-2 (e.g. without live CLINT), service cleanly */
    if (eid == AEROVM_SBI_EID_BASE || eid == AEROVM_SBI_EID_PMU ||
        eid == AEROVM_SBI_EID_FWFT || eid == AEROVM_SBI_EID_STA) {
        int64_t err = 0LL;
        uint64_t val = 0ULL;
        aerovm_sbi_service_local_internal(machine, hart, eid, fid, &err, &val);
        aerovm_set_reg(machine, hart, 10U, (uint64_t)err);
        aerovm_set_reg(machine, hart, 11U, val);
        aerovm_advance_pc_after_ecall(machine, hart);
        return AEROVM_SBI_OUTCOME_CONTINUE;
    }

    int64_t ret_err = AEROVM_SBI_SUCCESS;
    uint64_t ret_val = 0ULL;
    bool skip_pc_advance = false;
    aerovm_sbi_outcome_t outcome = AEROVM_SBI_OUTCOME_CONTINUE;

    switch (eid) {
        case AEROVM_SBI_EID_TIME:
            if (fid == 0ULL) {
                aerovm_clint_t *cl = (ops && ops->get_hart_clint) ? ops->get_hart_clint(ops->platform_user, hart) : NULL;
                if (cl != NULL) {
                    cl->stimecmp = a0;
                    cl->sbi_timer_armed = 1;
                }
                aerovm_sbi_record_pmu_fw_internal(machine, hart, AEROVM_SBI_PMU_FW_SET_TIMER);
            } else {
                ret_err = AEROVM_SBI_ERR_NOT_SUPPORTED;
            }
            break;

        case AEROVM_SBI_EID_SPI:
            if (fid != 0ULL) {
                ret_err = AEROVM_SBI_ERR_NOT_SUPPORTED;
            } else {
                uint64_t selected = 0ULL;
                ret_err = aerovm_sbi_resolve_hart_mask(a0, a1, aerovm_num_harts(machine), &selected);
                if (ret_err == AEROVM_SBI_SUCCESS) {
                    const uint64_t MIP_SSIP = (1ULL << 1);
                    uint32_t nh = aerovm_num_harts(machine);
                    for (uint32_t h = 0U; h < nh && h < 64U; ++h) {
                        if ((selected & (1ULL << h)) != 0ULL) {
                            aerovm_update_mip_bits(machine, h, MIP_SSIP, 0ULL);
                        }
                    }
                    sbi_record_pmu_to_mask(machine, hart, selected,
                                           AEROVM_SBI_PMU_FW_IPI_SENT, AEROVM_SBI_PMU_FW_IPI_RECEIVED);
                }
            }
            break;

        case AEROVM_SBI_EID_RFNC:
            sbi_handle_rfnc(machine, hart, fid, a0, a1, a2, a3, a4, ops, &ret_err);
            break;

        case AEROVM_SBI_EID_HSM:
            outcome = sbi_handle_hsm(machine, hart, fid, a0, a1, a2, ops,
                                     &ret_err, &ret_val, &skip_pc_advance, out_exit_value);
            if (outcome == AEROVM_SBI_OUTCOME_SHUTDOWN) return outcome;
            break;

        case AEROVM_SBI_EID_SRST: {
            uint64_t rtype_hi = a0 >> 32;
            uint64_t rreas_hi = a1 >> 32;
            bool rtype_ok = (rtype_hi == 0ULL) || (rtype_hi == 0xFFFFFFFFULL && (a0 & 0x80000000ULL) != 0ULL);
            bool rreas_ok = (rreas_hi == 0ULL) || (rreas_hi == 0xFFFFFFFFULL && (a1 & 0x80000000ULL) != 0ULL);
            uint32_t rtype = (uint32_t)a0;
            uint32_t rreas = (uint32_t)a1;
            /* SBI v2.0/v3.0 Chapter 11 Table 26 & 27:
             * Standard reset_reason values are NONE (0), SYS_FAILURE (1), and
             * implementation/vendor-specific reasons (0xE0000000..0xFFFFFFFF). */
            bool reason_valid = (rreas == (uint32_t)AEROVM_SBI_SRST_REASON_NONE ||
                                 rreas == (uint32_t)AEROVM_SBI_SRST_REASON_SYS_FAILURE ||
                                 rreas >= 0xE0000000U);
            if (fid != 0ULL) {
                ret_err = AEROVM_SBI_ERR_NOT_SUPPORTED;
            } else if (!rtype_ok || !rreas_ok || !reason_valid) {
                ret_err = AEROVM_SBI_ERR_INVALID_PARAM;
            } else if (rtype == (uint32_t)AEROVM_SBI_SRST_TYPE_SHUTDOWN) {
                if (out_exit_value) *out_exit_value = 0ULL;
                return AEROVM_SBI_OUTCOME_SHUTDOWN;
            } else if (rtype == (uint32_t)AEROVM_SBI_SRST_TYPE_COLD_REBOOT ||
                       rtype == (uint32_t)AEROVM_SBI_SRST_TYPE_WARM_REBOOT) {
                if (out_exit_value) *out_exit_value = (uint64_t)rtype;
                return AEROVM_SBI_OUTCOME_REBOOT;
            } else {
                ret_err = AEROVM_SBI_ERR_INVALID_PARAM;
            }
            break;
        }

        case AEROVM_SBI_EID_DBCN:
            sbi_handle_dbcn(machine, fid, a0, a1, a2, ops, &ret_err, &ret_val);
            break;

        case AEROVM_SBI_EID_SUSP:
            sbi_handle_susp(machine, hart, fid, a0, a1, a2, &ret_err, &ret_val, &skip_pc_advance);
            break;

        default: {
            /* Dispatch to dynamically registered custom / vendor SBI extensions */
            bool handled = false;
            uint32_t eid32 = (uint32_t)eid;
            for (size_t idx = g_custom_sbi_ext_count; idx > 0U; --idx) {
                const aerovm_sbi_ext_t *e = &g_custom_sbi_exts[idx - 1U];
                if (eid32 >= e->eid_start && eid32 <= e->eid_end) {
                    const uint64_t args[6] = { a0, a1, a2, a3, a4, a5 };
                    ret_err = e->handle(machine, hart, eid32, (uint32_t)fid, args, &ret_val, e->user);
                    handled = true;
                    break;
                }
            }
            if (!handled) {
                ret_err = AEROVM_SBI_ERR_NOT_SUPPORTED;
            }
            break;
        }
    }

    if (!skip_pc_advance) {
        aerovm_set_reg(machine, hart, 10U, (uint64_t)ret_err);
        aerovm_set_reg(machine, hart, 11U, ret_val);
        aerovm_advance_pc_after_ecall(machine, hart);
    }
    return outcome;
}
