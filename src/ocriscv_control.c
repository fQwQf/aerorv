/* Pure-C platform control loop: device bus dispatch, reset init, SBI/ECALL, WFI. */
#include "ocriscv_platform_internal.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define SBI_SUCCESS 0LL
#define SBI_ERR_FAILED -1LL
#define SBI_ERR_NOT_SUPPORTED -2LL
#define SBI_ERR_INVALID_PARAM -3LL
#define SBI_ERR_DENIED -4LL
#define SBI_ERR_INVALID_ADDRESS -5LL
#define SBI_ERR_ALREADY_AVAILABLE -6LL
#define SBI_ERR_ALREADY_STARTED -7LL
#define SBI_ERR_ALREADY_STOPPED -8LL

#define SBI_EID_LEGACY_SET_TIMER 0x00ULL
#define SBI_EID_LEGACY_CONSOLE_PUTCHAR 0x01ULL
#define SBI_EID_LEGACY_CONSOLE_GETCHAR 0x02ULL
#define SBI_EID_LEGACY_CLEAR_IPI 0x03ULL
#define SBI_EID_LEGACY_SEND_IPI 0x04ULL
#define SBI_EID_LEGACY_REMOTE_FENCE_I 0x05ULL
#define SBI_EID_LEGACY_REMOTE_SFENCE_VMA 0x06ULL
#define SBI_EID_LEGACY_REMOTE_SFENCE_VMA_ASID 0x07ULL
#define SBI_EID_LEGACY_SHUTDOWN 0x08ULL
#define SBI_EID_BASE 0x10ULL
#define SBI_EID_TIME 0x54494D45ULL
#define SBI_EID_SPI 0x00735049ULL
#define SBI_EID_RFNC 0x52464E43ULL
#define SBI_EID_HSM 0x0048534DULL
#define SBI_EID_SRST 0x53525354ULL
#define SBI_EID_DBCN 0x4442434EULL
#define SBI_EID_PMU 0x00504D55ULL
#define SBI_EID_SUSP 0x53555350ULL

#define MIP_SSIP (1ULL << 1)
#define MIP_STIP (1ULL << 5)
#define MIP_MTIP (1ULL << 7)
#define MIP_SEIP (1ULL << 9)
#define MIP_MEIP (1ULL << 11)

struct ocriscv_control {
    ocriscv_machine_t *machine;
    ocriscv_plic_t *plic;
    bool owns_plic;
    ocriscv_clint_t internal_clint;
    ocriscv_clint_t internal_harts[8];
    ocriscv_clint_t *clint;
    ocriscv_clint_dev_t *clint_dev;
    ocriscv_uart_t *uart;
    ocriscv_syscon_t *syscon;
    uint64_t uart_base;
    uint64_t plic_base;
    int64_t max_steps;
    int32_t chunk_steps;
    bool enable_uart;
    bool enable_plic;
    bool wfi_wait;
    ocriscv_uart_tx_fn uart_tx;
    void *uart_user;
};

static void control_sync_plic_mips(ocriscv_control_t *control) {
    if (control == NULL || control->plic == NULL) return;
    uint32_t nh = ocriscv_num_harts(control->machine);
    for (uint32_t h = 0; h < nh; ++h) {
        uint64_t wanted = ocriscv_plic_pending_mip_bits(control->plic, (int)h);
        uint64_t ext_mask = MIP_MEIP | MIP_SEIP;
        uint64_t set_bits = wanted & ext_mask;
        uint64_t clear_bits = (~wanted) & ext_mask;
        if (set_bits != 0ULL || clear_bits != 0ULL) {
            ocriscv_update_mip_bits(control->machine, h, set_bits, clear_bits);
        }
    }
}

ocriscv_control_t *ocriscv_control_create(ocriscv_machine_t *machine,
                                          const ocriscv_control_options_t *options) {
    if (machine == NULL || ocriscv_num_harts(machine) == 0U) return NULL;
    ocriscv_control_t *c = (ocriscv_control_t *)calloc(1U, sizeof(*c));
    if (c == NULL) return NULL;
    c->machine = machine;
    ocriscv_control_options_t def;
    memset(&def, 0, sizeof(def));
    def.uart_base = OCRISCV_CONTROL_DEFAULT_UART;
    def.plic_base = OCRISCV_PLIC_BASE_ADDR;
    def.max_steps = 100000000LL;
    def.enable_uart = true;
    def.enable_plic = true;
    const ocriscv_control_options_t *o = (options != NULL) ? options : &def;
    c->uart_base = o->uart_base;
    c->plic_base = o->plic_base != 0ULL ? o->plic_base : OCRISCV_PLIC_BASE_ADDR;
    c->max_steps = (o->max_steps > 0) ? o->max_steps : def.max_steps;
    c->chunk_steps = (o->chunk_steps > 0) ? o->chunk_steps : OCRISCV_CONTROL_DEFAULT_CHUNK;
    c->enable_uart = o->enable_uart;
    c->enable_plic = o->enable_plic;
    c->uart_tx = o->uart_tx;
    c->uart_user = o->uart_user;
    c->uart = o->external_uart;
    c->syscon = o->external_syscon;
    c->wfi_wait = o->wfi_wait;
    if (o->external_plic != NULL) {
        c->plic = o->external_plic;
        c->owns_plic = false;
    } else if (c->enable_plic) {
        c->plic = ocriscv_plic_create((int)ocriscv_num_harts(machine));
        if (c->plic == NULL) {
            free(c);
            return NULL;
        }
        c->owns_plic = true;
    }
    c->internal_clint.mtime = 0ULL;
    c->internal_clint.mtimecmp = UINT64_MAX;
    c->internal_clint.stimecmp = UINT64_MAX;
    c->internal_clint.sbi_timer_armed = 0;
    c->internal_clint.msip = 0;
    c->internal_clint.ticks_per_256_insns = 256;
    c->clint_dev = o->external_clint_dev;
    c->clint = (o->external_clint != NULL) ? o->external_clint : &c->internal_clint;
    for (uint32_t h = 0; h < 8U; ++h) {
        c->internal_harts[h].mtime = 0ULL;
        c->internal_harts[h].mtimecmp = UINT64_MAX;
        c->internal_harts[h].stimecmp = UINT64_MAX;
        c->internal_harts[h].sbi_timer_armed = 0;
        c->internal_harts[h].msip = 0;
        c->internal_harts[h].ticks_per_256_insns = 256;
    }
    return c;
}

void ocriscv_control_destroy(ocriscv_control_t *control) {
    if (control == NULL) return;
    if (control->owns_plic) ocriscv_plic_destroy(control->plic);
    free(control);
}

ocriscv_plic_t *ocriscv_control_plic(const ocriscv_control_t *control) {
    return control != NULL ? control->plic : NULL;
}

ocriscv_clint_t *ocriscv_control_clint(ocriscv_control_t *control) {
    return control != NULL ? control->clint : NULL;
}

void ocriscv_control_reset(ocriscv_control_t *control, uint64_t entry_pc) {
    if (control == NULL) return;
    uint32_t nh = ocriscv_num_harts(control->machine);
    for (uint32_t h = 0; h < nh; ++h) {
        ocriscv_reset(control->machine, h, entry_pc);
        ocriscv_update_mip_bits(control->machine, h, 0ULL, MIP_MEIP | MIP_SEIP);
    }
    ocriscv_machine_reset_devices(control->machine);
    if (control->plic != NULL) ocriscv_plic_reset(control->plic);
    if (control->clint != &control->internal_clint) {
        /* External CLINT device reset refreshed its shared params; keep pointer valid. */
    } else {
        control->internal_clint.mtime = 0ULL;
        control->internal_clint.mtimecmp = UINT64_MAX;
        control->internal_clint.stimecmp = UINT64_MAX;
        control->internal_clint.sbi_timer_armed = 0;
        control->internal_clint.msip = 0;
        for (uint32_t h = 0; h < 8U; ++h) control->internal_harts[h] = control->internal_clint;
    }
}

static void control_emit_uart(ocriscv_control_t *c, uint8_t ch) {
    if (c->uart != NULL) {
        ocriscv_uart_sbi_putchar(c->uart, ch);
    } else if (c->uart_tx != NULL) {
        c->uart_tx(c->uart_user, ch);
    }
}

static uint64_t control_plic_read(ocriscv_plic_t *plic, uint64_t off, uint32_t width) {
    if (plic == NULL) return 0ULL;
    switch (width) {
    case 1U: return ocriscv_plic_read8(plic, off);
    case 2U: return ocriscv_plic_read16(plic, off);
    case 4U: return ocriscv_plic_read32(plic, off);
    case 8U: return ocriscv_plic_read64(plic, off);
    default: return 0ULL;
    }
}
static void control_plic_write(ocriscv_plic_t *plic, uint64_t off, uint32_t width, uint64_t value) {
    if (plic == NULL) return;
    switch (width) {
    case 1U: ocriscv_plic_write8(plic, off, (uint32_t)value); break;
    case 2U: ocriscv_plic_write16(plic, off, (uint32_t)value); break;
    case 4U: ocriscv_plic_write32(plic, off, (uint32_t)value); break;
    case 8U: ocriscv_plic_write64(plic, off, value); break;
    default: break;
    }
}

static ocriscv_clint_t *control_clint_for(ocriscv_control_t *c, uint32_t hart) {
    if (!c) return NULL;
    if (c->clint_dev != NULL) {
        ocriscv_clint_t *p = ocriscv_clint_dev_hart_params(c->clint_dev, hart);
        if (p != NULL) return p;
    }
    if (hart == 0U || c->clint == &c->internal_clint || c->clint == &c->internal_harts[0]) {
        if (hart < 8U && c->clint == &c->internal_clint) return &c->internal_harts[hart];
        return c->clint;
    }
    if (c->clint == &c->internal_clint) return &c->internal_harts[hart < 8U ? hart : 0U];
    return c->clint;
}
static uint64_t control_global_mtime(ocriscv_control_t *c) {
    if (!c) return 0;
    if (c->clint_dev != NULL) return ocriscv_clint_dev_get_mtime(c->clint_dev);
    uint64_t max = c->clint ? c->clint->mtime : 0;
    for (uint32_t h = 0; h < 8U; ++h) if (c->internal_harts[h].mtime > max) max = c->internal_harts[h].mtime;
    return max;
}
static void control_sync_clint_mtime(ocriscv_control_t *c, uint64_t mtime) {
    if (!c) return;
    if (c->clint_dev != NULL) {
        ocriscv_clint_dev_set_mtime(c->clint_dev, mtime);
        return;
    }
    if (c->clint) c->clint->mtime = mtime;
    for (uint32_t h = 0; h < 8U; ++h) c->internal_harts[h].mtime = mtime;
    if (c->clint == &c->internal_harts[0]) { /* clint aliases internal_harts[0] */ }
}
static bool control_sbi_extension_supported(uint64_t eid) {
    if (eid >= SBI_EID_LEGACY_SET_TIMER && eid <= SBI_EID_LEGACY_SHUTDOWN) return true;
    return eid == SBI_EID_BASE || eid == SBI_EID_TIME || eid == SBI_EID_SPI || eid == SBI_EID_RFNC ||
           eid == SBI_EID_HSM || eid == SBI_EID_SRST || eid == SBI_EID_DBCN ||
           eid == SBI_EID_PMU || eid == SBI_EID_SUSP;
}

static int64_t control_read_guest_u64(ocriscv_control_t *c, uint64_t addr, uint64_t *out) {
    if (c == NULL || out == NULL) return SBI_ERR_INVALID_ADDRESS;
    uint8_t b[8];
    if (!ocriscv_ram_read(c->machine, addr, b, 8U)) return SBI_ERR_INVALID_ADDRESS;
    uint64_t v = 0;
    for (unsigned i = 0; i < 8; ++i) v |= (uint64_t)b[i] << (8U * i);
    *out = v;
    return SBI_SUCCESS;
}

static bool control_handle_sbi(ocriscv_control_t *c, uint32_t hart, ocriscv_control_result_t *out, bool *should_exit) {
    *should_exit = false;
    uint64_t eid = ocriscv_get_reg(c->machine, hart, 17U);
    uint64_t fid = ocriscv_get_reg(c->machine, hart, 16U);
    uint64_t a0 = ocriscv_get_reg(c->machine, hart, 10U);
    uint64_t a1 = ocriscv_get_reg(c->machine, hart, 11U);
    uint64_t a2 = ocriscv_get_reg(c->machine, hart, 12U);
    uint64_t a3 = ocriscv_get_reg(c->machine, hart, 13U);
    uint64_t a4 = ocriscv_get_reg(c->machine, hart, 14U);
    uint64_t ret0 = SBI_SUCCESS, ret1 = 0ULL;
    bool advance = true;
    ocriscv_clint_t *clint = control_clint_for(c, hart);
    if (eid == SBI_EID_LEGACY_SET_TIMER) {
        if (clint) { clint->stimecmp = a0; clint->sbi_timer_armed = 1; }
        ret0 = SBI_SUCCESS;
    } else if (eid == SBI_EID_LEGACY_CONSOLE_PUTCHAR) {
        control_emit_uart(c, (uint8_t)(a0 & 0xFFULL));
        ret0 = SBI_SUCCESS;
    } else if (eid == SBI_EID_LEGACY_CONSOLE_GETCHAR) {
        int ch = c->uart != NULL ? ocriscv_uart_sbi_getchar(c->uart) : -1;
        if (c->uart == NULL && ch == -1) ch = -1;
        ret0 = (uint64_t)(int64_t)ch;
    } else if (eid == SBI_EID_LEGACY_CLEAR_IPI) {
        ocriscv_update_mip_bits(c->machine, hart, 0ULL, MIP_SSIP);
        ret0 = SBI_SUCCESS;
    } else if (eid == SBI_EID_LEGACY_SEND_IPI) {
        uint64_t mask = 0;
        if (a0 != 0) (void)control_read_guest_u64(c, a0, &mask);
        else mask = ~0ULL;
        for (uint32_t h = 0; h < ocriscv_num_harts(c->machine); ++h)
            if (h < 64U && ((mask >> h) & 1ULL)) ocriscv_update_mip_bits(c->machine, h, MIP_SSIP, 0ULL);
        ret0 = SBI_SUCCESS;
    } else if (eid == SBI_EID_LEGACY_REMOTE_FENCE_I || eid == SBI_EID_LEGACY_REMOTE_SFENCE_VMA ||
               eid == SBI_EID_LEGACY_REMOTE_SFENCE_VMA_ASID) {
        uint32_t nh = ocriscv_num_harts(c->machine);
        for (uint32_t h = 0; h < nh; ++h) {
            if (eid == SBI_EID_LEGACY_REMOTE_FENCE_I) ocriscv_flush_jit(c->machine, h);
            ocriscv_flush_tlb(c->machine, h);
        }
        ret0 = SBI_SUCCESS;
    } else if (eid == SBI_EID_LEGACY_SHUTDOWN) {
        ret0 = SBI_SUCCESS;
        out->exit_code = 0;
        out->exit_value = 0;
        *should_exit = true;
    } else if (eid == SBI_EID_BASE) {
        if (fid == 0) ret1 = 0x02000000ULL;
        else if (fid == 1) ret1 = 0x4F435256ULL;
        else if (fid == 2) ret1 = 0x00010000ULL;
        else if (fid == 3) ret1 = control_sbi_extension_supported(a0) ? 1ULL : 0ULL;
        else if (fid == 4 || fid == 5 || fid == 6) ret1 = 0ULL;
        else ret0 = (uint64_t)SBI_ERR_NOT_SUPPORTED;
    } else if (eid == SBI_EID_TIME) {
        if (fid == 0) {
            if (clint) { clint->stimecmp = a0; clint->sbi_timer_armed = 1; }
            ret0 = SBI_SUCCESS;
            ret1 = 0;
        } else ret0 = (uint64_t)SBI_ERR_NOT_SUPPORTED;
    } else if (eid == SBI_EID_SPI) {
        if (fid == 0) {
            uint32_t nh = ocriscv_num_harts(c->machine);
            if (a1 != 0 && a1 != (uint64_t)-1LL && a1 >= nh) {
                ret0 = (uint64_t)SBI_ERR_INVALID_PARAM;
            } else {
                if (a1 == (uint64_t)-1LL) {
                    for (uint32_t h = 0; h < nh; ++h) ocriscv_update_mip_bits(c->machine, h, MIP_SSIP, 0ULL);
                } else {
                    for (uint32_t h = 0; h < nh; ++h) {
                        if (h < a1) continue;
                        uint64_t bit = (uint64_t)h - a1;
                        if (bit < 64ULL && ((a0 >> bit) & 1ULL)) {
                            ocriscv_update_mip_bits(c->machine, h, MIP_SSIP, 0ULL);
                        }
                    }
                }
                ret0 = SBI_SUCCESS;
            }
        } else ret0 = (uint64_t)SBI_ERR_NOT_SUPPORTED;
    } else if (eid == SBI_EID_RFNC) {
        if (fid > 6) ret0 = (uint64_t)SBI_ERR_NOT_SUPPORTED;
        else {
            uint32_t nh = ocriscv_num_harts(c->machine);
            if (a1 != 0 && a1 != (uint64_t)-1LL && a1 >= nh) ret0 = (uint64_t)SBI_ERR_INVALID_PARAM;
            else {
                for (uint32_t h = 0; h < nh; ++h) {
                    bool sel = (a1 == (uint64_t)-1LL);
                    if (!sel) {
                        uint64_t bit = (uint64_t)h - a1;
                        sel = (bit < 64ULL && ((a0 >> bit) & 1ULL));
                    }
                    if (sel) {
                        if (fid == 0) ocriscv_flush_jit(c->machine, h);
                        ocriscv_flush_tlb(c->machine, h);
                    }
                }
                ret0 = SBI_SUCCESS;
            }
        }
    } else if (eid == SBI_EID_HSM) {
        if (fid == 0) {
            uint32_t target = (uint32_t)a0;
            if (a1 == 0 || (a1 & 3ULL) != 0ULL) ret0 = (uint64_t)SBI_ERR_INVALID_ADDRESS;
            else if (a0 >= ocriscv_num_harts(c->machine)) ret0 = (uint64_t)SBI_ERR_INVALID_PARAM;
            else if (ocriscv_get_hart_state(c->machine, target) == 2 || ocriscv_get_hart_state(c->machine, target) == 3)
                ret0 = (uint64_t)SBI_ERR_ALREADY_AVAILABLE;
            else {
                ocriscv_boot_supervisor(c->machine, target, a1, 0ULL);
                ocriscv_set_reg(c->machine, target, 10U, (uint64_t)target);
                ocriscv_set_reg(c->machine, target, 11U, a2);
                ocriscv_update_mip_bits(c->machine, target, 0ULL, MIP_SSIP | MIP_STIP | MIP_SEIP);
                ocriscv_set_hart_state(c->machine, target, 2);
                ret0 = SBI_SUCCESS;
            }
        } else if (fid == 1) {
            ret0 = SBI_SUCCESS;
            ocriscv_set_hart_state(c->machine, hart, 1);
            bool any_started = false;
            for (uint32_t h = 0; h < ocriscv_num_harts(c->machine); ++h)
                if (ocriscv_get_hart_state(c->machine, h) == 2) any_started = true;
            if (!any_started) {
                out->exit_code = 0;
                out->exit_value = 0;
                *should_exit = true;
            }
        } else if (fid == 2) {
            if (a0 >= ocriscv_num_harts(c->machine)) ret0 = (uint64_t)SBI_ERR_INVALID_PARAM;
            else {
                int st = ocriscv_get_hart_state(c->machine, (uint32_t)a0);
                ret0 = SBI_SUCCESS;
                ret1 = (st == 2) ? 0ULL : 1ULL;
            }
        } else if (fid == 3) {
            ret0 = (uint64_t)SBI_ERR_NOT_SUPPORTED;
        } else ret0 = (uint64_t)SBI_ERR_NOT_SUPPORTED;
    } else if (eid == SBI_EID_SRST) {
        if (fid != 0) ret0 = (uint64_t)SBI_ERR_NOT_SUPPORTED;
        else if (a1 != 0 && a1 != 1) ret0 = (uint64_t)SBI_ERR_INVALID_PARAM;
        else if (a0 == 0) {
            ret0 = SBI_SUCCESS;
            out->exit_code = 0;
            out->exit_value = 0;
            *should_exit = true;
        } else if (a0 == 1 || a0 == 2) {
            ret0 = SBI_SUCCESS;
            out->exit_code = 0;
            out->exit_value = a0;
            out->reboot = true;
            *should_exit = true;
        } else ret0 = (uint64_t)SBI_ERR_INVALID_PARAM;
    } else if (eid == SBI_EID_DBCN) {
        if (fid != 0) ret0 = (uint64_t)SBI_ERR_NOT_SUPPORTED;
        else {
            uint64_t n = a0;
            uint64_t base = a1 | (a2 << 32);
            uint64_t written = 0;
            while (written < n) {
                uint8_t buf[512];
                size_t chunk = (size_t)((n - written) > sizeof(buf) ? sizeof(buf) : (n - written));
                if (!ocriscv_ram_read(c->machine, base + written, buf, chunk)) {
                    if (written == 0) { ret0 = (uint64_t)SBI_ERR_INVALID_ADDRESS; ret1 = 0; }
                    break;
                }
                for (size_t i = 0; i < chunk; ++i) control_emit_uart(c, buf[i]);
                written += chunk;
            }
            if (ret0 == SBI_SUCCESS) { ret1 = written; }
        }
    } else if (eid == SBI_EID_PMU) {
        if (fid == 0) { ret0 = SBI_SUCCESS; ret1 = 11; }
        else if (fid == 1) {
            if (a0 >= 11) ret0 = (uint64_t)SBI_ERR_INVALID_PARAM;
            else {
                ret0 = SBI_SUCCESS;
                if (a0 == 0) ret1 = 0xC00ULL | (63ULL << 12);
                else if (a0 == 1) ret1 = 0xC01ULL | (63ULL << 12);
                else if (a0 == 2) ret1 = 0xC02ULL | (63ULL << 12);
                else ret1 = (63ULL << 12) | (1ULL << 63);
            }
        } else if (fid == 5 || fid == 6) { ret0 = SBI_SUCCESS; ret1 = 0; }
        else ret0 = (uint64_t)SBI_ERR_NOT_SUPPORTED;
    } else if (eid == SBI_EID_SUSP) {
        ret0 = (uint64_t)SBI_ERR_NOT_SUPPORTED;
    } else {
        ret0 = (uint64_t)SBI_ERR_NOT_SUPPORTED;
    }
    if (*should_exit) return true;
    ocriscv_set_reg(c->machine, hart, 10U, ret0);
    ocriscv_set_reg(c->machine, hart, 11U, ret1);
    if (advance) ocriscv_advance_pc_after_ecall(c->machine, hart);
    return false;
}

int ocriscv_control_run(ocriscv_control_t *control, ocriscv_control_result_t *out) {
    if (out != NULL) memset(out, 0, sizeof(*out));
    if (control == NULL || out == NULL) return -1;
    uint32_t nh = ocriscv_num_harts(control->machine);
    if (nh > 8U) nh = 8U;
    bool hart_wfi[8];
    memset(hart_wfi, 0, sizeof(hart_wfi));
    int64_t total = 0;
    uint32_t next_hart = 0;
    for (;;) {
        if (total >= control->max_steps) {
            out->steps_executed = total;
            out->exit_code = 0;
            out->max_steps_reached = true;
            return 0;
        }
        ocriscv_machine_tick_devices(control->machine, ocriscv_host_monotonic_ns());
        if (control->syscon != NULL) {
            int act = ocriscv_syscon_requested_action(control->syscon);
            if (act != OCRISCV_SYSCON_ACTION_NONE) {
                out->steps_executed = total;
                out->exit_code = 0;
                out->exit_value = (uint64_t)act;
                out->reboot = (act == OCRISCV_SYSCON_ACTION_REBOOT);
                return 0;
            }
        }
        control_sync_plic_mips(control);
        /* Pick next runnable hart (round-robin, WFI-aware). */
        uint32_t active = 0;
        for (uint32_t h = 0; h < nh; ++h) if (ocriscv_get_hart_state(control->machine, h) == 2) active++;
        uint32_t hart = nh;
        uint64_t now = control_global_mtime(control);
        for (uint32_t tries = 0; tries < nh; ++tries) {
            uint32_t h = (next_hart + tries) % nh;
            if (ocriscv_get_hart_state(control->machine, h) != 2) continue;
            if (hart_wfi[h]) {
                uint64_t pending = ocriscv_get_mip(control->machine, h) & (MIP_SSIP | MIP_STIP | MIP_MTIP | MIP_MEIP | MIP_SEIP);
                if (pending == 0) {
                    ocriscv_clint_t *hc = control_clint_for(control, h);
                    if (hc) {
                        if (hc->mtimecmp != UINT64_MAX && hc->mtimecmp <= now) pending = 1;
                        if (hc->sbi_timer_armed && hc->stimecmp != UINT64_MAX && hc->stimecmp <= now) pending = 1;
                    }
                }
                if (pending == 0) continue;
                hart_wfi[h] = false;
            }
            hart = h; next_hart = (h + 1U) % nh; break;
        }
        if (hart >= nh) {
            /* No runnable hart: stop if all harts are stopped; otherwise handle WFI/timers. */
            if (active == 0) {
                out->steps_executed = total;
                out->exit_code = 0;
                out->exit_value = 0;
                return 0;
            }
            bool any_waiting = false;
            uint64_t next = UINT64_MAX;
            for (uint32_t h = 0; h < nh; ++h) {
                if (ocriscv_get_hart_state(control->machine, h) != 2) continue;
                if (hart_wfi[h]) any_waiting = true;
                ocriscv_clint_t *hc = control_clint_for(control, h);
                if (hc) {
                    if (hc->mtimecmp > now && hc->mtimecmp < next) next = hc->mtimecmp;
                    if (hc->sbi_timer_armed && hc->stimecmp > now && hc->stimecmp < next) next = hc->stimecmp;
                }
            }
            if (!control->wfi_wait || !any_waiting) {
                out->steps_executed = total;
                out->exit_code = 0;
                out->wfi = true;
                return 0;
            }
            if (next != UINT64_MAX) {
                control_sync_clint_mtime(control, next);
                continue;
            }
            /* Wake via external IRQ or report wfi. */
            out->steps_executed = total;
            out->exit_code = 0;
            out->wfi = true;
            return 0;
        }
        int64_t remain = control->max_steps - total;
        int32_t chunk = control->chunk_steps;
        if (active > 1 && chunk > 256) chunk /= (int32_t)active;
        if (chunk < 256 && control->chunk_steps >= 256) chunk = 256;
        if ((int64_t)chunk > remain) chunk = (int32_t)remain;
        ocriscv_clint_t *hc = control_clint_for(control, hart);
        if (hc != NULL) hc->mtime = now;
        ocriscv_slice_result_t res;
        int rc = ocriscv_run_slice(control->machine, hart, chunk, hc, &res);
        total += res.steps_executed;
        if (res.new_mtime > now) control_sync_clint_mtime(control, res.new_mtime);
        if (res.timer_valid && hc != NULL) {
            hc->stimecmp = res.stimecmp;
            hc->sbi_timer_armed = res.sbi_timer_armed;
        }
        if (rc == OCRISCV_EXIT_BUDGET) {
            if (res.steps_executed <= 0) {
                out->steps_executed = total;
                out->exit_code = 3;
                return 3;
            }
            continue;
        }
        if (rc == OCRISCV_EXIT_MMIO_READ || rc == OCRISCV_EXIT_MMIO_WRITE) {
            bool is_read = (rc == OCRISCV_EXIT_MMIO_READ);
            uint64_t value = 0ULL;
            bool handled = false;
            uint64_t addr = res.mmio_phys_addr;
            uint32_t width = res.mmio_width;
            if (is_read) {
                if (ocriscv_machine_mmio_read(control->machine, addr, width, &value)) handled = true;
            } else {
                if (ocriscv_machine_mmio_write(control->machine, addr, width, res.mmio_write_val)) handled = true;
            }
            if (handled) {
                control_sync_plic_mips(control);
                if (control->syscon != NULL) {
                    int act = ocriscv_syscon_requested_action(control->syscon);
                    if (act != OCRISCV_SYSCON_ACTION_NONE) {
                        bool trap = ocriscv_complete_mmio(control->machine, hart, value, false, 0ULL, 0ULL);
                        total++;
                        (void)trap;
                        out->steps_executed = total;
                        out->exit_code = 0;
                        out->exit_value = (uint64_t)act;
                        out->reboot = (act == OCRISCV_SYSCON_ACTION_REBOOT);
                        return 0;
                    }
                }
            } else if (control->enable_uart && control->uart_base != 0ULL &&
                       addr >= control->uart_base && addr < control->uart_base + 8ULL) {
                uint64_t off = addr - control->uart_base;
                if (is_read) {
                    if (off == 5ULL) value = 0x60ULL;
                    else if (off == 2ULL) value = 0x01ULL;
                    else value = 0ULL;
                } else if (off == 0ULL) {
                    control_emit_uart(control, (uint8_t)(res.mmio_write_val & 0xFFULL));
                }
                handled = true;
            } else if (control->enable_plic && control->plic != NULL &&
                       addr >= control->plic_base && addr < control->plic_base + OCRISCV_PLIC_SIZE) {
                uint64_t off = addr - control->plic_base;
                if (is_read) value = control_plic_read(control->plic, off, width);
                else control_plic_write(control->plic, off, width, res.mmio_write_val);
                handled = true;
                control_sync_plic_mips(control);
            } else if (addr >= OCRISCV_SYSCON_BASE_ADDR && addr < OCRISCV_SYSCON_BASE_ADDR + OCRISCV_SYSCON_SIZE) {
                if (!is_read) {
                    uint16_t v = (uint16_t)(res.mmio_write_val & 0xFFFFULL);
                    if (v == 0x5555U || v == 0x3333U) {
                        out->steps_executed = total;
                        out->exit_code = 0;
                        out->exit_value = v;
                        return 0;
                    }
                    value = 0ULL;
                }
                handled = true;
            }
            if (!handled) {
                out->steps_executed = total;
                out->exit_code = 3;
                out->unhandled_mmio = true;
                out->trap_tval = addr;
                return 3;
            }
            bool trap = ocriscv_complete_mmio(control->machine, hart, value, false, 0ULL, 0ULL);
            total++;
            if (trap) {
                out->steps_executed = total;
                out->exit_code = 3;
                out->unhandled_trap = true;
                out->trap_pc = ocriscv_get_pc(control->machine, hart);
                return 3;
            }
            continue;
        }
        if (rc == OCRISCV_EXIT_ECALL) {
            uint64_t a0 = ocriscv_get_reg(control->machine, hart, 10U);
            out->steps_executed = total;
            out->exit_value = a0;
            out->exit_code = (int)(a0 & 0xFFULL);
            return out->exit_code;
        }
        if (rc == OCRISCV_EXIT_SBI_ECALL) {
            bool should_exit = false;
            (void)control_handle_sbi(control, hart, out, &should_exit);
            total++;
            if (should_exit) {
                out->steps_executed = total;
                return out->exit_code;
            }
            continue;
        }
        if (rc == OCRISCV_EXIT_WFI) {
            if (!control->wfi_wait) {
                if (nh > 1) { hart_wfi[hart] = true; continue; }
                out->steps_executed = total;
                out->exit_code = 0;
                out->wfi = true;
                return 0;
            }
            control_sync_plic_mips(control);
            uint64_t pending = ocriscv_get_mip(control->machine, hart) & (MIP_SSIP | MIP_STIP | MIP_MTIP | MIP_MEIP | MIP_SEIP);
            if (pending != 0ULL) continue;
            if (nh > 1) { hart_wfi[hart] = true; continue; }
            uint64_t next = UINT64_MAX;
            if (hc) {
                if (hc->mtimecmp > now && hc->mtimecmp < next) next = hc->mtimecmp;
                if (hc->sbi_timer_armed && hc->stimecmp > now && hc->stimecmp < next) next = hc->stimecmp;
            }
            if (next > now && next != UINT64_MAX) {
                control_sync_clint_mtime(control, next);
                continue;
            }
            out->steps_executed = total;
            out->exit_code = 0;
            out->wfi = true;
            return 0;
        }
        out->steps_executed = total;
        out->exit_code = 3;
        out->unhandled_trap = true;
        out->trap_cause = res.trap_cause;
        out->trap_tval = res.trap_tval;
        out->trap_pc = ocriscv_get_pc(control->machine, hart);
        return 3;
    }
}
