/* Pure C platform control loop: reset init, UART16550, PLIC dispatch, CLINT/SBI/ECALL. */
#include "../include/ocriscv.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

struct ocriscv_control {
    ocriscv_machine_t *machine;
    ocriscv_plic_t *plic;
    bool owns_plic;
    ocriscv_clint_t clint;
    uint64_t uart_base;
    uint64_t plic_base;
    int64_t max_steps;
    int32_t chunk_steps;
    bool enable_uart;
    bool enable_plic;
    ocriscv_uart_tx_fn uart_tx;
    void *uart_user;
};

static void control_sync_plic_mips(ocriscv_control_t *control) {
    if (control == NULL || control->plic == NULL) return;
    uint32_t nh = ocriscv_num_harts(control->machine);
    for (uint32_t h = 0; h < nh; ++h) {
        uint64_t wanted = ocriscv_plic_pending_mip_bits(control->plic, (int)h);
        uint64_t ext_mask = OCRISCV_MIP_MEIP | OCRISCV_MIP_SEIP;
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
    c->clint.mtime = 0ULL;
    c->clint.mtimecmp = UINT64_MAX;
    c->clint.stimecmp = UINT64_MAX;
    c->clint.sbi_timer_armed = 0;
    c->clint.msip = 0;
    c->clint.ticks_per_256_insns = 256;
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
    return control != NULL ? &control->clint : NULL;
}

void ocriscv_control_reset(ocriscv_control_t *control, uint64_t entry_pc) {
    if (control == NULL) return;
    uint32_t nh = ocriscv_num_harts(control->machine);
    for (uint32_t h = 0; h < nh; ++h) {
        ocriscv_reset(control->machine, h, entry_pc);
        ocriscv_update_mip_bits(control->machine, h, 0ULL,
                                OCRISCV_MIP_MEIP | OCRISCV_MIP_SEIP);
    }
    if (control->plic != NULL) ocriscv_plic_reset(control->plic);
    control->clint.mtime = 0ULL;
    control->clint.mtimecmp = UINT64_MAX;
    control->clint.stimecmp = UINT64_MAX;
    control->clint.sbi_timer_armed = 0;
    control->clint.msip = 0;
}

static void control_emit_uart(ocriscv_control_t *c, uint8_t ch) {
    if (c->uart_tx != NULL) c->uart_tx(c->uart_user, ch);
}

static uint64_t control_read_u32(ocriscv_plic_t *plic, uint64_t off) {
    return (uint64_t)ocriscv_plic_read32(plic, off);
}

static uint64_t control_plic_read(ocriscv_plic_t *plic, uint64_t off, uint32_t width) {
    if (plic == NULL) return 0ULL;
    switch (width) {
    case 1U: return (control_read_u32(plic, off & ~3ULL) >> ((off & 3ULL) * 8ULL)) & 0xFFULL;
    case 2U: return (control_read_u32(plic, off & ~3ULL) >> ((off & 2ULL) * 8ULL)) & 0xFFFFULL;
    case 4U: return control_read_u32(plic, off) & 0xFFFFFFFFULL;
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

int ocriscv_control_run(ocriscv_control_t *control, ocriscv_control_result_t *out) {
    if (out != NULL) memset(out, 0, sizeof(*out));
    if (control == NULL || out == NULL) return -1;
    int64_t total = 0;
    for (;;) {
        if (total >= control->max_steps) {
            out->steps_executed = total;
            out->exit_code = 0;
            out->max_steps_reached = true;
            return 0;
        }
        control_sync_plic_mips(control);
        int64_t remain = control->max_steps - total;
        int32_t chunk = control->chunk_steps;
        if ((int64_t)chunk > remain) chunk = (int32_t)remain;
        ocriscv_slice_result_t res;
        int rc = ocriscv_run_slice(control->machine, 0U, chunk, &control->clint, &res);
        total += res.steps_executed;
        if (res.new_mtime > control->clint.mtime) control->clint.mtime = res.new_mtime;
        if (res.timer_valid) {
            control->clint.stimecmp = res.stimecmp;
            control->clint.sbi_timer_armed = res.sbi_timer_armed;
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
            if (control->enable_uart && control->uart_base != 0ULL &&
                addr >= control->uart_base && addr < control->uart_base + 8ULL) {
                uint64_t off = addr - control->uart_base;
                if (is_read) {
                    if (off == 5ULL) value = 0x60ULL; /* LSR: THRE | TEMT */
                    else if (off == 2ULL) value = 0x01ULL; /* IIR: none pending */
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
            } else if (addr >= 0x00100000ULL && addr < 0x00101000ULL) {
                /* SiFive test/syscon: finisher writes request platform shutdown/reset. */
                if (!is_read) {
                    uint16_t v = (uint16_t)(res.mmio_write_val & 0xFFFFULL);
                    if (v == 0x5555U) {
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
            bool trap = ocriscv_complete_mmio(control->machine, 0U, value, false, 0ULL, 0ULL);
            total++;
            if (trap) {
                out->steps_executed = total;
                out->exit_code = 3;
                out->unhandled_trap = true;
                out->trap_pc = ocriscv_get_pc(control->machine, 0U);
                return 3;
            }
            continue;
        }
        if (rc == OCRISCV_EXIT_ECALL) {
            uint64_t a0 = ocriscv_get_reg(control->machine, 0U, 10U);
            out->steps_executed = total;
            out->exit_value = a0;
            out->exit_code = (int)(a0 & 0xFFULL);
            return out->exit_code;
        }
        if (rc == OCRISCV_EXIT_SBI_ECALL) {
            uint64_t eid = ocriscv_get_reg(control->machine, 0U, 17U);
            uint64_t a0 = ocriscv_get_reg(control->machine, 0U, 10U);
            if (eid == 1ULL) {
                control_emit_uart(control, (uint8_t)(a0 & 0xFFULL));
                ocriscv_advance_pc_after_ecall(control->machine, 0U);
                total++;
                continue;
            }
            if (eid == 0ULL) {
                ocriscv_set_reg(control->machine, 0U, 10U, 0ULL);
                ocriscv_advance_pc_after_ecall(control->machine, 0U);
                total++;
                continue;
            }
            out->steps_executed = total;
            out->exit_value = a0;
            out->exit_code = (int)(a0 & 0xFFULL);
            return out->exit_code;
        }
        if (rc == OCRISCV_EXIT_WFI) {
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
        out->trap_pc = ocriscv_get_pc(control->machine, 0U);
        return 3;
    }
}
