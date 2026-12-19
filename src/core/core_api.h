#ifndef OCRISCV_CORE_API_H
#define OCRISCV_CORE_API_H

/* ============================================================================
 * Public pure-C core API (native/include/ocriscv.h) — shared by libocriscv
 * and the standalone ocriscv-cli; no JNI/JVM types cross this boundary.
 * ========================================================================== */

void ocriscv_platform_machine_cleanup(ocriscv_machine_t *machine);

void *ocriscv_machine_get_platform_bus(const ocriscv_machine_t *machine) {
    return machine != NULL ? machine->platform_bus : NULL;
}

void ocriscv_machine_set_platform_bus(ocriscv_machine_t *machine, void *bus) {
    if (machine != NULL) machine->platform_bus = bus;
}

static rv64_cpu_t *ocriscv_hart_ptr(ocriscv_machine_t *machine, uint32_t hart) {
    if (machine == NULL || machine->m == NULL || hart >= machine->m->num_harts) {
        return NULL;
    }
    return machine->m->harts[hart];
}

static const rv64_cpu_t *ocriscv_hart_ptr_const(const ocriscv_machine_t *machine, uint32_t hart) {
    if (machine == NULL || machine->m == NULL || hart >= machine->m->num_harts) {
        return NULL;
    }
    return machine->m->harts[hart];
}

static bool sbi_v3_snapshot_save(void *user, uint8_t **out_data, size_t *out_len);
static bool sbi_v3_snapshot_load(void *user, const uint8_t *data, size_t len);

ocriscv_machine_t *ocriscv_create(uint64_t ram_base, uint64_t ram_size, uint32_t num_harts) {
    if (ram_size > RV_MAX_NATIVE_RAM_BYTES) {
        return NULL;
    }
    if (num_harts < 1U) {
        num_harts = 1U;
    }
    if (num_harts > RV_MAX_HARTS) {
        num_harts = RV_MAX_HARTS;
    }
    rv64_machine_t *m = create_machine(ram_base, ram_size, num_harts);
    if (m == NULL) {
        return NULL;
    }
    ocriscv_machine_t *handle = (ocriscv_machine_t *)calloc(1U, sizeof(ocriscv_machine_t));
    if (handle == NULL) {
        destroy_machine(m);
        return NULL;
    }
    handle->m = m;
    m->public_handle = handle;
    m->sbi_impl_id = OCRISCV_SBI_IMPL_ID_DEFAULT;
    m->sbi_impl_version = OCRISCV_SBI_IMPL_VERSION_3_0;
    (void)ocriscv_snapshot_register(handle, "sbi_v3", handle, sbi_v3_snapshot_save, sbi_v3_snapshot_load);
    return handle;
}

void ocriscv_destroy(ocriscv_machine_t *machine) {
    if (machine == NULL) {
        return;
    }
    ocriscv_snap_codec_t *sc = machine->snap_codecs;
    while (sc != NULL) {
        ocriscv_snap_codec_t *next = sc->next;
        free(sc->name);
        free(sc);
        sc = next;
    }
    machine->snap_codecs = NULL;
    ocriscv_platform_machine_cleanup(machine);
    destroy_machine(machine->m);
    machine->m = NULL;
    free(machine);
}

uint32_t ocriscv_num_harts(const ocriscv_machine_t *machine) {
    return (machine != NULL && machine->m != NULL) ? machine->m->num_harts : 0U;
}

void ocriscv_reset(ocriscv_machine_t *machine, uint32_t hart, uint64_t entry_pc) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) {
        return;
    }
    cpu_reset(ctx, entry_pc);
}

bool ocriscv_ram_read(const ocriscv_machine_t *machine, uint64_t phys_addr, void *dst, size_t len) {
    if (machine == NULL || machine->m == NULL || (len > 0U && dst == NULL)) {
        return false;
    }
    rv64_machine_t *m = machine->m;
    if (len == 0U) {
        return ram_in_bounds_m(m, phys_addr, 0ULL) || len == 0U;
    }
    if (!ram_in_bounds_m(m, phys_addr, (uint64_t)len)) {
        const rv64_aux_mem_slot_t *asl = aux_mem_find_const_m(m, phys_addr, (uint64_t)len);
        if (asl == NULL) {
            return false;
        }
        memcpy(dst, asl->data + (phys_addr - asl->base), len);
        return true;
    }
    uint8_t *out = (uint8_t *)dst;
    uint64_t cur = phys_addr - m->ram_base;
    size_t remaining = len;
    while (remaining > 0U) {
        uint32_t page_idx = (uint32_t)(cur >> RV_RAM_PAGE_SHIFT);
        uint32_t page_off = (uint32_t)(cur & RV_RAM_PAGE_MASK);
        size_t chunk = (size_t)RV_RAM_PAGE_SIZE - page_off;
        if (chunk > remaining) chunk = remaining;
        const uint8_t *page = __atomic_load_n(&m->pages[page_idx], __ATOMIC_ACQUIRE);
        if (page != NULL) {
            memcpy(out, page + page_off, chunk);
        } else {
            memset(out, 0, chunk);
        }
        out += chunk;
        cur += chunk;
        remaining -= chunk;
    }
    return true;
}

bool ocriscv_ram_write(ocriscv_machine_t *machine, uint64_t phys_addr, const void *src, size_t len) {
    if (machine == NULL || machine->m == NULL || (len > 0U && src == NULL)) {
        return false;
    }
    rv64_machine_t *m = machine->m;
    if (len == 0U) {
        return ram_in_bounds_m(m, phys_addr, 0ULL) || aux_mem_find_const_m(m, phys_addr, 0ULL) != NULL;
    }
    if (!ram_in_bounds_m(m, phys_addr, (uint64_t)len)) {
        rv64_aux_mem_slot_t *asl = aux_mem_find_m(m, phys_addr, (uint64_t)len);
        if (asl == NULL) {
            return false;
        }
        memcpy(asl->data + (phys_addr - asl->base), src, len);
        aux_mem_flush_jit_m(m, asl);
        return true;
    }
    rv64_cpu_t *single_ctx = (m->num_harts == 1U) ? m->harts[0] : NULL;
    const uint8_t *in = (const uint8_t *)src;
    uint64_t cur = phys_addr - m->ram_base;
    size_t remaining = len;
    while (remaining > 0U) {
        uint32_t page_idx = (uint32_t)(cur >> RV_RAM_PAGE_SHIFT);
        uint32_t page_off = (uint32_t)(cur & RV_RAM_PAGE_MASK);
        size_t chunk = (size_t)RV_RAM_PAGE_SIZE - page_off;
        if (chunk > remaining) chunk = remaining;
        uint8_t *page = ram_get_or_alloc_page_m(m, single_ctx, page_idx);
        if (page == NULL) {
            return false;
        }
        memcpy(page + page_off, in, chunk);
        in += chunk;
        cur += chunk;
        remaining -= chunk;
    }
    uint64_t off = phys_addr - m->ram_base;
    size_t left = len;
    while (left > 0U) {
        uint32_t chunk = (left > (size_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)left;
        rv64_jit_smc_write_range_machine(m, off, chunk);
        off += chunk;
        left -= chunk;
    }
    return true;
}

bool ocriscv_ram_zero(ocriscv_machine_t *machine, uint64_t phys_addr, size_t len) {
    if (machine == NULL || machine->m == NULL) {
        return false;
    }
    rv64_machine_t *m = machine->m;
    if (len == 0U) {
        return ram_in_bounds_m(m, phys_addr, 0ULL) || aux_mem_find_const_m(m, phys_addr, 0ULL) != NULL;
    }
    if (!ram_in_bounds_m(m, phys_addr, (uint64_t)len)) {
        rv64_aux_mem_slot_t *asl = aux_mem_find_m(m, phys_addr, (uint64_t)len);
        if (asl == NULL) {
            return false;
        }
        memset(asl->data + (phys_addr - asl->base), 0, len);
        aux_mem_flush_jit_m(m, asl);
        return true;
    }
    rv64_cpu_t *single_ctx = (m->num_harts == 1U) ? m->harts[0] : NULL;
    uint64_t cur = phys_addr - m->ram_base;
    size_t remaining = len;
    while (remaining > 0U) {
        uint32_t page_idx = (uint32_t)(cur >> RV_RAM_PAGE_SHIFT);
        uint32_t page_off = (uint32_t)(cur & RV_RAM_PAGE_MASK);
        size_t chunk = (size_t)RV_RAM_PAGE_SIZE - page_off;
        if (chunk > remaining) chunk = remaining;
        uint8_t *page = ram_get_or_alloc_page_m(m, single_ctx, page_idx);
        if (page == NULL) {
            return false;
        }
        memset(page + page_off, 0, chunk);
        cur += chunk;
        remaining -= chunk;
    }
    rv64_jit_smc_write_range_machine(m, phys_addr - m->ram_base,
                                     (uint32_t)((len > (size_t)UINT32_MAX) ? UINT32_MAX : len));
    return true;
}

uint64_t ocriscv_get_reg(const ocriscv_machine_t *machine, uint32_t hart, uint32_t index) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    if (ctx == NULL || index >= 32U) {
        return 0ULL;
    }
    return (index == 0U) ? 0ULL : ctx->regs[index];
}

void ocriscv_set_reg(ocriscv_machine_t *machine, uint32_t hart, uint32_t index, uint64_t value) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL || index == 0U || index >= 32U) {
        return;
    }
    ctx->regs[index] = value;
}

uint64_t ocriscv_get_pc(const ocriscv_machine_t *machine, uint32_t hart) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    return (ctx != NULL) ? ctx->pc : 0ULL;
}

void ocriscv_set_pc(ocriscv_machine_t *machine, uint32_t hart, uint64_t pc) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx != NULL) {
        ctx->pc = pc;
    }
}

void ocriscv_set_privilege(ocriscv_machine_t *machine, uint32_t hart, int privilege) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx != NULL && (privilege == RV_PRIV_U || privilege == RV_PRIV_S || privilege == RV_PRIV_M)) {
        ctx->privilege = (int32_t)privilege;
    }
}

void ocriscv_set_jit_enabled(ocriscv_machine_t *machine, bool enabled) {
    if (machine == NULL || machine->m == NULL) {
        return;
    }
    for (uint32_t h = 0U; h < machine->m->num_harts; ++h) {
        if (machine->m->harts[h] != NULL) {
            machine->m->harts[h]->jit_enabled = enabled ? 1 : 0;
        }
    }
}

bool ocriscv_is_jit_active(const ocriscv_machine_t *machine, uint32_t hart) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    return ctx != NULL && ctx->jit != NULL;
}

int32_t ocriscv_jit_compiled_blocks(const ocriscv_machine_t *machine, uint32_t hart) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    return (ctx != NULL) ? rv64_jit_compiled_blocks(ctx) : 0;
}

uint64_t ocriscv_jit_exec_steps(const ocriscv_machine_t *machine, uint32_t hart) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    return (ctx != NULL) ? ctx->jit_exec_steps : 0ULL;
}

int ocriscv_run_slice(ocriscv_machine_t *machine, uint32_t hart, int32_t max_steps,
                      const ocriscv_clint_t *clint, ocriscv_slice_result_t *out) {
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) {
        return OCRISCV_EXIT_BUDGET;
    }
    int64_t cparams[6];
    const int64_t *cp = NULL;
    if (clint != NULL) {
        cparams[0] = (int64_t)clint->mtime;
        cparams[1] = (int64_t)clint->mtimecmp;
        cparams[2] = (int64_t)clint->stimecmp;
        cparams[3] = clint->sbi_timer_armed ? 1 : 0;
        cparams[4] = (int64_t)(clint->msip & 1);
        cparams[5] = (clint->ticks_per_256_insns < 0) ? -1 : clint->ticks_per_256_insns;
        cp = cparams;
    }
    int64_t raw[14];
    int32_t rc = run_hart_slice_core_raw(ctx, max_steps, cp, raw);
    if (out != NULL) {
        out->exit_code = (int)rc;
        out->steps_executed = (int64_t)raw[1];
        out->trap_cause = (uint64_t)raw[2];
        out->trap_tval = (uint64_t)raw[3];
        out->mmio_phys_addr = (uint64_t)raw[4];
        out->mmio_width = (uint32_t)raw[5];
        out->mmio_write_val = (uint64_t)raw[6];
        out->new_mtime = (uint64_t)raw[7];
        out->mip = (uint64_t)raw[8];
        out->timer_valid = (int)raw[9];
        out->stimecmp = (uint64_t)raw[10];
        out->sbi_timer_armed = (int)raw[11];
        out->fast_uart_tx = (int)raw[12];
        out->state_dirty = (uint64_t)raw[13];
    }
    return (int)rc;
}

bool ocriscv_complete_mmio(ocriscv_machine_t *machine, uint32_t hart, uint64_t read_value,
                           bool fault, uint64_t fault_cause, uint64_t fault_tval) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) {
        return false;
    }
    return complete_mmio_core(ctx, read_value, fault, fault_cause, fault_tval, false);
}

void ocriscv_advance_pc_after_ecall(ocriscv_machine_t *machine, uint32_t hart) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) {
        return;
    }
    ctx->pc += (uint64_t)(uint32_t)ctx->pending_ecall_len;
    ctx->mcycle++;
    ctx->minstret++;
    ctx->clint_insn_accum++;
}

void ocriscv_set_mip(ocriscv_machine_t *machine, uint32_t hart, uint64_t mip) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx != NULL) {
        __atomic_store_n(&ctx->mip, mip, __ATOMIC_RELEASE);
    }
}

void ocriscv_update_mip_bits(ocriscv_machine_t *machine, uint32_t hart,
                             uint64_t set_bits, uint64_t clear_bits) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) {
        return;
    }
    rv64_mip_update_atomic(ctx, set_bits, clear_bits);
    if (set_bits != 0ULL && ctx->num_harts > 1U) {
        __atomic_fetch_or(&ctx->async_exit_flags, RV_EXIT_FLAG_IRQ, __ATOMIC_SEQ_CST);
    }
}

uint64_t ocriscv_get_mip(const ocriscv_machine_t *machine, uint32_t hart) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    return (ctx != NULL) ? rv64_mip_load_atomic(ctx) : 0ULL;
}

uint64_t ocriscv_ram_base(const ocriscv_machine_t *machine) {
    return (machine != NULL && machine->m != NULL) ? machine->m->ram_base : 0ULL;
}
uint64_t ocriscv_ram_size(const ocriscv_machine_t *machine) {
    return (machine != NULL && machine->m != NULL) ? machine->m->ram_size : 0ULL;
}
void ocriscv_ram_clear(ocriscv_machine_t *machine) {
    if (machine == NULL || machine->m == NULL) return;
    ram_clear_m(machine->m);
    for (uint32_t h = 0; h < machine->m->num_harts; ++h) {
        if (machine->m->harts[h] != NULL) {
            rv64_cpu_t *ctx = machine->m->harts[h];
            rv64_softmmu_flush_all(ctx);
        }
    }
}

/* Pure-C PFlash mirror hooks shared by the standalone PFlash device and JNI. */
bool ocriscv_machine_pflash_configure(ocriscv_machine_t *machine, int slot, uint64_t base,
                                      uint64_t size, const uint8_t *fill_per_64k) {
    if (machine == NULL || machine->m == NULL || slot < 0 || slot >= (int)RV_MAX_PFLASH_SLOTS) return false;
    rv64_machine_t *m = machine->m;
    uint32_t s = (uint32_t)slot;
    pflash_destroy_slot_m(m, s);
    if (size == 0ULL) return true;
    uint64_t ubase = base, usize = size;
    if (usize > RV_PFLASH_MAX_BYTES || (usize & RV_PFLASH_CHUNK_MASK) != 0ULL ||
        (ubase & 0xFFFULL) != 0ULL || ubase > UINT64_MAX - usize) return false;
    uint32_t num_chunks = (uint32_t)(usize >> RV_PFLASH_CHUNK_SHIFT);
    if (num_chunks == 0U) return false;
    uint8_t **chunks = (uint8_t **)calloc(num_chunks, sizeof(uint8_t *));
    uint8_t *fills = (uint8_t *)malloc(num_chunks);
    if (chunks == NULL || fills == NULL) { free(chunks); free(fills); return false; }
    memset(fills, 0xFF, num_chunks);
    if (fill_per_64k != NULL) {
        for (uint32_t i = 0U; i < num_chunks; ++i) fills[i] = fill_per_64k[i];
    }
    for (uint32_t i = 0U; i < num_chunks; ++i) {
        uint8_t fb = fills[i];
        if (fb != 0x00U && fb != 0xFFU) {
            uint8_t *ch = (uint8_t *)malloc(RV_PFLASH_CHUNK_SIZE);
            if (ch == NULL) {
                for (uint32_t k = 0U; k < i; ++k) free(chunks[k]);
                free(chunks); free(fills); return false;
            }
            memset(ch, fb, RV_PFLASH_CHUNK_SIZE);
            chunks[i] = ch;
        }
    }
    rv64_pflash_slot_t *pf = &m->pflash[s];
    pf->base = ubase; pf->size = usize; pf->chunks_64k = chunks; pf->default_fill = fills;
    pf->num_chunks = num_chunks; pf->array_mode = 1U; pf->has_jit_tb = 0U;
    machine_flush_softmmu_all_harts(m);
    return true;
}
void ocriscv_machine_pflash_set_array(ocriscv_machine_t *machine, int slot, bool array_mode) {
    if (machine == NULL || machine->m == NULL || slot < 0 || slot >= (int)RV_MAX_PFLASH_SLOTS) return;
    rv64_pflash_slot_t *pf = &machine->m->pflash[(uint32_t)slot];
    if (pf->size == 0ULL) return;
    uint8_t old_mode = pf->array_mode;
    uint8_t new_mode = array_mode ? 1U : 0U;
    __atomic_store_n(&pf->array_mode, new_mode, __ATOMIC_RELEASE);
    if (old_mode != 0U && new_mode == 0U) {
        bool need_jit = (__atomic_load_n(&pf->has_jit_tb, __ATOMIC_ACQUIRE) != 0U);
        machine_sync_flush_all_harts(machine->m, need_jit);
    }
}
void ocriscv_machine_pflash_fill_range(ocriscv_machine_t *machine, int slot, uint64_t offset,
                                       uint64_t len, uint8_t fill_byte) {
    if (machine == NULL || machine->m == NULL || slot < 0 || slot >= (int)RV_MAX_PFLASH_SLOTS || len == 0ULL) return;
    rv64_machine_t *m = machine->m;
    rv64_pflash_slot_t *pf = &m->pflash[(uint32_t)slot];
    if (pf->size == 0ULL || pf->chunks_64k == NULL || pf->default_fill == NULL) return;
    if (offset > pf->size || len > pf->size - offset) return;
    uint8_t fb = fill_byte;
    bool ptr_changed = false;
    uint64_t cur = offset, rem = len;
    bool allow_free = (m->num_harts == 1U);
    while (rem > 0ULL) {
        uint32_t c = (uint32_t)(cur >> RV_PFLASH_CHUNK_SHIFT);
        uint32_t in_chunk = (uint32_t)(cur & RV_PFLASH_CHUNK_MASK);
        uint32_t step = RV_PFLASH_CHUNK_SIZE - in_chunk;
        if ((uint64_t)step > rem) step = (uint32_t)rem;
        if (allow_free && in_chunk == 0U && step == RV_PFLASH_CHUNK_SIZE && (fb == 0x00U || fb == 0xFFU)) {
            if (pf->chunks_64k[c] != NULL) { free(pf->chunks_64k[c]); pf->chunks_64k[c] = NULL; ptr_changed = true; }
            if (pf->default_fill[c] != fb) { pf->default_fill[c] = fb; ptr_changed = true; }
        } else {
            uint8_t *ch = __atomic_load_n(&pf->chunks_64k[c], __ATOMIC_ACQUIRE);
            if (ch == NULL) {
                if (pf->default_fill[c] != fb) {
                    ch = (uint8_t *)malloc(RV_PFLASH_CHUNK_SIZE);
                    if (ch == NULL) break;
                    memset(ch, pf->default_fill[c], RV_PFLASH_CHUNK_SIZE);
                    memset(ch + in_chunk, fb, step);
                    __atomic_store_n(&pf->chunks_64k[c], ch, __ATOMIC_RELEASE);
                    ptr_changed = true;
                }
            } else memset(ch + in_chunk, fb, step);
        }
        cur += (uint64_t)step; rem -= (uint64_t)step;
    }
    bool need_jit = (__atomic_load_n(&pf->has_jit_tb, __ATOMIC_ACQUIRE) != 0U);
    if (ptr_changed || need_jit) machine_sync_flush_all_harts(m, need_jit);
}
void ocriscv_machine_pflash_patch(ocriscv_machine_t *machine, int slot, uint64_t offset,
                                  const uint8_t *data, size_t len) {
    if (machine == NULL || machine->m == NULL || slot < 0 || slot >= (int)RV_MAX_PFLASH_SLOTS ||
        data == NULL || len == 0U) return;
    rv64_machine_t *m = machine->m;
    rv64_pflash_slot_t *pf = &m->pflash[(uint32_t)slot];
    if (pf->size == 0ULL || pf->chunks_64k == NULL || pf->default_fill == NULL) return;
    if (offset > pf->size || (uint64_t)len > pf->size - offset) return;
    bool allocated_new_chunk = false;
    uint64_t cur = offset; size_t rem = len; size_t src_pos = 0U;
    while (rem > 0U) {
        uint32_t c = (uint32_t)(cur >> RV_PFLASH_CHUNK_SHIFT);
        uint32_t in_chunk = (uint32_t)(cur & RV_PFLASH_CHUNK_MASK);
        size_t step = RV_PFLASH_CHUNK_SIZE - in_chunk;
        if (step > rem) step = rem;
        uint8_t *ch = __atomic_load_n(&pf->chunks_64k[c], __ATOMIC_ACQUIRE);
        if (ch == NULL) {
            ch = (uint8_t *)malloc(RV_PFLASH_CHUNK_SIZE);
            if (ch == NULL) break;
            memset(ch, pf->default_fill[c], RV_PFLASH_CHUNK_SIZE);
            __atomic_store_n(&pf->chunks_64k[c], ch, __ATOMIC_RELEASE);
            allocated_new_chunk = true;
        }
        memcpy(ch + in_chunk, data + src_pos, step);
        cur += (uint64_t)step; rem -= step; src_pos += step;
    }
    bool need_jit = (__atomic_load_n(&pf->has_jit_tb, __ATOMIC_ACQUIRE) != 0U);
    if (allocated_new_chunk || need_jit) machine_sync_flush_all_harts(m, need_jit);
}

/* Platform VRAM hooks (the C framebuffer device currently owns its own linear buffer;
 * these hooks let future shared-VRAM integration drive the native JIT fast path). */
uint32_t ocriscv_machine_configure_vram(ocriscv_machine_t *machine, uint64_t base_addr,
                                        uint32_t width, uint32_t height, uint32_t aperture_bytes,
                                        bool clear_memory) {
    (void)machine; (void)base_addr; (void)width; (void)height;
    (void)aperture_bytes; (void)clear_memory;
    return 0U;
}

uint32_t *ocriscv_machine_vram_pixels(ocriscv_machine_t *machine, uint32_t *out_width,
                                      uint32_t *out_height, uint64_t *out_aperture_bytes) {
    (void)machine;
    if (out_width) *out_width = 0;
    if (out_height) *out_height = 0;
    if (out_aperture_bytes) *out_aperture_bytes = 0;
    return NULL;
}

void ocriscv_machine_vram_mark_written(ocriscv_machine_t *machine, bool has_writes) {
    (void)machine; (void)has_writes;
}

void ocriscv_flush_tlb(ocriscv_machine_t *machine, uint32_t hart) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) return;
    tlb_flush(ctx);
    rv64_softmmu_sync_active(ctx);
}
void ocriscv_flush_jit(ocriscv_machine_t *machine, uint32_t hart) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx != NULL && ctx->jit != NULL) rv64_jit_flush(ctx);
}
void ocriscv_set_hart_state(ocriscv_machine_t *machine, uint32_t hart, int state) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx != NULL) __atomic_store_n(&ctx->hart_state, (uint32_t)state, __ATOMIC_RELEASE);
}
int ocriscv_get_hart_state(const ocriscv_machine_t *machine, uint32_t hart) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    return ctx != NULL ? (int)__atomic_load_n(&ctx->hart_state, __ATOMIC_ACQUIRE) : -1;
}
uint64_t ocriscv_enqueue_rfence(ocriscv_machine_t *machine, uint32_t hart, uint32_t mask,
                                uint64_t va, uint64_t size) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL || mask == 0U) return 0ULL;
    return (uint64_t)rv64_enqueue_rfence_hart(ctx, mask, va, size);
}
uint64_t ocriscv_rfence_ack_seq(const ocriscv_machine_t *machine, uint32_t hart) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    if (ctx == NULL) return 0ULL;
    return __atomic_load_n(&ctx->rfence_ack_seq, __ATOMIC_ACQUIRE);
}
bool ocriscv_poll_hart_async(ocriscv_machine_t *machine, uint32_t hart) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) return false;
    return rv64_process_async_flags(ctx);
}
void ocriscv_set_live_wallclock(ocriscv_machine_t *machine, uint64_t anchor_mtime, bool enabled) {
    if (machine == NULL || machine->m == NULL) return;
    rv64_machine_t *m = machine->m;
    uint32_t seq = __atomic_load_n(&m->mtime_anchor_seq, __ATOMIC_RELAXED);
    __atomic_store_n(&m->mtime_anchor_seq, (seq + 1U) | 1U, __ATOMIC_RELEASE);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    __atomic_store_n(&m->mtime_anchor_ns, rv_host_monotonic_ns(), __ATOMIC_RELAXED);
    __atomic_store_n(&m->mtime_anchor_val, anchor_mtime, __ATOMIC_RELAXED);
    __atomic_store_n(&m->mtime_live_wallclock, enabled ? 1U : 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->mtime_anchor_seq, ((seq + 1U) | 1U) + 1U, __ATOMIC_RELEASE);
}
bool ocriscv_get_live_mtime(const ocriscv_machine_t *machine, uint64_t *out_mtime) {
    if (out_mtime != NULL) *out_mtime = 0ULL;
    if (machine == NULL || machine->m == NULL || out_mtime == NULL) return false;
    return rv_read_machine_live_mtime(machine->m, out_mtime);
}

void ocriscv_set_host_sbi_enabled(ocriscv_machine_t *machine, bool enabled) {
    if (machine == NULL || machine->m == NULL) return;
    for (uint32_t h = 0; h < machine->m->num_harts; ++h) {
        if (machine->m->harts[h] != NULL) {
            machine->m->harts[h]->host_sbi_enabled = enabled ? 2 : 0;
        }
    }
}

void ocriscv_set_sbi_identity(ocriscv_machine_t *machine, uint64_t impl_id, uint64_t impl_version) {
    if (machine == NULL || machine->m == NULL) return;
    machine->m->sbi_impl_id = impl_id;
    machine->m->sbi_impl_id_set = 1U;
    if (impl_version != 0ULL) machine->m->sbi_impl_version = impl_version;
}

uint64_t ocriscv_get_sbi_impl_id(const ocriscv_machine_t *machine) {
    if (machine == NULL || machine->m == NULL) return OCRISCV_SBI_IMPL_ID_DEFAULT;
    if (machine->m->sbi_impl_id != 0ULL || machine->m->sbi_impl_id_set != 0U) return machine->m->sbi_impl_id;
    return OCRISCV_SBI_IMPL_ID_DEFAULT;
}

void ocriscv_sbi_stats(const ocriscv_machine_t *machine, uint32_t hart,
                       uint64_t *out_fastpath_calls, uint64_t *out_slowpath_calls) {
    if (out_fastpath_calls) *out_fastpath_calls = 0ULL;
    if (out_slowpath_calls) *out_slowpath_calls = 0ULL;
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    if (ctx == NULL) return;
    if (out_fastpath_calls) *out_fastpath_calls = ctx->sbi.fastpath_calls;
    if (out_slowpath_calls) *out_slowpath_calls = ctx->sbi.slowpath_calls;
}

void ocriscv_boot_supervisor(ocriscv_machine_t *machine, uint32_t hart, uint64_t entry_pc,
                             uint64_t dtb_pa) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) return;
    cpu_reset(ctx, entry_pc);
    ctx->misa = (2ULL << 62) | (1ULL << 0) | (1ULL << 2) | (1ULL << 3) | (1ULL << 5) |
                (1ULL << 8) | (1ULL << 12) | (1ULL << 18) | (1ULL << 20) | (1ULL << 21);
    ctx->medeleg = 0xB1FFULL;
    ctx->mideleg = (1ULL << 1) | (1ULL << 5) | (1ULL << 9);
    ctx->mcounteren = 0x7ULL;
    ctx->satp = 0ULL;
    if ((ctx->isa.priv_mask & OCRISCV_PRIV_S) != 0U) {
        ctx->privilege = RV_PRIV_S;
        ctx->host_sbi_enabled = 2;
    } else {
        ctx->privilege = RV_PRIV_M;
        ctx->host_sbi_enabled = 0;
    }
    ctx->regs[10] = 0ULL;
    ctx->regs[11] = dtb_pa;
    tlb_flush(ctx);
    rv64_softmmu_sync_active(ctx);
    if (ctx->jit != NULL) rv64_jit_flush(ctx);
}


bool ocriscv_set_hart_isa(ocriscv_machine_t *machine, uint32_t hart, const ocriscv_isa_config_t *cfg) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL || cfg == NULL) return false;
    ocriscv_isa_config_t norm = *cfg;
    rv64_normalize_isa_config(&norm);
    ctx->isa = norm;
    ctx->isa_customized = 1U;
    ctx->misa = rv64_compute_misa(&ctx->isa);
    csr_set_mstatus(ctx, ctx->mstatus);
    if ((ctx->isa.priv_mask & OCRISCV_PRIV_S) == 0U) {
        if (ctx->privilege == RV_PRIV_S) ctx->privilege = RV_PRIV_M;
        ctx->satp = 0ULL;
    } else if (!rv64_mmu_mode_supported(ctx, (uint32_t)((ctx->satp >> 60) & 0xFULL))) {
        ctx->satp = 0ULL;
    }
    tlb_flush(ctx);
    rv64_softmmu_sync_active(ctx);
    if (ctx->jit != NULL) rv64_jit_flush(ctx);
    return true;
}

bool ocriscv_get_hart_isa(const ocriscv_machine_t *machine, uint32_t hart, ocriscv_isa_config_t *out_cfg) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    if (ctx == NULL || out_cfg == NULL) return false;
    *out_cfg = ctx->isa;
    return true;
}

bool ocriscv_is_hart_isa_customized(const ocriscv_machine_t *machine, uint32_t hart) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    return ctx != NULL && ctx->isa_customized != 0U;
}

bool ocriscv_set_hart_profile(ocriscv_machine_t *machine, uint32_t hart, const char *profile_or_isa) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL || profile_or_isa == NULL || profile_or_isa[0] == '\0') return false;

    /* Extract leading profile name up to ',' / '+' first so hyphenated names
     * (sifive-u74, thead-c906, thead-c910, mcu-m) resolve intact. */
    const char *sep = profile_or_isa;
    while (*sep != '\0' && *sep != ',' && *sep != '+') sep++;
    size_t head_len = (size_t)(sep - profile_or_isa);
    ocriscv_isa_config_t cfg = ctx->isa;
    bool matched_profile = false;
    if (head_len > 0U && head_len < 64U) {
        char head[64];
        memcpy(head, profile_or_isa, head_len);
        head[head_len] = '\0';
        const ocriscv_cpu_profile_t *prof = ocriscv_find_cpu_profile(head);
        if (prof != NULL) {
            cfg = prof->isa;
            matched_profile = true;
        } else {
            const char *dash = strchr(head, '-');
            if (dash != NULL && dash > head) {
                size_t dlen = (size_t)(dash - head);
                head[dlen] = '\0';
                prof = ocriscv_find_cpu_profile(head);
                if (prof != NULL) {
                    cfg = prof->isa;
                    sep = profile_or_isa + dlen;
                    matched_profile = true;
                }
            }
        }
    }
    if (matched_profile) {
        if (*sep != '\0' && !ocriscv_parse_isa_string(sep, &cfg)) {
            return false;
        }
        return ocriscv_set_hart_isa(machine, hart, &cfg);
    }
    if (!ocriscv_parse_isa_string(profile_or_isa, &cfg)) {
        return false;
    }
    return ocriscv_set_hart_isa(machine, hart, &cfg);
}

bool ocriscv_set_cpu_profile(ocriscv_machine_t *machine, const char *profile_or_isa) {
    if (machine == NULL || machine->m == NULL || profile_or_isa == NULL) return false;
    for (uint32_t h = 0U; h < machine->m->num_harts; ++h) {
        if (!ocriscv_set_hart_profile(machine, h, profile_or_isa)) return false;
    }
    return true;
}

bool ocriscv_register_custom_insn(ocriscv_machine_t *machine, uint32_t custom_slot,
                                  ocriscv_custom_insn_fn fn, void *user) {
    if (machine == NULL || machine->m == NULL || custom_slot >= 4U) return false;
    rv64_machine_t *m = machine->m;
    m->custom_insn[custom_slot] = fn;
    m->custom_insn_user[custom_slot] = user;
    if (fn != NULL) m->custom_insn_mask |= (uint8_t)(1U << custom_slot);
    else m->custom_insn_mask &= (uint8_t)~(1U << custom_slot);
    for (uint32_t h = 0U; h < m->num_harts; ++h) {
        if (m->harts[h] != NULL && m->harts[h]->jit != NULL) {
            rv64_jit_flush(m->harts[h]);
        }
    }
    return true;
}

bool ocriscv_register_custom_csr(ocriscv_machine_t *machine,
                                 ocriscv_custom_csr_read_fn read_fn,
                                 ocriscv_custom_csr_write_fn write_fn,
                                 void *user) {
    if (machine == NULL || machine->m == NULL) return false;
    rv64_machine_t *m = machine->m;
    m->custom_csr_read = read_fn;
    m->custom_csr_write = write_fn;
    m->custom_csr_user = user;
    return true;
}

uint64_t ocriscv_read_csr_debug(const ocriscv_machine_t *machine, uint32_t hart, uint32_t csr) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    if (ctx == NULL) return 0ULL;
    uint64_t val = 0ULL, tc = 0ULL, tv = 0ULL;
    if (csr_read(ctx, (int)(csr & 0xFFFU), RV_PRIV_M, &val, &tc, &tv)) return val;
    return 0ULL;
}

bool ocriscv_write_csr_debug(ocriscv_machine_t *machine, uint32_t hart, uint32_t csr, uint64_t value) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) return false;
    uint64_t tc = 0ULL, tv = 0ULL;
    uint32_t c = csr & 0xFFFU;
    if (!csr_write(ctx, (int)c, value, RV_PRIV_M, &tc, &tv)) return false;
    if (c == RV_CSR_SATP) {
        rv64_softmmu_on_satp_change(ctx);
        rv64_jit_on_satp_change(ctx);
    }
    return true;
}

uint64_t ocriscv_get_freg(const ocriscv_machine_t *machine, uint32_t hart, uint32_t index) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    return (ctx != NULL && index < 32U) ? ctx->fregs[index] : 0ULL;
}

void ocriscv_set_freg(ocriscv_machine_t *machine, uint32_t hart, uint32_t index, uint64_t value) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx != NULL && index < 32U) ctx->fregs[index] = value;
}

int ocriscv_get_privilege(const ocriscv_machine_t *machine, uint32_t hart) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    return (ctx != NULL) ? (int)ctx->privilege : RV_PRIV_M;
}

bool ocriscv_debug_translate_va(const ocriscv_machine_t *machine, uint32_t hart,
                                uint64_t va, uint64_t *out_pa) {
    if (out_pa) *out_pa = 0ULL;
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    if (ctx == NULL || out_pa == NULL) return false;
    int eff_priv = ctx->privilege;
    if (eff_priv == RV_PRIV_M && (ctx->mstatus & RV_MSTATUS_MPRV) != 0ULL) {
        eff_priv = (int)((ctx->mstatus & RV_MSTATUS_MPP_MASK) >> RV_MSTATUS_MPP_SHIFT);
    }
    uint32_t mode = (uint32_t)((ctx->satp >> 60) & 0xFULL);
    if (eff_priv == RV_PRIV_M || !rv64_satp_mode_is_paged(mode)) {
        *out_pa = va;
        return true;
    }
    int va_bits = 39 + (int)(mode - RV_SATP_MODE_SV39) * 9;
    int shift = 64 - va_bits;
    uint64_t canon = (uint64_t)(((int64_t)(va << shift)) >> shift);
    if (canon != va) return false;
    int top_level = 2 + (int)(mode - RV_SATP_MODE_SV39);
    uint64_t table_base = (ctx->satp & RV_PPN_MASK) << 12;
    uint64_t vpn = va >> 12;
    for (int level = top_level; level >= 0; --level) {
        uint64_t vpn_part = (va >> (12 + level * 9)) & 0x1FFULL;
        uint64_t pte_addr = table_base + (vpn_part << 3);
        uint8_t pte_bytes[8];
        if (!ocriscv_ram_read(machine, pte_addr, pte_bytes, 8U)) return false;
        uint64_t pte = read_le64(pte_bytes);
        if ((pte & RV_PTE_RESERVED_MASK) != 0ULL) return false;
        if ((pte & RV_PTE_V) == 0ULL || ((pte & RV_PTE_R) == 0ULL && (pte & RV_PTE_W) != 0ULL))
            return false;
        bool is_leaf = (pte & (RV_PTE_R | RV_PTE_X)) != 0ULL;
        if (!is_leaf) {
            if (level == 0) return false;
            table_base = ((pte >> 10) & RV_PPN_MASK) << 12;
            continue;
        }
        uint64_t ppn = (pte >> 10) & RV_PPN_MASK;
        uint64_t resolved_ppn = ppn;
        if (level > 0) {
            uint64_t low_mask = (1ULL << (level * 9)) - 1ULL;
            if ((ppn & low_mask) != 0ULL) return false;
            resolved_ppn = (ppn & ~low_mask) | (vpn & low_mask);
        }
        *out_pa = (resolved_ppn << 12) | (va & 0xFFFULL);
        return true;
    }
    return false;
}

static bool debug_phys_read_one(const ocriscv_machine_t *machine, uint64_t pa, uint8_t *out) {
    if (ocriscv_ram_read(machine, pa, out, 1U)) return true;
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, 0U);
    if (ctx != NULL) {
        uint64_t pf_val = 0ULL;
        if (pflash_read_phys((rv64_cpu_t *)ctx, pa, 1, &pf_val)) {
            *out = (uint8_t)pf_val;
            return true;
        }
        uint64_t voff = 0ULL;
        if (vram_resolve_offset((rv64_cpu_t *)ctx, pa, 1ULL, &voff)) {
            *out = (uint8_t)vram_read((rv64_cpu_t *)ctx, voff, 1);
            return true;
        }
    }
    return false;
}

bool ocriscv_debug_mem_read(const ocriscv_machine_t *machine, uint32_t hart,
                            uint64_t addr, void *dst, size_t len) {
    if (machine == NULL || (len > 0U && dst == NULL)) return false;
    uint8_t *out = (uint8_t *)dst;
    size_t pos = 0U;
    while (pos < len) {
        uint64_t cur_va = addr + (uint64_t)pos;
        uint64_t pa = 0ULL;
        if (!ocriscv_debug_translate_va(machine, hart, cur_va, &pa)) return false;
        size_t page_rem = (size_t)(4096ULL - (cur_va & 0xFFFULL));
        size_t chunk = (len - pos) < page_rem ? (len - pos) : page_rem;
        if (!ocriscv_ram_read(machine, pa, out + pos, chunk)) {
            for (size_t i = 0U; i < chunk; ++i) {
                if (!debug_phys_read_one(machine, pa + (uint64_t)i, &out[pos + i])) return false;
            }
        }
        pos += chunk;
    }
    return true;
}

bool ocriscv_debug_mem_write(ocriscv_machine_t *machine, uint32_t hart,
                             uint64_t addr, const void *src, size_t len) {
    if (machine == NULL || machine->m == NULL || (len > 0U && src == NULL)) return false;
    const uint8_t *in = (const uint8_t *)src;
    size_t pos = 0U;
    while (pos < len) {
        uint64_t cur_va = addr + (uint64_t)pos;
        uint64_t pa = 0ULL;
        if (!ocriscv_debug_translate_va(machine, hart, cur_va, &pa)) return false;
        size_t page_rem = (size_t)(4096ULL - (cur_va & 0xFFFULL));
        size_t chunk = (len - pos) < page_rem ? (len - pos) : page_rem;
        if (!ocriscv_ram_write(machine, pa, in + pos, chunk)) {
            bool patched = false;
            for (int s = 0; s < (int)RV_MAX_PFLASH_SLOTS; ++s) {
                rv64_pflash_slot_t *pf = &machine->m->pflash[s];
                if (pf->size > 0ULL && pa >= pf->base && chunk <= pf->size && (pa - pf->base) <= pf->size - chunk) {
                    ocriscv_machine_pflash_patch(machine, s, pa - pf->base, in + pos, chunk);
                    patched = true;
                    break;
                }
            }
            if (!patched) return false;
        }
        pos += chunk;
    }
    return true;
}


static bool aux_mem_snapshot_save(void *user, uint8_t **out_data, size_t *out_len) {
    if (out_data) *out_data = NULL;
    if (out_len) *out_len = 0U;
    ocriscv_machine_t *machine = (ocriscv_machine_t *)user;
    if (machine == NULL || machine->m == NULL) return false;
    rv64_machine_t *m = machine->m;
    size_t total = 8U;
    for (uint32_t i = 0U; i < m->aux_mem_count; ++i) {
        total += 8U + 8U + 4U + (size_t)m->aux_mem[i].size;
    }
    uint8_t *buf = (uint8_t *)malloc(total);
    if (buf == NULL) return false;
    write_le32(buf + 0U, 0x4155584DU); /* 'AUXM' */
    write_le32(buf + 4U, m->aux_mem_count);
    size_t pos = 8U;
    for (uint32_t i = 0U; i < m->aux_mem_count; ++i) {
        const rv64_aux_mem_slot_t *sl = &m->aux_mem[i];
        write_le64(buf + pos, sl->base); pos += 8U;
        write_le64(buf + pos, sl->size); pos += 8U;
        write_le32(buf + pos, (uint32_t)sl->read_only); pos += 4U;
        memcpy(buf + pos, sl->data, (size_t)sl->size);
        pos += (size_t)sl->size;
    }
    *out_data = buf;
    *out_len = total;
    return true;
}

static bool aux_mem_snapshot_load(void *user, const uint8_t *data, size_t len) {
    ocriscv_machine_t *machine = (ocriscv_machine_t *)user;
    if (machine == NULL || machine->m == NULL || data == NULL || len < 8U) return false;
    if (read_le32(data + 0U) != 0x4155584DU) return false;
    uint32_t cnt = read_le32(data + 4U);
    rv64_machine_t *m = machine->m;
    if (cnt > RV_MAX_AUX_MEM_SLOTS) return false;
    size_t pos = 8U;
    for (uint32_t i = 0U; i < cnt; ++i) {
        if (len - pos < 20U) return false;
        uint64_t base = read_le64(data + pos); pos += 8U;
        uint64_t size = read_le64(data + pos); pos += 8U;
        uint32_t ro = read_le32(data + pos); pos += 4U;
        (void)ro;
        if (size > (uint64_t)(len - pos)) return false;
        rv64_aux_mem_slot_t *sl = aux_mem_find_m(m, base, size);
        if (sl == NULL || sl->base != base || sl->size != size) return false;
        memcpy(sl->data, data + pos, (size_t)size);
        aux_mem_flush_jit_m(m, sl);
        pos += (size_t)size;
    }
    return true;
}

bool ocriscv_machine_add_memory_region(ocriscv_machine_t *machine, uint64_t base, uint64_t size,
                                       bool read_only, const char *name) {
    if (machine == NULL || machine->m == NULL) return false;
    rv64_machine_t *m = machine->m;
    if (m->aux_mem_count >= RV_MAX_AUX_MEM_SLOTS) return false;
    if (size < 4096ULL || (base & 0xFFFULL) != 0ULL || (size & 0xFFFULL) != 0ULL) return false;
    if (base + size < base || size > (256ULL * 1024ULL * 1024ULL)) return false;

    /* Check non-overlap with primary DDR and existing auxiliary slots */
    if (m->ram_size > 0ULL) {
        uint64_t r0 = m->ram_base, r1 = m->ram_base + m->ram_size;
        if (base < r1 && (base + size) > r0) return false;
    }
    for (uint32_t i = 0U; i < m->aux_mem_count; ++i) {
        uint64_t s0 = m->aux_mem[i].base, s1 = s0 + m->aux_mem[i].size;
        if (base < s1 && (base + size) > s0) return false;
    }

    uint8_t *buf = (uint8_t *)calloc(1U, (size_t)size);
    if (buf == NULL) return false;

    uint32_t idx = m->aux_mem_count;
    rv64_aux_mem_slot_t *sl = &m->aux_mem[idx];
    sl->base = base;
    sl->size = size;
    sl->data = buf;
    sl->read_only = read_only ? 1U : 0U;
    sl->has_jit_tb = 0U;
    memset(sl->name, 0, sizeof(sl->name));
    if (name != NULL && name[0] != '\0') {
        size_t nl = strlen(name);
        if (nl >= sizeof(sl->name)) nl = sizeof(sl->name) - 1U;
        memcpy(sl->name, name, nl);
    } else {
        const char *def_name = read_only ? "rom" : "sram";
        memcpy(sl->name, def_name, strlen(def_name));
    }
    m->aux_mem_count = idx + 1U;

    if (idx == 0U) {
        (void)ocriscv_snapshot_register(machine, "core.aux_mem", machine,
                                        aux_mem_snapshot_save, aux_mem_snapshot_load);
    }
    for (uint32_t h = 0U; h < m->num_harts; ++h) {
        if (m->harts[h] != NULL) {
            rv64_softmmu_flush_all(m->harts[h]);
        }
    }
    return true;
}

size_t ocriscv_machine_memory_region_count(const ocriscv_machine_t *machine) {
    if (machine == NULL || machine->m == NULL) return 0U;
    return (size_t)machine->m->aux_mem_count;
}

bool ocriscv_machine_memory_region_at(const ocriscv_machine_t *machine, size_t index,
                                      uint64_t *out_base, uint64_t *out_size,
                                      bool *out_read_only, const char **out_name) {
    if (machine == NULL || machine->m == NULL || index >= (size_t)machine->m->aux_mem_count) {
        return false;
    }
    const rv64_aux_mem_slot_t *sl = &machine->m->aux_mem[index];
    if (out_base) *out_base = sl->base;
    if (out_size) *out_size = sl->size;
    if (out_read_only) *out_read_only = (sl->read_only != 0U);
    if (out_name) *out_name = sl->name;
    return true;
}


/* ============================================================================
 * Internal Cross-TU Bridges & Snapshot Codec for Modular SBI v3.0 Subsystem
 * ========================================================================== */

bool ocriscv_phys_range_valid_internal(const ocriscv_machine_t *machine, uint64_t pa, uint64_t len, bool need_write) {
    if (machine == NULL || machine->m == NULL) return false;
    return rv64_sbi_phys_check_range_m(machine->m, pa, len, need_write);
}

bool ocriscv_phys_read_ro_internal(const ocriscv_machine_t *machine, uint64_t pa, void *dst, size_t len) {
    if (machine == NULL || machine->m == NULL || machine->m->harts[0] == NULL) return false;
    return rv64_sbi_phys_read_m(machine->m->harts[0], pa, dst, len);
}

void ocriscv_sbi_record_pmu_fw_internal(ocriscv_machine_t *machine, uint32_t hart, uint32_t fw_event_code) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx != NULL) rv64_sbi_record_pmu_fw_event(ctx, fw_event_code);
}

void ocriscv_sbi_count_slowpath_internal(ocriscv_machine_t *machine, uint32_t hart) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx != NULL) ctx->sbi.slowpath_calls++;
}

void ocriscv_sbi_resume_non_retentive_internal(ocriscv_machine_t *machine, uint32_t hart,
                                               uint64_t resume_addr, uint64_t opaque) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) return;
    uint8_t saved_mis = ctx->sbi.fwft_misaligned_deleg;
    uint8_t saved_ad = ctx->sbi.fwft_pte_ad_hw;
    uint32_t saved_lock = ctx->sbi.fwft_lock_mask;
    uint64_t saved_pmu_sh = ctx->sbi.pmu_shmem_pa;
    uint64_t saved_sta_sh = ctx->sbi.sta_shmem_pa;
    uint32_t saved_sta_seq = ctx->sbi.sta_sequence;

    ctx->satp = 0ULL;
    csr_set_mstatus(ctx, ctx->mstatus & ~RV_MSTATUS_SIE);
    ctx->privilege = RV_PRIV_S;
    ctx->pc = resume_addr;
    ctx->regs[10] = (uint64_t)hart; /* a0 = hartid */
    ctx->regs[11] = opaque;         /* a1 = opaque */

    ctx->sbi.fwft_misaligned_deleg = saved_mis;
    ctx->sbi.fwft_pte_ad_hw = saved_ad;
    ctx->sbi.fwft_lock_mask = saved_lock;
    ctx->sbi.pmu_shmem_pa = saved_pmu_sh;
    ctx->sbi.sta_shmem_pa = saved_sta_sh;
    ctx->sbi.sta_sequence = saved_sta_seq;
    const uint64_t mis_bits = (1ULL << RV_CAUSE_LOAD_MISALIGNED) | (1ULL << RV_CAUSE_STORE_MISALIGNED);
    if (saved_mis != 0U) ctx->medeleg |= mis_bits;
    else ctx->medeleg &= ~mis_bits;

    tlb_flush(ctx);
    rv64_softmmu_sync_active(ctx);
    if (ctx->jit != NULL) rv64_jit_flush(ctx);
}

void ocriscv_sbi_service_local_internal(ocriscv_machine_t *machine, uint32_t hart,
                                        uint64_t eid, uint64_t fid,
                                        int64_t *out_err, uint64_t *out_val) {
    *out_err = OCRISCV_SBI_ERR_NOT_SUPPORTED;
    *out_val = 0ULL;
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) return;
    if (eid == OCRISCV_SBI_EID_BASE) {
        const rv64_machine_t *m = ctx->machine;
        *out_err = OCRISCV_SBI_SUCCESS;
        switch (fid) {
            case OCRISCV_SBI_BASE_GET_SPEC_VERSION: *out_val = OCRISCV_SBI_SPEC_VERSION; break;
            case OCRISCV_SBI_BASE_GET_IMPL_ID:      *out_val = ocriscv_get_sbi_impl_id(machine); break;
            case OCRISCV_SBI_BASE_GET_IMPL_VERSION: *out_val = (m && m->sbi_impl_version) ? m->sbi_impl_version : OCRISCV_SBI_IMPL_VERSION_3_0; break;
            case OCRISCV_SBI_BASE_PROBE_EXT:        *out_val = rv64_sbi_probe_ext_m(m, ctx->regs[10]); break;
            case OCRISCV_SBI_BASE_GET_MVENDORID:    *out_val = ctx->isa.mvendorid; break;
            case OCRISCV_SBI_BASE_GET_MARCHID:      *out_val = ctx->isa.marchid; break;
            case OCRISCV_SBI_BASE_GET_MIMPID:       *out_val = ctx->isa.mimpid; break;
            default: *out_err = OCRISCV_SBI_ERR_NOT_SUPPORTED; break;
        }
    } else if (eid == OCRISCV_SBI_EID_PMU) {
        rv64_sbi_handle_pmu_fast(ctx, fid, out_err, out_val);
    } else if (eid == OCRISCV_SBI_EID_FWFT) {
        rv64_sbi_handle_fwft_fast(ctx, fid, out_err, out_val);
    } else if (eid == OCRISCV_SBI_EID_STA) {
        rv64_sbi_handle_sta_fast(ctx, fid, out_err, out_val);
    }
}

static bool sbi_v3_snapshot_save(void *user, uint8_t **out_data, size_t *out_len) {
    if (out_data) *out_data = NULL;
    if (out_len) *out_len = 0U;
    ocriscv_machine_t *machine = (ocriscv_machine_t *)user;
    if (machine == NULL || machine->m == NULL) return false;
    rv64_machine_t *m = machine->m;
    size_t hdr = 24U;
    size_t per_hart = sizeof(rv64_sbi_hart_state_t);
    size_t total = hdr + (size_t)m->num_harts * per_hart;
    uint8_t *buf = (uint8_t *)calloc(1U, total);
    if (buf == NULL) return false;
    write_le32(buf + 0U, 0x53424933U); /* 'SBI3' */
    write_le32(buf + 4U, m->num_harts);
    write_le64(buf + 8U, m->sbi_impl_id);
    write_le64(buf + 16U, m->sbi_impl_version);
    for (uint32_t h = 0U; h < m->num_harts; ++h) {
        if (m->harts[h] != NULL) {
            memcpy(buf + hdr + (size_t)h * per_hart, &m->harts[h]->sbi, per_hart);
        }
    }
    *out_data = buf;
    *out_len = total;
    return true;
}

static bool sbi_v3_snapshot_load(void *user, const uint8_t *data, size_t len) {
    ocriscv_machine_t *machine = (ocriscv_machine_t *)user;
    if (machine == NULL || machine->m == NULL || data == NULL || len < 24U) return false;
    if (read_le32(data + 0U) != 0x53424933U) return false;
    uint32_t nh = read_le32(data + 4U);
    rv64_machine_t *m = machine->m;
    if (nh != m->num_harts) return false;
    size_t per_hart = sizeof(rv64_sbi_hart_state_t);
    if (len < 24U + (size_t)nh * per_hart) return false;
    m->sbi_impl_id = read_le64(data + 8U);
    m->sbi_impl_version = read_le64(data + 16U);
    m->sbi_impl_id_set = 1U;
    for (uint32_t h = 0U; h < nh; ++h) {
        if (m->harts[h] != NULL) {
            memcpy(&m->harts[h]->sbi, data + 24U + (size_t)h * per_hart, per_hart);
        }
    }
    return true;
}

#endif /* OCRISCV_CORE_API_H */
