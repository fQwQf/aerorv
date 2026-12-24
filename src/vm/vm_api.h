#ifndef AEROVM_CORE_API_H
#define AEROVM_CORE_API_H

/* ============================================================================
 * Public pure-C core API (native/include/aerovm.h) — shared by libaerovm
 * and the standalone aerovm; no JNI/JVM types cross this boundary.
 * ========================================================================== */

void aerovm_platform_machine_cleanup(aerovm_machine_t *machine);

void *aerovm_machine_get_platform_bus(const aerovm_machine_t *machine) {
    return machine != NULL ? machine->platform_bus : NULL;
}

void aerovm_machine_set_platform_bus(aerovm_machine_t *machine, void *bus) {
    if (machine != NULL) machine->platform_bus = bus;
}

static aerovm_cpu_t *aerovm_hart_ptr(aerovm_machine_t *machine, uint32_t hart) {
    if (machine == NULL || machine->m == NULL || hart >= machine->m->num_harts) {
        return NULL;
    }
    return machine->m->harts[hart];
}

static const aerovm_cpu_t *aerovm_hart_ptr_const(const aerovm_machine_t *machine, uint32_t hart) {
    if (machine == NULL || machine->m == NULL || hart >= machine->m->num_harts) {
        return NULL;
    }
    return machine->m->harts[hart];
}

static bool sbi_v3_snapshot_save(void *user, uint8_t **out_data, size_t *out_len);
static bool sbi_v3_snapshot_load(void *user, const uint8_t *data, size_t len);

typedef struct la64_extioi_snap_tail {
    uint32_t magic;
    uint32_t virt_features;
    uint32_t virt_config;
    uint32_t nodetype[8];
    uint32_t ipmap[2];
    uint32_t en[8];
    uint32_t bounce[8];
    uint32_t isr[8];
    uint32_t irq_levels[8];
    uint32_t coreisr[RV_MAX_HARTS][8];
    uint8_t  coremap[256];
    uint8_t  sw_coremap[256];
    uint8_t  sw_ipmap[8];
} la64_extioi_snap_tail_t;

static bool la64_arch_snapshot_save(void *user, uint8_t **out_data, size_t *out_len) {
    aerovm_machine_t *machine = (aerovm_machine_t *)user;
    if (machine == NULL || machine->m == NULL || out_data == NULL || out_len == NULL) return false;
    aerovm_vm_core_t *m = machine->m;
    size_t base_sz = 8U + (size_t)m->num_harts * sizeof(aerovm_la64_state_t);
    size_t sz = base_sz + sizeof(la64_extioi_snap_tail_t);
    uint8_t *buf = (uint8_t *)calloc(1U, sz);
    if (buf == NULL) return false;
    write_le32(buf + 0, m->arch);
    write_le32(buf + 4, m->num_harts);
    for (uint32_t h = 0U; h < m->num_harts; ++h) {
        if (m->harts[h] != NULL) {
            memcpy(buf + 8U + (size_t)h * sizeof(aerovm_la64_state_t), &m->harts[h]->la64, sizeof(aerovm_la64_state_t));
        }
    }
    la64_extioi_snap_tail_t tail;
    memset(&tail, 0, sizeof(tail));
    tail.magic = 0x45584931U; /* "EXI1" */
    tail.virt_features = m->extioi_virt_features;
    tail.virt_config = m->extioi_virt_config;
    memcpy(tail.nodetype, m->extioi_nodetype, sizeof(tail.nodetype));
    memcpy(tail.ipmap, m->extioi_ipmap, sizeof(tail.ipmap));
    memcpy(tail.en, m->extioi_en, sizeof(tail.en));
    memcpy(tail.bounce, m->extioi_bounce, sizeof(tail.bounce));
    memcpy(tail.isr, m->extioi_isr, sizeof(tail.isr));
    memcpy(tail.irq_levels, m->extioi_irq_levels, sizeof(tail.irq_levels));
    memcpy(tail.coreisr, m->extioi_coreisr, sizeof(tail.coreisr));
    memcpy(tail.coremap, m->extioi_coremap, sizeof(tail.coremap));
    memcpy(tail.sw_coremap, m->extioi_sw_coremap, sizeof(tail.sw_coremap));
    memcpy(tail.sw_ipmap, m->extioi_sw_ipmap, sizeof(tail.sw_ipmap));
    memcpy(buf + base_sz, &tail, sizeof(tail));
    *out_data = buf;
    *out_len = sz;
    return true;
}

static bool la64_arch_snapshot_load(void *user, const uint8_t *data, size_t len) {
    aerovm_machine_t *machine = (aerovm_machine_t *)user;
    if (machine == NULL || machine->m == NULL || data == NULL || len < 8U) return false;
    aerovm_vm_core_t *m = machine->m;
    uint32_t arch = read_le32(data + 0);
    uint32_t nh = read_le32(data + 4);
    if (arch > (uint32_t)AEROVM_ARCH_LOONGARCH64) return false;
    size_t base_sz = 8U + (size_t)nh * sizeof(aerovm_la64_state_t);
    if (len < base_sz) return false;
    m->arch = arch;
    ram_refresh_split_layout_m(m);
    if (len >= base_sz + sizeof(la64_extioi_snap_tail_t)) {
        la64_extioi_snap_tail_t tail;
        memcpy(&tail, data + base_sz, sizeof(tail));
        if (tail.magic == 0x45584931U) {
            m->extioi_virt_features = tail.virt_features;
            m->extioi_virt_config = tail.virt_config;
            memcpy(m->extioi_nodetype, tail.nodetype, sizeof(tail.nodetype));
            memcpy(m->extioi_ipmap, tail.ipmap, sizeof(tail.ipmap));
            memcpy(m->extioi_en, tail.en, sizeof(tail.en));
            memcpy(m->extioi_bounce, tail.bounce, sizeof(tail.bounce));
            memcpy(m->extioi_isr, tail.isr, sizeof(tail.isr));
            memcpy(m->extioi_irq_levels, tail.irq_levels, sizeof(tail.irq_levels));
            memcpy(m->extioi_coreisr, tail.coreisr, sizeof(tail.coreisr));
            memcpy(m->extioi_coremap, tail.coremap, sizeof(tail.coremap));
            memcpy(m->extioi_sw_coremap, tail.sw_coremap, sizeof(tail.sw_coremap));
            memcpy(m->extioi_sw_ipmap, tail.sw_ipmap, sizeof(tail.sw_ipmap));
        }
    }
    for (uint32_t h = 0U; h < m->num_harts && h < nh; ++h) {
        aerovm_cpu_t *c = m->harts[h];
        if (c != NULL) {
            c->arch = arch;
            memcpy(&c->la64, data + 8U + (size_t)h * sizeof(aerovm_la64_state_t), sizeof(aerovm_la64_state_t));
            if (arch == (uint32_t)AEROVM_ARCH_LOONGARCH64) {
                c->isa.ext_mask &= ~AEROVM_EXT_C;
                la64_sync_priv_mirror(c);
            }
            rv64_softmmu_flush_all(c);
            rv64_jit_flush(c);
        }
    }
    return true;
}

aerovm_machine_t *aerovm_create(uint64_t ram_base, uint64_t ram_size, uint32_t num_harts) {
    if (ram_size > RV_MAX_NATIVE_RAM_BYTES) {
        return NULL;
    }
    if (num_harts < 1U) {
        num_harts = 1U;
    }
    if (num_harts > RV_MAX_HARTS) {
        num_harts = RV_MAX_HARTS;
    }
    aerovm_vm_core_t *m = create_machine(ram_base, ram_size, num_harts);
    if (m == NULL) {
        return NULL;
    }
    aerovm_machine_t *handle = (aerovm_machine_t *)calloc(1U, sizeof(aerovm_machine_t));
    if (handle == NULL) {
        destroy_machine(m);
        return NULL;
    }
    handle->m = m;
    m->public_handle = handle;
    m->sbi_impl_id = AEROVM_SBI_IMPL_ID_DEFAULT;
    m->sbi_impl_version = AEROVM_SBI_IMPL_VERSION_3_0;
    (void)aerovm_snapshot_register(handle, "sbi_v3", handle, sbi_v3_snapshot_save, sbi_v3_snapshot_load);
    (void)aerovm_snapshot_register(handle, "multi_arch", handle, la64_arch_snapshot_save, la64_arch_snapshot_load);
    return handle;
}

aerovm_machine_t *aerovm_create_arch(aerovm_arch_t arch, uint64_t ram_base, uint64_t ram_size, uint32_t num_harts) {
    if (arch != AEROVM_ARCH_RISCV64 && arch != AEROVM_ARCH_LOONGARCH64) return NULL;
    aerovm_machine_t *m = aerovm_create(ram_base, ram_size, num_harts);
    if (m != NULL && arch != AEROVM_ARCH_RISCV64) {
        (void)aerovm_set_arch(m, arch);
    }
    return m;
}

aerovm_arch_t aerovm_get_arch(const aerovm_machine_t *machine) {
    if (machine == NULL || machine->m == NULL) return AEROVM_ARCH_RISCV64;
    return (aerovm_arch_t)machine->m->arch;
}

bool aerovm_set_arch(aerovm_machine_t *machine, aerovm_arch_t arch) {
    if (machine == NULL || machine->m == NULL) return false;
    if (arch != AEROVM_ARCH_RISCV64 && arch != AEROVM_ARCH_LOONGARCH64) return false;
    aerovm_vm_core_t *m = machine->m;
    m->arch = (uint32_t)arch;
    ram_refresh_split_layout_m(m);
    if (arch == AEROVM_ARCH_LOONGARCH64) {
        m->extioi_ipmap[0] = 0x01010101U;
        m->extioi_ipmap[1] = 0x01010101U;
        m->extioi_virt_features = 0x0BU;
        m->extioi_virt_config = 0U;
        memset(m->extioi_nodetype, 0, sizeof(m->extioi_nodetype));
        memset(m->extioi_en, 0, sizeof(m->extioi_en));
        memset(m->extioi_bounce, 0, sizeof(m->extioi_bounce));
        memset(m->extioi_isr, 0, sizeof(m->extioi_isr));
        memset(m->extioi_irq_levels, 0, sizeof(m->extioi_irq_levels));
        memset(m->extioi_coreisr, 0, sizeof(m->extioi_coreisr));
        memset(m->extioi_coremap, 0, sizeof(m->extioi_coremap));
        memset(m->extioi_sw_coremap, 0, sizeof(m->extioi_sw_coremap));
        memset(m->extioi_sw_ipmap, 0, sizeof(m->extioi_sw_ipmap));
    }
    for (uint32_t h = 0U; h < m->num_harts; ++h) {
        aerovm_cpu_t *c = m->harts[h];
        if (c != NULL) {
            c->arch = (uint32_t)arch;
            if (arch == AEROVM_ARCH_RISCV64 && !c->isa_customized) {
                c->isa = k_aerovm_cpu_profiles[0].isa;
            }
            cpu_reset(c, m->ram_base);
        }
    }
    return true;
}

const char *aerovm_arch_name(aerovm_arch_t arch) {
    switch (arch) {
        case AEROVM_ARCH_RISCV64:     return "riscv64";
        case AEROVM_ARCH_LOONGARCH64: return "loongarch64";
        default:                      return "unknown";
    }
}

bool aerovm_parse_arch(const char *name, aerovm_arch_t *out_arch) {
    if (name == NULL || name[0] == '\0') return false;
    char low[32];
    size_t i = 0U;
    for (; name[i] != '\0' && i + 1U < sizeof(low); ++i) {
        char c = name[i];
        low[i] = (c >= 'A' && c <= 'Z') ? (char)(c + ('a' - 'A')) : c;
    }
    low[i] = '\0';
    if (strcmp(low, "riscv64") == 0 || strcmp(low, "riscv") == 0 || strcmp(low, "rv64") == 0) {
        if (out_arch) *out_arch = AEROVM_ARCH_RISCV64;
        return true;
    }
    if (strcmp(low, "loongarch64") == 0 || strcmp(low, "loongarch") == 0 || strcmp(low, "la64") == 0) {
        if (out_arch) *out_arch = AEROVM_ARCH_LOONGARCH64;
        return true;
    }
    return false;
}

uint64_t aerovm_la64_get_csr(const aerovm_machine_t *machine, uint32_t hart, uint32_t csr) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    if (ctx == NULL || ctx->arch != AEROVM_ARCH_LOONGARCH64) return 0ULL;
    return aerovm_la64_csr_read((aerovm_cpu_t *)(uintptr_t)ctx, csr);
}

void aerovm_la64_set_csr(aerovm_machine_t *machine, uint32_t hart, uint32_t csr, uint64_t value) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx == NULL || ctx->arch != AEROVM_ARCH_LOONGARCH64) return;
    aerovm_la64_csr_write(ctx, csr, value);
}

uint8_t aerovm_la64_get_fcc(const aerovm_machine_t *machine, uint32_t hart) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    return (ctx != NULL && ctx->arch == AEROVM_ARCH_LOONGARCH64) ? ctx->la64.fcc : 0U;
}

void aerovm_la64_set_fcc(aerovm_machine_t *machine, uint32_t hart, uint8_t fcc_mask) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx != NULL && ctx->arch == AEROVM_ARCH_LOONGARCH64) ctx->la64.fcc = fcc_mask;
}

uint32_t aerovm_la64_get_fcsr0(const aerovm_machine_t *machine, uint32_t hart) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    return (ctx != NULL && ctx->arch == AEROVM_ARCH_LOONGARCH64) ? ctx->la64.fcsr0 : 0U;
}

void aerovm_la64_set_fcsr0(aerovm_machine_t *machine, uint32_t hart, uint32_t fcsr0) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx != NULL && ctx->arch == AEROVM_ARCH_LOONGARCH64) ctx->la64.fcsr0 = fcsr0 & 0x1F1F031FU;
}

void aerovm_la64_extioi_set_irq(aerovm_machine_t *machine, uint32_t irq, bool high) {
    if (machine == NULL || machine->m == NULL || machine->m->arch != (uint32_t)AEROVM_ARCH_LOONGARCH64) return;
    la64_extioi_set_irq_internal(machine->m, irq, high);
}

void aerovm_destroy(aerovm_machine_t *machine) {
    if (machine == NULL) {
        return;
    }
    aerovm_snap_codec_t *sc = machine->snap_codecs;
    while (sc != NULL) {
        aerovm_snap_codec_t *next = sc->next;
        free(sc->name);
        free(sc);
        sc = next;
    }
    machine->snap_codecs = NULL;
    aerovm_platform_machine_cleanup(machine);
    if (machine->m != NULL && machine->m->fast_uart_unbind_fn != NULL) {
        void (*ufn)(void *) = machine->m->fast_uart_unbind_fn;
        void *uctx = machine->m->fast_uart_ctx;
        __atomic_store_n(&machine->m->fast_uart_base, 0ULL, __ATOMIC_RELEASE);
        __atomic_store_n(&machine->m->fast_uart_tx_enabled, 0U, __ATOMIC_RELEASE);
        machine->m->fast_uart_flush_fn = NULL;
        machine->m->fast_uart_unbind_fn = NULL;
        machine->m->fast_uart_ctx = NULL;
        ufn(uctx);
    }
    destroy_machine(machine->m);
    machine->m = NULL;
    free(machine);
}

uint32_t aerovm_num_harts(const aerovm_machine_t *machine) {
    return (machine != NULL && machine->m != NULL) ? machine->m->num_harts : 0U;
}

void aerovm_set_overcommit_hint(aerovm_machine_t *machine, bool overcommit) {
    if (machine != NULL && machine->m != NULL) {
        __atomic_store_n(&machine->m->is_overcommit, overcommit ? 1U : 0U, __ATOMIC_RELEASE);
    }
}

bool aerovm_consume_ple_yield(aerovm_machine_t *machine, uint32_t hart) {
    if (machine == NULL || machine->m == NULL || hart >= machine->m->num_harts) return false;
    aerovm_cpu_t *ctx = machine->m->harts[hart];
    if (ctx == NULL || ctx->ple_yield_hint == 0U) return false;
    ctx->ple_yield_hint = 0U;
    return true;
}

uint32_t aerovm_host_online_cpus(void) {
    return rv_host_online_cpus();
}

void aerovm_reset(aerovm_machine_t *machine, uint32_t hart, uint64_t entry_pc) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx == NULL) {
        return;
    }
    cpu_reset(ctx, entry_pc);
}

bool aerovm_ram_read(const aerovm_machine_t *machine, uint64_t phys_addr, void *dst, size_t len) {
    if (machine == NULL || machine->m == NULL || (len > 0U && dst == NULL)) {
        return false;
    }
    aerovm_vm_core_t *m = machine->m;
    if (len == 0U) {
        return ram_in_bounds_m(m, phys_addr, 0ULL) || len == 0U;
    }
    uint64_t cur = 0ULL;
    if (!ram_gpa_to_offset_m(m, phys_addr, (uint64_t)len, &cur)) {
        const rv64_aux_mem_slot_t *asl = aux_mem_find_const_m(m, phys_addr, (uint64_t)len);
        if (asl == NULL) {
            return false;
        }
        memcpy(dst, asl->data + (phys_addr - asl->base), len);
        return true;
    }
    uint8_t *out = (uint8_t *)dst;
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

bool aerovm_ram_write(aerovm_machine_t *machine, uint64_t phys_addr, const void *src, size_t len) {
    if (machine == NULL || machine->m == NULL || (len > 0U && src == NULL)) {
        return false;
    }
    aerovm_vm_core_t *m = machine->m;
    if (len == 0U) {
        return ram_in_bounds_m(m, phys_addr, 0ULL) || aux_mem_find_const_m(m, phys_addr, 0ULL) != NULL;
    }
    uint64_t base_off = 0ULL;
    if (!ram_gpa_to_offset_m(m, phys_addr, (uint64_t)len, &base_off)) {
        rv64_aux_mem_slot_t *asl = aux_mem_find_m(m, phys_addr, (uint64_t)len);
        if (asl == NULL) {
            return false;
        }
        memcpy(asl->data + (phys_addr - asl->base), src, len);
        aux_mem_flush_jit_m(m, asl);
        return true;
    }
    aerovm_cpu_t *single_ctx = (m->num_harts == 1U) ? m->harts[0] : NULL;
    const uint8_t *in = (const uint8_t *)src;
    uint64_t cur = base_off;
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
    uint64_t off = base_off;
    size_t left = len;
    while (left > 0U) {
        uint32_t chunk = (left > (size_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)left;
        rv64_jit_smc_write_range_machine(m, off, chunk);
        off += chunk;
        left -= chunk;
    }
    return true;
}

bool aerovm_ram_zero(aerovm_machine_t *machine, uint64_t phys_addr, size_t len) {
    if (machine == NULL || machine->m == NULL) {
        return false;
    }
    aerovm_vm_core_t *m = machine->m;
    if (len == 0U) {
        return ram_in_bounds_m(m, phys_addr, 0ULL) || aux_mem_find_const_m(m, phys_addr, 0ULL) != NULL;
    }
    uint64_t base_off = 0ULL;
    if (!ram_gpa_to_offset_m(m, phys_addr, (uint64_t)len, &base_off)) {
        rv64_aux_mem_slot_t *asl = aux_mem_find_m(m, phys_addr, (uint64_t)len);
        if (asl == NULL) {
            return false;
        }
        memset(asl->data + (phys_addr - asl->base), 0, len);
        aux_mem_flush_jit_m(m, asl);
        return true;
    }
    aerovm_cpu_t *single_ctx = (m->num_harts == 1U) ? m->harts[0] : NULL;
    uint64_t cur = base_off;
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
    rv64_jit_smc_write_range_machine(m, base_off,
                                     (uint32_t)((len > (size_t)UINT32_MAX) ? UINT32_MAX : len));
    return true;
}

#ifndef AEROVM_IOV_SEG_DEFINED
#define AEROVM_IOV_SEG_DEFINED
struct aerovm_iov_seg {
    void *base;
    size_t len;
};
#endif

/* Map a guest physical range [phys_addr, phys_addr + len) directly to host memory iovec segments
 * for zero-copy VirtIO DMA (`preadv`/`pwritev`), allocating backing pages & notifying SMC on writes! */
size_t aerovm_ram_map_iov_internal(aerovm_machine_t *machine, uint64_t phys_addr,
                                   size_t len, bool write_to_ram,
                                   struct aerovm_iov_seg *out_segs, size_t max_segs) {
    if (machine == NULL || machine->m == NULL || len == 0U || out_segs == NULL || max_segs == 0U) {
        return 0U;
    }
    aerovm_vm_core_t *m = machine->m;
    uint64_t base_off = 0ULL;
    if (!ram_gpa_to_offset_m(m, phys_addr, (uint64_t)len, &base_off)) {
        if (write_to_ram) {
            rv64_aux_mem_slot_t *asl = aux_mem_find_m(m, phys_addr, (uint64_t)len);
            if (asl == NULL || asl->read_only) return 0U;
            out_segs[0].base = asl->data + (phys_addr - asl->base);
            out_segs[0].len = len;
            aux_mem_flush_jit_m(m, asl);
            return 1U;
        } else {
            const rv64_aux_mem_slot_t *asl = aux_mem_find_const_m(m, phys_addr, (uint64_t)len);
            if (asl == NULL) return 0U;
            out_segs[0].base = asl->data + (phys_addr - asl->base);
            out_segs[0].len = len;
            return 1U;
        }
    }
    aerovm_cpu_t *single_ctx = (m->num_harts == 1U) ? m->harts[0] : NULL;
    uint64_t cur = base_off;
    size_t remaining = len;
    size_t nseg = 0U;
    while (remaining > 0U) {
        uint32_t page_idx = (uint32_t)(cur >> RV_RAM_PAGE_SHIFT);
        uint32_t page_off = (uint32_t)(cur & RV_RAM_PAGE_MASK);
        size_t chunk = (size_t)RV_RAM_PAGE_SIZE - page_off;
        if (chunk > remaining) chunk = remaining;
        if (write_to_ram) {
            uint8_t *page = ram_get_or_alloc_page_m(m, single_ctx, page_idx);
            if (page == NULL) return 0U;
            uint8_t *ptr = page + page_off;
            if (nseg > 0U && (uint8_t *)out_segs[nseg - 1U].base + out_segs[nseg - 1U].len == ptr) {
                out_segs[nseg - 1U].len += chunk;
            } else {
                if (nseg >= max_segs) return 0U;
                out_segs[nseg].base = ptr;
                out_segs[nseg].len = chunk;
                nseg++;
            }
        } else {
            const uint8_t *page = __atomic_load_n(&m->pages[page_idx], __ATOMIC_ACQUIRE);
            if (page != NULL) {
                uint8_t *ptr = (uint8_t *)(uintptr_t)(page + page_off);
                if (nseg > 0U && (uint8_t *)out_segs[nseg - 1U].base + out_segs[nseg - 1U].len == ptr) {
                    out_segs[nseg - 1U].len += chunk;
                } else {
                    if (nseg >= max_segs) return 0U;
                    out_segs[nseg].base = ptr;
                    out_segs[nseg].len = chunk;
                    nseg++;
                }
            } else {
                size_t zrem = chunk;
                while (zrem > 0U) {
                    if (nseg >= max_segs) return 0U;
                    size_t ztake = zrem > 4096U ? 4096U : zrem;
                    out_segs[nseg].base = (void *)(uintptr_t)k_zero_page_4k;
                    out_segs[nseg].len = ztake;
                    nseg++;
                    zrem -= ztake;
                }
            }
        }
        cur += chunk;
        remaining -= chunk;
    }
    if (write_to_ram) {
        if (m->harts[0] != NULL) {
            invalidate_reservation(m->harts[0], phys_addr, (uint64_t)len);
        }
        uint64_t off = base_off;
        size_t left = len;
        while (left > 0U) {
            uint32_t chunk = (left > (size_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)left;
            rv64_jit_smc_write_range_machine(m, off, chunk);
            off += chunk;
            left -= chunk;
        }
    }
    return nseg;
}

uint64_t aerovm_get_reg(const aerovm_machine_t *machine, uint32_t hart, uint32_t index) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    if (ctx == NULL || index >= 32U) {
        return 0ULL;
    }
    return (index == 0U) ? 0ULL : ctx->regs[index];
}

void aerovm_set_reg(aerovm_machine_t *machine, uint32_t hart, uint32_t index, uint64_t value) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx == NULL || index == 0U || index >= 32U) {
        return;
    }
    ctx->regs[index] = value;
}

uint64_t aerovm_get_pc(const aerovm_machine_t *machine, uint32_t hart) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    return (ctx != NULL) ? ctx->pc : 0ULL;
}

void aerovm_set_pc(aerovm_machine_t *machine, uint32_t hart, uint64_t pc) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx != NULL) {
        ctx->pc = pc;
    }
}

void aerovm_set_privilege(aerovm_machine_t *machine, uint32_t hart, int privilege) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx == NULL) return;
    if (RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
        if (privilege >= 0 && privilege <= 3) {
            ctx->la64.crmd = (ctx->la64.crmd & ~LA64_CRMD_PLV_MASK) | ((uint64_t)privilege & 3ULL);
            la64_sync_priv_mirror(ctx);
            rv64_softmmu_sync_active(ctx);
        }
        return;
    }
    if (privilege == RV_PRIV_U || privilege == RV_PRIV_S || privilege == RV_PRIV_M) {
        ctx->privilege = (int32_t)privilege;
    }
}

void aerovm_set_jit_enabled(aerovm_machine_t *machine, bool enabled) {
    if (machine == NULL || machine->m == NULL) {
        return;
    }
    for (uint32_t h = 0U; h < machine->m->num_harts; ++h) {
        if (machine->m->harts[h] != NULL) {
            machine->m->harts[h]->jit_enabled = enabled ? 1 : 0;
        }
    }
}

bool aerovm_is_jit_active(const aerovm_machine_t *machine, uint32_t hart) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    return ctx != NULL && ctx->jit != NULL;
}

int32_t aerovm_jit_compiled_blocks(const aerovm_machine_t *machine, uint32_t hart) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    return (ctx != NULL) ? rv64_jit_compiled_blocks(ctx) : 0;
}

uint64_t aerovm_jit_total_compiled_blocks(const aerovm_machine_t *machine, uint32_t hart) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    return (ctx != NULL) ? rv64_jit_total_compiled_blocks(ctx) : 0ULL;
}

uint64_t aerovm_jit_cache_flushes(const aerovm_machine_t *machine, uint32_t hart) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    return (ctx != NULL) ? rv64_jit_cache_flushes(ctx) : 0ULL;
}

uint64_t aerovm_jit_exec_steps(const aerovm_machine_t *machine, uint32_t hart) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    return (ctx != NULL) ? ctx->jit_exec_steps : 0ULL;
}

void aerovm_machine_flush_fast_uart(aerovm_machine_t *machine);

int aerovm_run_slice(aerovm_machine_t *machine, uint32_t hart, int32_t max_steps,
                      const aerovm_clint_t *clint, aerovm_slice_result_t *out) {
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx == NULL) {
        return AEROVM_EXIT_BUDGET;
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
    if (RV_UNLIKELY(raw[12] != 0)) {
        aerovm_machine_flush_fast_uart(machine);
    }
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

bool aerovm_complete_mmio(aerovm_machine_t *machine, uint32_t hart, uint64_t read_value,
                           bool fault, uint64_t fault_cause, uint64_t fault_tval) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx == NULL) {
        return false;
    }
    return complete_mmio_core(ctx, read_value, fault, fault_cause, fault_tval, false);
}

void aerovm_advance_pc_after_ecall(aerovm_machine_t *machine, uint32_t hart) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx == NULL) {
        return;
    }
    ctx->pc += (uint64_t)(uint32_t)ctx->pending_ecall_len;
    ctx->mcycle++;
    ctx->minstret++;
    ctx->clint_insn_accum++;
}

void aerovm_set_mip(aerovm_machine_t *machine, uint32_t hart, uint64_t mip) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx != NULL) {
        __atomic_store_n(&ctx->mip, mip, __ATOMIC_RELEASE);
    }
}

void aerovm_update_mip_bits(aerovm_machine_t *machine, uint32_t hart,
                             uint64_t set_bits, uint64_t clear_bits) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx == NULL) {
        return;
    }
    rv64_mip_update_atomic(ctx, set_bits, clear_bits);
    if (RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64) &&
        (ctx->num_harts <= 1U || __atomic_load_n(&ctx->in_slice, __ATOMIC_ACQUIRE) == 0U)) {
        la64_sync_ext_irq_from_mip(ctx);
    }
    if (set_bits != 0ULL && ctx->num_harts > 1U) {
        __atomic_fetch_or(&ctx->async_exit_flags, RV_EXIT_FLAG_IRQ, __ATOMIC_SEQ_CST);
    }
}

void aerovm_set_hart_wake_cb(aerovm_machine_t *machine, aerovm_hart_wake_fn fn, void *user) {
    if (machine == NULL || machine->m == NULL) return;
    machine->m->on_hart_wake_user = user;
    __atomic_store_n(&machine->m->on_hart_wake, fn, __ATOMIC_RELEASE);
}

void aerovm_set_mttcg_active(aerovm_machine_t *machine, bool active) {
    if (machine == NULL || machine->m == NULL) return;
    __atomic_store_n(&machine->m->mttcg_active, active ? 1U : 0U, __ATOMIC_SEQ_CST);
}

void aerovm_request_stop_all(aerovm_machine_t *machine) {
    if (machine == NULL || machine->m == NULL) return;
    aerovm_vm_core_t *m = machine->m;
    for (uint32_t h = 0U; h < m->num_harts; ++h) {
        if (m->harts[h] != NULL) {
            __atomic_fetch_or(&m->harts[h]->async_exit_flags, RV_EXIT_FLAG_STOP, __ATOMIC_SEQ_CST);
        }
    }
}

void aerovm_clear_stop_all(aerovm_machine_t *machine) {
    if (machine == NULL || machine->m == NULL) return;
    aerovm_vm_core_t *m = machine->m;
    for (uint32_t h = 0U; h < m->num_harts; ++h) {
        if (m->harts[h] != NULL) {
            __atomic_fetch_and(&m->harts[h]->async_exit_flags, ~RV_EXIT_FLAG_STOP, __ATOMIC_SEQ_CST);
        }
    }
}

uint64_t aerovm_hart_wake_irq_mask(const aerovm_machine_t *machine, uint32_t hart) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    if (ctx == NULL) return 0ULL;
    if (ctx->arch == AEROVM_ARCH_LOONGARCH64) return RV_MIP_ALL_MASK;
    uint64_t mie = ctx->mie & RV_MIP_ALL_MASK;
    return (mie != 0ULL) ? mie : RV_MIP_ALL_MASK;
}

bool aerovm_hart_has_wake_event(aerovm_machine_t *machine, uint32_t hart, uint64_t now_ticks) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx == NULL) return false;
    if (ctx->arch == AEROVM_ARCH_LOONGARCH64) {
        la64_timer_tick(ctx, now_ticks);
        la64_sync_ext_irq_from_mip(ctx);
        return la64_pending_irqs(ctx) != 0ULL;
    }
    if (machine->m != NULL && hart < RV_MAX_HARTS &&
        __atomic_load_n(&machine->m->clint_sbi_timer_armed[hart], __ATOMIC_ACQUIRE) != 0U) {
        uint64_t stc = __atomic_load_n(&machine->m->clint_stimecmp[hart], __ATOMIC_ACQUIRE);
        if (stc != UINT64_MAX && now_ticks >= stc) {
            rv64_mip_update_atomic(ctx, RV_MIP_STIP, 0ULL);
        }
    }
    uint64_t mie = ctx->mie & RV_MIP_ALL_MASK;
    uint64_t eff_mie = (mie != 0ULL) ? mie : RV_MIP_ALL_MASK;
    return (rv64_mip_load_atomic(ctx) & eff_mie) != 0ULL;
}

uint64_t aerovm_hart_next_timer_deadline(const aerovm_machine_t *machine, uint32_t hart) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    if (ctx == NULL) return UINT64_MAX;
    if (ctx->arch == AEROVM_ARCH_LOONGARCH64) {
        return ctx->la64.timer_active ? ctx->la64.timer_deadline : UINT64_MAX;
    }
    if (machine->m != NULL && hart < RV_MAX_HARTS &&
        __atomic_load_n(&machine->m->clint_sbi_timer_armed[hart], __ATOMIC_ACQUIRE) != 0U &&
        (aerovm_hart_wake_irq_mask(machine, hart) & RV_MIP_STIP) != 0ULL) {
        return __atomic_load_n(&machine->m->clint_stimecmp[hart], __ATOMIC_ACQUIRE);
    }
    return UINT64_MAX;
}

uint64_t aerovm_get_mip(const aerovm_machine_t *machine, uint32_t hart) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    return (ctx != NULL) ? rv64_mip_load_atomic(ctx) : 0ULL;
}

uint64_t aerovm_ram_base(const aerovm_machine_t *machine) {
    return (machine != NULL && machine->m != NULL) ? machine->m->ram_base : 0ULL;
}
uint64_t aerovm_ram_size(const aerovm_machine_t *machine) {
    return (machine != NULL && machine->m != NULL) ? machine->m->ram_size : 0ULL;
}
void aerovm_ram_clear(aerovm_machine_t *machine) {
    if (machine == NULL || machine->m == NULL) return;
    ram_clear_m(machine->m);
    for (uint32_t h = 0; h < machine->m->num_harts; ++h) {
        if (machine->m->harts[h] != NULL) {
            aerovm_cpu_t *ctx = machine->m->harts[h];
            rv64_softmmu_flush_all(ctx);
        }
    }
}

/* Pure-C PFlash mirror hooks shared by the standalone PFlash device and JNI. */
bool aerovm_machine_pflash_configure(aerovm_machine_t *machine, int slot, uint64_t base,
                                      uint64_t size, const uint8_t *fill_per_64k) {
    if (machine == NULL || machine->m == NULL || slot < 0 || slot >= (int)RV_MAX_PFLASH_SLOTS) return false;
    aerovm_vm_core_t *m = machine->m;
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
void aerovm_machine_pflash_set_array(aerovm_machine_t *machine, int slot, bool array_mode) {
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
void aerovm_machine_pflash_fill_range(aerovm_machine_t *machine, int slot, uint64_t offset,
                                       uint64_t len, uint8_t fill_byte) {
    if (machine == NULL || machine->m == NULL || slot < 0 || slot >= (int)RV_MAX_PFLASH_SLOTS || len == 0ULL) return;
    aerovm_vm_core_t *m = machine->m;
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
void aerovm_machine_pflash_patch(aerovm_machine_t *machine, int slot, uint64_t offset,
                                  const uint8_t *data, size_t len) {
    if (machine == NULL || machine->m == NULL || slot < 0 || slot >= (int)RV_MAX_PFLASH_SLOTS ||
        data == NULL || len == 0U) return;
    aerovm_vm_core_t *m = machine->m;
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

/* Shared zero-VM-exit SoftMMU linear 32bpp VRAM hooks (32x32 dirty tiles + 4 KiB dirty pages). */
uint32_t aerovm_machine_configure_vram(aerovm_machine_t *machine, uint64_t base_addr,
                                        uint32_t width, uint32_t height, uint32_t aperture_bytes,
                                        bool clear_memory) {
    if (machine == NULL || machine->m == NULL) return 0U;
    aerovm_vm_core_t *m = machine->m;
    if (width == 0U || height == 0U || aperture_bytes == 0U) {
        vram_destroy_m(m);
        return 0U;
    }
    if ((base_addr & 0xFFFULL) != 0ULL) return 0U;
    uint64_t scan_bytes = (uint64_t)width * (uint64_t)height * 4ULL;
    uint64_t ap_bytes = (uint64_t)aperture_bytes < scan_bytes ? scan_bytes : (uint64_t)aperture_bytes;
    /* Align to 4 KiB page boundary so every scanline maps cleanly into SoftMMU fastpath. */
    ap_bytes = (ap_bytes + 4095ULL) & ~4095ULL;
    if (ap_bytes == 0ULL || ap_bytes > RV_VRAM_MAX_BYTES || base_addr > UINT64_MAX - ap_bytes) {
        return 0U;
    }

    uint64_t old_size = m->vram_size;
    uint32_t *old_px = m->vram_pixels;
    bool had_vram = (old_px != NULL || old_size != 0ULL);
    __atomic_store_n(&m->vram_size, 0ULL, __ATOMIC_SEQ_CST);
    if (had_vram) {
        machine_flush_softmmu_all_harts(m);
    }

    uint32_t *px = old_px;
    if (old_px == NULL || old_size != ap_bytes) {
        px = (uint32_t *)calloc((size_t)(ap_bytes >> 2), sizeof(uint32_t));
        if (px == NULL) {
            if (old_px != NULL && old_size != 0ULL) {
                __atomic_store_n(&m->vram_size, old_size, __ATOMIC_RELEASE);
            }
            return 0U;
        }
        if (!clear_memory && old_px != NULL && old_size > 0ULL) {
            uint64_t copy_bytes = old_size < ap_bytes ? old_size : ap_bytes;
            memcpy(px, old_px, (size_t)copy_bytes);
        }
        free(old_px);
    } else if (clear_memory) {
        memset(px, 0, (size_t)ap_bytes);
    }

    m->vram_pixels = px;
    m->vram_base = base_addr;
    m->vram_w = width;
    m->vram_h = height;
    m->vram_scanout_pixels = width * height;
    m->vram_tiles_x = (width + 31U) >> 5;
    m->vram_tiles_y = (height + 31U) >> 5;
    m->vram_w_recip_mul = vram_compute_recip(width);
    memset(m->vram_dirty_tiles, 0, sizeof(m->vram_dirty_tiles));
    memset(m->vram_dirty_pages, 0, sizeof(m->vram_dirty_pages));
    __atomic_store_n(&m->vram_dirty_page_count, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->vram_has_writes, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->vram_softmmu_mapped_w, 0U, __ATOMIC_RELEASE);
    __atomic_add_fetch(&m->vram_w_flush_gen, 1U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->vram_size, ap_bytes, __ATOMIC_RELEASE);
    return (uint32_t)ap_bytes;
}

uint32_t *aerovm_machine_vram_pixels(aerovm_machine_t *machine, uint32_t *out_width,
                                      uint32_t *out_height, uint64_t *out_aperture_bytes) {
    if (machine == NULL || machine->m == NULL || machine->m->vram_pixels == NULL ||
        __atomic_load_n(&machine->m->vram_size, __ATOMIC_ACQUIRE) == 0ULL) {
        if (out_width) *out_width = 0U;
        if (out_height) *out_height = 0U;
        if (out_aperture_bytes) *out_aperture_bytes = 0ULL;
        return NULL;
    }
    aerovm_vm_core_t *m = machine->m;
    if (out_width) *out_width = m->vram_w;
    if (out_height) *out_height = m->vram_h;
    if (out_aperture_bytes) *out_aperture_bytes = __atomic_load_n(&m->vram_size, __ATOMIC_ACQUIRE);
    return m->vram_pixels;
}

bool aerovm_machine_vram_has_writes(const aerovm_machine_t *machine) {
    if (machine == NULL || machine->m == NULL) return false;
    return __atomic_load_n(&machine->m->vram_has_writes, __ATOMIC_ACQUIRE) != 0U;
}

bool aerovm_machine_set_vram_alias(aerovm_machine_t *machine, uint64_t alias_base) {
    if (machine == NULL || machine->m == NULL) return false;
    if ((alias_base & 0xFFFULL) != 0ULL ||
        (alias_base != 0ULL && alias_base > UINT64_MAX - RV_VRAM_MAX_BYTES)) {
        return false;
    }
    aerovm_vm_core_t *m = machine->m;
    if (m->vram_alias_base == alias_base) return true;
    uint64_t cur_size = __atomic_load_n(&m->vram_size, __ATOMIC_ACQUIRE);
    if (cur_size != 0ULL) {
        __atomic_store_n(&m->vram_size, 0ULL, __ATOMIC_SEQ_CST);
        machine_flush_softmmu_all_harts(m);
        m->vram_alias_base = alias_base;
        __atomic_store_n(&m->vram_softmmu_mapped_w, 0U, __ATOMIC_RELEASE);
        __atomic_add_fetch(&m->vram_w_flush_gen, 1U, __ATOMIC_RELEASE);
        __atomic_store_n(&m->vram_size, cur_size, __ATOMIC_RELEASE);
    } else {
        m->vram_alias_base = alias_base;
    }
    return true;
}

void aerovm_set_io_time_hold(aerovm_machine_t *machine, bool hold) {
    if (machine == NULL || machine->m == NULL) return;
    __atomic_store_n(&machine->m->io_time_hold, hold ? 1U : 0U, __ATOMIC_RELEASE);
}

bool aerovm_get_io_time_hold(const aerovm_machine_t *machine) {
    if (machine == NULL || machine->m == NULL) return false;
    return __atomic_load_n(&machine->m->io_time_hold, __ATOMIC_ACQUIRE) != 0U;
}

bool aerovm_machine_bind_fast_uart(aerovm_machine_t *machine, uint64_t base_addr,
                                   bool tx_enabled, bool rx_pending,
                                   void (*flush_fn)(void *ctx),
                                   void (*unbind_fn)(void *ctx),
                                   void *ctx) {
    if (machine == NULL || machine->m == NULL || base_addr == 0ULL) return false;
    aerovm_vm_core_t *m = machine->m;
    while (__atomic_exchange_n(&m->fast_uart_tx_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {}
    if (m->fast_uart_ctx != NULL && m->fast_uart_ctx != ctx) {
        __atomic_store_n(&m->fast_uart_tx_lock, 0U, __ATOMIC_RELEASE);
        return false;
    }
    if (m->fast_uart_tx_ring == NULL) {
        m->fast_uart_tx_ring = (uint8_t *)malloc(RV_FAST_UART_RING_SIZE);
        if (m->fast_uart_tx_ring == NULL) {
            __atomic_store_n(&m->fast_uart_tx_lock, 0U, __ATOMIC_RELEASE);
            return false;
        }
        m->fast_uart_tx_cap = RV_FAST_UART_RING_SIZE;
        m->fast_uart_tx_head = 0U;
        m->fast_uart_tx_tail = 0U;
        __atomic_store_n(&m->fast_uart_tx_count, 0U, __ATOMIC_RELAXED);
    }
    m->fast_uart_flush_fn = flush_fn;
    m->fast_uart_unbind_fn = unbind_fn;
    m->fast_uart_ctx = ctx;
    __atomic_store_n(&m->fast_uart_rx_pending, rx_pending ? 1U : 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->fast_uart_tx_enabled, tx_enabled ? 1U : 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->fast_uart_base, base_addr, __ATOMIC_RELEASE);
    __atomic_store_n(&m->fast_uart_tx_lock, 0U, __ATOMIC_RELEASE);
    return true;
}

void aerovm_machine_unbind_fast_uart(aerovm_machine_t *machine, void *ctx) {
    if (machine == NULL || machine->m == NULL) return;
    aerovm_vm_core_t *m = machine->m;
    while (__atomic_exchange_n(&m->fast_uart_tx_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {}
    if (m->fast_uart_ctx == ctx) {
        __atomic_store_n(&m->fast_uart_base, 0ULL, __ATOMIC_RELEASE);
        __atomic_store_n(&m->fast_uart_tx_enabled, 0U, __ATOMIC_RELEASE);
        __atomic_store_n(&m->fast_uart_rx_pending, 0U, __ATOMIC_RELEASE);
        m->fast_uart_tx_head = 0U;
        m->fast_uart_tx_tail = 0U;
        __atomic_store_n(&m->fast_uart_tx_count, 0U, __ATOMIC_RELEASE);
        m->fast_uart_flush_fn = NULL;
        m->fast_uart_unbind_fn = NULL;
        m->fast_uart_ctx = NULL;
    }
    __atomic_store_n(&m->fast_uart_tx_lock, 0U, __ATOMIC_RELEASE);
}

void aerovm_machine_set_fast_uart_state(aerovm_machine_t *machine, void *ctx,
                                        bool tx_enabled, bool rx_pending) {
    if (machine == NULL || machine->m == NULL) return;
    aerovm_vm_core_t *m = machine->m;
    if (m->fast_uart_ctx != ctx) return;
    __atomic_store_n(&m->fast_uart_rx_pending, rx_pending ? 1U : 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->fast_uart_tx_enabled, tx_enabled ? 1U : 0U, __ATOMIC_RELEASE);
}

size_t aerovm_machine_drain_fast_uart_tx(aerovm_machine_t *machine, uint8_t *dst, size_t cap) {
    if (machine == NULL || machine->m == NULL || dst == NULL || cap == 0U) return 0U;
    aerovm_vm_core_t *m = machine->m;
    if (__atomic_load_n(&m->fast_uart_tx_count, __ATOMIC_ACQUIRE) == 0U) return 0U;
    while (__atomic_exchange_n(&m->fast_uart_tx_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {}
    uint32_t count = __atomic_load_n(&m->fast_uart_tx_count, __ATOMIC_RELAXED);
    size_t take = (size_t)count < cap ? (size_t)count : cap;
    uint32_t rcap = m->fast_uart_tx_cap;
    uint32_t head = m->fast_uart_tx_head;
    if (m->fast_uart_tx_ring != NULL && rcap > 0U) {
        for (size_t i = 0U; i < take; ++i) {
            dst[i] = m->fast_uart_tx_ring[head];
            head++;
            if (head >= rcap) head = 0U;
        }
        m->fast_uart_tx_head = head;
        __atomic_store_n(&m->fast_uart_tx_count, count - (uint32_t)take, __ATOMIC_RELEASE);
    } else {
        take = 0U;
    }
    __atomic_store_n(&m->fast_uart_tx_lock, 0U, __ATOMIC_RELEASE);
    return take;
}

uint64_t aerovm_machine_fast_uart_base(const aerovm_machine_t *machine) {
    if (machine == NULL || machine->m == NULL) return 0ULL;
    return __atomic_load_n(&machine->m->fast_uart_base, __ATOMIC_ACQUIRE);
}

void aerovm_machine_flush_fast_uart(aerovm_machine_t *machine) {
    if (machine == NULL || machine->m == NULL) return;
    aerovm_vm_core_t *m = machine->m;
    if (__atomic_load_n(&m->fast_uart_tx_count, __ATOMIC_ACQUIRE) == 0U) return;
    void (*fn)(void *) = m->fast_uart_flush_fn;
    void *ctx = m->fast_uart_ctx;
    if (fn != NULL && ctx != NULL) {
        fn(ctx);
    }
}

bool aerovm_machine_vram_consume_dirty(aerovm_machine_t *machine,
                                        uint64_t *out_dirty_tiles,
                                        size_t max_tile_words) {
    size_t cap = max_tile_words < 64U ? max_tile_words : 64U;
    if (machine == NULL || machine->m == NULL) {
        if (out_dirty_tiles != NULL && cap > 0U) memset(out_dirty_tiles, 0, cap * sizeof(uint64_t));
        return false;
    }
    aerovm_vm_core_t *m = machine->m;
    if (__atomic_load_n(&m->vram_has_writes, __ATOMIC_ACQUIRE) == 0U) {
        if (out_dirty_tiles != NULL && cap > 0U) memset(out_dirty_tiles, 0, cap * sizeof(uint64_t));
        return false;
    }
    __atomic_store_n(&m->vram_has_writes, 0U, __ATOMIC_RELEASE);
    for (uint32_t i = 0U; i < 64U; ++i) {
        (void)__atomic_exchange_n(&m->vram_dirty_pages[i], 0ULL, __ATOMIC_ACQ_REL);
    }
    __atomic_store_n(&m->vram_dirty_page_count, 0U, __ATOMIC_RELEASE);
    for (size_t i = 0U; i < 64U; ++i) {
        uint64_t w = __atomic_exchange_n(&m->vram_dirty_tiles[i], 0ULL, __ATOMIC_ACQ_REL);
        if (out_dirty_tiles != NULL && i < cap) out_dirty_tiles[i] = w;
    }
    if (__atomic_exchange_n(&m->vram_softmmu_mapped_w, 0U, __ATOMIC_ACQ_REL) != 0U) {
        uint32_t gen = __atomic_add_fetch(&m->vram_w_flush_gen, 1U, __ATOMIC_RELEASE);
        if (m->num_harts == 1U && m->harts[0] != NULL &&
            __atomic_load_n(&m->harts[0]->in_slice, __ATOMIC_SEQ_CST) == 0U) {
            rv64_softmmu_invalidate_vram_w(m->harts[0]);
            m->harts[0]->vram_w_seen_gen = gen;
        } else {
            for (uint32_t h = 0U; h < m->num_harts; ++h) {
                if (m->harts[h] != NULL) {
                    __atomic_fetch_or(&m->harts[h]->async_exit_flags,
                                      RV_EXIT_FLAG_VRAM_FLUSH, __ATOMIC_SEQ_CST);
                }
            }
        }
    }
    return true;
}

void aerovm_machine_vram_mark_written(aerovm_machine_t *machine, bool has_writes) {
    if (machine == NULL || machine->m == NULL) return;
    if (has_writes) {
        __atomic_store_n(&machine->m->vram_has_writes, 1U, __ATOMIC_RELEASE);
    } else {
        (void)aerovm_machine_vram_consume_dirty(machine, NULL, 0U);
    }
}

void aerovm_flush_tlb(aerovm_machine_t *machine, uint32_t hart) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx == NULL) return;
    tlb_flush(ctx);
    rv64_softmmu_sync_active(ctx);
}
void aerovm_flush_jit(aerovm_machine_t *machine, uint32_t hart) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx != NULL && ctx->jit != NULL) rv64_jit_flush(ctx);
}
void aerovm_set_hart_state(aerovm_machine_t *machine, uint32_t hart, int state) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx != NULL) __atomic_store_n(&ctx->hart_state, (uint32_t)state, __ATOMIC_RELEASE);
}
int aerovm_get_hart_state(const aerovm_machine_t *machine, uint32_t hart) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    return ctx != NULL ? (int)__atomic_load_n(&ctx->hart_state, __ATOMIC_ACQUIRE) : -1;
}
uint64_t aerovm_enqueue_rfence(aerovm_machine_t *machine, uint32_t hart, uint32_t mask,
                                uint64_t va, uint64_t size) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx == NULL || mask == 0U) return 0ULL;
    return (uint64_t)rv64_enqueue_rfence_hart(ctx, mask, va, size);
}
uint64_t aerovm_rfence_ack_seq(const aerovm_machine_t *machine, uint32_t hart) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    if (ctx == NULL) return 0ULL;
    return __atomic_load_n(&ctx->rfence_ack_seq, __ATOMIC_ACQUIRE);
}
bool aerovm_poll_hart_async(aerovm_machine_t *machine, uint32_t hart) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx == NULL) return false;
    return rv64_process_async_flags(ctx);
}
void aerovm_set_live_wallclock(aerovm_machine_t *machine, uint64_t anchor_mtime, bool enabled) {
    if (machine == NULL || machine->m == NULL) return;
    aerovm_vm_core_t *m = machine->m;
    uint32_t seq = __atomic_load_n(&m->mtime_anchor_seq, __ATOMIC_RELAXED);
    __atomic_store_n(&m->mtime_anchor_seq, (seq + 1U) | 1U, __ATOMIC_RELEASE);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    __atomic_store_n(&m->mtime_anchor_ns, rv_host_monotonic_ns(), __ATOMIC_RELAXED);
    __atomic_store_n(&m->mtime_anchor_val, anchor_mtime, __ATOMIC_RELAXED);
    __atomic_store_n(&m->mtime_live_wallclock, enabled ? 1U : 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->mtime_anchor_seq, ((seq + 1U) | 1U) + 1U, __ATOMIC_RELEASE);
}
bool aerovm_get_live_mtime(const aerovm_machine_t *machine, uint64_t *out_mtime) {
    if (out_mtime != NULL) *out_mtime = 0ULL;
    if (machine == NULL || machine->m == NULL || out_mtime == NULL) return false;
    return rv_read_machine_live_mtime(machine->m, out_mtime);
}

void aerovm_set_ebreak_hook(aerovm_machine_t *machine, aerovm_ebreak_hook_fn fn, void *user) {
    if (machine == NULL || machine->m == NULL) return;
    machine->m->ebreak_hook_user = user;
    __atomic_store_n(&machine->m->ebreak_hook, fn, __ATOMIC_RELEASE);
}

void aerovm_set_host_sbi_enabled(aerovm_machine_t *machine, bool enabled) {
    if (machine == NULL || machine->m == NULL) return;
    for (uint32_t h = 0; h < machine->m->num_harts; ++h) {
        if (machine->m->harts[h] != NULL) {
            machine->m->harts[h]->host_sbi_enabled = enabled ? 2 : 0;
        }
    }
}

void aerovm_set_sbi_identity(aerovm_machine_t *machine, uint64_t impl_id, uint64_t impl_version) {
    if (machine == NULL || machine->m == NULL) return;
    machine->m->sbi_impl_id = impl_id;
    machine->m->sbi_impl_id_set = 1U;
    if (impl_version != 0ULL) machine->m->sbi_impl_version = impl_version;
}

uint64_t aerovm_get_sbi_impl_id(const aerovm_machine_t *machine) {
    if (machine == NULL || machine->m == NULL) return AEROVM_SBI_IMPL_ID_DEFAULT;
    if (machine->m->sbi_impl_id != 0ULL || machine->m->sbi_impl_id_set != 0U) return machine->m->sbi_impl_id;
    return AEROVM_SBI_IMPL_ID_DEFAULT;
}

void aerovm_sbi_stats(const aerovm_machine_t *machine, uint32_t hart,
                       uint64_t *out_fastpath_calls, uint64_t *out_slowpath_calls) {
    if (out_fastpath_calls) *out_fastpath_calls = 0ULL;
    if (out_slowpath_calls) *out_slowpath_calls = 0ULL;
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    if (ctx == NULL) return;
    if (out_fastpath_calls) *out_fastpath_calls = ctx->sbi.fastpath_calls;
    if (out_slowpath_calls) *out_slowpath_calls = ctx->sbi.slowpath_calls;
}

void aerovm_boot_supervisor(aerovm_machine_t *machine, uint32_t hart, uint64_t entry_pc,
                             uint64_t dtb_pa) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx == NULL) return;
    if (ctx->arch == AEROVM_ARCH_LOONGARCH64) {
        cpu_reset(ctx, entry_pc);
        /* Standard LoongArch64 Linux / UEFI ExitBootServices entry environment:
         *   DMW0 = 0x8000_xxxx_xxxx_xxxx (Uncached MMIO, PLV0)
         *   DMW1 = 0x9000_xxxx_xxxx_xxxx (Cached RAM, PLV0)
         *   EUEN.FPE = 1, 3-level 4 KiB PWCL + HPTW_En */
        ctx->la64.dmw[0] = 0x8000000000000001ULL;
        ctx->la64.dmw[1] = 0x9000000000000011ULL;
        if ((entry_pc >> 60) == 0x8ULL || (entry_pc >> 60) == 0x9ULL) {
            ctx->la64.crmd = LA64_CRMD_PG | (1ULL << 5) | (1ULL << 7);
        } else {
            ctx->la64.crmd = LA64_CRMD_PG | (1ULL << 5) | (1ULL << 7);
            ctx->pc = 0x9000000000000000ULL | (entry_pc & LA64_PHYS_MASK);
        }
        ctx->la64.euen = LA64_EUEN_FPE;
        ctx->la64.pwcl = 12ULL | (9ULL << 5) | (21ULL << 10) | (9ULL << 15) | (30ULL << 20) | (9ULL << 25);
        ctx->la64.pwch = LA64_PWCH_HPTW_EN;
        la64_sync_priv_mirror(ctx);
        __atomic_store_n(&ctx->hart_state, RV_HART_STATE_STARTED, __ATOMIC_RELEASE);
        ctx->regs[4] = 0ULL;    /* $a0: fw_arg0 (0 = FDT direct boot unless overridden by EFI table) */
        ctx->regs[5] = dtb_pa;  /* $a1: fw_arg1 */
        ctx->regs[6] = dtb_pa;  /* $a2: fw_arg2 */
        rv64_softmmu_flush_all(ctx);
        if (ctx->jit != NULL) rv64_jit_flush(ctx);
        return;
    }
    cpu_reset(ctx, entry_pc);
    ctx->misa = (2ULL << 62) | (1ULL << 0) | (1ULL << 2) | (1ULL << 3) | (1ULL << 5) |
                (1ULL << 8) | (1ULL << 12) | (1ULL << 18) | (1ULL << 20) | (1ULL << 21);
    ctx->medeleg = 0xB1FFULL;
    ctx->mideleg = (1ULL << 1) | (1ULL << 5) | (1ULL << 9);
    ctx->mcounteren = 0x7ULL;
    ctx->satp = 0ULL;
    if ((ctx->isa.priv_mask & AEROVM_PRIV_S) != 0U) {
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


bool aerovm_set_hart_isa(aerovm_machine_t *machine, uint32_t hart, const aerovm_isa_config_t *cfg) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx == NULL || cfg == NULL) return false;
    aerovm_isa_config_t norm = *cfg;
    rv64_normalize_isa_config(&norm);
    ctx->isa = norm;
    ctx->isa_customized = 1U;
    ctx->misa = rv64_compute_misa(&ctx->isa);
    csr_set_mstatus(ctx, ctx->mstatus);
    if ((ctx->isa.priv_mask & AEROVM_PRIV_S) == 0U) {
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

bool aerovm_get_hart_isa(const aerovm_machine_t *machine, uint32_t hart, aerovm_isa_config_t *out_cfg) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    if (ctx == NULL || out_cfg == NULL) return false;
    *out_cfg = ctx->isa;
    return true;
}

bool aerovm_is_hart_isa_customized(const aerovm_machine_t *machine, uint32_t hart) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    return ctx != NULL && ctx->isa_customized != 0U;
}

bool aerovm_set_hart_profile(aerovm_machine_t *machine, uint32_t hart, const char *profile_or_isa) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx == NULL || profile_or_isa == NULL || profile_or_isa[0] == '\0') return false;

    /* Extract leading profile name up to ',' / '+' first so hyphenated names
     * (sifive-u74, thead-c906, thead-c910, mcu-m) resolve intact. */
    const char *sep = profile_or_isa;
    while (*sep != '\0' && *sep != ',' && *sep != '+') sep++;
    size_t head_len = (size_t)(sep - profile_or_isa);
    aerovm_isa_config_t cfg = ctx->isa;
    bool matched_profile = false;
    if (head_len > 0U && head_len < 64U) {
        char head[64];
        memcpy(head, profile_or_isa, head_len);
        head[head_len] = '\0';
        const aerovm_cpu_profile_t *prof = aerovm_find_cpu_profile(head);
        if (prof != NULL) {
            cfg = prof->isa;
            matched_profile = true;
        } else {
            const char *dash = strchr(head, '-');
            if (dash != NULL && dash > head) {
                size_t dlen = (size_t)(dash - head);
                head[dlen] = '\0';
                prof = aerovm_find_cpu_profile(head);
                if (prof != NULL) {
                    cfg = prof->isa;
                    sep = profile_or_isa + dlen;
                    matched_profile = true;
                }
            }
        }
    }
    if (matched_profile) {
        if (*sep != '\0' && !aerovm_parse_isa_string(sep, &cfg)) {
            return false;
        }
        return aerovm_set_hart_isa(machine, hart, &cfg);
    }
    if (!aerovm_parse_isa_string(profile_or_isa, &cfg)) {
        return false;
    }
    return aerovm_set_hart_isa(machine, hart, &cfg);
}

bool aerovm_set_cpu_profile(aerovm_machine_t *machine, const char *profile_or_isa) {
    if (machine == NULL || machine->m == NULL || profile_or_isa == NULL) return false;
    for (uint32_t h = 0U; h < machine->m->num_harts; ++h) {
        if (!aerovm_set_hart_profile(machine, h, profile_or_isa)) return false;
    }
    return true;
}

bool aerovm_register_custom_insn(aerovm_machine_t *machine, uint32_t custom_slot,
                                  aerovm_custom_insn_fn fn, void *user) {
    if (machine == NULL || machine->m == NULL || custom_slot >= 4U) return false;
    aerovm_vm_core_t *m = machine->m;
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

bool aerovm_register_custom_csr(aerovm_machine_t *machine,
                                 aerovm_custom_csr_read_fn read_fn,
                                 aerovm_custom_csr_write_fn write_fn,
                                 void *user) {
    if (machine == NULL || machine->m == NULL) return false;
    aerovm_vm_core_t *m = machine->m;
    m->custom_csr_read = read_fn;
    m->custom_csr_write = write_fn;
    m->custom_csr_user = user;
    return true;
}

uint64_t aerovm_read_csr_debug(const aerovm_machine_t *machine, uint32_t hart, uint32_t csr) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    if (ctx == NULL) return 0ULL;
    if (ctx->arch == AEROVM_ARCH_LOONGARCH64) {
        return aerovm_la64_csr_read((aerovm_cpu_t *)(uintptr_t)ctx, csr & 0x3FFFU);
    }
    uint64_t val = 0ULL, tc = 0ULL, tv = 0ULL;
    if (csr_read(ctx, (int)(csr & 0xFFFU), RV_PRIV_M, &val, &tc, &tv)) return val;
    return 0ULL;
}

bool aerovm_write_csr_debug(aerovm_machine_t *machine, uint32_t hart, uint32_t csr, uint64_t value) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx == NULL) return false;
    if (ctx->arch == AEROVM_ARCH_LOONGARCH64) {
        aerovm_la64_csr_write(ctx, csr & 0x3FFFU, value);
        return true;
    }
    uint64_t tc = 0ULL, tv = 0ULL;
    uint32_t c = csr & 0xFFFU;
    if (!csr_write(ctx, (int)c, value, RV_PRIV_M, &tc, &tv)) return false;
    if (c == RV_CSR_SATP) {
        rv64_softmmu_on_satp_change(ctx);
        rv64_jit_on_satp_change(ctx);
    }
    return true;
}

uint64_t aerovm_get_freg(const aerovm_machine_t *machine, uint32_t hart, uint32_t index) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    return (ctx != NULL && index < 32U) ? ctx->fregs[index] : 0ULL;
}

void aerovm_set_freg(aerovm_machine_t *machine, uint32_t hart, uint32_t index, uint64_t value) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx != NULL && index < 32U) ctx->fregs[index] = value;
}

int aerovm_get_privilege(const aerovm_machine_t *machine, uint32_t hart) {
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    return (ctx != NULL) ? (int)ctx->privilege : RV_PRIV_M;
}

bool aerovm_debug_translate_va(const aerovm_machine_t *machine, uint32_t hart,
                                uint64_t va, uint64_t *out_pa) {
    if (out_pa) *out_pa = 0ULL;
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, hart);
    if (ctx == NULL || out_pa == NULL) return false;
    if (ctx->arch == AEROVM_ARCH_LOONGARCH64) {
        uint64_t tc = 0ULL, tv = 0ULL;
        return aerovm_la64_mmu_translate((aerovm_cpu_t *)(uintptr_t)ctx, va, RV_ACC_LOAD, out_pa, NULL, &tc, &tv);
    }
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
        if (!aerovm_ram_read(machine, pte_addr, pte_bytes, 8U)) return false;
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

static bool debug_phys_read_one(const aerovm_machine_t *machine, uint64_t pa, uint8_t *out) {
    if (aerovm_ram_read(machine, pa, out, 1U)) return true;
    const aerovm_cpu_t *ctx = aerovm_hart_ptr_const(machine, 0U);
    if (ctx != NULL) {
        uint64_t pf_val = 0ULL;
        if (pflash_read_phys((aerovm_cpu_t *)ctx, pa, 1, &pf_val)) {
            *out = (uint8_t)pf_val;
            return true;
        }
        uint64_t voff = 0ULL;
        if (vram_resolve_offset((aerovm_cpu_t *)ctx, pa, 1ULL, &voff)) {
            *out = (uint8_t)vram_read((aerovm_cpu_t *)ctx, voff, 1);
            return true;
        }
    }
    return false;
}

bool aerovm_debug_mem_read(const aerovm_machine_t *machine, uint32_t hart,
                            uint64_t addr, void *dst, size_t len) {
    if (machine == NULL || (len > 0U && dst == NULL)) return false;
    uint8_t *out = (uint8_t *)dst;
    size_t pos = 0U;
    while (pos < len) {
        uint64_t cur_va = addr + (uint64_t)pos;
        uint64_t pa = 0ULL;
        if (!aerovm_debug_translate_va(machine, hart, cur_va, &pa)) return false;
        size_t page_rem = (size_t)(4096ULL - (cur_va & 0xFFFULL));
        size_t chunk = (len - pos) < page_rem ? (len - pos) : page_rem;
        if (!aerovm_ram_read(machine, pa, out + pos, chunk)) {
            for (size_t i = 0U; i < chunk; ++i) {
                if (!debug_phys_read_one(machine, pa + (uint64_t)i, &out[pos + i])) return false;
            }
        }
        pos += chunk;
    }
    return true;
}

bool aerovm_debug_mem_write(aerovm_machine_t *machine, uint32_t hart,
                             uint64_t addr, const void *src, size_t len) {
    if (machine == NULL || machine->m == NULL || (len > 0U && src == NULL)) return false;
    const uint8_t *in = (const uint8_t *)src;
    size_t pos = 0U;
    while (pos < len) {
        uint64_t cur_va = addr + (uint64_t)pos;
        uint64_t pa = 0ULL;
        if (!aerovm_debug_translate_va(machine, hart, cur_va, &pa)) return false;
        size_t page_rem = (size_t)(4096ULL - (cur_va & 0xFFFULL));
        size_t chunk = (len - pos) < page_rem ? (len - pos) : page_rem;
        if (!aerovm_ram_write(machine, pa, in + pos, chunk)) {
            bool patched = false;
            for (int s = 0; s < (int)RV_MAX_PFLASH_SLOTS; ++s) {
                rv64_pflash_slot_t *pf = &machine->m->pflash[s];
                if (pf->size > 0ULL && pa >= pf->base && chunk <= pf->size && (pa - pf->base) <= pf->size - chunk) {
                    aerovm_machine_pflash_patch(machine, s, pa - pf->base, in + pos, chunk);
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
    aerovm_machine_t *machine = (aerovm_machine_t *)user;
    if (machine == NULL || machine->m == NULL) return false;
    aerovm_vm_core_t *m = machine->m;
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
    aerovm_machine_t *machine = (aerovm_machine_t *)user;
    if (machine == NULL || machine->m == NULL || data == NULL || len < 8U) return false;
    if (read_le32(data + 0U) != 0x4155584DU) return false;
    uint32_t cnt = read_le32(data + 4U);
    aerovm_vm_core_t *m = machine->m;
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

bool aerovm_machine_add_memory_region(aerovm_machine_t *machine, uint64_t base, uint64_t size,
                                       bool read_only, const char *name) {
    if (machine == NULL || machine->m == NULL) return false;
    aerovm_vm_core_t *m = machine->m;
    if (m->aux_mem_count >= RV_MAX_AUX_MEM_SLOTS) return false;
    if (size < 4096ULL || (base & 0xFFFULL) != 0ULL || (size & 0xFFFULL) != 0ULL) return false;
    if (base + size < base || size > (256ULL * 1024ULL * 1024ULL)) return false;

    /* Check non-overlap with primary DDR (including LA64 split low/high RAM) and auxiliary slots */
    if (m->ram_size > 0ULL) {
        if (m->la64_split_ram != 0U) {
            uint64_t low_sz = AEROVM_LA64_LOW_RAM_LIMIT - m->ram_base;
            uint64_t high_sz = m->ram_size - low_sz;
            if (base < AEROVM_LA64_LOW_RAM_LIMIT && (base + size) > m->ram_base) return false;
            if (base < (AEROVM_LA64_HIGH_RAM_BASE + high_sz) && (base + size) > AEROVM_LA64_HIGH_RAM_BASE) return false;
        } else {
            uint64_t r0 = m->ram_base, r1 = m->ram_base + m->ram_size;
            if (base < r1 && (base + size) > r0) return false;
        }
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
        (void)aerovm_snapshot_register(machine, "core.aux_mem", machine,
                                        aux_mem_snapshot_save, aux_mem_snapshot_load);
    }
    for (uint32_t h = 0U; h < m->num_harts; ++h) {
        if (m->harts[h] != NULL) {
            rv64_softmmu_flush_all(m->harts[h]);
        }
    }
    return true;
}

size_t aerovm_machine_memory_region_count(const aerovm_machine_t *machine) {
    if (machine == NULL || machine->m == NULL) return 0U;
    return (size_t)machine->m->aux_mem_count;
}

bool aerovm_machine_memory_region_at(const aerovm_machine_t *machine, size_t index,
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

bool aerovm_phys_range_valid_internal(const aerovm_machine_t *machine, uint64_t pa, uint64_t len, bool need_write) {
    if (machine == NULL || machine->m == NULL) return false;
    return rv64_sbi_phys_check_range_m(machine->m, pa, len, need_write);
}

bool aerovm_phys_read_ro_internal(const aerovm_machine_t *machine, uint64_t pa, void *dst, size_t len) {
    if (machine == NULL || machine->m == NULL || machine->m->harts[0] == NULL) return false;
    return rv64_sbi_phys_read_m(machine->m->harts[0], pa, dst, len);
}

void aerovm_sbi_record_pmu_fw_internal(aerovm_machine_t *machine, uint32_t hart, uint32_t fw_event_code) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx != NULL) rv64_sbi_record_pmu_fw_event(ctx, fw_event_code);
}

void aerovm_sbi_count_slowpath_internal(aerovm_machine_t *machine, uint32_t hart) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx != NULL) ctx->sbi.slowpath_calls++;
}

void aerovm_sbi_resume_non_retentive_internal(aerovm_machine_t *machine, uint32_t hart,
                                               uint64_t resume_addr, uint64_t opaque) {
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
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

void aerovm_sbi_service_local_internal(aerovm_machine_t *machine, uint32_t hart,
                                        uint64_t eid, uint64_t fid,
                                        int64_t *out_err, uint64_t *out_val) {
    *out_err = AEROVM_SBI_ERR_NOT_SUPPORTED;
    *out_val = 0ULL;
    aerovm_cpu_t *ctx = aerovm_hart_ptr(machine, hart);
    if (ctx == NULL) return;
    if (eid == AEROVM_SBI_EID_BASE) {
        const aerovm_vm_core_t *m = ctx->machine;
        *out_err = AEROVM_SBI_SUCCESS;
        switch (fid) {
            case AEROVM_SBI_BASE_GET_SPEC_VERSION: *out_val = AEROVM_SBI_SPEC_VERSION; break;
            case AEROVM_SBI_BASE_GET_IMPL_ID:      *out_val = aerovm_get_sbi_impl_id(machine); break;
            case AEROVM_SBI_BASE_GET_IMPL_VERSION: *out_val = (m && m->sbi_impl_version) ? m->sbi_impl_version : AEROVM_SBI_IMPL_VERSION_3_0; break;
            case AEROVM_SBI_BASE_PROBE_EXT:        *out_val = rv64_sbi_probe_ext_m(m, ctx->regs[10]); break;
            case AEROVM_SBI_BASE_GET_MVENDORID:    *out_val = ctx->isa.mvendorid; break;
            case AEROVM_SBI_BASE_GET_MARCHID:      *out_val = ctx->isa.marchid; break;
            case AEROVM_SBI_BASE_GET_MIMPID:       *out_val = ctx->isa.mimpid; break;
            default: *out_err = AEROVM_SBI_ERR_NOT_SUPPORTED; break;
        }
    } else if (eid == AEROVM_SBI_EID_PMU) {
        rv64_sbi_handle_pmu_fast(ctx, fid, out_err, out_val);
    } else if (eid == AEROVM_SBI_EID_FWFT) {
        rv64_sbi_handle_fwft_fast(ctx, fid, out_err, out_val);
    } else if (eid == AEROVM_SBI_EID_STA) {
        rv64_sbi_handle_sta_fast(ctx, fid, out_err, out_val);
    }
}

static bool sbi_v3_snapshot_save(void *user, uint8_t **out_data, size_t *out_len) {
    if (out_data) *out_data = NULL;
    if (out_len) *out_len = 0U;
    aerovm_machine_t *machine = (aerovm_machine_t *)user;
    if (machine == NULL || machine->m == NULL) return false;
    aerovm_vm_core_t *m = machine->m;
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
    aerovm_machine_t *machine = (aerovm_machine_t *)user;
    if (machine == NULL || machine->m == NULL || data == NULL || len < 24U) return false;
    if (read_le32(data + 0U) != 0x53424933U) return false;
    uint32_t nh = read_le32(data + 4U);
    aerovm_vm_core_t *m = machine->m;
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

#endif /* AEROVM_CORE_API_H */
