/* JIT code-cache lifecycle, shared physical-TB pool, SATP/ASID tagging & SMC invalidation. */
/* ============================================================================
 * Lifecycle, Allocation, SATP-Tagging, Cross-Chain Unlinking & Flush
 * ========================================================================== */

static uint32_t calc_code_page_4k_len(uint64_t ram_size) {
    if (ram_size == 0ULL) {
        return 1U;
    }
    uint64_t pages = (ram_size + 4095ULL) >> 12;
    if (pages > 0xFFFFFFFFULL) {
        pages = 0xFFFFFFFFULL;
    }
    return (uint32_t)pages;
}

static inline uint32_t jit_cc_bloom_b1(uint64_t va_page) {
    uint64_t v = va_page >> 12;
    return (uint32_t)(((v * 0x9E3779B97F4A7C15ULL) >> 50) & 16383ULL);
}

static inline uint32_t jit_cc_bloom_b2(uint64_t va_page) {
    uint64_t v = va_page >> 12;
    return (uint32_t)(((v * 0xBF58476D1CE4E5B9ULL) >> 50) & 16383ULL);
}

static inline void jit_cc_bloom_add(rv64_jit_state_t *jit, uint64_t va_page) {
    if (va_page != UINT64_MAX) {
        uint32_t b1 = jit_cc_bloom_b1(va_page);
        uint32_t b2 = jit_cc_bloom_b2(va_page);
        jit->cross_chain_vpn_bloom[b1 >> 6] |= (1ULL << (b1 & 63U));
        jit->cross_chain_vpn_bloom[b2 >> 6] |= (1ULL << (b2 & 63U));
    }
}

static inline bool jit_cc_bloom_may_contain(const rv64_jit_state_t *jit, uint64_t va_page) {
    uint32_t b1 = jit_cc_bloom_b1(va_page);
    uint32_t b2 = jit_cc_bloom_b2(va_page);
    return ((jit->cross_chain_vpn_bloom[b1 >> 6] & (1ULL << (b1 & 63U))) != 0ULL) &&
           ((jit->cross_chain_vpn_bloom[b2 >> 6] & (1ULL << (b2 & 63U))) != 0ULL);
}

static void jit_unlink_cross_chains(rv64_jit_state_t *jit) {
    if (jit == NULL) {
        return;
    }
    if (jit->cross_chain_cnt != 0U) {
        for (uint32_t i = 0U; i < jit->cross_chain_cnt; i++) {
            jit_dispatch_set_chain(jit, jit->cross_chains[i].patch_off, 0U);
        }
        jit->cross_chain_cnt = 0U;
    }
    memset(jit->cross_chain_vpn_bloom, 0, sizeof(jit->cross_chain_vpn_bloom));
}

static void jit_unlink_cross_chains_user_only(rv64_jit_state_t *jit) {
    if (jit == NULL || jit->cross_chain_cnt == 0U) {
        return;
    }
    memset(jit->cross_chain_vpn_bloom, 0, sizeof(jit->cross_chain_vpn_bloom));
    uint32_t out = 0U;
    for (uint32_t i = 0U; i < jit->cross_chain_cnt; i++) {
        uint64_t src_vp = jit->cross_chains[i].source_va_page;
        uint64_t dst_vp = jit->cross_chains[i].target_va_page;
        /* Keep strictly high-half -> high-half kernel chains (both source & target known & >> 63 == 1) */
        bool is_high_kernel = (src_vp != UINT64_MAX) &&
                              ((src_vp >> 63) != 0ULL) &&
                              ((dst_vp >> 63) != 0ULL);
        if (!is_high_kernel) {
            jit_dispatch_set_chain(jit, jit->cross_chains[i].patch_off, 0U);
        } else {
            if (out != i) {
                jit->cross_chains[out] = jit->cross_chains[i];
            }
            jit_cc_bloom_add(jit, src_vp);
            jit_cc_bloom_add(jit, dst_vp);
            out++;
        }
    }
    jit->cross_chain_cnt = out;
}

static void jit_unlink_cross_chains_va_page(rv64_jit_state_t *jit, uint64_t va_page) {
    if (jit == NULL || jit->cross_chain_cnt == 0U) {
        return;
    }
    if (!jit_cc_bloom_may_contain(jit, va_page)) {
        return;
    }
    uint32_t out = 0U;
    for (uint32_t i = 0U; i < jit->cross_chain_cnt; i++) {
        if (jit->cross_chains[i].target_va_page == va_page ||
            jit->cross_chains[i].source_va_page == va_page) {
            jit_dispatch_set_chain(jit, jit->cross_chains[i].patch_off, 0U);
        } else {
            if (out != i) {
                jit->cross_chains[out] = jit->cross_chains[i];
            }
            out++;
        }
    }
    jit->cross_chain_cnt = out;
}

static uint32_t jit_alloc_fresh_satp_id(rv64_jit_state_t *jit) {
    uint32_t new_id = ++jit->next_satp_id;
    if (JIT_UNLIKELY(new_id == 0U)) {
        jit->va_gen++;
        if (jit->va_gen == 0ULL) {
            memset(jit->l1_cache, 0, RV_JIT_L1_SIZE * sizeof(rv64_l1_entry_t));
            if (jit->icache != NULL) {
                memset(jit->icache, 0, RV_JIT_IC_SIZE * sizeof(rv64_l1_entry_t));
            }
            jit->va_gen = 1ULL;
        }
        memset(jit->satp_cache, 0, sizeof(jit->satp_cache));
        jit->kernel_pgd_valid = 0U;
        jit->kernel_satp_id = 0U;
        jit->high_chain_domain = 0ULL;
        new_id = ++jit->next_satp_id;
    }
    return new_id;
}

static rv64_satp_id_entry_t *jit_lookup_or_insert_satp(rv64_jit_state_t *jit, uint64_t satp) {
    if (!rv64_satp_mode_is_paged((uint32_t)((satp >> 60) & 0xFULL))) {
        return NULL;
    }
    /* 64 sets x 4 ways set-associative SATP-to-ID cache */
    uint32_t set_base = (uint32_t)(((satp ^ (satp >> 12) ^ (satp >> 24) ^ (satp >> 44)) &
                                    (uint64_t)RV_JIT_SATP_CACHE_MASK) << 2);
    for (uint32_t w = 0U; w < 4U; w++) {
        rv64_satp_id_entry_t *e = &jit->satp_cache[set_base + w];
        if (e->used && e->satp == satp) {
            return e;
        }
    }
    uint32_t new_id = jit_alloc_fresh_satp_id(jit);
    uint32_t victim = set_base + (new_id & 3U);
    for (uint32_t w = 0U; w < 4U; w++) {
        if (!jit->satp_cache[set_base + w].used) {
            victim = set_base + w;
            break;
        }
    }
    rv64_satp_id_entry_t *ve = &jit->satp_cache[victim];
    ve->satp = satp;
    ve->id = new_id;
    ve->used = 1U;
    ve->shares_kernel_upper = 0U;
    return ve;
}

static uint32_t jit_get_satp_id(rv64_jit_state_t *jit, uint64_t satp) {
    rv64_satp_id_entry_t *e = jit_lookup_or_insert_satp(jit, satp);
    return (e != NULL) ? e->id : 0U;
}

static bool jit_rv64_satp_shares_kernel_upper(const aerovm_cpu_t *ctx, rv64_jit_state_t *jit,
                                              uint64_t satp, rv64_satp_id_entry_t *ent) {
    if (ctx->has_nonglobal_high_exec != 0U ||
        ((satp >> 60) & 0xFULL) != (uint64_t)RV_SATP_MODE_SV39 || ent == NULL) {
        return false;
    }
    if (!jit->kernel_pgd_valid) {
        if (ctx->privilege != RV_PRIV_S || (ctx->pc >> 63) == 0ULL) {
            return false;
        }
        uint64_t root_pa = (satp & RV_PPN_MASK) << 12;
        const uint8_t *hp = rv64_ram_host_page_ro(ctx, root_pa);
        if (hp == NULL) {
            return false;
        }
        memcpy(jit->kernel_pgd_upper, hp + 2048U, 2048U);
        if (jit->kernel_satp_id == 0U) {
            jit->kernel_satp_id = jit_alloc_fresh_satp_id(jit);
        }
        jit->kernel_pgd_valid = 1U;
        ent->shares_kernel_upper = 1U;
        return true;
    }
    if (ent->shares_kernel_upper == 0U) {
        uint64_t root_pa = (satp & RV_PPN_MASK) << 12;
        const uint8_t *hp = rv64_ram_host_page_ro(ctx, root_pa);
        if (hp != NULL && memcmp(hp + 2048U, jit->kernel_pgd_upper, 2048U) == 0) {
            ent->shares_kernel_upper = 1U;
        } else {
            ent->shares_kernel_upper = 2U;
        }
    }
    return ent->shares_kernel_upper == 1U;
}

static inline void jit_update_l1_tag(aerovm_cpu_t *ctx) {
    rv64_jit_state_t *jit = ctx->jit;
    if (jit == NULL) {
        return;
    }
    uint32_t low_id = 0U;
    uint32_t high_id = 0U;
    uint64_t domain = 0ULL;

    if (JIT_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
        low_id = jit_get_satp_id(jit, aerovm_la64_mmu_context_key(ctx));
        high_id = low_id;
        uint64_t kkey = aerovm_la64_kernel_mmu_key(ctx);
        if (kkey != 0ULL) {
            uint32_t kid = jit_get_satp_id(jit, kkey);
            domain = (jit->va_gen << 32) | (uint64_t)kid;
            if ((ctx->la64.crmd & LA64_CRMD_PLV_MASK) == LA64_PLV0) {
                high_id = kid;
            }
        }
    } else if (ctx->privilege != RV_PRIV_M) {
        rv64_satp_id_entry_t *ent = jit_lookup_or_insert_satp(jit, ctx->satp);
        low_id = (ent != NULL) ? ent->id : 0U;
        high_id = low_id;
        if (jit_rv64_satp_shares_kernel_upper(ctx, jit, ctx->satp, ent)) {
            domain = (jit->va_gen << 32) | (uint64_t)jit->kernel_satp_id;
            if (ctx->privilege == RV_PRIV_S) {
                high_id = jit->kernel_satp_id;
            }
        }
    }

    jit->high_chain_domain = domain;
    ctx->jit_l1_tag_low  = (jit->va_gen << 32) | (uint64_t)low_id;
    ctx->jit_l1_tag_high = (jit->va_gen << 32) | (uint64_t)high_id;
    ctx->jit_l1_tag      = ((ctx->pc >> 63) != 0ULL) ? ctx->jit_l1_tag_high : ctx->jit_l1_tag_low;
}

static const aerovm_jit_backend_t *jit_resolve_active_backend_internal(bool *out_is_builtin);
static const aerovm_jit_core_abi_t *jit_get_core_abi_internal(void);

static inline void smp_jit_lock_acquire(aerovm_cpu_t *ctx, aerovm_vm_core_t *m) {
    if (m == NULL) return;
    uint32_t spins = 0U;
    while (__atomic_exchange_n(&m->smp_jit_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {
        if (ctx != NULL) rv64_jit_qsbr_enter(ctx);
        rv_cpu_relax();
        if (++spins >= 256U) {
            rv_thread_yield();
            spins = 0U;
        }
    }
}

static inline void smp_jit_lock_release(aerovm_vm_core_t *m) {
    if (m == NULL) return;
    __atomic_store_n(&m->smp_jit_lock, 0U, __ATOMIC_RELEASE);
}

static __attribute__((unused)) rv64_jit_state_t *rv64_jit_get_or_create_shared(aerovm_cpu_t *ctx, aerovm_vm_core_t *m,
                                                       const aerovm_jit_backend_t *be) {
    rv64_jit_state_t *existing = __atomic_load_n(&m->smp_shared_jit, __ATOMIC_ACQUIRE);
    if (JIT_LIKELY(existing != NULL)) {
        return existing;
    }
    smp_jit_lock_acquire(ctx, m);
    existing = m->smp_shared_jit;
    if (existing != NULL) {
        smp_jit_lock_release(m);
        return existing;
    }
    rv64_jit_state_t *sh = (rv64_jit_state_t *)calloc(1U, sizeof(rv64_jit_state_t));
    if (sh == NULL) {
        smp_jit_lock_release(m);
        return NULL;
    }
    uint32_t code_alloc = RV_JIT_CODE_CAP;
    sh->code_alloc_size = code_alloc;
    if (!rv64_jit_os_alloc(sh, code_alloc)) {
        free(sh);
        smp_jit_lock_release(m);
        return NULL;
    }
    uint32_t pages_4k = (m->smc_code_page_4k_len > 0U) ? m->smc_code_page_4k_len : calc_code_page_4k_len(m->ram_size);
    sh->tb_pool = (rv64_tb_t *)calloc(RV_JIT_MAX_TBS, sizeof(rv64_tb_t));
    sh->phys_ht_head = (int32_t *)malloc(RV_JIT_PHYS_HT_SIZE * sizeof(int32_t));
    sh->ss_table = (rv64_ss_tb_t *)calloc(RV_JIT_SS_SIZE, sizeof(rv64_ss_tb_t));
    sh->page_tb_head = (int32_t *)malloc(pages_4k * sizeof(int32_t));
    if (sh->tb_pool == NULL || sh->phys_ht_head == NULL || sh->ss_table == NULL || sh->page_tb_head == NULL) {
        free(sh->tb_pool);
        free(sh->phys_ht_head);
        free(sh->ss_table);
        free(sh->page_tb_head);
        rv64_jit_os_free(sh);
        free(sh);
        smp_jit_lock_release(m);
        return NULL;
    }
    for (uint32_t i = 0U; i < RV_JIT_PHYS_HT_SIZE; i++) sh->phys_ht_head[i] = -1;
    for (uint32_t i = 0U; i < pages_4k; i++) sh->page_tb_head[i] = -1;
    sh->code_cap = code_alloc - RV_JIT_SS_CODE_CAP;
    sh->ss_code_base = code_alloc - RV_JIT_SS_CODE_CAP;
    sh->ss_code_used = 0U;
    sh->page_tb_head_len = pages_4k;
    sh->tb_alloc_used = 0U;
    sh->compiled_blocks = 0;
    sh->va_gen = 1ULL;
    sh->flush_gen = 1ULL;
    sh->smc_gen = 1ULL;
    sh->is_smp = true;
    sh->is_shared_smp = true;
    sh->ple_poll_window = (m->num_harts >= 8U) ? 16U : 128U;
    jit_detect_cpu_features(sh);
    sh->backend = be;
    sh->backend_is_builtin = true;
    sh->max_tb_insns = (be->max_tb_insns > 0U && be->max_tb_insns <= AEROVM_JIT_IR_MAX_INSNS)
        ? be->max_tb_insns : (uint16_t)RV_JIT_MAX_TB_INSNS;
    sh->retry_insns = (be->retry_insns > 0U && be->retry_insns <= sh->max_tb_insns)
        ? be->retry_insns : 1U;
    sh->max_tb_bytes = (be->max_tb_bytes >= 4096U) ? be->max_tb_bytes : RV_JIT_MAX_TB_BYTES;
    sh->supports_tier0 = false;
    sh->allow_tail_self_loop = be->allow_tail_self_loop;
    sh->tier0_entry_patch_disp = be->tier0_entry_patch_disp;
    sh->arena.jit_handle = sh;
    sh->arena.exec_base  = sh->code_buf;
    sh->arena.write_base = sh->writable;
    sh->arena.alloc_size = code_alloc;
    sh->arena.main_cap   = sh->code_cap;
    sh->arena.is_smp     = true;
    sh->arena.host_caps  = sh->host_caps;
    uint32_t tramp_end = 0U;
    aerovm_jit_enter_fn enter_fn = NULL;
    void *hart_priv = NULL;
    if (!be->init_hart(&sh->arena, jit_get_core_abi_internal(), be->backend_user,
                       &tramp_end, &enter_fn, &hart_priv) ||
        enter_fn == NULL || tramp_end > sh->code_cap) {
        free(sh->tb_pool);
        free(sh->phys_ht_head);
        free(sh->ss_table);
        free(sh->page_tb_head);
        rv64_jit_os_free(sh);
        free(sh);
        smp_jit_lock_release(m);
        return NULL;
    }
    sh->trampoline_end = tramp_end;
    sh->code_used = tramp_end;
    sh->backend_priv = hart_priv;
    memcpy(&sh->enter_fn, &enter_fn, sizeof(sh->enter_fn));
    __atomic_store_n(&m->smp_shared_jit, sh, __ATOMIC_RELEASE);
    smp_jit_lock_release(m);
    return sh;
}

bool rv64_jit_ensure_init(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->machine == NULL || ctx->jit_enabled == 0 || ctx->jit_failed != 0) {
        return false;
    }
    if (ctx->jit != NULL) {
        return true;
    }

    aerovm_vm_core_t *m = ctx->machine;
    rv64_jit_state_t *jit = (rv64_jit_state_t *)calloc(1U, sizeof(rv64_jit_state_t));
    if (jit == NULL) {
        ctx->jit_failed = 1;
        return false;
    }

    bool is_builtin_be = false;
    const aerovm_jit_backend_t *be = jit_resolve_active_backend_internal(&is_builtin_be);
    if (be == NULL || be->init_hart == NULL || be->compile_tb == NULL) {
        free(jit);
        ctx->jit_failed = 1;
        return false;
    }

#if RV_JIT_X64
    if (m->num_harts > 1U && is_builtin_be) {
        rv64_jit_state_t *sh = rv64_jit_get_or_create_shared(ctx, m, be);
        if (sh == NULL) {
            free(jit);
            ctx->jit_failed = 1;
            return false;
        }
        rv64_l1_entry_t *l1 = (rv64_l1_entry_t *)calloc(RV_JIT_L1_SIZE, sizeof(rv64_l1_entry_t));
        rv64_l1_entry_t *ic = (rv64_l1_entry_t *)calloc(RV_JIT_IC_SIZE, sizeof(rv64_l1_entry_t));
        if (l1 == NULL || ic == NULL) {
            free(l1);
            free(ic);
            free(jit);
            ctx->jit_failed = 1;
            return false;
        }
        /* Copy read-only trampoline pointers, offsets, caps & shared table pointers from sh */
        *jit = *sh;
        jit->shared_owner = sh;
        jit->is_smp = true;
        jit->is_shared_smp = true;
        jit->l1_cache = l1;
        jit->icache = ic;
        jit->compiled_blocks = 0;
        jit->va_gen = 1ULL;
        jit->next_satp_id = 0U;
        jit->kernel_pgd_valid = 0U;
        jit->high_chain_domain = 0ULL;
        memset(jit->l1_va_page_filter, 0, sizeof(jit->l1_va_page_filter));
        memset(jit->l1_filter_overflow, 0, sizeof(jit->l1_filter_overflow));
        memset(jit->ic_page_dirty, 0, sizeof(jit->ic_page_dirty));
        memset(jit->l1_super_bloom, 0, sizeof(jit->l1_super_bloom));
        memset(jit->satp_cache, 0, sizeof(jit->satp_cache));
        ctx->jit = jit;
        ctx->jit_l1_cache = jit->l1_cache;
        ctx->jit_icache = jit->icache;
        ctx->jit_ic_page_dirty = jit->ic_page_dirty;
        jit_update_l1_tag(ctx);
        return true;
    }
#endif

    uint32_t code_alloc = (ctx->hart_id == 0U) ? RV_JIT_CODE_CAP : RV_JIT_SECONDARY_CODE_CAP;
    jit->code_alloc_size = code_alloc;
    if (!rv64_jit_os_alloc(jit, code_alloc)) {
        free(jit);
        ctx->jit_failed = 1;
        return false;
    }

    jit->tb_pool = (rv64_tb_t *)calloc(RV_JIT_MAX_TBS, sizeof(rv64_tb_t));
    jit->phys_ht_head = (int32_t *)malloc(RV_JIT_PHYS_HT_SIZE * sizeof(int32_t));
    jit->l1_cache = (rv64_l1_entry_t *)calloc(RV_JIT_L1_SIZE, sizeof(rv64_l1_entry_t));
    jit->icache = (rv64_l1_entry_t *)calloc(RV_JIT_IC_SIZE, sizeof(rv64_l1_entry_t));
    jit->cross_chains = (rv64_cross_chain_t *)malloc(RV_JIT_MAX_CROSS_CHAINS * sizeof(rv64_cross_chain_t));
    jit->ss_table = (rv64_ss_tb_t *)calloc(RV_JIT_SS_SIZE, sizeof(rv64_ss_tb_t));
    uint32_t pages_4k = (m->smc_code_page_4k_len > 0U) ? m->smc_code_page_4k_len : calc_code_page_4k_len(m->ram_size);
    jit->page_tb_head = (int32_t *)malloc(pages_4k * sizeof(int32_t));
    jit->page_va = (rv64_page_va_t *)calloc(pages_4k, sizeof(rv64_page_va_t));
    if (jit->tb_pool == NULL || jit->phys_ht_head == NULL || jit->l1_cache == NULL ||
        jit->icache == NULL || jit->page_va == NULL ||
        jit->cross_chains == NULL || jit->ss_table == NULL || jit->page_tb_head == NULL) {
        free(jit->tb_pool);
        free(jit->phys_ht_head);
        free(jit->l1_cache);
        free(jit->icache);
        free(jit->cross_chains);
    free(jit->cross_repatch_cnt);
        free(jit->ss_table);
        free(jit->page_tb_head);
        free(jit->page_va);
        rv64_jit_os_free(jit);
        free(jit);
        ctx->jit_failed = 1;
        return false;
    }

    for (uint32_t i = 0U; i < RV_JIT_PHYS_HT_SIZE; i++) {
        jit->phys_ht_head[i] = -1;
    }
    for (uint32_t i = 0U; i < pages_4k; i++) {
        jit->page_tb_head[i] = -1;
    }
    memset(jit->l1_va_page_filter, 0, sizeof(jit->l1_va_page_filter));
    memset(jit->satp_cache, 0, sizeof(jit->satp_cache));

    jit->code_cap = code_alloc - RV_JIT_SS_CODE_CAP;
    jit->cross_repatch_len = jit->code_cap >> 4;
    jit->cross_repatch_cnt = (uint8_t *)calloc(jit->cross_repatch_len, sizeof(uint8_t));
    jit->ss_code_base = code_alloc - RV_JIT_SS_CODE_CAP;
    jit->ss_code_used = 0U;
    jit->page_tb_head_len = pages_4k;
    jit->tb_alloc_used = 0U;
    jit->cross_chain_cnt = 0U;
    jit->cross_chain_cap = RV_JIT_MAX_CROSS_CHAINS;
    jit->compiled_blocks = 0;
    jit->va_gen = 1ULL;
    jit->next_satp_id = 0U;
    jit->flush_gen = 1ULL;
    jit->smc_gen = 1ULL;
    jit->is_smp = (ctx->num_harts > 1U);
    jit->ple_poll_window = (ctx->num_harts >= 8U) ? 16U : 128U;
    jit->flush_cnt = 0U;
    jit->flush_pending = false;

    jit_detect_cpu_features(jit);

    jit->backend = be;
    jit->backend_is_builtin = is_builtin_be;
    jit->max_tb_insns = (be->max_tb_insns > 0U && be->max_tb_insns <= AEROVM_JIT_IR_MAX_INSNS)
        ? be->max_tb_insns : (uint16_t)RV_JIT_MAX_TB_INSNS;
    jit->retry_insns = (be->retry_insns > 0U && be->retry_insns <= jit->max_tb_insns)
        ? be->retry_insns : 1U;
    jit->max_tb_bytes = (be->max_tb_bytes >= 4096U) ? be->max_tb_bytes : RV_JIT_MAX_TB_BYTES;
    jit->supports_tier0 = be->supports_tier0;
    jit->allow_tail_self_loop = be->allow_tail_self_loop;
    jit->tier0_entry_patch_disp = be->tier0_entry_patch_disp;

    jit->arena.jit_handle = jit;
    jit->arena.exec_base  = jit->code_buf;
    jit->arena.write_base = jit->writable;
    jit->arena.alloc_size = code_alloc;
    jit->arena.main_cap   = jit->code_cap;
    jit->arena.is_smp     = jit->is_smp;
    jit->arena.host_caps  = jit->host_caps;

    uint32_t tramp_end = 0U;
    aerovm_jit_enter_fn enter_fn = NULL;
    void *hart_priv = NULL;
    if (!be->init_hart(&jit->arena, jit_get_core_abi_internal(), be->backend_user,
                       &tramp_end, &enter_fn, &hart_priv) ||
        enter_fn == NULL || tramp_end > jit->code_cap) {
        free(jit->tb_pool);
        free(jit->phys_ht_head);
        free(jit->l1_cache);
        free(jit->icache);
        free(jit->cross_chains);
    free(jit->cross_repatch_cnt);
        free(jit->ss_table);
        free(jit->page_tb_head);
        free(jit->page_va);
        rv64_jit_os_free(jit);
        free(jit);
        ctx->jit_failed = 1;
        return false;
    }
    jit->trampoline_end = tramp_end;
    jit->code_used = tramp_end;
    jit->backend_priv = hart_priv;
    memcpy(&jit->enter_fn, &enter_fn, sizeof(jit->enter_fn));

    ctx->jit = jit;
    ctx->jit_l1_cache = jit->l1_cache;
    ctx->jit_icache = jit->icache;
    ctx->jit_ic_page_dirty = jit->ic_page_dirty;
    jit_update_l1_tag(ctx);
    return true;
}

void rv64_jit_destroy(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    if (ctx->machine != NULL && ctx->machine->smc_code_page_4k != NULL) {
        uint64_t my_bit = 1ULL << ctx->hart_id;
        uint64_t clear_mask = ~my_bit;
        uint32_t n = ctx->machine->smc_code_page_4k_len;
        uint64_t *smc_map = ctx->machine->smc_code_page_4k;
        for (uint32_t i = 0U; i < n; i++) {
            if ((__atomic_load_n(&smc_map[i], __ATOMIC_RELAXED) & my_bit) != 0U) {
                __atomic_fetch_and(&smc_map[i], clear_mask, __ATOMIC_SEQ_CST);
            }
        }
    }
    if (jit->shared_owner != NULL) {
        free(jit->l1_cache);
        free(jit->icache);
        free(jit);
    } else {
        if (jit->backend != NULL && jit->backend->destroy_hart != NULL) {
            jit->backend->destroy_hart(jit->backend_priv, jit->backend->backend_user);
        }
        rv64_jit_os_free(jit);
        free(jit->tb_pool);
        free(jit->phys_ht_head);
        free(jit->l1_cache);
        free(jit->icache);
        free(jit->cross_chains);
        free(jit->cross_repatch_cnt);
        free(jit->ss_table);
        free(jit->page_tb_head);
        free(jit->page_va);
        free(jit);
    }
    ctx->jit = NULL;
    ctx->jit_l1_cache = NULL;
    ctx->jit_icache = NULL;
    ctx->jit_ic_page_dirty = NULL;
    ctx->jit_l1_tag = 0ULL;
    ctx->jit_l1_tag_low = 0ULL;
    ctx->jit_l1_tag_high = 0ULL;
}

void rv64_jit_destroy_shared(aerovm_vm_core_t *m) {
    if (m == NULL || m->smp_shared_jit == NULL) {
        return;
    }
    rv64_jit_state_t *sh = m->smp_shared_jit;
    m->smp_shared_jit = NULL;
    if (sh->backend != NULL && sh->backend->destroy_hart != NULL) {
        sh->backend->destroy_hart(sh->backend_priv, sh->backend->backend_user);
    }
    rv64_jit_os_free(sh);
    free(sh->tb_pool);
    free(sh->phys_ht_head);
    free(sh->ss_table);
    free(sh->page_tb_head);
    free(sh);
}

void rv64_jit_invalidate_va_cache(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    jit_unlink_cross_chains(jit);
    jit->va_gen++;
    if (JIT_UNLIKELY(jit->va_gen == 0ULL)) {
        memset(jit->l1_cache, 0, RV_JIT_L1_SIZE * sizeof(rv64_l1_entry_t));
        if (jit->icache != NULL) {
            memset(jit->icache, 0, RV_JIT_IC_SIZE * sizeof(rv64_l1_entry_t));
        }
        jit->va_gen = 1ULL;
    }
    memset(jit->l1_va_page_filter, 0, sizeof(jit->l1_va_page_filter));
    memset(jit->l1_filter_overflow, 0, sizeof(jit->l1_filter_overflow));
    memset(jit->ic_page_dirty, 0, sizeof(jit->ic_page_dirty));
    memset(jit->l1_super_bloom, 0, sizeof(jit->l1_super_bloom));
    jit->l1_super_cnt = 0U;
    jit->l1_has_non_2m_super = 0U;
    if (jit->kernel_pgd_valid != 0U) {
        jit->kernel_pgd_valid = 0U;
        for (uint32_t i = 0U; i < RV_JIT_SATP_CACHE_SIZE; i++) {
            jit->satp_cache[i].shares_kernel_upper = 0U;
        }
    }
    jit->high_chain_domain = 0ULL;
    jit_update_l1_tag(ctx);
    ctx->jit_last_patch_off = 0U;
}

void rv64_jit_on_satp_change(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    uint64_t prev_domain = jit->high_chain_domain;
    jit_update_l1_tag(ctx);
    if (prev_domain != 0ULL && jit->high_chain_domain == prev_domain) {
        jit_unlink_cross_chains_user_only(jit);
    } else {
        jit_unlink_cross_chains(jit);
    }
    ctx->jit_last_patch_off = 0U;
}

void rv64_jit_record_superpage_mask(aerovm_cpu_t *ctx, uint64_t sbase, uint64_t smask) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    uint32_t scnt = jit->l1_super_cnt;
    if (scnt > RV_TLB_MAX_SUPER) {
        return;
    }
    bool is_2m = (smask == RV_SUPER_2M_MASK);
    uint32_t bidx = 0U;
    uint64_t bbit = 0ULL;
    if (is_2m) {
        bidx = rv64_super_2m_bloom_idx(sbase);
        bbit = 1ULL << (bidx & 63U);
        if ((jit->l1_super_bloom[bidx >> 6] & bbit) != 0ULL) {
            for (uint32_t si = 0U; si < scnt; si++) {
                if (jit->l1_super_base[si] == sbase && jit->l1_super_mask[si] == smask) {
                    return;
                }
            }
        }
    } else {
        for (uint32_t si = 0U; si < scnt; si++) {
            if (jit->l1_super_base[si] == sbase && jit->l1_super_mask[si] == smask) {
                return;
            }
        }
    }
    if (scnt < RV_TLB_MAX_SUPER) {
        jit->l1_super_base[scnt] = sbase;
        jit->l1_super_mask[scnt] = smask;
        jit->l1_super_cnt = scnt + 1U;
        if (is_2m) {
            jit->l1_super_bloom[bidx >> 6] |= bbit;
        } else {
            jit->l1_has_non_2m_super = 1U;
        }
    } else {
        jit->l1_super_cnt = RV_TLB_MAX_SUPER + 1U;
    }
}

void rv64_jit_record_superpage(aerovm_cpu_t *ctx, uint64_t vpn, uint8_t level) {
    if (ctx == NULL || ctx->jit == NULL || level == 0U) {
        return;
    }
    uint64_t smask = (level == 1U) ? ~0x1FFULL : ~0x3FFFFULL;
    rv64_jit_record_superpage_mask(ctx, vpn & smask, smask);
}

/*
 * Compact 64-bit L1 VA-Page Filter Word:
 *   [36:0]  : 37-bit folded canonical VPN (((va >> 12) & 0xFFFFFFFFF) | (((va >> 63) & 1) << 36))
 *   [40:37] : 4-bit L1 2048-entry block index (l1_idx >> 11)
 *   [56:41] : 16-bit sub-block bitmap (1 << ((l1_idx >> 7) & 15)) — 128 L1 slots per bit
 *   [58:57] : 2-bit L1 index parity mask (1 << (l1_idx & 1)) — halves scan to 64 slots on 4B-aligned code
 *   [59]    : STRADDLE (page holds second half of a 2-page straddling TB at va_page - 4096)
 *   [60]    : MULTI_HI4 (>1 2048-entry block touched across >2048 address spaces)
 *   [63]    : VALID
 */
#define JIT_L1_FILT_FVPN_MASK  0x0000003FFFFFFFFFULL
#define JIT_L1_FILT_HI4_SHIFT  38U
#define JIT_L1_FILT_SUB_SHIFT  42U
#define JIT_L1_FILT_PAR_SHIFT  58U
#define JIT_L1_FILT_STRADDLE   (1ULL << 60)
#define JIT_L1_FILT_MULTI_HI4  (1ULL << 61)
#define JIT_L1_FILT_VALID      (1ULL << 63)

static inline uint32_t jit_l1_filter_set(uint64_t vpn) {
    return (uint32_t)((vpn ^ (vpn >> 11) ^ (vpn >> 22) ^ (vpn >> 33)) &
                      (uint64_t)RV_JIT_L1_FILTER_MASK);
}

static inline uint32_t jit_ic_page_hash(uint64_t vpn) {
    return (uint32_t)((vpn ^ (vpn >> 11)) & 2047ULL);
}

static inline bool jit_va_to_fvpn(uint64_t va, uint64_t *out_fvpn) {
    uint64_t hi16 = va >> 48;
    uint64_t seg;
    if (hi16 == 0x0000ULL)      seg = 0ULL;
    else if (hi16 == 0xFFFFULL) seg = 1ULL;
    else if (hi16 == 0x9000ULL) seg = 2ULL; /* LA64 DMW1 cached kernel window */
    else if (hi16 == 0x8000ULL) seg = 3ULL; /* LA64 DMW0 uncached window */
    else                        return false;
    *out_fvpn = ((va >> 12) & 0x0FFFFFFFFFULL) | (seg << 36);
    return true;
}

static inline void jit_l1_filter_record_va(rv64_jit_state_t *jit, uint64_t va_page,
                                           uint32_t l1_idx, bool is_straddle_page2) {
    uint64_t vpn = va_page >> 12;
    uint32_t set = jit_l1_filter_set(vpn);
    uint64_t fvpn = 0ULL;
    if (JIT_UNLIKELY(!jit_va_to_fvpn(va_page, &fvpn))) {
        jit->l1_filter_overflow[set] = 1U;
        return;
    }
    uint64_t hi4 = (uint64_t)((l1_idx >> 11) & 0xFU);
    uint64_t sub_bit = 1ULL << (((l1_idx >> 7) & 0xFU) + JIT_L1_FILT_SUB_SHIFT);
    uint64_t par_bit = 1ULL << ((l1_idx & 1U) + JIT_L1_FILT_PAR_SHIFT);
    uint64_t strad_bit = is_straddle_page2 ? JIT_L1_FILT_STRADDLE : 0ULL;
    uint64_t *ways = jit->l1_va_page_filter[set];
    uint32_t empty_w = RV_JIT_L1_FILTER_WAYS;
    for (uint32_t w = 0U; w < RV_JIT_L1_FILTER_WAYS; w++) {
        uint64_t cur = ways[w];
        if (cur == 0ULL) {
            if (empty_w == RV_JIT_L1_FILTER_WAYS) {
                empty_w = w;
            }
            continue;
        }
        if ((cur & JIT_L1_FILT_FVPN_MASK) == fvpn) {
            uint64_t cur_hi4 = (cur >> JIT_L1_FILT_HI4_SHIFT) & 0xFULL;
            if (cur_hi4 != hi4) {
                cur |= JIT_L1_FILT_MULTI_HI4;
            }
            ways[w] = cur | sub_bit | par_bit | strad_bit;
            return;
        }
    }
    if (empty_w < RV_JIT_L1_FILTER_WAYS) {
        ways[empty_w] = JIT_L1_FILT_VALID | strad_bit | sub_bit | par_bit |
                        (hi4 << JIT_L1_FILT_HI4_SHIFT) | fvpn;
    } else {
        jit->l1_filter_overflow[set] = 1U;
    }
}

void rv64_jit_invalidate_va_asid(aerovm_cpu_t *ctx, uint64_t asid) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    uint64_t a = asid & 0xFFFFULL;
    rv64_jit_state_t *jit = ctx->jit;
    if (ctx->arch == AEROVM_ARCH_LOONGARCH64 && a == 0xFFFFULL) {
        /* 10-bit LA64 ASIDs are 0..0x3FF; never match sentinel 0xFFFF kernel key */
        return;
    }
    for (uint32_t i = 0U; i < RV_JIT_SATP_CACHE_SIZE; i++) {
        if (jit->satp_cache[i].used && ((jit->satp_cache[i].satp >> 44) & 0xFFFFULL) == a) {
            jit->satp_cache[i].used = 0U;
        }
    }
    bool active_match;
    if (JIT_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
        uint64_t key = aerovm_la64_mmu_context_key(ctx);
        active_match = (key != 0ULL) && (((key >> 44) & 0xFFFFULL) == a);
    } else {
        active_match = (ctx->privilege != RV_PRIV_M) && (((ctx->satp >> 44) & 0xFFFFULL) == a);
    }
    if (active_match) {
        uint64_t prev_domain = jit->high_chain_domain;
        jit_update_l1_tag(ctx);
        if (prev_domain != 0ULL && jit->high_chain_domain == prev_domain) {
            jit_unlink_cross_chains_user_only(jit);
        } else {
            jit_unlink_cross_chains(jit);
        }
    }
    ctx->jit_last_patch_off = 0U;
}

void rv64_jit_invalidate_va_page(aerovm_cpu_t *ctx, uint64_t va) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    uint64_t vpn = va >> 12;
    uint32_t scnt = jit->l1_super_cnt;
    if (scnt != 0U) {
        if (JIT_UNLIKELY(scnt > RV_TLB_MAX_SUPER)) {
            rv64_jit_invalidate_va_cache(ctx);
            return;
        }
        uint32_t bidx = rv64_super_2m_bloom_idx(vpn);
        if (jit->l1_has_non_2m_super != 0U ||
            ((jit->l1_super_bloom[bidx >> 6] >> (bidx & 63U)) & 1ULL) != 0ULL) {
            for (uint32_t i = 0U; i < scnt; i++) {
                if ((vpn & jit->l1_super_mask[i]) == jit->l1_super_base[i]) {
                    rv64_jit_invalidate_va_cache(ctx);
                    return;
                }
            }
        }
    }
    uint64_t va_page = va & ~0xFFFULL;
    jit_unlink_cross_chains_va_page(jit, va_page);

    uint32_t set = jit_l1_filter_set(vpn);
    uint64_t fvpn = 0ULL;
    if (JIT_UNLIKELY(jit->l1_filter_overflow[set] != 0U || !jit_va_to_fvpn(va_page, &fvpn))) {
        rv64_jit_invalidate_va_cache(ctx);
        return;
    }
    uint64_t *ways = jit->l1_va_page_filter[set];
    for (uint32_t w = 0U; w < RV_JIT_L1_FILTER_WAYS; w++) {
        uint64_t cur = ways[w];
        if ((cur & JIT_L1_FILT_VALID) != 0ULL && (cur & JIT_L1_FILT_FVPN_MASK) == fvpn) {
            ways[w] = 0ULL;
            bool has_strad = (cur & JIT_L1_FILT_STRADDLE) != 0ULL;
            uint64_t prev_page = va_page - 0x1000ULL;
            if (has_strad) {
                jit_unlink_cross_chains_va_page(jit, prev_page);
            }
            uint32_t sub_mask = (uint32_t)((cur >> JIT_L1_FILT_SUB_SHIFT) & 0xFFFFU);
            uint32_t par_mask = (uint32_t)((cur >> JIT_L1_FILT_PAR_SHIFT) & 0x3U);
            uint32_t step = (par_mask == 1U || par_mask == 2U) ? 2U : 1U;
            uint32_t p_off = (par_mask == 2U) ? 1U : 0U;
            uint32_t hi4_start = (uint32_t)((cur >> JIT_L1_FILT_HI4_SHIFT) & 0xFULL);
            uint32_t hi4_end = ((cur & JIT_L1_FILT_MULTI_HI4) != 0ULL) ? 15U : hi4_start;
            if ((cur & JIT_L1_FILT_MULTI_HI4) != 0ULL) {
                hi4_start = 0U;
            }
            rv64_l1_entry_t *l1 = jit->l1_cache;
            for (uint32_t h4 = hi4_start; h4 <= hi4_end; h4++) {
                uint32_t blk_base = h4 << 11;
                uint32_t sm = sub_mask;
                while (sm != 0U) {
                    uint32_t sb = (uint32_t)__builtin_ctz(sm);
                    sm &= sm - 1U;
                    uint32_t start = blk_base + (sb << 7) + p_off;
                    uint32_t end = blk_base + (sb << 7) + 128U;
                    for (uint32_t i = start; i < end; i += step) {
                        uint64_t vp = l1[i].va_pc & ~0xFFFULL;
                        if (vp == va_page || (has_strad && vp == prev_page)) {
                            l1[i].tag = 0ULL;
                        }
                    }
                }
            }
            if (jit->icache != NULL && jit->ic_used != 0U) {
                uint32_t ich = jit_ic_page_hash(vpn);
                uint32_t ich_prev = jit_ic_page_hash(prev_page >> 12);
                bool need_ic = !jit->has_ic_page_dirty ||
                               (jit->ic_page_dirty[ich] != 0U) ||
                               (has_strad && jit->ic_page_dirty[ich_prev] != 0U);
                if (need_ic) {
                    uint32_t ic_n = jit->ic_used;
                    rv64_l1_entry_t *ic = jit->icache;
                    bool keep_ich = false;
                    for (uint32_t i = 0U; i < ic_n; i++) {
                        if (ic[i].tag == 0ULL) {
                            continue;
                        }
                        uint64_t vp = ic[i].va_pc & ~0xFFFULL;
                        if (vp == va_page || (has_strad && vp == prev_page)) {
                            ic[i].tag = 0ULL;
                        } else if (jit->has_ic_page_dirty && jit_ic_page_hash(vp >> 12) == ich) {
                            keep_ich = true;
                        }
                    }
                    if (jit->has_ic_page_dirty && !keep_ich) {
                        jit->ic_page_dirty[ich] = 0U;
                    }
                }
            }
            ctx->jit_last_patch_off = 0U;
            return;
        }
    }
}

void rv64_jit_invalidate_shared_phys_page(aerovm_vm_core_t *m, uint32_t ram_page_4k) {
    if (m == NULL || m->smp_shared_jit == NULL || (ram_page_4k & RV_JIT_ROM_PAGE_FLAG) != 0U) {
        return;
    }
    rv64_jit_state_t *sh = m->smp_shared_jit;
    if (ram_page_4k >= sh->page_tb_head_len) {
        return;
    }
    if (__atomic_load_n(&sh->page_tb_head[ram_page_4k], __ATOMIC_ACQUIRE) >= 0) {
        smp_jit_lock_acquire(NULL, m);
        int32_t tid_s = sh->page_tb_head[ram_page_4k];
        if (tid_s >= 0) {
            while (tid_s >= 0) {
                rv64_tb_t *tb_s = &sh->tb_pool[tid_s];
                int32_t next_s = (tb_s->pa_page1 == ram_page_4k) ? tb_s->next_on_page1 : tb_s->next_on_page2;
                if (__atomic_load_n(&tb_s->valid, __ATOMIC_RELAXED) != 0U) {
                    __atomic_store_n(&tb_s->valid, 0U, __ATOMIC_RELEASE);
                    if (sh->compiled_blocks > 0) sh->compiled_blocks--;
                }
                tid_s = next_s;
            }
            __atomic_store_n(&sh->page_tb_head[ram_page_4k], -1, __ATOMIC_RELEASE);
            (void)__atomic_add_fetch(&sh->smc_gen, 1ULL, __ATOMIC_RELEASE);
        }
        smp_jit_lock_release(m);
    }
}

void rv64_jit_invalidate_phys_page(aerovm_cpu_t *ctx, uint32_t ram_page_4k) {
    if (ctx == NULL || ctx->machine == NULL || (ram_page_4k & RV_JIT_ROM_PAGE_FLAG) != 0U) {
        return;
    }
    aerovm_vm_core_t *m = ctx->machine;
    if (m->smp_shared_jit != NULL && (ctx->jit == NULL || ctx->jit->shared_owner != NULL)) {
        rv64_jit_state_t *sh = m->smp_shared_jit;
        if (ram_page_4k >= sh->page_tb_head_len) {
            return;
        }
        uint64_t my_bit_s = 1ULL << ctx->hart_id;
        if (m->smc_code_page_4k != NULL && ram_page_4k < m->smc_code_page_4k_len) {
            (void)__atomic_fetch_and(&m->smc_code_page_4k[ram_page_4k], ~my_bit_s, __ATOMIC_SEQ_CST);
        }
        if (__atomic_load_n(&sh->page_tb_head[ram_page_4k], __ATOMIC_ACQUIRE) >= 0) {
            smp_jit_lock_acquire(ctx, m);
            int32_t tid_s = sh->page_tb_head[ram_page_4k];
            if (tid_s >= 0) {
                while (tid_s >= 0) {
                    rv64_tb_t *tb_s = &sh->tb_pool[tid_s];
                    int32_t next_s = (tb_s->pa_page1 == ram_page_4k) ? tb_s->next_on_page1 : tb_s->next_on_page2;
                    if (__atomic_load_n(&tb_s->valid, __ATOMIC_RELAXED) != 0U) {
                        __atomic_store_n(&tb_s->valid, 0U, __ATOMIC_RELEASE);
                        if (sh->compiled_blocks > 0) sh->compiled_blocks--;
                    }
                    tid_s = next_s;
                }
                __atomic_store_n(&sh->page_tb_head[ram_page_4k], -1, __ATOMIC_RELEASE);
                (void)__atomic_add_fetch(&sh->smc_gen, 1ULL, __ATOMIC_RELEASE);
            }
            smp_jit_lock_release(m);
        }
        if (ctx->jit != NULL) {
            rv64_jit_invalidate_va_cache(ctx);
        }
        return;
    }
    if (ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    if (ram_page_4k >= jit->page_tb_head_len) {
        return;
    }
    uint64_t my_bit = 1ULL << ctx->hart_id;
    uint64_t prev = 0ULL;
    if (m->smc_code_page_4k != NULL && ram_page_4k < m->smc_code_page_4k_len) {
        prev = __atomic_fetch_and(&m->smc_code_page_4k[ram_page_4k], ~my_bit, __ATOMIC_SEQ_CST);
    }
    int32_t tid = jit->page_tb_head[ram_page_4k];
    if (tid < 0 && (prev & my_bit) == 0U) {
        return;
    }
    uint32_t dead_offs[32];
    uint16_t dead_l1[32];
    uint32_t dead_cnt = 0U;
    uint32_t min_off = UINT32_MAX;
    uint32_t max_off = 0U;
    bool need_full_flush = !jit->backend_is_builtin;

    while (tid >= 0) {
        rv64_tb_t *tb = &jit->tb_pool[tid];
        int32_t next_tid = (tb->pa_page1 == ram_page_4k) ? tb->next_on_page1 : tb->next_on_page2;
        if (tb->valid) {
            tb->valid = 0U;
            if (jit->compiled_blocks > 0) {
                jit->compiled_blocks--;
            }
            if (tb->pa_page2 != RV_JIT_NO_PAGE2 || tb->l1_slot_meta == 1U || dead_cnt >= 32U) {
                need_full_flush = true;
            } else {
                uint32_t coff = (uint32_t)(tb->code - jit->code_buf);
                dead_offs[dead_cnt] = coff;
                dead_l1[dead_cnt] = tb->l1_slot_meta;
                if (coff < min_off) min_off = coff;
                if (coff > max_off) max_off = coff;
                dead_cnt++;
            }
        }
        tid = next_tid;
    }
    jit->page_tb_head[ram_page_4k] = -1;
    if (jit->page_va != NULL) {
        jit->page_va[ram_page_4k].tag = 0ULL;
        jit->page_va[ram_page_4k].va_page = UINT64_MAX;
    }
    jit->smc_gen++;

    if (JIT_UNLIKELY(need_full_flush)) {
        rv64_jit_invalidate_va_cache(ctx);
        return;
    }
    if (dead_cnt == 0U) {
        ctx->jit_last_patch_off = 0U;
        return;
    }

    for (uint32_t d = 0U; d < dead_cnt; d++) {
        uint16_t meta = dead_l1[d];
        if ((meta & 0x8000U) != 0U) {
            uint32_t idx = (uint32_t)(meta & 0x7FFFU);
            if (jit->l1_cache[idx].code == jit->code_buf + dead_offs[d]) {
                jit->l1_cache[idx].tag = 0ULL;
            }
        }
    }
    if (jit->cross_chain_cnt != 0U) {
        uint32_t out = 0U;
        for (uint32_t i = 0U; i < jit->cross_chain_cnt; i++) {
            uint32_t toff = jit->cross_chains[i].target_code_off;
            bool hit = false;
            if (toff >= min_off && toff <= max_off) {
                for (uint32_t d = 0U; d < dead_cnt; d++) {
                    if (toff == dead_offs[d]) {
                        hit = true;
                        break;
                    }
                }
            }
            if (hit) {
                jit_dispatch_set_chain(jit, jit->cross_chains[i].patch_off, 0U);
            } else {
                if (out != i) {
                    jit->cross_chains[out] = jit->cross_chains[i];
                }
                out++;
            }
        }
        jit->cross_chain_cnt = out;
    }
    if (jit->icache != NULL && jit->ic_used != 0U) {
        const uint8_t *min_ptr = jit->code_buf + min_off;
        const uint8_t *max_ptr = jit->code_buf + max_off;
        uint32_t ic_n = jit->ic_used;
        rv64_l1_entry_t *ic = jit->icache;
        for (uint32_t i = 0U; i < ic_n; i++) {
            const uint8_t *c = ic[i].code;
            if (c >= min_ptr && c <= max_ptr) {
                for (uint32_t d = 0U; d < dead_cnt; d++) {
                    if (c == jit->code_buf + dead_offs[d]) {
                        ic[i].tag = 0ULL;
                        break;
                    }
                }
            }
        }
    }
    ctx->jit_last_patch_off = 0U;
}

static void rv64_jit_flush_body(aerovm_cpu_t *ctx);

static void rv64_jit_flush_shared_locked(aerovm_cpu_t *ctx) {
    aerovm_vm_core_t *m = ctx->machine;
    rv64_jit_state_t *sh = m->smp_shared_jit;
    if (sh == NULL) return;
    rv64_jit_qsbr_begin(ctx);
    for (uint32_t s = 0U; s < RV_MAX_PFLASH_SLOTS; s++) {
        __atomic_store_n(&m->pflash[s].has_jit_tb, 0ULL, __ATOMIC_SEQ_CST);
    }
    for (uint32_t s = 0U; s < m->aux_mem_count; s++) {
        __atomic_store_n(&m->aux_mem[s].has_jit_tb, 0ULL, __ATOMIC_SEQ_CST);
    }
    for (uint32_t i = 0U; i < RV_JIT_PHYS_HT_SIZE; i++) {
        __atomic_store_n(&sh->phys_ht_head[i], -1, __ATOMIC_RELAXED);
    }
    if (sh->page_tb_head != NULL && sh->page_tb_head_len > 0U) {
        for (uint32_t i = 0U; i < sh->page_tb_head_len; i++) sh->page_tb_head[i] = -1;
    }
    if (m->smc_code_page_4k != NULL && m->smc_code_page_4k_len > 0U) {
        memset(m->smc_code_page_4k, 0, (size_t)m->smc_code_page_4k_len * sizeof(uint64_t));
    }
    bool had_shared_code = (sh->compiled_blocks > 0 || sh->tb_alloc_used > 0U ||
                            sh->code_used > sh->trampoline_end || sh->ss_code_used > 0U);
    sh->tb_alloc_used = 0U;
    sh->code_used = sh->trampoline_end;
    sh->ss_code_used = 0U;
    if (sh->ss_table != NULL) {
        memset(sh->ss_table, 0, RV_JIT_SS_SIZE * sizeof(rv64_ss_tb_t));
    }
    sh->compiled_blocks = 0;
    if (had_shared_code) {
        sh->cache_flush_count++;
        if (ctx->jit != NULL && ctx->jit != sh) {
            ctx->jit->cache_flush_count++;
        }
    }
    sh->ic_used = 0U;
    __atomic_add_fetch(&sh->flush_gen, 1ULL, __ATOMIC_RELEASE);
    __atomic_add_fetch(&sh->smc_gen, 1ULL, __ATOMIC_RELEASE);
    for (uint32_t h = 0U; h < m->num_harts; ++h) {
        if (m->harts[h] != NULL && m->harts[h]->jit != NULL &&
            m->harts[h]->jit->shared_owner == sh) {
            rv64_jit_state_t *hj = m->harts[h]->jit;
            hj->compiled_blocks = 0;
            hj->tb_alloc_used = 0U;
            hj->code_used = sh->trampoline_end;
            hj->ss_code_used = 0U;
            hj->flush_gen = sh->flush_gen;
            hj->smc_gen = sh->smc_gen;
            rv64_jit_invalidate_va_cache(m->harts[h]);
        }
    }
    rv64_jit_qsbr_end(ctx);
}

void rv64_jit_flush(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->machine == NULL) {
        return;
    }
    if (ctx->jit != NULL && ctx->jit->shared_owner != NULL) {
        smp_jit_lock_acquire(ctx, ctx->machine);
        rv64_jit_flush_shared_locked(ctx);
        smp_jit_lock_release(ctx->machine);
        return;
    }
    /* QSBR: reset/reuse of this hart's JIT code buffer and TB pool waits for all
     * other harts to reach a quiescent slice/TB boundary. */
    rv64_jit_qsbr_begin(ctx);
    rv64_jit_flush_body(ctx);
    rv64_jit_qsbr_end(ctx);
}

static void rv64_jit_flush_body(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->machine == NULL) {
        return;
    }
    aerovm_vm_core_t *m = ctx->machine;
    uint64_t clear_mask = ~(1ULL << ctx->hart_id);
    for (uint32_t s = 0U; s < RV_MAX_PFLASH_SLOTS; s++) {
        __atomic_fetch_and(&m->pflash[s].has_jit_tb, clear_mask, __ATOMIC_SEQ_CST);
    }
    for (uint32_t s = 0U; s < m->aux_mem_count; s++) {
        __atomic_fetch_and(&m->aux_mem[s].has_jit_tb, clear_mask, __ATOMIC_SEQ_CST);
    }
    if (ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    if (jit->compiled_blocks == 0 && jit->tb_alloc_used == 0U &&
        jit->code_used == jit->trampoline_end && jit->ss_code_used == 0U) {
        rv64_jit_invalidate_va_cache(ctx);
        return;
    }
    for (uint32_t i = 0U; i < RV_JIT_PHYS_HT_SIZE; i++) {
        jit->phys_ht_head[i] = -1;
    }
    if (jit->page_tb_head != NULL && jit->page_tb_head_len > 0U) {
        uint64_t *smc_map = m->smc_code_page_4k;
        uint32_t smc_len = m->smc_code_page_4k_len;
        for (uint32_t i = 0U; i < jit->page_tb_head_len; i++) {
            if (jit->page_tb_head[i] >= 0) {
                jit->page_tb_head[i] = -1;
                if (smc_map != NULL && i < smc_len) {
                    __atomic_fetch_and(&smc_map[i], clear_mask, __ATOMIC_SEQ_CST);
                }
            }
        }
        if (m->num_harts == 1U && smc_map != NULL && smc_len > 0U) {
            memset(smc_map, 0, (size_t)smc_len * sizeof(uint64_t));
        } else if (smc_map != NULL && smc_len > 0U) {
            /* Also clear any single-step TB bits owned by this hart */
            for (uint32_t i = 0U; i < smc_len; i++) {
                if ((__atomic_load_n(&smc_map[i], __ATOMIC_RELAXED) & (1ULL << ctx->hart_id)) != 0U) {
                    __atomic_fetch_and(&smc_map[i], clear_mask, __ATOMIC_SEQ_CST);
                }
            }
        }
    }
#if RV_JIT_A64 && defined(__linux__)
    if (jit->code_used > jit->trampoline_end || jit->ss_code_used > 0U) {
        size_t flen = (size_t)jit->code_alloc_size;
        (void)mprotect(jit->code_buf, flen, PROT_READ);
        (void)mprotect(jit->code_buf, flen, PROT_READ | PROT_EXEC);
    }
#endif
    jit->tb_alloc_used = 0U;
    jit->cross_chain_cnt = 0U;
    jit->code_used = jit->trampoline_end;
    jit->ss_code_used = 0U;
    if (jit->ss_table != NULL) {
        memset(jit->ss_table, 0, RV_JIT_SS_SIZE * sizeof(rv64_ss_tb_t));
    }
    if (jit->page_va != NULL && jit->page_tb_head_len > 0U) {
        memset(jit->page_va, 0, (size_t)jit->page_tb_head_len * sizeof(rv64_page_va_t));
    }
    if (jit->cross_repatch_cnt != NULL) {
        memset(jit->cross_repatch_cnt, 0, jit->cross_repatch_len);
    }
    jit->compiled_blocks = 0;
    jit->cache_flush_count++;
    jit->ic_used = 0U;
    jit->flush_gen++;
    jit->smc_gen++;
    rv64_jit_invalidate_va_cache(ctx);
}

void rv64_jit_on_ram_resize(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL || ctx->machine == NULL) {
        return;
    }
    if (ctx->jit->shared_owner != NULL) {
        rv64_jit_state_t *sh = ctx->jit->shared_owner;
        aerovm_vm_core_t *m = ctx->machine;
        rv64_jit_flush(ctx);
        smp_jit_lock_acquire(ctx, m);
        uint32_t new_len = (m->smc_code_page_4k_len > 0U) ? m->smc_code_page_4k_len : calc_code_page_4k_len(m->ram_size);
        if (new_len != sh->page_tb_head_len) {
            int32_t *new_heads = (int32_t *)malloc(new_len * sizeof(int32_t));
            if (new_heads != NULL) {
                for (uint32_t i = 0U; i < new_len; i++) new_heads[i] = -1;
                free(sh->page_tb_head);
                sh->page_tb_head = new_heads;
                sh->page_tb_head_len = new_len;
                for (uint32_t h = 0U; h < m->num_harts; ++h) {
                    if (m->harts[h] != NULL && m->harts[h]->jit != NULL &&
                        m->harts[h]->jit->shared_owner == sh) {
                        m->harts[h]->jit->page_tb_head = new_heads;
                        m->harts[h]->jit->page_tb_head_len = new_len;
                    }
                }
            }
        }
        smp_jit_lock_release(m);
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    aerovm_vm_core_t *m = ctx->machine;
    rv64_jit_flush(ctx);
    uint32_t new_len = (m->smc_code_page_4k_len > 0U) ? m->smc_code_page_4k_len : calc_code_page_4k_len(m->ram_size);
    if (new_len != jit->page_tb_head_len) {
        int32_t *new_heads = (int32_t *)malloc(new_len * sizeof(int32_t));
        rv64_page_va_t *new_va = (rv64_page_va_t *)calloc(new_len, sizeof(rv64_page_va_t));
        if (new_heads != NULL && new_va != NULL) {
            for (uint32_t i = 0U; i < new_len; i++) {
                new_heads[i] = -1;
            }
            free(jit->page_tb_head);
            free(jit->page_va);
            jit->page_tb_head = new_heads;
            jit->page_va = new_va;
            jit->page_tb_head_len = new_len;
        } else {
            free(new_heads);
            free(new_va);
        }
    }
}

bool rv64_jit_is_active(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit_enabled == 0 || ctx->jit_failed != 0) {
        return false;
    }
    if (ctx->jit == NULL) {
        rv64_jit_ensure_init(ctx);
    }
    return (ctx->jit != NULL && ctx->jit->code_buf != NULL);
}

int32_t rv64_jit_compiled_blocks(const aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL) {
        return 0;
    }
    return ctx->jit->compiled_blocks;
}

uint64_t rv64_jit_total_compiled_blocks(const aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL) {
        return 0ULL;
    }
    return ctx->jit->total_compiled_blocks;
}

uint64_t rv64_jit_cache_flushes(const aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL) {
        return 0ULL;
    }
    return ctx->jit->cache_flush_count;
}
