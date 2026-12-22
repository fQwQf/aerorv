#ifndef AEROVM_CORE_SMP_QSBR_H
#define AEROVM_CORE_SMP_QSBR_H

/* ============================================================================
 * QEMU MTTCG Cross-Hart Atomic MIP, SMC Ring, RFENCE & Async Flag Engine
 * ========================================================================== */

uint64_t rv64_mip_load_atomic(const aerovm_cpu_t *ctx) {
    return __atomic_load_n(&ctx->mip, __ATOMIC_ACQUIRE);
}

void rv64_mip_update_atomic(aerovm_cpu_t *ctx, uint64_t set_bits, uint64_t clear_bits) {
    if (ctx == NULL || (set_bits == 0ULL && clear_bits == 0ULL)) {
        return;
    }
    uint64_t cur = __atomic_load_n(&ctx->mip, __ATOMIC_RELAXED);
    for (;;) {
        uint64_t next = (cur & ~clear_bits) | set_bits;
        if (next == cur) {
            return;
        }
        if (__atomic_compare_exchange_n(&ctx->mip, &cur, next, true, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED)) {
            return;
        }
    }
}

static void rv64_smc_enqueue_hart(aerovm_cpu_t *target, uint32_t page_entry) {
    if (target == NULL) {
        return;
    }
    bool is_mark_code = (page_entry & RV_SMC_RING_MARK_CODE_BIT) != 0U;
    while (__atomic_exchange_n(&target->smc_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {
        /* Brief spin (~10 ns) */
    }
    /* smc_flush_all bitmask: bit 0 (1U) = full JIT + SoftMMU flush; bit 1 (2U) = SoftMMU-only flush. */
    if ((target->smc_flush_all & 1U) == 0U) {
        if (is_mark_code && (target->smc_flush_all & 2U) != 0U) {
            /* Already scheduled a full SoftMMU write-cache flush; no need to enqueue more MARK_CODE entries. */
        } else {
            bool dup = false;
            for (uint32_t i = 0U; i < target->smc_inv_count; i++) {
                if (target->smc_inv_ring[i] == page_entry) {
                    dup = true;
                    break;
                }
            }
            if (!dup) {
                if (target->smc_inv_count < RV_SMC_RING_SIZE) {
                    target->smc_inv_ring[target->smc_inv_count++] = page_entry;
                } else if (is_mark_code) {
                    /* Evict existing MARK_CODE entries from ring and escalate ONLY SoftMMU-W flush (0 JIT flushes!). */
                    uint32_t kept = 0U;
                    for (uint32_t i = 0U; i < target->smc_inv_count; i++) {
                        if ((target->smc_inv_ring[i] & RV_SMC_RING_MARK_CODE_BIT) == 0U) {
                            target->smc_inv_ring[kept++] = target->smc_inv_ring[i];
                        }
                    }
                    target->smc_inv_count = kept;
                    target->smc_flush_all |= 2U;
                } else {
                    target->smc_flush_all |= 1U;
                    target->smc_inv_count = 0U;
                }
            }
        }
    }
    __atomic_store_n(&target->smc_lock, 0U, __ATOMIC_RELEASE);
    __atomic_fetch_or(&target->async_exit_flags, RV_EXIT_FLAG_SMC, __ATOMIC_SEQ_CST);
}

void rv64_smc_notify_write_page(aerovm_cpu_t *writer_ctx, aerovm_vm_core_t *m, uint32_t page_4k) {
    if (m == NULL || m->smc_code_page_4k == NULL || page_4k >= m->smc_code_page_4k_len) {
        return;
    }
    if (__atomic_load_n(&m->smc_code_page_4k[page_4k], __ATOMIC_ACQUIRE) == 0ULL) {
        return;
    }
    while (__atomic_exchange_n(&m->smc_notify_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {}
    uint64_t mask = __atomic_load_n(&m->smc_code_page_4k[page_4k], __ATOMIC_ACQUIRE);
    if (mask == 0ULL) {
        __atomic_store_n(&m->smc_notify_lock, 0U, __ATOMIC_RELEASE);
        return;
    }
    if (m->smp_w_slot_4k != NULL) {
        __atomic_store_n(&m->smp_w_slot_4k[page_4k], 0xFFFFFFFFFFFFFFFFULL, __ATOMIC_SEQ_CST);
    }
    if (writer_ctx != NULL) {
        uint64_t my_bit = 1ULL << writer_ctx->hart_id;
        if ((mask & my_bit) != 0ULL || m->smp_shared_jit != NULL) {
            rv64_jit_invalidate_phys_page(writer_ctx, page_4k);
        }
        uint64_t others = mask & ~my_bit;
        if (others != 0ULL) {
            for (uint32_t h = 0U; h < m->num_harts && h < 64U; h++) {
                if ((others & (1ULL << h)) != 0ULL && m->harts[h] != NULL) {
                    __atomic_fetch_and(&m->smc_code_page_4k[page_4k], ~(1ULL << h), __ATOMIC_SEQ_CST);
                    rv64_smc_enqueue_hart(m->harts[h], page_4k);
                }
            }
        }
    } else if (m->num_harts == 1U) {
        if (m->harts[0] != NULL) {
            rv64_jit_invalidate_phys_page(m->harts[0], page_4k);
        }
    } else {
        if (m->smp_shared_jit != NULL) {
            rv64_jit_invalidate_shared_phys_page(m, page_4k);
        }
        for (uint32_t h = 0U; h < m->num_harts && h < 64U; h++) {
            if ((mask & (1ULL << h)) != 0ULL && m->harts[h] != NULL) {
                __atomic_fetch_and(&m->smc_code_page_4k[page_4k], ~(1ULL << h), __ATOMIC_SEQ_CST);
                rv64_smc_enqueue_hart(m->harts[h], page_4k);
            }
        }
    }
    __atomic_store_n(&m->smc_notify_lock, 0U, __ATOMIC_RELEASE);
}

void rv64_smc_notify_code_page_cross_hart(aerovm_cpu_t *compiler_ctx, uint32_t page_4k) {
    if (compiler_ctx == NULL || compiler_ctx->machine == NULL) {
        return;
    }
    aerovm_vm_core_t *m = compiler_ctx->machine;
    if (m->num_harts <= 1U) {
        return;
    }
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        if (h != compiler_ctx->hart_id && m->harts[h] != NULL) {
            /* Synchronously CAS-set SLOW_BIT in target hart's softmmu_w; paired with SEQ_CST
             * Dekker re-check in softmmu_fill_w so zero RV_EXIT_FLAG_SMC kicks are needed! */
            rv64_softmmu_mark_code_page(m->harts[h], page_4k);
        }
    }
}

static uint64_t rv64_enqueue_rfence_hart(aerovm_cpu_t *target, uint32_t rmask, uint64_t va, uint64_t size) {
    if (target == NULL) {
        return 0ULL;
    }
    while (__atomic_exchange_n(&target->rfence_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {
        /* Brief spin */
    }
    if ((rmask & RV_RFENCE_SFENCE_VMA_VA) != 0U && (target->rfence_mask & RV_RFENCE_SFENCE_VMA_VA) != 0U) {
        /* Multiple VA ranges queued before target drained -> escalate cleanly to full SFENCE_VMA_ALL */
        target->rfence_mask |= RV_RFENCE_SFENCE_VMA_ALL;
    } else {
        target->rfence_mask |= rmask;
        if ((rmask & RV_RFENCE_SFENCE_VMA_VA) != 0U) {
            target->rfence_va = va;
            target->rfence_size = size;
        }
    }
    uint64_t seq = target->rfence_req_seq + 1ULL;
    __atomic_store_n(&target->rfence_req_seq, seq, __ATOMIC_RELEASE);
    __atomic_store_n(&target->rfence_lock, 0U, __ATOMIC_RELEASE);
    __atomic_fetch_or(&target->async_exit_flags, RV_EXIT_FLAG_RFENCE, __ATOMIC_SEQ_CST);
    return seq;
}

static void rv64_drain_smc_ring(aerovm_cpu_t *ctx) {
    __atomic_fetch_and(&ctx->async_exit_flags, ~RV_EXIT_FLAG_SMC, __ATOMIC_SEQ_CST);
    uint32_t local_ring[RV_SMC_RING_SIZE];
    uint32_t local_cnt = 0U;
    uint8_t flush_all = 0U;
    uint64_t seen_req_seq = 0ULL;
    while (__atomic_exchange_n(&ctx->smc_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {}
    flush_all = ctx->smc_flush_all;
    ctx->smc_flush_all = 0U;
    seen_req_seq = ctx->smc_req_seq;
    local_cnt = ctx->smc_inv_count;
    if (local_cnt > RV_SMC_RING_SIZE) {
        local_cnt = RV_SMC_RING_SIZE;
    }
    if (local_cnt > 0U) {
        memcpy(local_ring, ctx->smc_inv_ring, (size_t)local_cnt * sizeof(uint32_t));
        ctx->smc_inv_count = 0U;
    }
    __atomic_store_n(&ctx->smc_lock, 0U, __ATOMIC_RELEASE);

    if ((flush_all & 1U) != 0U) {
        rv64_jit_flush(ctx);
        rv64_softmmu_flush_all(ctx);
    } else {
        if ((flush_all & 2U) != 0U) {
            rv64_softmmu_flush_all(ctx);
        }
        for (uint32_t i = 0U; i < local_cnt; i++) {
            uint32_t e = local_ring[i];
            if ((e & RV_SMC_RING_MARK_CODE_BIT) != 0U) {
                if ((flush_all & 2U) == 0U) {
                    rv64_softmmu_mark_code_page(ctx, e & ~RV_SMC_RING_MARK_CODE_BIT);
                }
            } else {
                rv64_jit_invalidate_phys_page(ctx, e);
            }
        }
    }
    if (seen_req_seq > 0ULL) {
        __atomic_store_n(&ctx->smc_ack_seq, seen_req_seq, __ATOMIC_RELEASE);
    }
}

/* ============================================================================
 * Machine-wide QSBR reclamation barrier for JIT code buffers / TB pools.
 *
 * Readers report the current epoch whenever they are at a TB/slice safe point
 * (rv64_jit_qsbr_enter) and are forced out of compiled code/slices by
 * RV_EXIT_FLAG_JIT_QSBR. A reclaiming hart increments the epoch, waits until
 * every other hart is either outside a slice/JIT run or has reported the new
 * epoch, then may reset/reuse code buffers and TB descriptors. It clears the
 * flags/active gate afterwards so readers resume.
 * ========================================================================== */

static void rv64_jit_qsbr_report(aerovm_cpu_t *ctx, uint64_t epoch) {
    aerovm_vm_core_t *m = ctx->machine;
    if (m == NULL || ctx->hart_id >= RV_MAX_HARTS) {
        return;
    }
    __atomic_store_n(&m->hart_sync[ctx->hart_id].jit_qs_epoch, epoch, __ATOMIC_RELEASE);
}

void rv64_jit_qsbr_enter(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->machine == NULL || ctx->machine->num_harts <= 1U) {
        return;
    }
    aerovm_vm_core_t *m = ctx->machine;
    if (__atomic_load_n(&m->jit_qsbr_active, __ATOMIC_ACQUIRE) == 0U) {
        return;
    }
    ctx->qsbr_reclaimed = 1U;
    uint32_t spins = 0U;
    for (;;) {
        uint64_t epoch = __atomic_load_n(&m->jit_qsbr_epoch, __ATOMIC_ACQUIRE);
        rv64_jit_qsbr_report(ctx, epoch);
        if (__atomic_load_n(&m->jit_qsbr_active, __ATOMIC_ACQUIRE) == 0U) {
            return;
        }
        if (++spins >= 256U) {
            rv_thread_yield();
            spins = 0U;
        }
    }
}

void rv64_jit_qsbr_begin(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->machine == NULL || ctx->machine->num_harts <= 1U) {
        return;
    }
    aerovm_vm_core_t *m = ctx->machine;
    uint32_t spins = 0U;
    /* Wait for any concurrent reclaim (reporting our quiescent epoch if it is
     * waiting on a hart that happens to be at a dispatcher boundary). */
    for (;;) {
        if (__atomic_load_n(&m->jit_qsbr_active, __ATOMIC_ACQUIRE) != 0U) {
            uint64_t ep = __atomic_load_n(&m->jit_qsbr_epoch, __ATOMIC_ACQUIRE);
            rv64_jit_qsbr_report(ctx, ep);
            if (++spins >= 64U) {
                rv_thread_yield();
                spins = 0U;
            }
            continue;
        }
        if (__atomic_exchange_n(&m->jit_qsbr_lock, 1U, __ATOMIC_ACQUIRE) == 0U) {
            break;
        }
        if (++spins >= 64U) {
            rv_thread_yield();
            spins = 0U;
        }
    }
    uint64_t epoch = __atomic_load_n(&m->jit_qsbr_epoch, __ATOMIC_RELAXED) + 1ULL;
    __atomic_store_n(&m->jit_qsbr_epoch, epoch, __ATOMIC_RELEASE);
    __atomic_store_n(&m->jit_qsbr_active, 1U, __ATOMIC_RELEASE);
    for (uint32_t h = 0U; h < m->num_harts; ++h) {
        aerovm_cpu_t *hc = m->harts[h];
        if (hc == NULL || h == ctx->hart_id) {
            continue;
        }
        __atomic_fetch_or(&hc->async_exit_flags, RV_EXIT_FLAG_JIT_QSBR, __ATOMIC_SEQ_CST);
    }
    for (uint32_t h = 0U; h < m->num_harts; ++h) {
        aerovm_cpu_t *hc = m->harts[h];
        if (hc == NULL || h == ctx->hart_id) {
            continue;
        }
        uint32_t wait_spins = 0U;
        for (;;) {
            uint64_t qs = __atomic_load_n(&m->hart_sync[h].jit_qs_epoch, __ATOMIC_ACQUIRE);
            uint32_t in_slice = __atomic_load_n(&hc->in_slice, __ATOMIC_ACQUIRE);
            uint32_t in_run = __atomic_load_n(&hc->jit_in_run, __ATOMIC_ACQUIRE);
            if (qs >= epoch || (in_slice == 0U && in_run == 0U)) {
                break;
            }
            if (++wait_spins >= 256U) {
                rv_thread_yield();
                wait_spins = 0U;
            }
        }
    }
}

void rv64_jit_qsbr_end(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->machine == NULL || ctx->machine->num_harts <= 1U) {
        return;
    }
    aerovm_vm_core_t *m = ctx->machine;
    for (uint32_t h = 0U; h < m->num_harts; ++h) {
        aerovm_cpu_t *hc = m->harts[h];
        if (hc != NULL) {
            __atomic_fetch_and(&hc->async_exit_flags, ~RV_EXIT_FLAG_JIT_QSBR, __ATOMIC_SEQ_CST);
        }
    }
    __atomic_store_n(&m->jit_qsbr_active, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->jit_qsbr_lock, 0U, __ATOMIC_RELEASE);
}

bool rv64_process_async_flags(aerovm_cpu_t *ctx) {
    if (ctx == NULL) {
        return false;
    }
    uint32_t flags = __atomic_load_n(&ctx->async_exit_flags, __ATOMIC_ACQUIRE);
    if (flags == 0U && ctx->qsbr_reclaimed == 0U) {
        return false;
    }

    if ((flags & RV_EXIT_FLAG_SMC) != 0U) {
        rv64_drain_smc_ring(ctx);
    }

    if ((flags & RV_EXIT_FLAG_RFENCE) != 0U) {
        __atomic_fetch_and(&ctx->async_exit_flags, ~RV_EXIT_FLAG_RFENCE, __ATOMIC_SEQ_CST);
        uint32_t rmask = 0U;
        uint64_t rva = 0ULL;
        uint64_t rsize = 0ULL;
        uint64_t rseq = 0ULL;
        while (__atomic_exchange_n(&ctx->rfence_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {}
        rmask = ctx->rfence_mask;
        rva = ctx->rfence_va;
        rsize = ctx->rfence_size;
        rseq = ctx->rfence_req_seq;
        ctx->rfence_mask = 0U;
        __atomic_store_n(&ctx->rfence_lock, 0U, __ATOMIC_RELEASE);

        if ((rmask & RV_RFENCE_FENCE_I) != 0U) {
            /* All cross-hart code-page stores are already tracked in smc_inv_ring at 4 KiB page
             * granularity via m->smc_code_page_4k; draining smc_inv_ring guarantees exact I-cache
             * coherency with ZERO full 32-64 MiB JIT code-cache flushes! */
            rv64_drain_smc_ring(ctx);
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
        }
        if ((rmask & RV_RFENCE_SFENCE_VMA_ALL) != 0U) {
            rv64_tlb_flush_all(ctx);
            rv64_jit_invalidate_va_cache(ctx);
        } else if ((rmask & RV_RFENCE_SFENCE_VMA_VA) != 0U) {
            if (rsize == 0ULL || rsize == UINT64_MAX || rsize > (64ULL * 4096ULL)) {
                rv64_tlb_flush_all(ctx);
                rv64_jit_invalidate_va_cache(ctx);
            } else {
                uint64_t start_pg = rva & ~0xFFFULL;
                uint64_t end_pg = (rva + rsize - 1ULL) & ~0xFFFULL;
                bool flushed_all = false;
                for (uint64_t pg = start_pg; pg <= end_pg; pg += 4096ULL) {
                    if (rv64_tlb_flush_va(ctx, pg)) {
                        rv64_jit_invalidate_va_cache(ctx);
                        flushed_all = true;
                        break;
                    }
                    rv64_jit_invalidate_va_page(ctx, pg);
                    if (pg == UINT64_MAX - 4095ULL) {
                        break;
                    }
                }
                (void)flushed_all;
            }
        }
        if (rseq > __atomic_load_n(&ctx->rfence_ack_seq, __ATOMIC_RELAXED)) {
            __atomic_store_n(&ctx->rfence_ack_seq, rseq, __ATOMIC_RELEASE);
        }
    }

    if ((flags & RV_EXIT_FLAG_VRAM_FLUSH) != 0U) {
        __atomic_fetch_and(&ctx->async_exit_flags, ~RV_EXIT_FLAG_VRAM_FLUSH, __ATOMIC_SEQ_CST);
        rv64_softmmu_invalidate_vram_w(ctx);
        if (ctx->machine != NULL) {
            ctx->vram_w_seen_gen = __atomic_load_n(&ctx->machine->vram_w_flush_gen, __ATOMIC_ACQUIRE);
        }
    }

    if ((flags & RV_EXIT_FLAG_IRQ) != 0U) {
        __atomic_fetch_and(&ctx->async_exit_flags, ~RV_EXIT_FLAG_IRQ, __ATOMIC_SEQ_CST);
        ctx->jit_check_irq = 1U;
    }
    if ((flags & RV_EXIT_FLAG_PLE) != 0U) {
        __atomic_fetch_and(&ctx->async_exit_flags, ~RV_EXIT_FLAG_PLE, __ATOMIC_SEQ_CST);
        ctx->ple_yield_hint = 1U;
    }
    if ((flags & RV_EXIT_FLAG_JIT_QSBR) != 0U || ctx->qsbr_reclaimed != 0U) {
        /* Leave bit set until the reclaiming hart finishes and clears it; returning true
         * makes rv64_jit_run / run_hart_slice_core break to a quiescent boundary. */
        ctx->qsbr_reclaimed = 0U;
        return true;
    }
    return (flags & (RV_EXIT_FLAG_PAUSE | RV_EXIT_FLAG_STOP | RV_EXIT_FLAG_PLE)) != 0U;
}

static void tlb_flush(aerovm_cpu_t *ctx) {
    tlb_flush_c_only(ctx);
    rv64_softmmu_flush_all(ctx);
}

void rv64_tlb_flush_all(aerovm_cpu_t *ctx) {
    tlb_flush(ctx);
}

bool rv64_tlb_flush_va(aerovm_cpu_t *ctx, uint64_t va) {
    uint64_t vpn = va >> 12;
    uint32_t scnt = ctx->tlb_super_cnt;
    if (scnt != 0U) {
        if (RV_UNLIKELY(scnt > RV_TLB_MAX_SUPER)) {
            tlb_flush(ctx);
            return true;
        }
        uint32_t bidx = rv64_super_2m_bloom_idx(vpn);
        if (ctx->tlb_has_non_2m_super != 0U ||
            ((ctx->tlb_super_bloom[bidx >> 6] >> (bidx & 63U)) & 1ULL) != 0ULL) {
            for (uint32_t i = 0U; i < scnt; i++) {
                if ((vpn & ctx->tlb_super_mask[i]) == ctx->tlb_super_base[i]) {
                    tlb_flush(ctx);
                    return true;
                }
            }
        }
    }
    uint32_t idx = (uint32_t)(vpn & RV_TLB_MASK);
    rv64_tlb_entry_t *ent = &ctx->tlb[idx];
    if (ent->epoch == ctx->tlb_epoch && ent->vpn == vpn) {
        ent->epoch = 0U;
    }
    if (RV_LIKELY(ctx->softmmu_initialized)) {
        for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
            rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
            if (!sc->valid) continue;
            uint8_t amask = __atomic_load_n(&sc->bank_alloc_mask, __ATOMIC_ACQUIRE);
            for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
                if ((amask & (1U << b)) == 0U) continue;
                __atomic_store_n(&sc->r[b][idx].tag, RV_SOFTMMU_INVALID, __ATOMIC_RELEASE);
                __atomic_store_n(&sc->w[b][idx].tag, RV_SOFTMMU_INVALID, __ATOMIC_RELEASE);
            }
        }
    }
    return false;
}

#define RV_MAX_NATIVE_RAM_BYTES (64ULL * 1024ULL * 1024ULL * 1024ULL)

RV_INLINE uint32_t ram_page_count_for_size(uint64_t size_bytes) {
    if (size_bytes == 0ULL) {
        return 0U;
    }
    return (uint32_t)((size_bytes + RV_RAM_PAGE_SIZE - 1ULL) >> RV_RAM_PAGE_SHIFT);
}

RV_INLINE uint32_t smc_page_count_for_size(uint64_t size_bytes) {
    uint64_t p = (size_bytes + 4095ULL) >> 12;
    if (p == 0ULL) {
        p = 1ULL;
    }
    return (uint32_t)p;
}

RV_INLINE uint32_t ram_page_length_m(const aerovm_vm_core_t *m, uint32_t page_idx) {
    uint64_t page_base = ((uint64_t)page_idx) << RV_RAM_PAGE_SHIFT;
    if (page_base >= m->ram_size) {
        return 0U;
    }
    uint64_t remaining = m->ram_size - page_base;
    return remaining < (uint64_t)RV_RAM_PAGE_SIZE ? (uint32_t)remaining : RV_RAM_PAGE_SIZE;
}

RV_INLINE bool ram_in_bounds_m(const aerovm_vm_core_t *m, uint64_t phys_addr, uint64_t width) {
    return ram_gpa_to_offset_m(m, phys_addr, width, NULL);
}

RV_INLINE bool ram_in_bounds(const aerovm_cpu_t *ctx, uint64_t phys_addr, uint64_t width) {
    return ram_gpa_to_offset_m(ctx->machine, phys_addr, width, NULL);
}

#endif /* AEROVM_CORE_SMP_QSBR_H */
