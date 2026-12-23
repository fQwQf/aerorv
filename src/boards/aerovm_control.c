/* Platform control core: lifecycle, input ring, IRQ/timer sync, SBI & MMIO bus. */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "aerovm_control_internal.h"

bool aerovm_ctl_sync_plic_mips(aerovm_control_t *control) {
    if (control == NULL || control->plic == NULL) return false;
    uint32_t nh = aerovm_num_harts(control->machine);
    bool changed = false;
    for (uint32_t h = 0; h < nh; ++h) {
        uint64_t old_mip = aerovm_get_mip(control->machine, h);
        uint64_t wanted = aerovm_plic_pending_mip_bits(control->plic, (int)h);
        uint64_t ext_mask = MIP_MEIP | MIP_SEIP;
        uint64_t cur_ext = old_mip & ext_mask;
        uint64_t want_ext = wanted & ext_mask;
        if (cur_ext != want_ext) {
            aerovm_update_mip_bits(control->machine, h, want_ext & ~cur_ext, cur_ext & ~want_ext);
            changed = true;
        }
    }
    return changed;
}

aerovm_control_t *aerovm_control_create(aerovm_machine_t *machine,
                                          const aerovm_control_options_t *options) {
    if (machine == NULL || aerovm_num_harts(machine) == 0U) return NULL;
    aerovm_control_t *c = (aerovm_control_t *)calloc(1U, sizeof(*c));
    if (c == NULL) return NULL;
#if !defined(_WIN32)
    if (pthread_mutex_init(&c->mu, NULL) != 0) { free(c); return NULL; }
    if (pthread_cond_init(&c->cv, NULL) != 0) {
        pthread_mutex_destroy(&c->mu);
        free(c);
        return NULL;
    }
    c->mt_sync_ready = true;
#endif
    c->stop_flag = 0;
    c->input_ring = (uint8_t *)malloc(CONTROL_INPUT_RING_SIZE);
    if (c->input_ring == NULL) {
#if !defined(_WIN32)
        pthread_cond_destroy(&c->cv);
        pthread_mutex_destroy(&c->mu);
#endif
        free(c);
        return NULL;
    }
    c->input_head = 0U;
    c->input_count = 0U;
    c->machine = machine;
    aerovm_control_options_t def;
    memset(&def, 0, sizeof(def));
    def.uart_base = AEROVM_CONTROL_DEFAULT_UART;
    def.plic_base = AEROVM_PLIC_BASE_ADDR;
    def.max_steps = 100000000LL;
    def.enable_uart = true;
    def.enable_plic = true;
    const aerovm_control_options_t *o = (options != NULL) ? options : &def;
    c->uart_base = o->uart_base;
    c->plic_base = o->plic_base != 0ULL ? o->plic_base : AEROVM_PLIC_BASE_ADDR;
    c->max_steps = (o->max_steps > 0) ? o->max_steps : def.max_steps;
    c->chunk_steps = (o->chunk_steps > 0) ? o->chunk_steps : AEROVM_CONTROL_DEFAULT_CHUNK;
    c->enable_uart = o->enable_uart;
    c->enable_plic = o->enable_plic;
    c->uart_tx = o->uart_tx;
    c->uart_user = o->uart_user;
    c->uart = o->external_uart;
    c->syscon = o->external_syscon;
    c->wfi_wait = o->wfi_wait;
    c->live_wallclock = o->live_wallclock;
    c->interactive_wait = o->interactive_wait;
    if (o->external_plic != NULL) {
        c->plic = o->external_plic;
        c->owns_plic = false;
    } else if (c->enable_plic) {
        c->plic = aerovm_plic_create((int)aerovm_num_harts(machine));
        if (c->plic == NULL) {
            free(c);
            return NULL;
        }
        c->owns_plic = true;
    }
    if (c->plic != NULL) {
        aerovm_plic_bind_machine(c->plic, machine);
    }
    c->internal_clint.mtime = 0ULL;
    c->internal_clint.mtimecmp = UINT64_MAX;
    c->internal_clint.stimecmp = UINT64_MAX;
    c->internal_clint.sbi_timer_armed = 0;
    c->internal_clint.msip = 0;
    c->internal_clint.ticks_per_256_insns = 256;
    c->clint_dev = o->external_clint_dev;
    c->clint = (o->external_clint != NULL) ? o->external_clint : &c->internal_clint;
    for (uint32_t h = 0; h < CONTROL_MAX_HARTS; ++h) {
        c->internal_harts[h].mtime = 0ULL;
        c->internal_harts[h].mtimecmp = UINT64_MAX;
        c->internal_harts[h].stimecmp = UINT64_MAX;
        c->internal_harts[h].sbi_timer_armed = 0;
        c->internal_harts[h].msip = 0;
        c->internal_harts[h].ticks_per_256_insns = 256;
    }
    if (c->uart != NULL) {
        aerovm_uart_bind_machine(c->uart, machine);
    }
    return c;
}

void aerovm_control_destroy(aerovm_control_t *control) {
    if (control == NULL) return;
    if (control->owns_plic) aerovm_plic_destroy(control->plic);
    free(control->input_ring);
#if !defined(_WIN32)
    if (control->mt_sync_ready) {
        pthread_cond_destroy(&control->cv);
        pthread_mutex_destroy(&control->mu);
    }
#endif
    free(control);
}

aerovm_plic_t *aerovm_control_plic(const aerovm_control_t *control) {
    return control != NULL ? control->plic : NULL;
}

aerovm_clint_t *aerovm_control_clint(aerovm_control_t *control) {
    return control != NULL ? control->clint : NULL;
}

void aerovm_control_reset(aerovm_control_t *control, uint64_t entry_pc) {
    if (control == NULL) return;
    uint32_t nh = aerovm_num_harts(control->machine);
    for (uint32_t h = 0; h < nh; ++h) {
        aerovm_reset(control->machine, h, entry_pc);
        aerovm_update_mip_bits(control->machine, h, 0ULL, MIP_MEIP | MIP_SEIP);
    }
    aerovm_machine_reset_devices(control->machine);
    if (control->plic != NULL) aerovm_plic_reset(control->plic);
    if (control->clint != &control->internal_clint) {
        /* External CLINT device reset refreshed its shared params; keep pointer valid. */
    } else {
        control->internal_clint.mtime = 0ULL;
        control->internal_clint.mtimecmp = UINT64_MAX;
        control->internal_clint.stimecmp = UINT64_MAX;
        control->internal_clint.sbi_timer_armed = 0;
        control->internal_clint.msip = 0;
        for (uint32_t h = 0; h < CONTROL_MAX_HARTS; ++h) control->internal_harts[h] = control->internal_clint;
    }
}

static void control_emit_uart(aerovm_control_t *c, uint8_t ch) {
    if (c->uart != NULL) {
        aerovm_uart_sbi_putchar(c->uart, ch);
    } else if (c->uart_tx != NULL) {
        c->uart_tx(c->uart_user, ch);
    }
}

size_t aerovm_ctl_drain_input_locked(aerovm_control_t *c) {
    if (c == NULL || c->input_count == 0U) return 0U;
    if (c->console_uart == NULL && c->console_vcon == NULL) return 0U;
    uint8_t tmp[512];
    size_t total = 0U;
    while (c->input_count > 0U) {
        uint32_t take = c->input_count;
        if (take > (uint32_t)sizeof(tmp)) take = (uint32_t)sizeof(tmp);
        uint8_t *ring = c->input_ring;
        uint32_t head = c->input_head;
        for (uint32_t i = 0U; i < take; ++i) {
            tmp[i] = ring[(head + i) % CONTROL_INPUT_RING_SIZE];
        }
        c->input_head = (head + take) % CONTROL_INPUT_RING_SIZE;
        c->input_count -= take;
        if (c->console_uart != NULL) (void)aerovm_uart_push_rx_bytes(c->console_uart, tmp, take);
        if (c->console_vcon != NULL) (void)aerovm_virtio_console_push_rx(c->console_vcon, tmp, take);
        total += take;
    }
    return total;
}

void aerovm_ctl_lock(aerovm_control_t *c) {
#if !defined(_WIN32)
    if (c != NULL && c->mt_sync_ready) pthread_mutex_lock(&c->mu);
#else
    (void)c;
#endif
}
void aerovm_ctl_unlock(aerovm_control_t *c) {
#if !defined(_WIN32)
    if (c != NULL && c->mt_sync_ready) pthread_mutex_unlock(&c->mu);
#else
    (void)c;
#endif
}

#if !defined(_WIN32)
void aerovm_ctl_mt_broadcast_all_locked(aerovm_control_t *c, control_mt_shared_t *sh) {
    pthread_cond_broadcast(&c->cv);
    if (sh != NULL) {
        for (uint32_t h = 0U; h < sh->num_harts && h < CONTROL_MAX_HARTS; ++h) {
            if (sh->hart_cv_ready[h]) pthread_cond_signal(&sh->hart_cv[h]);
        }
    }
}

void aerovm_ctl_mt_signal_hart_locked(aerovm_control_t *c, control_mt_shared_t *sh, uint32_t hart) {
    if (sh != NULL && hart < CONTROL_MAX_HARTS && sh->hart_cv_ready[hart]) {
        pthread_cond_signal(&sh->hart_cv[hart]);
    } else {
        pthread_cond_broadcast(&c->cv);
    }
}
#endif

void aerovm_control_request_stop(aerovm_control_t *control) {
    if (control == NULL) return;
    __atomic_store_n(&control->stop_flag, 1, __ATOMIC_RELEASE);
    aerovm_request_stop_all(control->machine);
#if !defined(_WIN32)
    if (control->mt_sync_ready) {
        pthread_mutex_lock(&control->mu);
        aerovm_ctl_mt_broadcast_all_locked(control, control->mt);
        pthread_mutex_unlock(&control->mu);
    }
#endif
}

void aerovm_control_set_console(aerovm_control_t *control, aerovm_uart_t *uart,
                                 aerovm_virtio_console_t *vcon) {
    if (control == NULL) return;
    aerovm_ctl_lock(control);
    control->console_uart = uart;
    control->console_vcon = vcon;
    aerovm_ctl_unlock(control);
}

void aerovm_control_set_gdb(aerovm_control_t *control, aerovm_gdb_t *gdb) {
    if (control == NULL) return;
    aerovm_ctl_lock(control);
    control->gdb = gdb;
    aerovm_ctl_unlock(control);
}

void aerovm_control_set_host_poll(aerovm_control_t *control, aerovm_host_poll_fn fn, void *user) {
    if (control == NULL) return;
    aerovm_ctl_lock(control);
    control->host_poll = fn;
    control->host_poll_user = user;
    aerovm_ctl_unlock(control);
}

size_t aerovm_control_inject_input(aerovm_control_t *control, const void *data, size_t len) {
    if (control == NULL || data == NULL || len == 0U || control->input_ring == NULL) return 0U;
    aerovm_ctl_lock(control);
    size_t free_bytes = (size_t)(CONTROL_INPUT_RING_SIZE - control->input_count);
    size_t n = len < free_bytes ? len : free_bytes;
    const uint8_t *src = (const uint8_t *)data;
    uint32_t tail = (control->input_head + control->input_count) % CONTROL_INPUT_RING_SIZE;
    for (size_t i = 0U; i < n; ++i) {
        control->input_ring[tail] = src[i];
        tail++;
        if (tail >= CONTROL_INPUT_RING_SIZE) tail = 0U;
    }
    control->input_count += (uint32_t)n;
#if !defined(_WIN32)
    if (n > 0U && control->mt_sync_ready) aerovm_ctl_mt_broadcast_all_locked(control, control->mt);
#endif
    aerovm_ctl_unlock(control);
    return n;
}

size_t aerovm_control_pending_input(const aerovm_control_t *control) {
    if (control == NULL) return 0U;
    aerovm_control_t *c = (aerovm_control_t *)control;
    aerovm_ctl_lock(c);
    size_t n = control->input_count;
    aerovm_ctl_unlock(c);
    return n;
}

static uint64_t control_plic_read(aerovm_plic_t *plic, uint64_t off, uint32_t width) {
    if (plic == NULL) return 0ULL;
    switch (width) {
    case 1U: return aerovm_plic_read8(plic, off);
    case 2U: return aerovm_plic_read16(plic, off);
    case 4U: return aerovm_plic_read32(plic, off);
    case 8U: return aerovm_plic_read64(plic, off);
    default: return 0ULL;
    }
}
static void control_plic_write(aerovm_plic_t *plic, uint64_t off, uint32_t width, uint64_t value) {
    if (plic == NULL) return;
    switch (width) {
    case 1U: aerovm_plic_write8(plic, off, (uint32_t)value); break;
    case 2U: aerovm_plic_write16(plic, off, (uint32_t)value); break;
    case 4U: aerovm_plic_write32(plic, off, (uint32_t)value); break;
    case 8U: aerovm_plic_write64(plic, off, value); break;
    default: break;
    }
}

aerovm_clint_t *aerovm_ctl_clint_for(aerovm_control_t *c, uint32_t hart) {
    if (!c) return NULL;
    if (c->clint_dev != NULL) {
        aerovm_clint_t *p = aerovm_clint_dev_hart_params(c->clint_dev, hart);
        if (p != NULL) return p;
    }
    if (hart == 0U || c->clint == &c->internal_clint || c->clint == &c->internal_harts[0]) {
        if (hart < CONTROL_MAX_HARTS && c->clint == &c->internal_clint) return &c->internal_harts[hart];
        return c->clint;
    }
    if (c->clint == &c->internal_clint) return &c->internal_harts[hart < CONTROL_MAX_HARTS ? hart : 0U];
    return c->clint;
}
uint64_t aerovm_ctl_global_mtime(aerovm_control_t *c) {
    if (!c) return 0;
    if (c->clint_dev != NULL) return aerovm_clint_dev_get_mtime(c->clint_dev);
    uint64_t max = c->clint ? c->clint->mtime : 0;
    for (uint32_t h = 0; h < CONTROL_MAX_HARTS; ++h) if (c->internal_harts[h].mtime > max) max = c->internal_harts[h].mtime;
    return max;
}
void aerovm_ctl_sync_clint_mtime(aerovm_control_t *c, uint64_t mtime) {
    if (!c) return;
    if (c->clint_dev != NULL) {
        aerovm_clint_dev_set_mtime(c->clint_dev, mtime);
        return;
    }
    if (c->clint) c->clint->mtime = mtime;
    for (uint32_t h = 0; h < CONTROL_MAX_HARTS; ++h) c->internal_harts[h].mtime = mtime;
    if (c->clint == &c->internal_harts[0]) { /* clint aliases internal_harts[0] */ }
}


#if !defined(_WIN32)
void aerovm_ctl_mt_stop_locked(aerovm_control_t *c, control_mt_shared_t *sh) {
    if (sh != NULL) sh->stop = true;
    __atomic_store_n(&c->stop_flag, 1, __ATOMIC_RELEASE);
    aerovm_request_stop_all(c->machine);
    aerovm_ctl_mt_broadcast_all_locked(c, sh);
}

void aerovm_ctl_mt_on_hart_wake(void *user, uint32_t target_hart) {
    aerovm_control_t *c = (aerovm_control_t *)user;
    if (c == NULL || target_hart >= CONTROL_MAX_HARTS) return;
    control_mt_shared_t *sh = __atomic_load_n(&c->mt, __ATOMIC_ACQUIRE);
    if (sh == NULL) return;
    /* Dekker fast-path: waker already stored IRQ / hart_state with SEQ_CST; if target hart
     * is not sleeping in cond_wait and max_steps is unbounded, zero mutex locks needed! */
    uint64_t smask = __atomic_load_n(&sh->sleeping_mask, __ATOMIC_SEQ_CST);
    const bool lf_mode = (sh->wallclock && c->gdb == NULL && c->max_steps >= 10000000LL);
    if ((smask & (1ULL << target_hart)) == 0ULL && lf_mode) {
        return;
    }
    pthread_mutex_lock(&c->mu);
    if (c->mt == sh) {
        if (c->max_steps < INT64_MAX) {
            sh->wake_pending_mask |= (1ULL << target_hart);
        }
        aerovm_ctl_mt_signal_hart_locked(c, sh, target_hart);
    }
    pthread_mutex_unlock(&c->mu);
}
#endif

/* Apply a remote TLB/JIT fence to a set of harts.  In single-threaded mode this preserves the
 * original direct-flush behavior.  Under MTTCG (mt && lock held) remote harts receive queued
 * RFENCE requests through the async-exit path; the mutex is released while waiting for acks so
 * target vCPUs can keep servicing slices/MMIO without deadlocking. */
static void control_apply_fences(aerovm_control_t *c, uint32_t self, uint64_t selected,
                                 uint32_t rmask, uint64_t va, uint64_t size, bool mt) {
    if (c == NULL) return;
    aerovm_machine_t *m = c->machine;
    uint32_t nh = aerovm_num_harts(m);
    if (!mt) {
        for (uint32_t h = 0; h < nh; ++h) {
            if ((selected & (1ULL << h)) == 0ULL) continue;
            if ((rmask & AEROVM_RFENCE_FENCE_I) != 0U) aerovm_flush_jit(m, h);
            if ((rmask & (AEROVM_RFENCE_SFENCE_VMA_ALL | AEROVM_RFENCE_SFENCE_VMA_VA)) != 0U)
                aerovm_flush_tlb(m, h);
        }
        return;
    }
#if !defined(_WIN32)
    uint32_t wait_hart[CONTROL_MAX_HARTS];
    uint64_t wait_seq[CONTROL_MAX_HARTS];
    uint32_t nwait = 0U;
    for (uint32_t h = 0; h < nh && h < CONTROL_MAX_HARTS; ++h) {
        if ((selected & (1ULL << h)) == 0ULL) continue;
        if (h == self) {
            if ((rmask & AEROVM_RFENCE_FENCE_I) != 0U) aerovm_flush_jit(m, h);
            if ((rmask & (AEROVM_RFENCE_SFENCE_VMA_ALL | AEROVM_RFENCE_SFENCE_VMA_VA)) != 0U)
                aerovm_flush_tlb(m, h);
            continue;
        }
        uint64_t seq = aerovm_enqueue_rfence(m, h, rmask, va, size);
        if (seq != 0ULL && aerovm_get_hart_state(m, h) == 2) {
            wait_hart[nwait] = h;
            wait_seq[nwait] = seq;
            ++nwait;
        }
    }
    if (nwait == 0U) return;
    aerovm_ctl_mt_broadcast_all_locked(c, c->mt);
    pthread_mutex_unlock(&c->mu);
    uint32_t spins = 0U;
    while (__atomic_load_n(&c->stop_flag, __ATOMIC_ACQUIRE) == 0) {
        (void)aerovm_poll_hart_async(m, self);
        bool all_done = true;
        for (uint32_t i = 0U; i < nwait; ++i) {
            if (wait_seq[i] == 0ULL) continue;
            if (aerovm_get_hart_state(m, wait_hart[i]) != 2) {
                wait_seq[i] = 0ULL;
                continue;
            }
            if (aerovm_rfence_ack_seq(m, wait_hart[i]) >= wait_seq[i]) {
                wait_seq[i] = 0ULL;
                continue;
            }
            all_done = false;
        }
        if (all_done) break;
        if (++spins >= 64U) {
            sched_yield();
            spins = 0U;
        }
    }
    pthread_mutex_lock(&c->mu);
#else
    (void)self; (void)selected; (void)rmask; (void)va; (void)size;
#endif
}

typedef struct control_sbi_bridge {
    aerovm_control_t *ctl;
    bool mt;
} control_sbi_bridge_t;

static aerovm_clint_t *control_sbi_cb_clint(void *u, uint32_t hart) {
    return aerovm_ctl_clint_for(((control_sbi_bridge_t *)u)->ctl, hart);
}
static void control_sbi_cb_putc(void *u, uint8_t ch) {
    control_emit_uart(((control_sbi_bridge_t *)u)->ctl, ch);
}
static int control_sbi_cb_getc(void *u) {
    aerovm_control_t *c = ((control_sbi_bridge_t *)u)->ctl;
    if (c == NULL) return -1;
    if (c->uart != NULL) {
        if (c->input_count > 0U && (c->console_uart == NULL || c->console_uart == c->uart)) {
            (void)aerovm_ctl_drain_input_locked(c);
        }
        return aerovm_uart_sbi_getchar(c->uart);
    }
    if (c->input_ring != NULL && c->input_count > 0U) {
        uint8_t ch = c->input_ring[c->input_head];
        c->input_head = (c->input_head + 1U) % CONTROL_INPUT_RING_SIZE;
        c->input_count--;
        return (int)ch;
    }
    return -1;
}
static void control_sbi_cb_rfence(void *u, uint32_t self, uint64_t selected,
                                  uint32_t rmask, uint64_t va, uint64_t size) {
    control_sbi_bridge_t *br = (control_sbi_bridge_t *)u;
    control_apply_fences(br->ctl, self, selected, rmask, va, size, br->mt);
}
static void control_sbi_cb_hart_started(void *u, uint32_t target) {
    control_sbi_bridge_t *br = (control_sbi_bridge_t *)u;
#if !defined(_WIN32)
    aerovm_control_t *c = br->ctl;
    if (br->mt && c != NULL) {
        if (c->mt != NULL && c->max_steps < INT64_MAX && target < CONTROL_MAX_HARTS) {
            c->mt->pending_start_mask |= (1ULL << target);
        }
        aerovm_ctl_mt_signal_hart_locked(c, c->mt, target);
    }
#else
    (void)br; (void)target;
#endif
}
static void control_sbi_cb_hart_stopped(void *u, uint32_t stopped_hart) {
    control_sbi_bridge_t *br = (control_sbi_bridge_t *)u;
    (void)stopped_hart;
#if !defined(_WIN32)
    if (br->mt && br->ctl != NULL) {
        aerovm_ctl_mt_broadcast_all_locked(br->ctl, br->ctl->mt);
    }
#else
    (void)br;
#endif
}

bool aerovm_ctl_handle_sbi(aerovm_control_t *c, uint32_t hart, aerovm_control_result_t *out,
                               bool *should_exit, bool mt) {
    *should_exit = false;
    control_sbi_bridge_t bridge = { .ctl = c, .mt = mt };
    const aerovm_sbi_platform_ops_t ops = {
        .platform_user   = &bridge,
        .get_hart_clint  = control_sbi_cb_clint,
        .console_putc    = control_sbi_cb_putc,
        .console_getc    = control_sbi_cb_getc,
        .apply_rfence    = control_sbi_cb_rfence,
        .on_hart_started = control_sbi_cb_hart_started,
        .on_hart_stopped = control_sbi_cb_hart_stopped,
    };
    uint64_t exit_val = 0ULL;
    aerovm_sbi_outcome_t outcome = aerovm_sbi_dispatch(c->machine, hart, &ops, &exit_val);
    if (outcome == AEROVM_SBI_OUTCOME_SHUTDOWN) {
        out->exit_code = 0;
        out->exit_value = exit_val;
        *should_exit = true;
        return true;
    }
    if (outcome == AEROVM_SBI_OUTCOME_REBOOT) {
        out->exit_code = 0;
        out->exit_value = exit_val;
        out->reboot = true;
        *should_exit = true;
        return true;
    }
    return false;
}

/* Unified MMIO bus + built-in UART/PLIC/Syscon fallback dispatcher shared by 1-hart & SMP loops.
 * Sets `*out_plic_changed = true` if PLIC MIP bits changed, and `*out_syscon_act` to non-zero if
 * syscon requested poweroff/reboot. Returns true iff the MMIO address was decoded and serviced. */
bool aerovm_ctl_service_mmio_bus_or_fallback(aerovm_control_t *c, bool is_read,
                                                 uint64_t addr, uint32_t width, uint64_t write_val,
                                                 uint64_t *out_read_val, bool *out_plic_changed,
                                                 int *out_syscon_act, bool *out_raw_syscon_exit) {
    *out_read_val = 0ULL;
    *out_plic_changed = false;
    *out_syscon_act = AEROVM_SYSCON_ACTION_NONE;
    *out_raw_syscon_exit = false;

    bool handled = is_read
        ? aerovm_machine_mmio_read(c->machine, addr, width, out_read_val)
        : aerovm_machine_mmio_write(c->machine, addr, width, write_val);
    if (handled) {
        *out_plic_changed = aerovm_ctl_sync_plic_mips(c);
        if (c->syscon != NULL) {
            *out_syscon_act = aerovm_syscon_requested_action(c->syscon);
        }
        return true;
    }
    if (c->enable_uart && c->uart_base != 0ULL &&
        addr >= c->uart_base && addr < c->uart_base + 8ULL) {
        uint64_t off = addr - c->uart_base;
        if (is_read) {
            if (off == 5ULL) *out_read_val = 0x60ULL;
            else if (off == 2ULL) *out_read_val = 0x01ULL;
        } else if (off == 0ULL) {
            control_emit_uart(c, (uint8_t)(write_val & 0xFFULL));
        }
        return true;
    }
    if (c->enable_plic && c->plic != NULL &&
        addr >= c->plic_base && addr < c->plic_base + AEROVM_PLIC_SIZE) {
        uint64_t off = addr - c->plic_base;
        if (is_read) *out_read_val = control_plic_read(c->plic, off, width);
        else control_plic_write(c->plic, off, width, write_val);
        *out_plic_changed = aerovm_ctl_sync_plic_mips(c);
        return true;
    }
    if (addr >= AEROVM_SYSCON_BASE_ADDR && addr < AEROVM_SYSCON_BASE_ADDR + AEROVM_SYSCON_SIZE) {
        if (!is_read) {
            uint16_t v = (uint16_t)(write_val & 0xFFFFULL);
            if (v == 0x5555U || v == 0x3333U) {
                *out_read_val = (uint64_t)v;
                *out_raw_syscon_exit = true;
            } else if (v == 0x7777U) {
                *out_syscon_act = AEROVM_SYSCON_ACTION_REBOOT;
            }
        }
        return true;
    }
    return false;
}

uint64_t aerovm_ctl_hart_earliest_deadline(aerovm_control_t *c, uint32_t hart) {
    uint64_t next = aerovm_hart_next_timer_deadline(c->machine, hart);
    uint64_t mask = aerovm_hart_wake_irq_mask(c->machine, hart);
    aerovm_clint_t *hc = aerovm_ctl_clint_for(c, hart);
    if (hc != NULL) {
        if ((mask & MIP_MTIP) != 0ULL && hc->mtimecmp < next) next = hc->mtimecmp;
        if ((mask & MIP_STIP) != 0ULL && hc->sbi_timer_armed && hc->stimecmp < next) next = hc->stimecmp;
    }
    return next;
}

bool aerovm_ctl_wallclock_requested(aerovm_control_t *c) {
    if (c->live_wallclock) return true;
    aerovm_clint_t *hc = aerovm_ctl_clint_for(c, 0U);
    return hc != NULL && hc->ticks_per_256_insns < 0;
}
