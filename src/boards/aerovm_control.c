/* Pure-C platform control loop: device bus dispatch, reset init, SBI/ECALL, WFI. */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "aerovm_platform_internal.h"
#include "../sbi/aerovm_sbi.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>
#define CONTROL_INPUT_RING_SIZE 65536U
#if !defined(_WIN32)
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <time.h>
#endif

/* SBI v3.0 protocol handled by modular subsystem in native/src/sbi/ */

#define MIP_SSIP (1ULL << 1)
#define MIP_MSIP (1ULL << 3)
#define MIP_STIP (1ULL << 5)
#define MIP_MTIP (1ULL << 7)
#define MIP_SEIP (1ULL << 9)
#define MIP_MEIP (1ULL << 11)
#define CONTROL_MAX_HARTS 64U

typedef struct control_mt_shared {
    uint32_t num_harts;
    bool stop;
    bool result_set;
    aerovm_control_result_t result;
    int64_t total_steps;
    int64_t atomic_total_steps;
    int64_t budget_remaining;
    int inflight;
    int budget_waiters;
    uint64_t wfi_mask;
    uint64_t sleeping_mask;
    uint32_t expected_workers;
    uint32_t ready_count;
    uint64_t pending_start_mask;
    uint64_t wake_pending_mask;
    uint64_t last_poll_ns;
    bool wallclock;
#if !defined(_WIN32)
    pthread_cond_t hart_cv[CONTROL_MAX_HARTS];
    bool hart_cv_ready[CONTROL_MAX_HARTS];
#endif
} control_mt_shared_t;

struct aerovm_control {
    aerovm_machine_t *machine;
    int stop_flag; /* atomic, read without mu in remote fence waits */
#if !defined(_WIN32)
    pthread_mutex_t mu;
    pthread_cond_t cv;
    bool mt_sync_ready;
    control_mt_shared_t *mt;
#endif
    aerovm_plic_t *plic;
    bool owns_plic;
    aerovm_clint_t internal_clint;
    aerovm_clint_t internal_harts[CONTROL_MAX_HARTS];
    aerovm_clint_t *clint;
    aerovm_clint_dev_t *clint_dev;
    aerovm_uart_t *uart;
    aerovm_syscon_t *syscon;
    uint64_t uart_base;
    uint64_t plic_base;
    int64_t max_steps;
    int32_t chunk_steps;
    bool enable_uart;
    bool enable_plic;
    bool wfi_wait;
    bool live_wallclock;
    bool interactive_wait;
    aerovm_uart_t *console_uart;
    aerovm_virtio_console_t *console_vcon;
    uint8_t *input_ring;
    uint32_t input_head;
    uint32_t input_count;
    aerovm_uart_tx_fn uart_tx;
    void *uart_user;
    aerovm_gdb_t *gdb;
    aerovm_host_poll_fn host_poll;
    void *host_poll_user;
};

static bool control_sync_plic_mips(aerovm_control_t *control) {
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

static size_t control_drain_input_locked(aerovm_control_t *c) {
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

static void control_lock(aerovm_control_t *c) {
#if !defined(_WIN32)
    if (c != NULL && c->mt_sync_ready) pthread_mutex_lock(&c->mu);
#else
    (void)c;
#endif
}
static void control_unlock(aerovm_control_t *c) {
#if !defined(_WIN32)
    if (c != NULL && c->mt_sync_ready) pthread_mutex_unlock(&c->mu);
#else
    (void)c;
#endif
}

#if !defined(_WIN32)
static void control_mt_broadcast_all_locked(aerovm_control_t *c, control_mt_shared_t *sh) {
    pthread_cond_broadcast(&c->cv);
    if (sh != NULL) {
        for (uint32_t h = 0U; h < sh->num_harts && h < CONTROL_MAX_HARTS; ++h) {
            if (sh->hart_cv_ready[h]) pthread_cond_signal(&sh->hart_cv[h]);
        }
    }
}

static void control_mt_signal_hart_locked(aerovm_control_t *c, control_mt_shared_t *sh, uint32_t hart) {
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
        control_mt_broadcast_all_locked(control, control->mt);
        pthread_mutex_unlock(&control->mu);
    }
#endif
}

void aerovm_control_set_console(aerovm_control_t *control, aerovm_uart_t *uart,
                                 aerovm_virtio_console_t *vcon) {
    if (control == NULL) return;
    control_lock(control);
    control->console_uart = uart;
    control->console_vcon = vcon;
    control_unlock(control);
}

void aerovm_control_set_gdb(aerovm_control_t *control, aerovm_gdb_t *gdb) {
    if (control == NULL) return;
    control_lock(control);
    control->gdb = gdb;
    control_unlock(control);
}

void aerovm_control_set_host_poll(aerovm_control_t *control, aerovm_host_poll_fn fn, void *user) {
    if (control == NULL) return;
    control_lock(control);
    control->host_poll = fn;
    control->host_poll_user = user;
    control_unlock(control);
}

size_t aerovm_control_inject_input(aerovm_control_t *control, const void *data, size_t len) {
    if (control == NULL || data == NULL || len == 0U || control->input_ring == NULL) return 0U;
    control_lock(control);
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
    if (n > 0U && control->mt_sync_ready) control_mt_broadcast_all_locked(control, control->mt);
#endif
    control_unlock(control);
    return n;
}

size_t aerovm_control_pending_input(const aerovm_control_t *control) {
    if (control == NULL) return 0U;
    aerovm_control_t *c = (aerovm_control_t *)control;
    control_lock(c);
    size_t n = control->input_count;
    control_unlock(c);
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

static aerovm_clint_t *control_clint_for(aerovm_control_t *c, uint32_t hart) {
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
static uint64_t control_global_mtime(aerovm_control_t *c) {
    if (!c) return 0;
    if (c->clint_dev != NULL) return aerovm_clint_dev_get_mtime(c->clint_dev);
    uint64_t max = c->clint ? c->clint->mtime : 0;
    for (uint32_t h = 0; h < CONTROL_MAX_HARTS; ++h) if (c->internal_harts[h].mtime > max) max = c->internal_harts[h].mtime;
    return max;
}
static void control_sync_clint_mtime(aerovm_control_t *c, uint64_t mtime) {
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
static void control_mt_stop_locked(aerovm_control_t *c, control_mt_shared_t *sh) {
    if (sh != NULL) sh->stop = true;
    __atomic_store_n(&c->stop_flag, 1, __ATOMIC_RELEASE);
    aerovm_request_stop_all(c->machine);
    control_mt_broadcast_all_locked(c, sh);
}

static void control_mt_on_hart_wake(void *user, uint32_t target_hart) {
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
        control_mt_signal_hart_locked(c, sh, target_hart);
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
    control_mt_broadcast_all_locked(c, c->mt);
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
    return control_clint_for(((control_sbi_bridge_t *)u)->ctl, hart);
}
static void control_sbi_cb_putc(void *u, uint8_t ch) {
    control_emit_uart(((control_sbi_bridge_t *)u)->ctl, ch);
}
static int control_sbi_cb_getc(void *u) {
    aerovm_control_t *c = ((control_sbi_bridge_t *)u)->ctl;
    if (c == NULL) return -1;
    if (c->uart != NULL) {
        if (c->input_count > 0U && (c->console_uart == NULL || c->console_uart == c->uart)) {
            (void)control_drain_input_locked(c);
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
        control_mt_signal_hart_locked(c, c->mt, target);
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
        control_mt_broadcast_all_locked(br->ctl, br->ctl->mt);
    }
#else
    (void)br;
#endif
}

static bool control_handle_sbi(aerovm_control_t *c, uint32_t hart, aerovm_control_result_t *out,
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
static bool control_service_mmio_bus_or_fallback(aerovm_control_t *c, bool is_read,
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
        *out_plic_changed = control_sync_plic_mips(c);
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
        *out_plic_changed = control_sync_plic_mips(c);
        return true;
    }
    if (addr >= AEROVM_SYSCON_BASE_ADDR && addr < AEROVM_SYSCON_BASE_ADDR + AEROVM_SYSCON_SIZE) {
        if (!is_read) {
            uint16_t v = (uint16_t)(write_val & 0xFFFFULL);
            if (v == 0x5555U || v == 0x3333U) {
                *out_read_val = (uint64_t)v;
                *out_raw_syscon_exit = true;
            }
        }
        return true;
    }
    return false;
}

#if !defined(_WIN32)
static void control_mt_add_step_locked(control_mt_shared_t *sh) {
    if (sh == NULL) return;
    sh->total_steps++;
    if (sh->budget_remaining > 0) sh->budget_remaining--;
}

static uint64_t control_mt_started_mask_locked(aerovm_control_t *c) {
    uint32_t nh = aerovm_num_harts(c->machine);
    if (nh > CONTROL_MAX_HARTS) nh = CONTROL_MAX_HARTS;
    uint64_t mask = 0ULL;
    for (uint32_t h = 0U; h < nh; ++h) {
        int st = aerovm_get_hart_state(c->machine, h);
        if (st == 2 || st == 1) mask |= (1ULL << h);
    }
    return mask;
}

static uint64_t control_mt_now_locked(aerovm_control_t *c, control_mt_shared_t *sh) {
    if (sh != NULL && sh->wallclock) {
        uint64_t live = 0ULL;
        if (aerovm_get_live_mtime(c->machine, &live)) {
            uint64_t cur = control_global_mtime(c);
            if (live > cur) control_sync_clint_mtime(c, live);
            return (live > cur) ? live : cur;
        }
    }
    return control_global_mtime(c);
}

static uint64_t control_hart_earliest_deadline(aerovm_control_t *c, uint32_t hart) {
    uint64_t next = aerovm_hart_next_timer_deadline(c->machine, hart);
    uint64_t mask = aerovm_hart_wake_irq_mask(c->machine, hart);
    aerovm_clint_t *hc = control_clint_for(c, hart);
    if (hc != NULL) {
        if ((mask & MIP_MTIP) != 0ULL && hc->mtimecmp < next) next = hc->mtimecmp;
        if ((mask & MIP_STIP) != 0ULL && hc->sbi_timer_armed && hc->stimecmp < next) next = hc->stimecmp;
    }
    return next;
}

static bool control_mt_hart_wakeable_locked(aerovm_control_t *c, control_mt_shared_t *sh,
                                            uint32_t hart) {
    uint64_t now = control_mt_now_locked(c, sh);
    if (aerovm_hart_has_wake_event(c->machine, hart, now)) return true;
    uint64_t mask = aerovm_hart_wake_irq_mask(c->machine, hart);
    aerovm_clint_t *hc = control_clint_for(c, hart);
    if (hc != NULL) {
        if ((mask & MIP_MSIP) != 0ULL && hc->msip != 0) return true;
        if ((mask & MIP_MTIP) != 0ULL && hc->mtimecmp != UINT64_MAX && hc->mtimecmp <= now) return true;
        if ((mask & MIP_STIP) != 0ULL && hc->sbi_timer_armed && hc->stimecmp != UINT64_MAX && hc->stimecmp <= now) return true;
    }
    return false;
}

static void control_mt_wake_waiting_locked(aerovm_control_t *c, control_mt_shared_t *sh) {
    if (sh == NULL || sh->wfi_mask == 0ULL) return;
    if (sh->wallclock) (void)control_mt_now_locked(c, sh);
    uint64_t mask = sh->wfi_mask;
    for (uint32_t h = 0U; h < sh->num_harts && h < CONTROL_MAX_HARTS; ++h) {
        if ((mask & (1ULL << h)) == 0ULL) continue;
        if (aerovm_get_hart_state(c->machine, h) == 2 &&
            control_mt_hart_wakeable_locked(c, sh, h)) {
            sh->wake_pending_mask |= (1ULL << h);
            control_mt_signal_hart_locked(c, sh, h);
        }
    }
}

static void control_mt_hart_wait_locked(aerovm_control_t *c, control_mt_shared_t *sh, uint32_t hart) {
    pthread_cond_t *cv = (sh != NULL && hart < CONTROL_MAX_HARTS && sh->hart_cv_ready[hart])
                             ? &sh->hart_cv[hart]
                             : &c->cv;
    pthread_cond_wait(cv, &c->mu);
}

static void control_mt_cond_wait_ns(aerovm_control_t *c, control_mt_shared_t *sh,
                                    uint32_t hart, uint64_t wait_ns) {
    if (wait_ns == 0ULL) {
        pthread_mutex_unlock(&c->mu);
        sched_yield();
        pthread_mutex_lock(&c->mu);
        return;
    }
    if (wait_ns > 3600ULL * 1000000000ULL) wait_ns = 3600ULL * 1000000000ULL;
    pthread_cond_t *cv = (sh != NULL && hart < CONTROL_MAX_HARTS && sh->hart_cv_ready[hart])
                             ? &sh->hart_cv[hart]
                             : &c->cv;
    struct timespec ts;
    if (clock_gettime(CLOCK_REALTIME, &ts) != 0) {
        pthread_cond_wait(cv, &c->mu);
        return;
    }
    uint64_t nsec = (uint64_t)ts.tv_nsec + (wait_ns % 1000000000ULL);
    uint64_t sec = (uint64_t)ts.tv_sec + wait_ns / 1000000000ULL + nsec / 1000000000ULL;
    ts.tv_sec = (time_t)sec;
    ts.tv_nsec = (long)(nsec % 1000000000ULL);
    (void)pthread_cond_timedwait(cv, &c->mu, &ts);
}

static bool control_wallclock_requested(aerovm_control_t *c) {
    if (c->live_wallclock) return true;
    aerovm_clint_t *hc = control_clint_for(c, 0U);
    return hc != NULL && hc->ticks_per_256_insns < 0;
}

static void control_mt_set_exit_locked(aerovm_control_t *c, control_mt_shared_t *sh,
                                       int exit_code, uint64_t exit_value, bool reboot, bool wfi,
                                       bool max_steps) {
    if (!sh->result_set) {
        memset(&sh->result, 0, sizeof(sh->result));
        sh->result.exit_code = exit_code;
        sh->result.exit_value = exit_value;
        sh->result.reboot = reboot;
        sh->result.wfi = wfi;
        sh->result.max_steps_reached = max_steps;
        sh->result_set = true;
    }
    control_mt_stop_locked(c, sh);
}

static void control_mt_set_trap_locked(aerovm_control_t *c, control_mt_shared_t *sh,
                                       bool unhandled_mmio, uint64_t trap_cause, uint64_t trap_tval,
                                       uint64_t trap_pc) {
    if (!sh->result_set) {
        memset(&sh->result, 0, sizeof(sh->result));
        sh->result.exit_code = 3;
        sh->result.unhandled_mmio = unhandled_mmio;
        sh->result.unhandled_trap = !unhandled_mmio;
        sh->result.trap_cause = trap_cause;
        sh->result.trap_tval = trap_tval;
        sh->result.trap_pc = trap_pc;
        sh->result_set = true;
    }
    control_mt_stop_locked(c, sh);
}

typedef enum {
    CONTROL_MMIO_HANDLED = 0,
    CONTROL_MMIO_STOPPED = 1
} control_mt_mmio_res_t;

/* Service one MMIO exit under c->mu.  Mirrors the single-threaded CLI dispatch including the
 * direct UART/PLIC/Syscon fallbacks used when those devices were not added to the bus. */
static control_mt_mmio_res_t control_mt_service_mmio_locked(
    aerovm_control_t *c, control_mt_shared_t *sh, uint32_t hart, int rc,
    const aerovm_slice_result_t *res) {
    if (sh->wallclock) (void)control_mt_now_locked(c, sh);
    uint64_t value = 0ULL;
    bool plic_changed = false;
    int syscon_act = AEROVM_SYSCON_ACTION_NONE;
    bool raw_syscon_exit = false;
    bool handled = control_service_mmio_bus_or_fallback(
        c, rc == AEROVM_EXIT_MMIO_READ, res->mmio_phys_addr, res->mmio_width,
        res->mmio_write_val, &value, &plic_changed, &syscon_act, &raw_syscon_exit);
    if (plic_changed) control_mt_wake_waiting_locked(c, sh);
    if (!handled) {
        control_mt_set_trap_locked(c, sh, true, 0ULL, res->mmio_phys_addr, 0ULL);
        return CONTROL_MMIO_STOPPED;
    }
    if (raw_syscon_exit) {
        control_mt_set_exit_locked(c, sh, 0, value, false, false, false);
        return CONTROL_MMIO_STOPPED;
    }
    if (syscon_act != AEROVM_SYSCON_ACTION_NONE) {
        (void)aerovm_complete_mmio(c->machine, hart, value, false, 0ULL, 0ULL);
        control_mt_add_step_locked(sh);
        control_mt_set_exit_locked(c, sh, 0, (uint64_t)syscon_act,
                                   syscon_act == AEROVM_SYSCON_ACTION_REBOOT, false, false);
        return CONTROL_MMIO_STOPPED;
    }
    bool trap = aerovm_complete_mmio(c->machine, hart, value, false, 0ULL, 0ULL);
    control_mt_add_step_locked(sh);
    if (trap) {
        control_mt_set_trap_locked(c, sh, false, 0ULL, 0ULL, aerovm_get_pc(c->machine, hart));
        return CONTROL_MMIO_STOPPED;
    }
    control_mt_wake_waiting_locked(c, sh);
    return CONTROL_MMIO_HANDLED;
}

typedef struct control_mt_worker {
    aerovm_control_t *c;
    control_mt_shared_t *sh;
    uint32_t hart;
} control_mt_worker_t;

static void *control_mt_hart_main(void *arg) {
    control_mt_worker_t *w = (control_mt_worker_t *)arg;
    aerovm_control_t *c = w->c;
    control_mt_shared_t *sh = w->sh;
    uint32_t hart = w->hart;
    aerovm_machine_t *m = c->machine;
    uint64_t bit = 1ULL << hart;

    pthread_mutex_lock(&c->mu);
    sh->ready_count++;
    if (sh->ready_count >= sh->expected_workers) {
        pthread_cond_broadcast(&c->cv);
    }
    while (sh->ready_count < sh->expected_workers && !sh->stop &&
           __atomic_load_n(&c->stop_flag, __ATOMIC_ACQUIRE) == 0) {
        pthread_cond_wait(&c->cv, &c->mu);
    }
    pthread_mutex_unlock(&c->mu);

    const bool lockfree_wall = (sh->wallclock && c->gdb == NULL && c->max_steps >= 10000000LL);

    for (;;) {
        pthread_mutex_lock(&c->mu);
        if (sh->stop || __atomic_load_n(&c->stop_flag, __ATOMIC_ACQUIRE) != 0) {
            pthread_mutex_unlock(&c->mu);
            break;
        }
        if (control_drain_input_locked(c) > 0U) {
            (void)control_sync_plic_mips(c);
            control_mt_wake_waiting_locked(c, sh);
        }
        if (aerovm_get_hart_state(m, hart) != 2) {
            __atomic_fetch_or(&sh->sleeping_mask, bit, __ATOMIC_SEQ_CST);
            if (aerovm_get_hart_state(m, hart) == 2 || sh->stop ||
                __atomic_load_n(&c->stop_flag, __ATOMIC_ACQUIRE) != 0) {
                __atomic_fetch_and(&sh->sleeping_mask, ~bit, __ATOMIC_SEQ_CST);
                pthread_mutex_unlock(&c->mu);
                continue;
            }
            uint64_t started = control_mt_started_mask_locked(c);
            if (started == 0ULL && sh->wfi_mask == 0ULL) {
                __atomic_fetch_and(&sh->sleeping_mask, ~bit, __ATOMIC_SEQ_CST);
                control_mt_set_exit_locked(c, sh, 0, 0ULL, false, false, false);
                pthread_mutex_unlock(&c->mu);
                break;
            }
            control_mt_hart_wait_locked(c, sh, hart);
            __atomic_fetch_and(&sh->sleeping_mask, ~bit, __ATOMIC_SEQ_CST);
            pthread_mutex_unlock(&c->mu);
            continue;
        }

        aerovm_slice_result_t res;
        memset(&res, 0, sizeof(res));
        int rc = AEROVM_EXIT_BUDGET;
        aerovm_clint_t *hc = control_clint_for(c, hart);
        bool has_hc = (hc != NULL);
        aerovm_clint_t cl_copy;
        memset(&cl_copy, 0, sizeof(cl_copy));
        uint64_t slice_start_mtime = 0ULL;

        if (lockfree_wall) {
            slice_start_mtime = control_mt_now_locked(c, sh);
            if (has_hc) {
                cl_copy = *hc;
                cl_copy.mtime = slice_start_mtime;
                cl_copy.ticks_per_256_insns = -1;
            }
            pthread_mutex_unlock(&c->mu);

            uint32_t host_cpus = aerovm_host_online_cpus();
            bool is_overcommit = (sh->num_harts > host_cpus);
            int32_t lf_chunk = (c->chunk_steps < 524288) ? 524288 : c->chunk_steps;
            if (is_overcommit) {
                uint32_t ratio = (sh->num_harts + host_cpus - 1U) / host_cpus;
                if (ratio > 32U) ratio = 32U;
                lf_chunk = 524288 / (int32_t)ratio;
                if (lf_chunk < 16384) lf_chunk = 16384;
            }
            bool hit_lf_max = false;
            bool lf_timer_valid = false;
            for (;;) {
                if (__atomic_load_n(&c->stop_flag, __ATOMIC_ACQUIRE) != 0 ||
                    aerovm_get_hart_state(m, hart) != 2) {
                    rc = AEROVM_EXIT_BUDGET;
                    break;
                }
                int32_t step_budget = lf_chunk;
                if (c->max_steps < INT64_MAX) {
                    int64_t cur_steps = __atomic_load_n(&sh->atomic_total_steps, __ATOMIC_RELAXED);
                    int64_t rem = c->max_steps - cur_steps;
                    if (rem <= 0) {
                        hit_lf_max = true;
                        rc = AEROVM_EXIT_BUDGET;
                        break;
                    }
                    if (rem < (int64_t)step_budget) step_budget = (int32_t)rem;
                }
                uint64_t now_ns = aerovm_host_monotonic_ns();
                uint64_t prev_ns = __atomic_load_n(&sh->last_poll_ns, __ATOMIC_RELAXED);
                if (now_ns - prev_ns >= 1000000ULL &&
                    __atomic_compare_exchange_n(&sh->last_poll_ns, &prev_ns, now_ns, true,
                                                __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {
                    if (pthread_mutex_trylock(&c->mu) == 0) {
                        (void)control_drain_input_locked(c);
                        aerovm_machine_tick_devices(m, now_ns);
                        if (__builtin_expect(c->host_poll != NULL, 0)) c->host_poll(c->host_poll_user);
                        if (c->syscon != NULL) {
                            int act = aerovm_syscon_requested_action(c->syscon);
                            if (act != AEROVM_SYSCON_ACTION_NONE) {
                                control_mt_set_exit_locked(c, sh, 0, (uint64_t)act,
                                                           act == AEROVM_SYSCON_ACTION_REBOOT, false, false);
                            }
                        }
                        if (control_sync_plic_mips(c)) control_mt_wake_waiting_locked(c, sh);
                        pthread_mutex_unlock(&c->mu);
                    }
                }
                if (has_hc) {
                    uint64_t live_mt = 0ULL;
                    if (aerovm_get_live_mtime(m, &live_mt) && live_mt > cl_copy.mtime) {
                        cl_copy.mtime = live_mt;
                    }
                }
                memset(&res, 0, sizeof(res));
                rc = aerovm_run_slice(m, hart, step_budget, has_hc ? &cl_copy : NULL, &res);
                if (res.steps_executed > 0) {
                    int64_t tot_now = __atomic_add_fetch(&sh->atomic_total_steps, res.steps_executed, __ATOMIC_RELAXED);
                    if (c->max_steps < INT64_MAX && tot_now >= c->max_steps && rc == AEROVM_EXIT_BUDGET) {
                        hit_lf_max = true;
                    }
                }
                if (has_hc) {
                    if (res.new_mtime > cl_copy.mtime) cl_copy.mtime = res.new_mtime;
                    if (res.timer_valid) {
                        cl_copy.stimecmp = res.stimecmp;
                        cl_copy.sbi_timer_armed = res.sbi_timer_armed;
                        lf_timer_valid = true;
                    }
                }
                if ((rc == AEROVM_EXIT_MMIO_READ || rc == AEROVM_EXIT_MMIO_WRITE) && !hit_lf_max) {
                    uint64_t lf_val = 0ULL;
                    if (aerovm_machine_mmio_try_lockfree(
                            m, rc == AEROVM_EXIT_MMIO_READ,
                            res.mmio_phys_addr, res.mmio_width, res.mmio_write_val, &lf_val)) {
                        bool lf_plic_chg = control_sync_plic_mips(c);
                        if ((lf_plic_chg || rc == AEROVM_EXIT_MMIO_WRITE) &&
                            __atomic_load_n(&sh->sleeping_mask, __ATOMIC_SEQ_CST) != 0ULL) {
                            pthread_mutex_lock(&c->mu);
                            control_mt_wake_waiting_locked(c, sh);
                            pthread_mutex_unlock(&c->mu);
                        }
                        if (!aerovm_complete_mmio(m, hart, lf_val, false, 0ULL, 0ULL)) {
                            int64_t tot_m = __atomic_add_fetch(&sh->atomic_total_steps, 1, __ATOMIC_RELAXED);
                            if (c->max_steps < INT64_MAX && tot_m >= c->max_steps) {
                                rc = AEROVM_EXIT_BUDGET;
                                hit_lf_max = true;
                                break;
                            }
                            continue;
                        }
                    }
                }
                if (rc != AEROVM_EXIT_BUDGET || hit_lf_max) break;
                if (is_overcommit && aerovm_consume_ple_yield(m, hart)) {
                    sched_yield();
                }
            }
            pthread_mutex_lock(&c->mu);
            (void)control_drain_input_locked(c);
            aerovm_machine_tick_devices(m, aerovm_host_monotonic_ns());
            if (__builtin_expect(c->host_poll != NULL, 0)) c->host_poll(c->host_poll_user);
            if (c->syscon != NULL) {
                int act = aerovm_syscon_requested_action(c->syscon);
                if (act != AEROVM_SYSCON_ACTION_NONE) {
                    control_mt_set_exit_locked(c, sh, 0, (uint64_t)act,
                                               act == AEROVM_SYSCON_ACTION_REBOOT, false, false);
                    pthread_mutex_unlock(&c->mu);
                    break;
                }
            }
            if (control_sync_plic_mips(c)) control_mt_wake_waiting_locked(c, sh);
            if (lf_timer_valid) {
                res.timer_valid = 1;
                res.stimecmp = cl_copy.stimecmp;
                res.sbi_timer_armed = cl_copy.sbi_timer_armed;
            }
            if (cl_copy.mtime > res.new_mtime) res.new_mtime = cl_copy.mtime;
            if (hit_lf_max) {
                if (has_hc) {
                    if (cl_copy.mtime > hc->mtime) hc->mtime = cl_copy.mtime;
                    if (lf_timer_valid) {
                        hc->stimecmp = cl_copy.stimecmp;
                        hc->sbi_timer_armed = cl_copy.sbi_timer_armed;
                    }
                }
                control_mt_set_exit_locked(c, sh, 0, 0ULL, false, false, true);
                pthread_mutex_unlock(&c->mu);
                break;
            }
        } else {
            aerovm_machine_tick_devices(m, aerovm_host_monotonic_ns());
            if (__builtin_expect(c->host_poll != NULL, 0)) c->host_poll(c->host_poll_user);
            if (c->syscon != NULL) {
                int act = aerovm_syscon_requested_action(c->syscon);
                if (act != AEROVM_SYSCON_ACTION_NONE) {
                    control_mt_set_exit_locked(c, sh, 0, (uint64_t)act,
                                               act == AEROVM_SYSCON_ACTION_REBOOT, false, false);
                    pthread_mutex_unlock(&c->mu);
                    break;
                }
            }
            if (control_sync_plic_mips(c)) control_mt_wake_waiting_locked(c, sh);
            control_mt_wake_waiting_locked(c, sh);
            if (sh->stop) {
                pthread_mutex_unlock(&c->mu);
                break;
            }
            if (sh->total_steps >= c->max_steps) {
                control_mt_set_exit_locked(c, sh, 0, 0ULL, false, false, true);
                pthread_mutex_unlock(&c->mu);
                break;
            }
            while (sh->budget_remaining <= 0 && sh->inflight > 0 && !sh->stop &&
                   __atomic_load_n(&c->stop_flag, __ATOMIC_ACQUIRE) == 0) {
                sh->budget_waiters++;
                pthread_cond_wait(&c->cv, &c->mu);
                sh->budget_waiters--;
            }
            if (sh->stop || __atomic_load_n(&c->stop_flag, __ATOMIC_ACQUIRE) != 0) {
                pthread_mutex_unlock(&c->mu);
                break;
            }
            if (sh->total_steps >= c->max_steps || sh->budget_remaining <= 0) {
                control_mt_set_exit_locked(c, sh, 0, 0ULL, false, false, true);
                pthread_mutex_unlock(&c->mu);
                break;
            }
            bool had_my_wake = ((sh->wake_pending_mask & bit) != 0ULL);
            if (had_my_wake) {
                sh->wake_pending_mask &= ~bit;
                control_mt_broadcast_all_locked(c, sh);
            }
            if (!had_my_wake &&
                ((sh->wake_pending_mask & ~bit) & control_mt_started_mask_locked(c)) != 0ULL) {
                control_mt_broadcast_all_locked(c, sh);
                control_mt_cond_wait_ns(c, sh, hart, 1000000ULL);
                pthread_mutex_unlock(&c->mu);
                continue;
            }
            sh->pending_start_mask &= ~bit;
            if ((sh->pending_start_mask & ~bit) != 0ULL) {
                uint64_t active_mask = control_mt_started_mask_locked(c);
                sh->pending_start_mask &= active_mask;
                int64_t floor_steps = (int64_t)c->chunk_steps * 2;
                if (floor_steps < 2048) floor_steps = 2048;
                if ((sh->pending_start_mask & ~bit) != 0ULL && sh->budget_remaining <= floor_steps) {
                    control_mt_broadcast_all_locked(c, sh);
                    control_mt_cond_wait_ns(c, sh, hart, 2000000ULL);
                    pthread_mutex_unlock(&c->mu);
                    continue;
                }
            }
            int64_t reserve = sh->budget_remaining;
            if (reserve > (int64_t)c->chunk_steps) reserve = c->chunk_steps;
            if (reserve > INT32_MAX) reserve = INT32_MAX;
            if (reserve < 1) reserve = 1;
            int32_t chunk = (int32_t)reserve;
            sh->budget_remaining -= reserve;
            sh->inflight++;

            slice_start_mtime = control_mt_now_locked(c, sh);
            if (has_hc) {
                cl_copy = *hc;
                cl_copy.mtime = slice_start_mtime;
                if (sh->wallclock) cl_copy.ticks_per_256_insns = -1;
                hc->mtime = slice_start_mtime;
            }
            pthread_mutex_unlock(&c->mu);

            rc = aerovm_run_slice(m, hart, chunk, has_hc ? &cl_copy : NULL, &res);

            pthread_mutex_lock(&c->mu);
            int64_t exec = res.steps_executed;
            if (exec < 0) exec = 0;
            if (exec > reserve) exec = reserve;
            sh->inflight--;
            sh->budget_remaining += reserve - exec;
            sh->total_steps += exec;
            if (sh->budget_waiters > 0) pthread_cond_broadcast(&c->cv);
        }

        if (has_hc) {
            aerovm_clint_t *hc2 = control_clint_for(c, hart);
            if (hc2 != NULL) {
                if (sh->wallclock) {
                    uint64_t cur = control_global_mtime(c);
                    uint64_t target = res.new_mtime > cur ? res.new_mtime : cur;
                    uint64_t live = 0ULL;
                    if (aerovm_get_live_mtime(m, &live) && live > target) target = live;
                    if (target > cur) control_sync_clint_mtime(c, target);
                } else {
                    uint64_t delta = (res.new_mtime > slice_start_mtime)
                                         ? (res.new_mtime - slice_start_mtime)
                                         : 0ULL;
                    if (delta > 0ULL) {
                        uint64_t cur = control_global_mtime(c);
                        control_sync_clint_mtime(c, cur + delta);
                    }
                }
                if (res.timer_valid) {
                    hc2->stimecmp = res.stimecmp;
                    hc2->sbi_timer_armed = res.sbi_timer_armed;
                }
            }
            control_mt_wake_waiting_locked(c, sh);
        }
        if (sh->stop || __atomic_load_n(&c->stop_flag, __ATOMIC_ACQUIRE) != 0) {
            pthread_mutex_unlock(&c->mu);
            break;
        }

        if (rc == AEROVM_EXIT_BUDGET) {
            pthread_mutex_unlock(&c->mu);
            continue;
        }
        if (rc == AEROVM_EXIT_MMIO_READ || rc == AEROVM_EXIT_MMIO_WRITE) {
            control_mt_mmio_res_t mr = control_mt_service_mmio_locked(c, sh, hart, rc, &res);
            bool stop = (mr == CONTROL_MMIO_STOPPED) || sh->stop;
            pthread_mutex_unlock(&c->mu);
            if (stop) break;
            continue;
        }
        if (rc == AEROVM_EXIT_ECALL) {
            uint64_t a0 = aerovm_get_reg(m, hart, 10U);
            control_mt_set_exit_locked(c, sh, (int)(a0 & 0xFFULL), a0, false, false, false);
            pthread_mutex_unlock(&c->mu);
            break;
        }
        if (rc == AEROVM_EXIT_SBI_ECALL) {
            aerovm_control_result_t sbi_out;
            memset(&sbi_out, 0, sizeof(sbi_out));
            bool should_exit = false;
            (void)control_handle_sbi(c, hart, &sbi_out, &should_exit, true);
            control_mt_add_step_locked(sh);
            if (should_exit) {
                if (!sh->result_set) {
                    sh->result = sbi_out;
                    sh->result_set = true;
                }
                control_mt_stop_locked(c, sh);
                pthread_mutex_unlock(&c->mu);
                break;
            }
            if (c->max_steps < INT64_MAX) {
                uint64_t started = control_mt_started_mask_locked(c);
                for (uint32_t h = 0U; h < sh->num_harts; ++h) {
                    uint64_t hbit = 1ULL << h;
                    if (h == hart || (started & hbit) == 0U) continue;
                    if (control_mt_hart_wakeable_locked(c, sh, h)) {
                        sh->wake_pending_mask |= hbit;
                    }
                }
            }
            control_mt_wake_waiting_locked(c, sh);
            pthread_mutex_unlock(&c->mu);
            continue;
        }
        if (rc == AEROVM_EXIT_WFI) {
            if (sh->total_steps >= c->max_steps) {
                control_mt_set_exit_locked(c, sh, 0, 0ULL, false, false, true);
                pthread_mutex_unlock(&c->mu);
                break;
            }
            sh->wfi_mask |= bit;
            __atomic_fetch_or(&sh->sleeping_mask, bit, __ATOMIC_SEQ_CST);
            bool exit_wfi = false;
            bool stop_here = false;
            while (!sh->stop && __atomic_load_n(&c->stop_flag, __ATOMIC_ACQUIRE) == 0) {
                (void)aerovm_poll_hart_async(m, hart);
                if (control_drain_input_locked(c) > 0U) {
                    (void)control_sync_plic_mips(c);
                    control_mt_wake_waiting_locked(c, sh);
                }
                uint64_t started = control_mt_started_mask_locked(c);
                if (started == 0U) {
                    control_mt_set_exit_locked(c, sh, 0, 0ULL, false, true, false);
                    stop_here = true;
                    break;
                }
                if (control_mt_hart_wakeable_locked(c, sh, hart)) {
                    sh->wfi_mask &= ~bit;
                    if (c->max_steps < INT64_MAX) {
                        sh->wake_pending_mask |= bit;
                    }
                    exit_wfi = true;
                    break;
                }
                if (!c->wfi_wait && (sh->wfi_mask & started) == started) {
                    control_mt_set_exit_locked(c, sh, 0, 0ULL, false, true, false);
                    stop_here = true;
                    break;
                }
                if (sh->wallclock) {
                    uint64_t now = control_mt_now_locked(c, sh);
                    uint64_t self_next = control_hart_earliest_deadline(c, hart);
                    bool all_waiting = (started != 0ULL && (sh->wfi_mask & started) == started);
                    uint64_t next = self_next;
                    if (all_waiting) {
                        next = UINT64_MAX;
                        for (uint32_t h = 0U; h < sh->num_harts && h < CONTROL_MAX_HARTS; ++h) {
                            if ((started & (1ULL << h)) == 0ULL) continue;
                            uint64_t hd = control_hart_earliest_deadline(c, h);
                            if (hd < next) next = hd;
                        }
                    }
                    if (next == UINT64_MAX) {
                        if (all_waiting && !c->interactive_wait) {
                            control_mt_set_exit_locked(c, sh, 0, 0ULL, false, true, false);
                            stop_here = true;
                            break;
                        }
                        control_mt_hart_wait_locked(c, sh, hart);
                        continue;
                    }
                    if (next <= now) {
                        control_mt_wake_waiting_locked(c, sh);
                        if (control_mt_hart_wakeable_locked(c, sh, hart)) {
                            continue;
                        }
                        if (self_next == UINT64_MAX) {
                            control_mt_hart_wait_locked(c, sh, hart);
                            continue;
                        }
                        next = (self_next > now) ? self_next : (now + 1000ULL);
                    }
                    uint64_t wait_ticks = next - now;
                    uint64_t wait_ns = wait_ticks > (UINT64_MAX / 100ULL)
                                           ? (UINT64_MAX / 100ULL) * 100ULL
                                           : wait_ticks * 100ULL;
                    if (wait_ns < 100000ULL) wait_ns = 100000ULL; /* 100us min sleep */
                    if ((c->host_poll != NULL || c->gdb != NULL) && wait_ns > 2000000ULL)
                        wait_ns = 2000000ULL;
                    control_mt_cond_wait_ns(c, sh, hart, wait_ns);
                    aerovm_machine_tick_devices(m, aerovm_host_monotonic_ns());
                    if (c->host_poll != NULL) c->host_poll(c->host_poll_user);
                    (void)control_sync_plic_mips(c);
                    continue;
                }
                if (c->wfi_wait && started != 0ULL && (sh->wfi_mask & started) == started) {
                    uint64_t now = control_global_mtime(c);
                    uint64_t next = UINT64_MAX;
                    for (uint32_t h = 0U; h < sh->num_harts && h < CONTROL_MAX_HARTS; ++h) {
                        if ((started & (1ULL << h)) == 0ULL) continue;
                        uint64_t hd = control_hart_earliest_deadline(c, h);
                        if (hd < next) next = hd;
                    }
                    if (next <= now) {
                        control_mt_broadcast_all_locked(c, sh);
                        control_mt_hart_wait_locked(c, sh, hart);
                        continue;
                    }
                    if (next == UINT64_MAX) {
                        control_mt_set_exit_locked(c, sh, 0, 0ULL, false, true, false);
                        stop_here = true;
                        break;
                    }
                    control_sync_clint_mtime(c, next);
                    aerovm_machine_tick_devices(m, aerovm_host_monotonic_ns());
                    (void)control_sync_plic_mips(c);
                    control_mt_broadcast_all_locked(c, sh);
                    continue;
                }
                control_mt_hart_wait_locked(c, sh, hart);
            }
            __atomic_fetch_and(&sh->sleeping_mask, ~bit, __ATOMIC_SEQ_CST);
            if (stop_here || sh->stop ||
                __atomic_load_n(&c->stop_flag, __ATOMIC_ACQUIRE) != 0) {
                pthread_mutex_unlock(&c->mu);
                break;
            }
            if (!exit_wfi) {
                pthread_mutex_unlock(&c->mu);
                break;
            }
            pthread_mutex_unlock(&c->mu);
            continue;
        }
        if (rc == AEROVM_EXIT_UNHANDLED_TRAP) {
            control_mt_set_trap_locked(c, sh, false, res.trap_cause, res.trap_tval,
                                       aerovm_get_pc(m, hart));
            pthread_mutex_unlock(&c->mu);
            break;
        }
        control_mt_set_trap_locked(c, sh, false, res.trap_cause, res.trap_tval,
                                   aerovm_get_pc(m, hart));
        pthread_mutex_unlock(&c->mu);
        break;
    }
    return NULL;
}

static int control_run_mt(aerovm_control_t *control, aerovm_control_result_t *out) {
    uint32_t nh = aerovm_num_harts(control->machine);
    if (nh > CONTROL_MAX_HARTS) nh = CONTROL_MAX_HARTS;
    control_mt_shared_t sh;
    memset(&sh, 0, sizeof(sh));
    sh.num_harts = nh;
    sh.expected_workers = nh;
    sh.pending_start_mask = (control->max_steps < INT64_MAX)
                                ? control_mt_started_mask_locked(control)
                                : 0U;
    sh.budget_remaining = control->max_steps;
    sh.result_set = false;
    sh.wallclock = control_wallclock_requested(control);
    aerovm_set_overcommit_hint(control->machine, nh > aerovm_host_online_cpus());
    sh.last_poll_ns = aerovm_host_monotonic_ns();
    for (uint32_t h = 0U; h < nh; ++h) {
        if (pthread_cond_init(&sh.hart_cv[h], NULL) == 0) {
            sh.hart_cv_ready[h] = true;
        }
    }
    if (sh.wallclock) {
        uint64_t anchor = control_global_mtime(control);
        aerovm_set_live_wallclock(control->machine, anchor, true);
    }
    control_mt_worker_t workers[CONTROL_MAX_HARTS];
    pthread_t threads[CONTROL_MAX_HARTS];
    uint32_t created = 0U;

    const bool lockfree_wall = (sh.wallclock && control->gdb == NULL && control->max_steps >= 10000000LL);
    pthread_mutex_lock(&control->mu);
    __atomic_store_n(&control->stop_flag, 0, __ATOMIC_RELEASE);
    aerovm_clear_stop_all(control->machine);
    __atomic_store_n(&control->mt, &sh, __ATOMIC_RELEASE);
    aerovm_set_hart_wake_cb(control->machine, control_mt_on_hart_wake, control);
    aerovm_set_mttcg_active(control->machine, lockfree_wall);
    pthread_mutex_unlock(&control->mu);

    for (uint32_t h = 0U; h < nh; ++h) {
        workers[h].c = control;
        workers[h].sh = &sh;
        workers[h].hart = h;
        if (pthread_create(&threads[h], NULL, control_mt_hart_main, &workers[h]) != 0) {
            pthread_mutex_lock(&control->mu);
            sh.expected_workers = created;
            control_mt_stop_locked(control, &sh);
            pthread_mutex_unlock(&control->mu);
            break;
        }
        ++created;
    }
    for (uint32_t h = 0U; h < created; ++h) pthread_join(threads[h], NULL);
    pthread_mutex_lock(&control->mu);
    aerovm_set_mttcg_active(control->machine, false);
    aerovm_set_hart_wake_cb(control->machine, NULL, NULL);
    aerovm_clear_stop_all(control->machine);
    __atomic_store_n(&control->mt, NULL, __ATOMIC_RELEASE);
    if (sh.wallclock) aerovm_set_live_wallclock(control->machine, control_global_mtime(control), false);
    pthread_mutex_unlock(&control->mu);

    for (uint32_t h = 0U; h < nh; ++h) {
        if (sh.hart_cv_ready[h]) {
            pthread_cond_destroy(&sh.hart_cv[h]);
            sh.hart_cv_ready[h] = false;
        }
    }

    if (created == 0U) {
        return -1;
    }
    if (!sh.result_set) {
        memset(&sh.result, 0, sizeof(sh.result));
        sh.result.exit_code = 0;
    }
    *out = sh.result;
    out->steps_executed = sh.total_steps + __atomic_load_n(&sh.atomic_total_steps, __ATOMIC_RELAXED);
    return out->exit_code;
}
#endif /* !_WIN32 */

#if !defined(_WIN32)
static __attribute__((unused)) void control_sleep_ticks(uint64_t ticks) {
    if (ticks == 0ULL) return;
    uint64_t ns = (ticks > (UINT64_MAX / 100ULL)) ? (UINT64_MAX / 100ULL) * 100ULL : ticks * 100ULL;
    struct timespec ts;
    ts.tv_sec = (time_t)(ns / 1000000000ULL);
    ts.tv_nsec = (long)(ns % 1000000000ULL);
    while (nanosleep(&ts, &ts) != 0 && errno == EINTR) {}
}
#else
static __attribute__((unused)) void control_sleep_ticks(uint64_t ticks) { (void)ticks; }
#endif

int aerovm_control_run(aerovm_control_t *control, aerovm_control_result_t *out) {
    if (out != NULL) memset(out, 0, sizeof(*out));
    if (control == NULL || out == NULL) return -1;
    uint32_t nh = aerovm_num_harts(control->machine);
    if (nh > CONTROL_MAX_HARTS) nh = CONTROL_MAX_HARTS;
    bool hart_wfi[CONTROL_MAX_HARTS];
    memset(hart_wfi, 0, sizeof(hart_wfi));
    int64_t total = 0;
    uint32_t next_hart = 0;
#if !defined(_WIN32)
    if (nh > 1U && control->mt_sync_ready) {
        return control_run_mt(control, out);
    }
#endif
    bool wallclock = control_wallclock_requested(control);
    __atomic_store_n(&control->stop_flag, 0, __ATOMIC_RELEASE);
    for (;;) {
        if (__atomic_load_n(&control->stop_flag, __ATOMIC_ACQUIRE) != 0) {
            out->steps_executed = total;
            out->exit_code = 0;
            return 0;
        }
        control_lock(control);
        (void)control_drain_input_locked(control);
        control_unlock(control);
        if (__atomic_load_n(&control->stop_flag, __ATOMIC_ACQUIRE) != 0) {
            out->steps_executed = total;
            out->exit_code = 0;
            return 0;
        }
        if (total >= control->max_steps) {
            out->steps_executed = total;
            out->exit_code = 0;
            out->max_steps_reached = true;
            return 0;
        }
        aerovm_machine_tick_devices(control->machine, aerovm_host_monotonic_ns());
        if (__builtin_expect(control->host_poll != NULL, 0))
            control->host_poll(control->host_poll_user);
        if (control->syscon != NULL) {
            int act = aerovm_syscon_requested_action(control->syscon);
            if (act != AEROVM_SYSCON_ACTION_NONE) {
                out->steps_executed = total;
                out->exit_code = 0;
                out->exit_value = (uint64_t)act;
                out->reboot = (act == AEROVM_SYSCON_ACTION_REBOOT);
                return 0;
            }
        }
        control_sync_plic_mips(control);
        /* Pick next runnable hart (round-robin, WFI-aware). */
        uint32_t active = 0;
        for (uint32_t h = 0; h < nh; ++h) if (aerovm_get_hart_state(control->machine, h) == 2) active++;
        uint32_t hart = nh;
        uint64_t now = control_global_mtime(control);
        for (uint32_t tries = 0; tries < nh; ++tries) {
            uint32_t h = (next_hart + tries) % nh;
            if (aerovm_get_hart_state(control->machine, h) != 2) continue;
            if (hart_wfi[h]) {
                bool wake = aerovm_hart_has_wake_event(control->machine, h, now);
                if (!wake) {
                    aerovm_clint_t *hc = control_clint_for(control, h);
                    if (hc) {
                        if (hc->mtimecmp != UINT64_MAX && hc->mtimecmp <= now) wake = true;
                        if (hc->sbi_timer_armed && hc->stimecmp != UINT64_MAX && hc->stimecmp <= now) wake = true;
                    }
                }
                if (!wake) continue;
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
                if (aerovm_get_hart_state(control->machine, h) != 2) continue;
                if (hart_wfi[h]) any_waiting = true;
                uint64_t la_dl = aerovm_hart_next_timer_deadline(control->machine, h);
                if (la_dl > now && la_dl < next) next = la_dl;
                aerovm_clint_t *hc = control_clint_for(control, h);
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
        aerovm_clint_t *hc = control_clint_for(control, hart);
        if (hc != NULL) hc->mtime = now;
        aerovm_slice_result_t res;
        aerovm_clint_t hc_wall_copy;
        aerovm_clint_t *slice_clint = hc;
        if (wallclock && hc != NULL) {
            hc_wall_copy = *hc;
            hc_wall_copy.mtime = now;
            hc_wall_copy.ticks_per_256_insns = -1;
            slice_clint = &hc_wall_copy;
            aerovm_set_live_wallclock(control->machine, now, true);
        }
        if (__builtin_expect(control->gdb != NULL, 0)) {
            chunk = aerovm_gdb_adjust_slice_budget(control->gdb, hart, chunk);
            if (__atomic_load_n(&control->stop_flag, __ATOMIC_ACQUIRE) != 0 || chunk <= 0) {
                out->steps_executed = total;
                out->exit_code = 0;
                return 0;
            }
        }
        int rc = aerovm_run_slice(control->machine, hart, chunk, slice_clint, &res);
        if (wallclock) aerovm_set_live_wallclock(control->machine, now, false);
        total += res.steps_executed;
        if (res.new_mtime > now) control_sync_clint_mtime(control, res.new_mtime);
        if (res.timer_valid && hc != NULL) {
            hc->stimecmp = res.stimecmp;
            hc->sbi_timer_armed = res.sbi_timer_armed;
        }
        if (rc == AEROVM_EXIT_BUDGET) {
            if (res.steps_executed <= 0) {
                out->steps_executed = total;
                out->exit_code = 3;
                return 3;
            }
            if (__builtin_expect(control->gdb != NULL, 0))
                aerovm_gdb_after_slice(control->gdb, hart, res.steps_executed);
            continue;
        }
        if (rc == AEROVM_EXIT_MMIO_READ || rc == AEROVM_EXIT_MMIO_WRITE) {
            uint64_t value = 0ULL;
            bool plic_changed = false;
            int syscon_act = AEROVM_SYSCON_ACTION_NONE;
            bool raw_syscon_exit = false;
            bool handled = control_service_mmio_bus_or_fallback(
                control, rc == AEROVM_EXIT_MMIO_READ, res.mmio_phys_addr, res.mmio_width,
                res.mmio_write_val, &value, &plic_changed, &syscon_act, &raw_syscon_exit);
            (void)plic_changed;
            if (!handled) {
                out->steps_executed = total;
                out->exit_code = 3;
                out->unhandled_mmio = true;
                out->trap_tval = res.mmio_phys_addr;
                return 3;
            }
            if (raw_syscon_exit) {
                out->steps_executed = total;
                out->exit_code = 0;
                out->exit_value = value;
                return 0;
            }
            if (syscon_act != AEROVM_SYSCON_ACTION_NONE) {
                (void)aerovm_complete_mmio(control->machine, hart, value, false, 0ULL, 0ULL);
                total++;
                out->steps_executed = total;
                out->exit_code = 0;
                out->exit_value = (uint64_t)syscon_act;
                out->reboot = (syscon_act == AEROVM_SYSCON_ACTION_REBOOT);
                return 0;
            }
            bool trap = aerovm_complete_mmio(control->machine, hart, value, false, 0ULL, 0ULL);
            total++;
            if (trap) {
                out->steps_executed = total;
                out->exit_code = 3;
                out->unhandled_trap = true;
                out->trap_pc = aerovm_get_pc(control->machine, hart);
                return 3;
            }
            if (__builtin_expect(control->gdb != NULL, 0))
                aerovm_gdb_after_slice(control->gdb, hart, 1);
            continue;
        }
        if (rc == AEROVM_EXIT_ECALL) {
            uint64_t a0 = aerovm_get_reg(control->machine, hart, 10U);
            out->steps_executed = total;
            out->exit_value = a0;
            out->exit_code = (int)(a0 & 0xFFULL);
            return out->exit_code;
        }
        if (rc == AEROVM_EXIT_SBI_ECALL) {
            bool should_exit = false;
            (void)control_handle_sbi(control, hart, out, &should_exit, false);
            total++;
            if (should_exit) {
                out->steps_executed = total;
                return out->exit_code;
            }
            if (__builtin_expect(control->gdb != NULL, 0))
                aerovm_gdb_after_slice(control->gdb, hart, 1);
            continue;
        }
        if (rc == AEROVM_EXIT_WFI) {
            if (!control->wfi_wait) {
                if (nh > 1) { hart_wfi[hart] = true; continue; }
                out->steps_executed = total;
                out->exit_code = 0;
                out->wfi = true;
                return 0;
            }
            control_sync_plic_mips(control);
            uint64_t wnow = wallclock ? control_global_mtime(control) : now;
            if (aerovm_hart_has_wake_event(control->machine, hart, wnow)) continue;
            if (nh > 1) { hart_wfi[hart] = true; continue; }
            uint64_t next = aerovm_hart_next_timer_deadline(control->machine, hart);
            if (next <= wnow) next = UINT64_MAX;
            if (hc) {
                if (hc->mtimecmp > wnow && hc->mtimecmp < next) next = hc->mtimecmp;
                if (hc->sbi_timer_armed && hc->stimecmp > wnow && hc->stimecmp < next) next = hc->stimecmp;
            }
            if (next > wnow && next != UINT64_MAX) {
                if (wallclock) {
#if !defined(_WIN32)
                    uint64_t wait_ticks = next - wnow;
                    uint64_t wait_ns = (wait_ticks > (UINT64_MAX / 100ULL))
                                           ? (UINT64_MAX / 100ULL) * 100ULL
                                           : wait_ticks * 100ULL;
                    if (wait_ns > 3600ULL * 1000000000ULL) wait_ns = 3600ULL * 1000000000ULL;
                    struct timespec deadline;
                    if (clock_gettime(CLOCK_REALTIME, &deadline) == 0) {
                        uint64_t ns = (uint64_t)deadline.tv_nsec + (wait_ns % 1000000000ULL);
                        deadline.tv_sec = (time_t)((uint64_t)deadline.tv_sec + wait_ns / 1000000000ULL +
                                                   ns / 1000000000ULL);
                        deadline.tv_nsec = (long)(ns % 1000000000ULL);
                    } else {
                        deadline.tv_sec = 0;
                        deadline.tv_nsec = 0;
                    }
                    bool woke_io = false;
                    bool stopped = false;
                    pthread_mutex_lock(&control->mu);
                    for (;;) {
                        if (__atomic_load_n(&control->stop_flag, __ATOMIC_ACQUIRE) != 0) {
                            stopped = true;
                            break;
                        }
                        if (control->input_count > 0U) {
                            (void)control_drain_input_locked(control);
                            (void)control_sync_plic_mips(control);
                        }
                        uint64_t pending = aerovm_get_mip(control->machine, hart) &
                            (MIP_SSIP | MIP_STIP | MIP_MTIP | MIP_MEIP | MIP_SEIP);
                        if (pending != 0ULL) { woke_io = true; break; }
                        if (deadline.tv_sec == 0) break;
                        if (control->host_poll != NULL || control->gdb != NULL) {
                            struct timespec step_ts;
                            if (clock_gettime(CLOCK_REALTIME, &step_ts) == 0) {
                                uint64_t sns = (uint64_t)step_ts.tv_nsec + 2000000ULL;
                                step_ts.tv_sec += (time_t)(sns / 1000000000ULL);
                                step_ts.tv_nsec = (long)(sns % 1000000000ULL);
                                bool past = (step_ts.tv_sec > deadline.tv_sec) ||
                                            (step_ts.tv_sec == deadline.tv_sec && step_ts.tv_nsec >= deadline.tv_nsec);
                                int wr = pthread_cond_timedwait(&control->cv, &control->mu, past ? &deadline : &step_ts);
                                pthread_mutex_unlock(&control->mu);
                                aerovm_machine_tick_devices(control->machine, aerovm_host_monotonic_ns());
                                if (control->host_poll != NULL) control->host_poll(control->host_poll_user);
                                if (control->gdb != NULL) (void)aerovm_gdb_adjust_slice_budget(control->gdb, hart, 256);
                                pthread_mutex_lock(&control->mu);
                                (void)control_sync_plic_mips(control);
                                if (past && wr == ETIMEDOUT) break;
                                continue;
                            }
                        }
                        int wr = pthread_cond_timedwait(&control->cv, &control->mu, &deadline);
                        if (wr == ETIMEDOUT) break;
                    }
                    pthread_mutex_unlock(&control->mu);
                    if (stopped) {
                        out->steps_executed = total;
                        out->exit_code = 0;
                        return 0;
                    }
                    if (woke_io) continue;
#endif
                }
                control_sync_clint_mtime(control, next);
                continue;
            }
#if !defined(_WIN32)
            if (wallclock && control->interactive_wait && next == UINT64_MAX) {
                bool stopped = false;
                pthread_mutex_lock(&control->mu);
                for (;;) {
                    if (__atomic_load_n(&control->stop_flag, __ATOMIC_ACQUIRE) != 0) {
                        stopped = true;
                        break;
                    }
                    if (control->input_count > 0U) {
                        (void)control_drain_input_locked(control);
                        (void)control_sync_plic_mips(control);
                    }
                    uint64_t pending = aerovm_get_mip(control->machine, hart) &
                        (MIP_SSIP | MIP_STIP | MIP_MTIP | MIP_MEIP | MIP_SEIP);
                    if (pending != 0ULL) break;
                    pthread_cond_wait(&control->cv, &control->mu);
                }
                pthread_mutex_unlock(&control->mu);
                if (stopped) {
                    out->steps_executed = total;
                    out->exit_code = 0;
                    return 0;
                }
                continue;
            }
#endif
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
        out->trap_pc = aerovm_get_pc(control->machine, hart);
        return 3;
    }
}
