/* Pure-C platform control loop: device bus dispatch, reset init, SBI/ECALL, WFI. */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "ocriscv_platform_internal.h"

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

typedef struct control_mt_shared {
    uint32_t num_harts;
    bool stop;
    bool result_set;
    ocriscv_control_result_t result;
    int64_t total_steps;
    int64_t budget_remaining;
    int inflight;
    int budget_waiters;
    uint32_t wfi_mask;
    uint32_t expected_workers;
    uint32_t ready_count;
    uint32_t pending_start_mask;
    bool wallclock;
} control_mt_shared_t;

struct ocriscv_control {
    ocriscv_machine_t *machine;
    int stop_flag; /* atomic, read without mu in remote fence waits */
#if !defined(_WIN32)
    pthread_mutex_t mu;
    pthread_cond_t cv;
    bool mt_sync_ready;
    control_mt_shared_t *mt;
#endif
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
    bool live_wallclock;
    bool interactive_wait;
    ocriscv_uart_t *console_uart;
    ocriscv_virtio_console_t *console_vcon;
    uint8_t *input_ring;
    uint32_t input_head;
    uint32_t input_count;
    ocriscv_uart_tx_fn uart_tx;
    void *uart_user;
};

static bool control_sync_plic_mips(ocriscv_control_t *control) {
    if (control == NULL || control->plic == NULL) return false;
    uint32_t nh = ocriscv_num_harts(control->machine);
    bool changed = false;
    for (uint32_t h = 0; h < nh; ++h) {
        uint64_t old_mip = ocriscv_get_mip(control->machine, h);
        uint64_t wanted = ocriscv_plic_pending_mip_bits(control->plic, (int)h);
        uint64_t ext_mask = MIP_MEIP | MIP_SEIP;
        uint64_t set_bits = wanted & ext_mask;
        uint64_t clear_bits = (~wanted) & ext_mask;
        if (set_bits != 0ULL || clear_bits != 0ULL) {
            ocriscv_update_mip_bits(control->machine, h, set_bits, clear_bits);
            if (ocriscv_get_mip(control->machine, h) != old_mip) changed = true;
        }
    }
    return changed;
}

ocriscv_control_t *ocriscv_control_create(ocriscv_machine_t *machine,
                                          const ocriscv_control_options_t *options) {
    if (machine == NULL || ocriscv_num_harts(machine) == 0U) return NULL;
    ocriscv_control_t *c = (ocriscv_control_t *)calloc(1U, sizeof(*c));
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
    c->live_wallclock = o->live_wallclock;
    c->interactive_wait = o->interactive_wait;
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
    free(control->input_ring);
#if !defined(_WIN32)
    if (control->mt_sync_ready) {
        pthread_cond_destroy(&control->cv);
        pthread_mutex_destroy(&control->mu);
    }
#endif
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

static size_t control_drain_input_locked(ocriscv_control_t *c) {
    if (c == NULL || c->input_count == 0U) return 0U;
    uint8_t tmp[512];
    size_t total = 0U;
    while (c->input_count > 0U) {
        uint32_t take = c->input_count;
        if (take > (uint32_t)sizeof(tmp)) take = (uint32_t)sizeof(tmp);
        uint8_t *ring = c->input_ring;
        uint32_t head = c->input_head;
        for (uint32_t i = 0U; i < take; ++i) tmp[i] = ring[head + i];
        c->input_head = (head + take) % CONTROL_INPUT_RING_SIZE;
        c->input_count -= take;
        if (c->console_uart != NULL) (void)ocriscv_uart_push_rx_bytes(c->console_uart, tmp, take);
        if (c->console_vcon != NULL) (void)ocriscv_virtio_console_push_rx(c->console_vcon, tmp, take);
        total += take;
    }
    return total;
}

static void control_lock(ocriscv_control_t *c) {
#if !defined(_WIN32)
    if (c != NULL && c->mt_sync_ready) pthread_mutex_lock(&c->mu);
#else
    (void)c;
#endif
}
static void control_unlock(ocriscv_control_t *c) {
#if !defined(_WIN32)
    if (c != NULL && c->mt_sync_ready) pthread_mutex_unlock(&c->mu);
#else
    (void)c;
#endif
}

void ocriscv_control_request_stop(ocriscv_control_t *control) {
    if (control == NULL) return;
    __atomic_store_n(&control->stop_flag, 1, __ATOMIC_RELEASE);
#if !defined(_WIN32)
    if (control->mt_sync_ready) {
        pthread_mutex_lock(&control->mu);
        pthread_cond_broadcast(&control->cv);
        pthread_mutex_unlock(&control->mu);
    }
#endif
}

void ocriscv_control_set_console(ocriscv_control_t *control, ocriscv_uart_t *uart,
                                 ocriscv_virtio_console_t *vcon) {
    if (control == NULL) return;
    control_lock(control);
    control->console_uart = uart;
    control->console_vcon = vcon;
    control_unlock(control);
}

size_t ocriscv_control_inject_input(ocriscv_control_t *control, const void *data, size_t len) {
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
    if (n > 0U && control->mt_sync_ready) pthread_cond_broadcast(&control->cv);
#endif
    control_unlock(control);
    return n;
}

size_t ocriscv_control_pending_input(const ocriscv_control_t *control) {
    if (control == NULL) return 0U;
    ocriscv_control_t *c = (ocriscv_control_t *)control;
    control_lock(c);
    size_t n = control->input_count;
    control_unlock(c);
    return n;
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
    if (eid <= SBI_EID_LEGACY_SHUTDOWN) return true;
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

#if !defined(_WIN32)
static void control_mt_stop_locked(ocriscv_control_t *c, control_mt_shared_t *sh) {
    if (sh != NULL) sh->stop = true;
    __atomic_store_n(&c->stop_flag, 1, __ATOMIC_RELEASE);
    pthread_cond_broadcast(&c->cv);
}
#endif

/* Apply a remote TLB/JIT fence to a set of harts.  In single-threaded mode this preserves the
 * original direct-flush behavior.  Under MTTCG (mt && lock held) remote harts receive queued
 * RFENCE requests through the async-exit path; the mutex is released while waiting for acks so
 * target vCPUs can keep servicing slices/MMIO without deadlocking. */
static void control_apply_fences(ocriscv_control_t *c, uint32_t self, uint32_t selected,
                                 uint32_t rmask, uint64_t va, uint64_t size, bool mt) {
    if (c == NULL) return;
    ocriscv_machine_t *m = c->machine;
    uint32_t nh = ocriscv_num_harts(m);
    if (!mt) {
        for (uint32_t h = 0; h < nh; ++h) {
            if ((selected & (1U << h)) == 0U) continue;
            if ((rmask & OCRISCV_RFENCE_FENCE_I) != 0U) ocriscv_flush_jit(m, h);
            if ((rmask & (OCRISCV_RFENCE_SFENCE_VMA_ALL | OCRISCV_RFENCE_SFENCE_VMA_VA)) != 0U)
                ocriscv_flush_tlb(m, h);
        }
        return;
    }
#if !defined(_WIN32)
    uint32_t wait_hart[8];
    uint64_t wait_seq[8];
    uint32_t nwait = 0U;
    for (uint32_t h = 0; h < nh && h < 8U; ++h) {
        if ((selected & (1U << h)) == 0U) continue;
        if (h == self) {
            if ((rmask & OCRISCV_RFENCE_FENCE_I) != 0U) ocriscv_flush_jit(m, h);
            if ((rmask & (OCRISCV_RFENCE_SFENCE_VMA_ALL | OCRISCV_RFENCE_SFENCE_VMA_VA)) != 0U)
                ocriscv_flush_tlb(m, h);
            continue;
        }
        uint64_t seq = ocriscv_enqueue_rfence(m, h, rmask, va, size);
        if (seq != 0ULL && ocriscv_get_hart_state(m, h) == 2) {
            wait_hart[nwait] = h;
            wait_seq[nwait] = seq;
            ++nwait;
        }
    }
    if (nwait == 0U) return;
    pthread_cond_broadcast(&c->cv);
    pthread_mutex_unlock(&c->mu);
    uint32_t spins = 0U;
    while (__atomic_load_n(&c->stop_flag, __ATOMIC_ACQUIRE) == 0) {
        (void)ocriscv_poll_hart_async(m, self);
        bool all_done = true;
        for (uint32_t i = 0U; i < nwait; ++i) {
            if (wait_seq[i] == 0ULL) continue;
            if (ocriscv_get_hart_state(m, wait_hart[i]) != 2) {
                wait_seq[i] = 0ULL;
                continue;
            }
            if (ocriscv_rfence_ack_seq(m, wait_hart[i]) >= wait_seq[i]) {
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

static bool control_handle_sbi(ocriscv_control_t *c, uint32_t hart, ocriscv_control_result_t *out,
                               bool *should_exit, bool mt) {
    *should_exit = false;
    uint64_t eid = ocriscv_get_reg(c->machine, hart, 17U);
    uint64_t fid = ocriscv_get_reg(c->machine, hart, 16U);
    uint64_t a0 = ocriscv_get_reg(c->machine, hart, 10U);
    uint64_t a1 = ocriscv_get_reg(c->machine, hart, 11U);
    uint64_t a2 = ocriscv_get_reg(c->machine, hart, 12U);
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
        uint32_t selected = (nh >= 32U) ? 0xFFFFFFFFU : ((1U << nh) - 1U);
        uint32_t rmask = (eid == SBI_EID_LEGACY_REMOTE_FENCE_I)
                             ? (OCRISCV_RFENCE_FENCE_I | OCRISCV_RFENCE_SFENCE_VMA_ALL)
                             : OCRISCV_RFENCE_SFENCE_VMA_ALL;
        control_apply_fences(c, hart, selected, rmask, 0ULL, 0ULL, mt);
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
                uint32_t selected = 0U;
                for (uint32_t h = 0; h < nh; ++h) {
                    bool sel = (a1 == (uint64_t)-1LL);
                    if (!sel) {
                        uint64_t bit = (uint64_t)h - a1;
                        sel = (bit < 64ULL && ((a0 >> bit) & 1ULL));
                    }
                    if (sel) selected |= (1U << h);
                }
                uint32_t rmask = OCRISCV_RFENCE_SFENCE_VMA_ALL |
                                 ((fid == 0) ? OCRISCV_RFENCE_FENCE_I : 0U);
                control_apply_fences(c, hart, selected, rmask, 0ULL, 0ULL, mt);
                ret0 = SBI_SUCCESS;
            }
        }
    } else if (eid == SBI_EID_HSM) {
        if (fid == 0) {
            uint32_t target = (uint32_t)a0;
            if (a1 == 0 || (a1 & 1ULL) != 0ULL) ret0 = (uint64_t)SBI_ERR_INVALID_ADDRESS;
            else if (a0 >= ocriscv_num_harts(c->machine)) ret0 = (uint64_t)SBI_ERR_INVALID_PARAM;
            else if (ocriscv_get_hart_state(c->machine, target) == 2 ||
                     ocriscv_get_hart_state(c->machine, target) == 3)
                ret0 = (uint64_t)SBI_ERR_ALREADY_AVAILABLE;
            else {
                ocriscv_boot_supervisor(c->machine, target, a1, 0ULL);
                ocriscv_set_reg(c->machine, target, 10U, (uint64_t)target);
                ocriscv_set_reg(c->machine, target, 11U, a2);
                ocriscv_update_mip_bits(c->machine, target, 0ULL, MIP_SSIP | MIP_STIP | MIP_SEIP);
                ocriscv_set_hart_state(c->machine, target, 2);
#if !defined(_WIN32)
                if (mt) {
                    if (c->mt != NULL && c->max_steps < INT64_MAX) {
                        c->mt->pending_start_mask |= (1U << target);
                    }
                    pthread_cond_broadcast(&c->cv);
                }
#endif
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
#if !defined(_WIN32)
            if (mt) pthread_cond_broadcast(&c->cv);
#endif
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

#if !defined(_WIN32)
static void control_mt_add_step_locked(control_mt_shared_t *sh) {
    if (sh == NULL) return;
    sh->total_steps++;
    if (sh->budget_remaining > 0) sh->budget_remaining--;
}

static uint32_t control_mt_started_mask_locked(ocriscv_control_t *c) {
    uint32_t nh = ocriscv_num_harts(c->machine);
    if (nh > 8U) nh = 8U;
    uint32_t mask = 0U;
    for (uint32_t h = 0U; h < nh; ++h) {
        if (ocriscv_get_hart_state(c->machine, h) == 2) mask |= (1U << h);
    }
    return mask;
}

static uint64_t control_mt_now_locked(ocriscv_control_t *c, control_mt_shared_t *sh) {
    if (sh != NULL && sh->wallclock) {
        uint64_t live = 0ULL;
        if (ocriscv_get_live_mtime(c->machine, &live)) {
            uint64_t cur = control_global_mtime(c);
            if (live > cur) control_sync_clint_mtime(c, live);
            return (live > cur) ? live : cur;
        }
    }
    return control_global_mtime(c);
}

static bool control_mt_hart_wakeable_locked(ocriscv_control_t *c, control_mt_shared_t *sh,
                                            uint32_t hart) {
    uint64_t pending = ocriscv_get_mip(c->machine, hart) &
                       (MIP_SSIP | MIP_STIP | MIP_MTIP | MIP_MEIP | MIP_SEIP);
    if (pending != 0ULL) return true;
    ocriscv_clint_t *hc = control_clint_for(c, hart);
    if (hc != NULL) {
        uint64_t now = control_mt_now_locked(c, sh);
        if (hc->mtimecmp != UINT64_MAX && hc->mtimecmp <= now) return true;
        if (hc->sbi_timer_armed && hc->stimecmp != UINT64_MAX && hc->stimecmp <= now) return true;
    }
    return false;
}

static void control_mt_wake_waiting_locked(ocriscv_control_t *c, control_mt_shared_t *sh) {
    if (sh == NULL || sh->wfi_mask == 0U) return;
    if (sh->wallclock) (void)control_mt_now_locked(c, sh);
    uint32_t mask = sh->wfi_mask;
    for (uint32_t h = 0U; h < 8U; ++h) {
        if ((mask & (1U << h)) == 0U) continue;
        if (ocriscv_get_hart_state(c->machine, h) == 2 &&
            control_mt_hart_wakeable_locked(c, sh, h)) {
            pthread_cond_broadcast(&c->cv);
            return;
        }
    }
}

static void control_mt_cond_wait_ns(ocriscv_control_t *c, uint64_t wait_ns) {
    if (wait_ns == 0ULL) {
        pthread_mutex_unlock(&c->mu);
        sched_yield();
        pthread_mutex_lock(&c->mu);
        return;
    }
    if (wait_ns > 3600ULL * 1000000000ULL) wait_ns = 3600ULL * 1000000000ULL;
    struct timespec ts;
    if (clock_gettime(CLOCK_REALTIME, &ts) != 0) {
        pthread_cond_wait(&c->cv, &c->mu);
        return;
    }
    uint64_t nsec = (uint64_t)ts.tv_nsec + (wait_ns % 1000000000ULL);
    uint64_t sec = (uint64_t)ts.tv_sec + wait_ns / 1000000000ULL + nsec / 1000000000ULL;
    ts.tv_sec = (time_t)sec;
    ts.tv_nsec = (long)(nsec % 1000000000ULL);
    (void)pthread_cond_timedwait(&c->cv, &c->mu, &ts);
}

static bool control_wallclock_requested(ocriscv_control_t *c) {
    if (c->live_wallclock) return true;
    ocriscv_clint_t *hc = control_clint_for(c, 0U);
    return hc != NULL && hc->ticks_per_256_insns < 0;
}

static void control_mt_set_exit_locked(ocriscv_control_t *c, control_mt_shared_t *sh,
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

static void control_mt_set_trap_locked(ocriscv_control_t *c, control_mt_shared_t *sh,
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
    ocriscv_control_t *c, control_mt_shared_t *sh, uint32_t hart, int rc,
    const ocriscv_slice_result_t *res) {
    if (sh->wallclock) (void)control_mt_now_locked(c, sh);
    bool is_read = (rc == OCRISCV_EXIT_MMIO_READ);
    uint64_t value = 0ULL;
    bool handled = false;
    uint64_t addr = res->mmio_phys_addr;
    uint32_t width = res->mmio_width;
    if (is_read) {
        if (ocriscv_machine_mmio_read(c->machine, addr, width, &value)) handled = true;
    } else {
        if (ocriscv_machine_mmio_write(c->machine, addr, width, res->mmio_write_val)) handled = true;
    }
    if (handled) {
        bool changed = control_sync_plic_mips(c);
        if (changed) pthread_cond_broadcast(&c->cv);
        if (c->syscon != NULL) {
            int act = ocriscv_syscon_requested_action(c->syscon);
            if (act != OCRISCV_SYSCON_ACTION_NONE) {
                (void)ocriscv_complete_mmio(c->machine, hart, value, false, 0ULL, 0ULL);
                control_mt_add_step_locked(sh);
                control_mt_set_exit_locked(c, sh, 0, (uint64_t)act, act == OCRISCV_SYSCON_ACTION_REBOOT,
                                           false, false);
                return CONTROL_MMIO_STOPPED;
            }
        }
    } else if (c->enable_uart && c->uart_base != 0ULL &&
               addr >= c->uart_base && addr < c->uart_base + 8ULL) {
        uint64_t off = addr - c->uart_base;
        if (is_read) {
            if (off == 5ULL) value = 0x60ULL;
            else if (off == 2ULL) value = 0x01ULL;
            else value = 0ULL;
        } else if (off == 0ULL) {
            control_emit_uart(c, (uint8_t)(res->mmio_write_val & 0xFFULL));
        }
        handled = true;
    } else if (c->enable_plic && c->plic != NULL &&
               addr >= c->plic_base && addr < c->plic_base + OCRISCV_PLIC_SIZE) {
        uint64_t off = addr - c->plic_base;
        if (is_read) value = control_plic_read(c->plic, off, width);
        else control_plic_write(c->plic, off, width, res->mmio_write_val);
        handled = true;
        if (control_sync_plic_mips(c)) pthread_cond_broadcast(&c->cv);
    } else if (addr >= OCRISCV_SYSCON_BASE_ADDR && addr < OCRISCV_SYSCON_BASE_ADDR + OCRISCV_SYSCON_SIZE) {
        if (!is_read) {
            uint16_t v = (uint16_t)(res->mmio_write_val & 0xFFFFULL);
            if (v == 0x5555U || v == 0x3333U) {
                control_mt_set_exit_locked(c, sh, 0, (uint64_t)v, false, false, false);
                return CONTROL_MMIO_STOPPED;
            }
            value = 0ULL;
        }
        handled = true;
    }
    if (!handled) {
        control_mt_set_trap_locked(c, sh, true, 0ULL, addr, 0ULL);
        return CONTROL_MMIO_STOPPED;
    }
    bool trap = ocriscv_complete_mmio(c->machine, hart, value, false, 0ULL, 0ULL);
    control_mt_add_step_locked(sh);
    if (trap) {
        control_mt_set_trap_locked(c, sh, false, 0ULL, 0ULL, ocriscv_get_pc(c->machine, hart));
        return CONTROL_MMIO_STOPPED;
    }
    control_mt_wake_waiting_locked(c, sh);
    return CONTROL_MMIO_HANDLED;
}

typedef struct control_mt_worker {
    ocriscv_control_t *c;
    control_mt_shared_t *sh;
    uint32_t hart;
} control_mt_worker_t;

static void *control_mt_hart_main(void *arg) {
    control_mt_worker_t *w = (control_mt_worker_t *)arg;
    ocriscv_control_t *c = w->c;
    control_mt_shared_t *sh = w->sh;
    uint32_t hart = w->hart;
    ocriscv_machine_t *m = c->machine;
    uint32_t bit = 1U << hart;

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

    for (;;) {
        pthread_mutex_lock(&c->mu);
        if (sh->stop || __atomic_load_n(&c->stop_flag, __ATOMIC_ACQUIRE) != 0) {
            pthread_mutex_unlock(&c->mu);
            break;
        }
        if (control_drain_input_locked(c) > 0U) {
            (void)control_sync_plic_mips(c);
            pthread_cond_broadcast(&c->cv);
        }
        if (ocriscv_get_hart_state(m, hart) != 2) {
            uint32_t started = control_mt_started_mask_locked(c);
            if (started == 0U && sh->wfi_mask == 0U) {
                control_mt_set_exit_locked(c, sh, 0, 0ULL, false, false, false);
                pthread_mutex_unlock(&c->mu);
                break;
            }
            pthread_cond_wait(&c->cv, &c->mu);
            pthread_mutex_unlock(&c->mu);
            continue;
        }

        ocriscv_machine_tick_devices(m, ocriscv_host_monotonic_ns());
        if (c->syscon != NULL) {
            int act = ocriscv_syscon_requested_action(c->syscon);
            if (act != OCRISCV_SYSCON_ACTION_NONE) {
                control_mt_set_exit_locked(c, sh, 0, (uint64_t)act,
                                           act == OCRISCV_SYSCON_ACTION_REBOOT, false, false);
                pthread_mutex_unlock(&c->mu);
                break;
            }
        }
        if (control_sync_plic_mips(c)) pthread_cond_broadcast(&c->cv);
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
        sh->pending_start_mask &= ~bit;
        if ((sh->pending_start_mask & ~bit) != 0U) {
            uint32_t active_mask = control_mt_started_mask_locked(c);
            sh->pending_start_mask &= active_mask;
            int64_t floor_steps = (int64_t)c->chunk_steps * 2;
            if (floor_steps < 2048) floor_steps = 2048;
            if ((sh->pending_start_mask & ~bit) != 0U && sh->budget_remaining <= floor_steps) {
                pthread_cond_broadcast(&c->cv);
                control_mt_cond_wait_ns(c, 2000000ULL);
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

        ocriscv_clint_t *hc = control_clint_for(c, hart);
        bool has_hc = (hc != NULL);
        ocriscv_clint_t cl_copy;
        memset(&cl_copy, 0, sizeof(cl_copy));
        uint64_t slice_start_mtime = control_mt_now_locked(c, sh);
        if (has_hc) {
            cl_copy = *hc;
            cl_copy.mtime = slice_start_mtime;
            if (sh->wallclock) cl_copy.ticks_per_256_insns = -1;
            hc->mtime = slice_start_mtime;
        }
        pthread_mutex_unlock(&c->mu);

        ocriscv_slice_result_t res;
        memset(&res, 0, sizeof(res));
        int rc = ocriscv_run_slice(m, hart, chunk, has_hc ? &cl_copy : NULL, &res);

        pthread_mutex_lock(&c->mu);
        int64_t exec = res.steps_executed;
        if (exec < 0) exec = 0;
        if (exec > reserve) exec = reserve;
        sh->inflight--;
        sh->budget_remaining += reserve - exec;
        sh->total_steps += exec;
        if (sh->budget_waiters > 0) pthread_cond_broadcast(&c->cv);

        if (has_hc) {
            ocriscv_clint_t *hc2 = control_clint_for(c, hart);
            if (hc2 != NULL) {
                if (sh->wallclock) {
                    uint64_t cur = control_global_mtime(c);
                    uint64_t target = res.new_mtime > cur ? res.new_mtime : cur;
                    uint64_t live = 0ULL;
                    if (ocriscv_get_live_mtime(m, &live) && live > target) target = live;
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

        if (rc == OCRISCV_EXIT_BUDGET) {
            pthread_mutex_unlock(&c->mu);
            continue;
        }
        if (rc == OCRISCV_EXIT_MMIO_READ || rc == OCRISCV_EXIT_MMIO_WRITE) {
            control_mt_mmio_res_t mr = control_mt_service_mmio_locked(c, sh, hart, rc, &res);
            bool stop = (mr == CONTROL_MMIO_STOPPED) || sh->stop;
            pthread_mutex_unlock(&c->mu);
            if (stop) break;
            continue;
        }
        if (rc == OCRISCV_EXIT_ECALL) {
            uint64_t a0 = ocriscv_get_reg(m, hart, 10U);
            control_mt_set_exit_locked(c, sh, (int)(a0 & 0xFFULL), a0, false, false, false);
            pthread_mutex_unlock(&c->mu);
            break;
        }
        if (rc == OCRISCV_EXIT_SBI_ECALL) {
            ocriscv_control_result_t sbi_out;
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
            pthread_cond_broadcast(&c->cv);
            control_mt_wake_waiting_locked(c, sh);
            pthread_mutex_unlock(&c->mu);
            continue;
        }
        if (rc == OCRISCV_EXIT_WFI) {
            if (sh->total_steps >= c->max_steps) {
                control_mt_set_exit_locked(c, sh, 0, 0ULL, false, false, true);
                pthread_mutex_unlock(&c->mu);
                break;
            }
            sh->wfi_mask |= bit;
            bool exit_wfi = false;
            bool stop_here = false;
            while (!sh->stop && __atomic_load_n(&c->stop_flag, __ATOMIC_ACQUIRE) == 0) {
                (void)ocriscv_poll_hart_async(m, hart);
                if (control_drain_input_locked(c) > 0U) {
                    (void)control_sync_plic_mips(c);
                    pthread_cond_broadcast(&c->cv);
                }
                uint32_t started = control_mt_started_mask_locked(c);
                if (started == 0U) {
                    control_mt_set_exit_locked(c, sh, 0, 0ULL, false, true, false);
                    stop_here = true;
                    break;
                }
                if (control_mt_hart_wakeable_locked(c, sh, hart)) {
                    sh->wfi_mask &= ~bit;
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
                    uint64_t self_next = UINT64_MAX;
                    ocriscv_clint_t *hc_self = control_clint_for(c, hart);
                    if (hc_self != NULL) {
                        if (hc_self->mtimecmp < self_next) self_next = hc_self->mtimecmp;
                        if (hc_self->sbi_timer_armed && hc_self->stimecmp < self_next)
                            self_next = hc_self->stimecmp;
                    }
                    bool all_waiting = (started != 0U && (sh->wfi_mask & started) == started);
                    uint64_t next = self_next;
                    if (all_waiting) {
                        next = UINT64_MAX;
                        for (uint32_t h = 0U; h < 8U; ++h) {
                            if ((started & (1U << h)) == 0U) continue;
                            ocriscv_clint_t *hh = control_clint_for(c, h);
                            if (hh == NULL) continue;
                            if (hh->mtimecmp < next) next = hh->mtimecmp;
                            if (hh->sbi_timer_armed && hh->stimecmp < next) next = hh->stimecmp;
                        }
                    }
                    if (next == UINT64_MAX) {
                        if (all_waiting && !c->interactive_wait) {
                            control_mt_set_exit_locked(c, sh, 0, 0ULL, false, true, false);
                            stop_here = true;
                            break;
                        }
                        pthread_cond_wait(&c->cv, &c->mu);
                        continue;
                    }
                    if (next <= now) {
                        pthread_cond_broadcast(&c->cv);
                        continue;
                    }
                    uint64_t wait_ticks = next - now;
                    uint64_t wait_ns = wait_ticks > (UINT64_MAX / 100ULL)
                                           ? (UINT64_MAX / 100ULL) * 100ULL
                                           : wait_ticks * 100ULL;
                    if (wait_ns < 100000ULL) wait_ns = 100000ULL; /* 100us min sleep */
                    control_mt_cond_wait_ns(c, wait_ns);
                    continue;
                }
                if (c->wfi_wait && started != 0U && (sh->wfi_mask & started) == started) {
                    uint64_t now = control_global_mtime(c);
                    uint64_t next = UINT64_MAX;
                    for (uint32_t h = 0U; h < 8U; ++h) {
                        if ((started & (1U << h)) == 0U) continue;
                        ocriscv_clint_t *hh = control_clint_for(c, h);
                        if (hh == NULL) continue;
                        if (hh->mtimecmp < next) next = hh->mtimecmp;
                        if (hh->sbi_timer_armed && hh->stimecmp < next) next = hh->stimecmp;
                    }
                    if (next <= now) {
                        pthread_cond_broadcast(&c->cv);
                        pthread_cond_wait(&c->cv, &c->mu);
                        continue;
                    }
                    if (next == UINT64_MAX) {
                        control_mt_set_exit_locked(c, sh, 0, 0ULL, false, true, false);
                        stop_here = true;
                        break;
                    }
                    control_sync_clint_mtime(c, next);
                    ocriscv_machine_tick_devices(m, ocriscv_host_monotonic_ns());
                    if (control_sync_plic_mips(c)) pthread_cond_broadcast(&c->cv);
                    pthread_cond_broadcast(&c->cv);
                    continue;
                }
                pthread_cond_wait(&c->cv, &c->mu);
            }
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
        if (rc == OCRISCV_EXIT_UNHANDLED_TRAP) {
            control_mt_set_trap_locked(c, sh, false, res.trap_cause, res.trap_tval,
                                       ocriscv_get_pc(m, hart));
            pthread_mutex_unlock(&c->mu);
            break;
        }
        control_mt_set_trap_locked(c, sh, false, res.trap_cause, res.trap_tval,
                                   ocriscv_get_pc(m, hart));
        pthread_mutex_unlock(&c->mu);
        break;
    }
    return NULL;
}

static int control_run_mt(ocriscv_control_t *control, ocriscv_control_result_t *out) {
    uint32_t nh = ocriscv_num_harts(control->machine);
    if (nh > 8U) nh = 8U;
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
    if (sh.wallclock) {
        uint64_t anchor = control_global_mtime(control);
        ocriscv_set_live_wallclock(control->machine, anchor, true);
    }
    control_mt_worker_t workers[8];
    pthread_t threads[8];
    uint32_t created = 0U;

    pthread_mutex_lock(&control->mu);
    __atomic_store_n(&control->stop_flag, 0, __ATOMIC_RELEASE);
    control->mt = &sh;
    pthread_mutex_unlock(&control->mu);

    for (uint32_t h = 0U; h < nh; ++h) {
        workers[h].c = control;
        workers[h].sh = &sh;
        workers[h].hart = h;
        if (pthread_create(&threads[h], NULL, control_mt_hart_main, &workers[h]) != 0) {
            pthread_mutex_lock(&control->mu);
            sh.expected_workers = created;
            control_mt_stop_locked(control, &sh);
            pthread_cond_broadcast(&control->cv);
            pthread_mutex_unlock(&control->mu);
            break;
        }
        ++created;
    }
    for (uint32_t h = 0U; h < created; ++h) pthread_join(threads[h], NULL);
    pthread_mutex_lock(&control->mu);
    control->mt = NULL;
    if (sh.wallclock) ocriscv_set_live_wallclock(control->machine, control_global_mtime(control), false);
    pthread_mutex_unlock(&control->mu);

    if (created == 0U) {
        return -1;
    }
    if (!sh.result_set) {
        memset(&sh.result, 0, sizeof(sh.result));
        sh.result.exit_code = 0;
    }
    *out = sh.result;
    out->steps_executed = sh.total_steps;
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

int ocriscv_control_run(ocriscv_control_t *control, ocriscv_control_result_t *out) {
    if (out != NULL) memset(out, 0, sizeof(*out));
    if (control == NULL || out == NULL) return -1;
    uint32_t nh = ocriscv_num_harts(control->machine);
    if (nh > 8U) nh = 8U;
    bool hart_wfi[8];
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
        ocriscv_clint_t hc_wall_copy;
        ocriscv_clint_t *slice_clint = hc;
        if (wallclock && hc != NULL) {
            hc_wall_copy = *hc;
            hc_wall_copy.mtime = now;
            hc_wall_copy.ticks_per_256_insns = -1;
            slice_clint = &hc_wall_copy;
            ocriscv_set_live_wallclock(control->machine, now, true);
        }
        int rc = ocriscv_run_slice(control->machine, hart, chunk, slice_clint, &res);
        if (wallclock) ocriscv_set_live_wallclock(control->machine, now, false);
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
            (void)control_handle_sbi(control, hart, out, &should_exit, false);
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
            uint64_t wnow = wallclock ? control_global_mtime(control) : now;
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
                        uint64_t pending = ocriscv_get_mip(control->machine, hart) &
                            (MIP_SSIP | MIP_STIP | MIP_MTIP | MIP_MEIP | MIP_SEIP);
                        if (pending != 0ULL) { woke_io = true; break; }
                        if (deadline.tv_sec == 0) break;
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
                    uint64_t pending = ocriscv_get_mip(control->machine, hart) &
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
        out->trap_pc = ocriscv_get_pc(control->machine, hart);
        return 3;
    }
}
