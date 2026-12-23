/*
 * Internal shared structures and cross-module prototypes for AeroVM's
 * platform control subsystem (core bus/SBI/IRQ sync, SMP scheduler, ST loop).
 */
#ifndef AEROVM_CONTROL_INTERNAL_H
#define AEROVM_CONTROL_INTERNAL_H

#include "aerovm_platform_internal.h"
#include "../sbi/aerovm_sbi.h"

#include <limits.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CONTROL_INPUT_RING_SIZE 65536U

#if !defined(_WIN32)
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <time.h>
#endif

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
    bool hart_cv_monotonic[CONTROL_MAX_HARTS];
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


bool aerovm_ctl_sync_plic_mips(aerovm_control_t *control);
size_t aerovm_ctl_drain_input_locked(aerovm_control_t *c);
void aerovm_ctl_lock(aerovm_control_t *c);
void aerovm_ctl_unlock(aerovm_control_t *c);
aerovm_clint_t *aerovm_ctl_clint_for(aerovm_control_t *c, uint32_t hart);
uint64_t aerovm_ctl_global_mtime(aerovm_control_t *c);
void aerovm_ctl_sync_clint_mtime(aerovm_control_t *c, uint64_t mtime);
bool aerovm_ctl_wallclock_requested(aerovm_control_t *c);
uint64_t aerovm_ctl_hart_earliest_deadline(aerovm_control_t *c, uint32_t hart);
bool aerovm_ctl_handle_sbi(aerovm_control_t *c, uint32_t hart,
                           aerovm_control_result_t *out, bool *should_exit, bool mt_mode);
bool aerovm_ctl_service_mmio_bus_or_fallback(
    aerovm_control_t *c, bool is_read, uint64_t pa, uint32_t width, uint64_t write_val,
    uint64_t *out_read_val, bool *out_plic_changed, int *out_syscon_act, bool *out_raw_syscon_exit);

#if !defined(_WIN32)
void aerovm_ctl_mt_broadcast_all_locked(aerovm_control_t *c, control_mt_shared_t *sh);
void aerovm_ctl_mt_signal_hart_locked(aerovm_control_t *c, control_mt_shared_t *sh, uint32_t hart);
void aerovm_ctl_mt_stop_locked(aerovm_control_t *c, control_mt_shared_t *sh);
void aerovm_ctl_mt_on_hart_wake(void *user, uint32_t target_hart);
int  aerovm_ctl_run_mt(aerovm_control_t *control, aerovm_control_result_t *out);
#endif

#endif /* AEROVM_CONTROL_INTERNAL_H */
