/* Multi-threaded SMP hart scheduler (1..64 harts) + Main-Thread Host Event Pump. */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "aerovm_control_internal.h"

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
            uint64_t cur = aerovm_ctl_global_mtime(c);
            if (live > cur) aerovm_ctl_sync_clint_mtime(c, live);
            return (live > cur) ? live : cur;
        }
    }
    return aerovm_ctl_global_mtime(c);
}


static bool control_mt_hart_wakeable_locked(aerovm_control_t *c, control_mt_shared_t *sh,
                                            uint32_t hart) {
    uint64_t now = control_mt_now_locked(c, sh);
    if (aerovm_hart_has_wake_event(c->machine, hart, now)) return true;
    uint64_t mask = aerovm_hart_wake_irq_mask(c->machine, hart);
    aerovm_clint_t *hc = aerovm_ctl_clint_for(c, hart);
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
            aerovm_ctl_mt_signal_hart_locked(c, sh, h);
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
    bool use_hart_cv = (sh != NULL && hart < CONTROL_MAX_HARTS && sh->hart_cv_ready[hart]);
    pthread_cond_t *cv = use_hart_cv ? &sh->hart_cv[hart] : &c->cv;
    clockid_t clk = CLOCK_REALTIME;
#if defined(CLOCK_MONOTONIC) && !defined(__APPLE__)
    if (use_hart_cv && sh->hart_cv_monotonic[hart]) clk = CLOCK_MONOTONIC;
#endif
    struct timespec ts;
    if (clock_gettime(clk, &ts) != 0) {
        pthread_cond_wait(cv, &c->mu);
        return;
    }
    uint64_t nsec = (uint64_t)ts.tv_nsec + (wait_ns % 1000000000ULL);
    uint64_t sec = (uint64_t)ts.tv_sec + wait_ns / 1000000000ULL + nsec / 1000000000ULL;
    ts.tv_sec = (time_t)sec;
    ts.tv_nsec = (long)(nsec % 1000000000ULL);
    (void)pthread_cond_timedwait(cv, &c->mu, &ts);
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
    aerovm_ctl_mt_stop_locked(c, sh);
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
    aerovm_ctl_mt_stop_locked(c, sh);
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
    bool handled = aerovm_ctl_service_mmio_bus_or_fallback(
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
        if (aerovm_ctl_drain_input_locked(c) > 0U) {
            (void)aerovm_ctl_sync_plic_mips(c);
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
        aerovm_clint_t *hc = aerovm_ctl_clint_for(c, hart);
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
                        (void)aerovm_ctl_drain_input_locked(c);
                        aerovm_machine_tick_devices(m, now_ns);
                                                if (c->syscon != NULL) {
                            int act = aerovm_syscon_requested_action(c->syscon);
                            if (act != AEROVM_SYSCON_ACTION_NONE) {
                                control_mt_set_exit_locked(c, sh, 0, (uint64_t)act,
                                                           act == AEROVM_SYSCON_ACTION_REBOOT, false, false);
                            }
                        }
                        if (aerovm_ctl_sync_plic_mips(c)) control_mt_wake_waiting_locked(c, sh);
                        pthread_mutex_unlock(&c->mu);
                    }
                }
                if (has_hc) {
                    uint64_t live_mt = 0ULL;
                    if (aerovm_get_live_mtime(m, &live_mt) && live_mt > cl_copy.mtime) {
                        cl_copy.mtime = live_mt;
                    }
                    cl_copy.msip = __atomic_load_n(&hc->msip, __ATOMIC_ACQUIRE);
                    cl_copy.mtimecmp = __atomic_load_n(&hc->mtimecmp, __ATOMIC_ACQUIRE);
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
                        bool lf_plic_chg = aerovm_ctl_sync_plic_mips(c);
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
            (void)aerovm_ctl_drain_input_locked(c);
            aerovm_machine_tick_devices(m, aerovm_host_monotonic_ns());
                        if (c->syscon != NULL) {
                int act = aerovm_syscon_requested_action(c->syscon);
                if (act != AEROVM_SYSCON_ACTION_NONE) {
                    control_mt_set_exit_locked(c, sh, 0, (uint64_t)act,
                                               act == AEROVM_SYSCON_ACTION_REBOOT, false, false);
                    pthread_mutex_unlock(&c->mu);
                    break;
                }
            }
            if (aerovm_ctl_sync_plic_mips(c)) control_mt_wake_waiting_locked(c, sh);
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
                        if (c->syscon != NULL) {
                int act = aerovm_syscon_requested_action(c->syscon);
                if (act != AEROVM_SYSCON_ACTION_NONE) {
                    control_mt_set_exit_locked(c, sh, 0, (uint64_t)act,
                                               act == AEROVM_SYSCON_ACTION_REBOOT, false, false);
                    pthread_mutex_unlock(&c->mu);
                    break;
                }
            }
            if (aerovm_ctl_sync_plic_mips(c)) control_mt_wake_waiting_locked(c, sh);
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
                aerovm_ctl_mt_broadcast_all_locked(c, sh);
            }
            if (!had_my_wake &&
                ((sh->wake_pending_mask & ~bit) & control_mt_started_mask_locked(c)) != 0ULL) {
                aerovm_ctl_mt_broadcast_all_locked(c, sh);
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
                    aerovm_ctl_mt_broadcast_all_locked(c, sh);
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
            aerovm_clint_t *hc2 = aerovm_ctl_clint_for(c, hart);
            if (hc2 != NULL) {
                if (sh->wallclock) {
                    uint64_t cur = aerovm_ctl_global_mtime(c);
                    uint64_t target = res.new_mtime > cur ? res.new_mtime : cur;
                    uint64_t live = 0ULL;
                    if (aerovm_get_live_mtime(m, &live) && live > target) target = live;
                    if (target > cur) aerovm_ctl_sync_clint_mtime(c, target);
                } else {
                    uint64_t delta = (res.new_mtime > slice_start_mtime)
                                         ? (res.new_mtime - slice_start_mtime)
                                         : 0ULL;
                    if (delta > 0ULL) {
                        uint64_t cur = aerovm_ctl_global_mtime(c);
                        aerovm_ctl_sync_clint_mtime(c, cur + delta);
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
            (void)aerovm_ctl_handle_sbi(c, hart, &sbi_out, &should_exit, true);
            control_mt_add_step_locked(sh);
            if (should_exit) {
                if (!sh->result_set) {
                    sh->result = sbi_out;
                    sh->result_set = true;
                }
                aerovm_ctl_mt_stop_locked(c, sh);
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
                if (aerovm_ctl_drain_input_locked(c) > 0U) {
                    (void)aerovm_ctl_sync_plic_mips(c);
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
                    uint64_t self_next = aerovm_ctl_hart_earliest_deadline(c, hart);
                    bool all_waiting = (started != 0ULL && (sh->wfi_mask & started) == started);
                    uint64_t next = self_next;
                    if (all_waiting) {
                        next = UINT64_MAX;
                        for (uint32_t h = 0U; h < sh->num_harts && h < CONTROL_MAX_HARTS; ++h) {
                            if ((started & (1ULL << h)) == 0ULL) continue;
                            uint64_t hd = aerovm_ctl_hart_earliest_deadline(c, h);
                            if (hd < next) next = hd;
                        }
                    }
                    if (next == UINT64_MAX) {
                        if (all_waiting && !c->interactive_wait && c->host_poll == NULL) {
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
                    if (c->gdb != NULL && wait_ns > 2000000ULL)
                        wait_ns = 2000000ULL;
                    control_mt_cond_wait_ns(c, sh, hart, wait_ns);
                    aerovm_machine_tick_devices(m, aerovm_host_monotonic_ns());
                                        if (aerovm_ctl_sync_plic_mips(c)) control_mt_wake_waiting_locked(c, sh);
                    continue;
                }
                if (c->wfi_wait && started != 0ULL && (sh->wfi_mask & started) == started) {
                    uint64_t now = aerovm_ctl_global_mtime(c);
                    uint64_t next = UINT64_MAX;
                    for (uint32_t h = 0U; h < sh->num_harts && h < CONTROL_MAX_HARTS; ++h) {
                        if ((started & (1ULL << h)) == 0ULL) continue;
                        uint64_t hd = aerovm_ctl_hart_earliest_deadline(c, h);
                        if (hd < next) next = hd;
                    }
                    if (next <= now) {
                        aerovm_ctl_mt_broadcast_all_locked(c, sh);
                        control_mt_hart_wait_locked(c, sh, hart);
                        continue;
                    }
                    if (next == UINT64_MAX) {
                        control_mt_set_exit_locked(c, sh, 0, 0ULL, false, true, false);
                        stop_here = true;
                        break;
                    }
                    aerovm_ctl_sync_clint_mtime(c, next);
                    aerovm_machine_tick_devices(m, aerovm_host_monotonic_ns());
                    (void)aerovm_ctl_sync_plic_mips(c);
                    aerovm_ctl_mt_broadcast_all_locked(c, sh);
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

int aerovm_ctl_run_mt(aerovm_control_t *control, aerovm_control_result_t *out) {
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
    sh.wallclock = aerovm_ctl_wallclock_requested(control);
    aerovm_set_overcommit_hint(control->machine, nh > aerovm_host_online_cpus());
    sh.last_poll_ns = aerovm_host_monotonic_ns();
    for (uint32_t h = 0U; h < nh; ++h) {
#if defined(CLOCK_MONOTONIC) && !defined(__APPLE__)
        pthread_condattr_t ca;
        if (pthread_condattr_init(&ca) == 0) {
            if (pthread_condattr_setclock(&ca, CLOCK_MONOTONIC) == 0 &&
                pthread_cond_init(&sh.hart_cv[h], &ca) == 0) {
                sh.hart_cv_ready[h] = true;
                sh.hart_cv_monotonic[h] = true;
            }
            pthread_condattr_destroy(&ca);
        }
#endif
        if (!sh.hart_cv_ready[h] && pthread_cond_init(&sh.hart_cv[h], NULL) == 0) {
            sh.hart_cv_ready[h] = true;
        }
    }
    if (sh.wallclock) {
        uint64_t anchor = aerovm_ctl_global_mtime(control);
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
    aerovm_set_hart_wake_cb(control->machine, aerovm_ctl_mt_on_hart_wake, control);
    aerovm_set_mttcg_active(control->machine, lockfree_wall);
    pthread_mutex_unlock(&control->mu);

    for (uint32_t h = 0U; h < nh; ++h) {
        workers[h].c = control;
        workers[h].sh = &sh;
        workers[h].hart = h;
        if (pthread_create(&threads[h], NULL, control_mt_hart_main, &workers[h]) != 0) {
            pthread_mutex_lock(&control->mu);
            sh.expected_workers = created;
            aerovm_ctl_mt_stop_locked(control, &sh);
            pthread_mutex_unlock(&control->mu);
            break;
        }
        ++created;
    }
    /* Main-Thread Host Event & Device Pump:
     * Keeps SDL2 (SDL_PollEvent / SDL_RenderPresent) strictly on the window-creating
     * main thread (preventing X11/Wayland/OpenGL thread-affinity hangs) and pumps
     * network/display/console/syscon every 2 ms even when all guest harts sleep in WFI,
     * while adding zero wakeups on headless non-interactive compute benchmarks. */
    if (created > 0U && (control->host_poll != NULL || control->interactive_wait)) {
        for (;;) {
            if (control->host_poll != NULL) {
                control->host_poll(control->host_poll_user);
            }
            pthread_mutex_lock(&control->mu);
            if (sh.stop || __atomic_load_n(&control->stop_flag, __ATOMIC_ACQUIRE) != 0) {
                aerovm_ctl_mt_stop_locked(control, &sh);
                pthread_mutex_unlock(&control->mu);
                break;
            }
            (void)aerovm_ctl_drain_input_locked(control);
            aerovm_machine_tick_devices(control->machine, aerovm_host_monotonic_ns());
            if (control->syscon != NULL) {
                int act = aerovm_syscon_requested_action(control->syscon);
                if (act != AEROVM_SYSCON_ACTION_NONE) {
                    control_mt_set_exit_locked(control, &sh, 0, (uint64_t)act,
                                               act == AEROVM_SYSCON_ACTION_REBOOT, false, false);
                    pthread_mutex_unlock(&control->mu);
                    break;
                }
            }
            (void)aerovm_ctl_sync_plic_mips(control);
            if (sh.wfi_mask != 0ULL) {
                control_mt_wake_waiting_locked(control, &sh);
            }
            struct timespec ts;
            if (clock_gettime(CLOCK_REALTIME, &ts) == 0) {
                uint64_t ns = (uint64_t)ts.tv_nsec + 2000000ULL; /* 2 ms */
                ts.tv_sec += (time_t)(ns / 1000000000ULL);
                ts.tv_nsec = (long)(ns % 1000000000ULL);
                (void)pthread_cond_timedwait(&control->cv, &control->mu, &ts);
            }
            pthread_mutex_unlock(&control->mu);
        }
    }
    for (uint32_t h = 0U; h < created; ++h) pthread_join(threads[h], NULL);
    pthread_mutex_lock(&control->mu);
    aerovm_set_mttcg_active(control->machine, false);
    aerovm_set_hart_wake_cb(control->machine, NULL, NULL);
    aerovm_clear_stop_all(control->machine);
    __atomic_store_n(&control->mt, NULL, __ATOMIC_RELEASE);
    if (sh.wallclock) aerovm_set_live_wallclock(control->machine, aerovm_ctl_global_mtime(control), false);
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
