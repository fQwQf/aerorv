/* Single-hart deterministic & wallclock control execution loop. */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "aerovm_control_internal.h"

static int aerovm_ctl_run_st(aerovm_control_t *control, aerovm_control_result_t *out) {
    uint32_t nh = aerovm_num_harts(control->machine);
    if (nh > CONTROL_MAX_HARTS) nh = CONTROL_MAX_HARTS;
    bool hart_wfi[CONTROL_MAX_HARTS];
    memset(hart_wfi, 0, sizeof(hart_wfi));
    int64_t total = 0;
    uint32_t next_hart = 0;
    bool wallclock = aerovm_ctl_wallclock_requested(control);
    __atomic_store_n(&control->stop_flag, 0, __ATOMIC_RELEASE);
    for (;;) {
        if (__atomic_load_n(&control->stop_flag, __ATOMIC_ACQUIRE) != 0) {
            out->steps_executed = total;
            out->exit_code = 0;
            return 0;
        }
        aerovm_ctl_lock(control);
        (void)aerovm_ctl_drain_input_locked(control);
        aerovm_ctl_unlock(control);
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
        aerovm_ctl_sync_plic_mips(control);
        /* Pick next runnable hart (round-robin, WFI-aware). */
        uint32_t active = 0;
        for (uint32_t h = 0; h < nh; ++h) if (aerovm_get_hart_state(control->machine, h) == 2) active++;
        uint32_t hart = nh;
        uint64_t now = aerovm_ctl_global_mtime(control);
        for (uint32_t tries = 0; tries < nh; ++tries) {
            uint32_t h = (next_hart + tries) % nh;
            if (aerovm_get_hart_state(control->machine, h) != 2) continue;
            if (hart_wfi[h]) {
                bool wake = aerovm_hart_has_wake_event(control->machine, h, now);
                if (!wake) {
                    aerovm_clint_t *hc = aerovm_ctl_clint_for(control, h);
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
                aerovm_clint_t *hc = aerovm_ctl_clint_for(control, h);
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
                aerovm_ctl_sync_clint_mtime(control, next);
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
        aerovm_clint_t *hc = aerovm_ctl_clint_for(control, hart);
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
        if (res.new_mtime > now) aerovm_ctl_sync_clint_mtime(control, res.new_mtime);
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
            bool handled = aerovm_ctl_service_mmio_bus_or_fallback(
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
            (void)aerovm_ctl_handle_sbi(control, hart, out, &should_exit, false);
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
            aerovm_ctl_sync_plic_mips(control);
            uint64_t wnow = wallclock ? aerovm_ctl_global_mtime(control) : now;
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
                            (void)aerovm_ctl_drain_input_locked(control);
                            (void)aerovm_ctl_sync_plic_mips(control);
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
                                (void)aerovm_ctl_sync_plic_mips(control);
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
                aerovm_ctl_sync_clint_mtime(control, next);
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
                        (void)aerovm_ctl_drain_input_locked(control);
                        (void)aerovm_ctl_sync_plic_mips(control);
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

int aerovm_control_run(aerovm_control_t *control, aerovm_control_result_t *out) {
    if (out != NULL) memset(out, 0, sizeof(*out));
    if (control == NULL || out == NULL) return -1;
    int rc;
#if !defined(_WIN32)
    uint32_t nh = aerovm_num_harts(control->machine);
    if (nh > 1U && control->mt_sync_ready) {
        rc = aerovm_ctl_run_mt(control, out);
    } else
#endif
    {
        rc = aerovm_ctl_run_st(control, out);
    }
    if (control->uart != NULL) {
        aerovm_uart_flush_fast_tx(control->uart);
    }
    return rc;
}
