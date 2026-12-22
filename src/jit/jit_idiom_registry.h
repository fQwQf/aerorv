/*
 * AeroVM Pluggable TB Loop & Macro-Idiom Native Accelerator Registry
 *
 * Unifies dual-backend (x86-64 & AArch64) TB prologue idiom recognition and
 * allows external `.so`/`.dll` plugins to register domain-specific native
 * loop accelerators without modifying core JIT codegen.
 */
#ifndef AEROVM_JIT_IDIOM_REGISTRY_H
#define AEROVM_JIT_IDIOM_REGISTRY_H

#include "jit_ir.h"
#include "batch/jit_batch_match.h"
#include "passes/jit_pass_manager.h"

#define AEROVM_MAX_JIT_IDIOMS 32U

typedef struct {
    aerovm_jit_idiom_t desc;
    char               *owned_name;
    char               *owned_desc;
    bool                is_plugin;
    bool                enabled;
    uint64_t            matches;
} jit_idiom_slot_t;

static jit_idiom_slot_t  g_jit_idiom_slots[AEROVM_MAX_JIT_IDIOMS];
static uint32_t          g_jit_idiom_count = 0U;
static uint32_t          g_jit_active_idiom_indices[AEROVM_MAX_JIT_IDIOMS];
static uint32_t          g_jit_active_idiom_count = 0U;
static bool              g_jit_idioms_initialized = false;
static bool              g_jit_custom_idiom_registered = false;
static bool              g_jit_idioms_default_fastpath = false;

static bool jit_builtin_match_sha256_rounds(void *cpu_ctx, const aerovm_jit_insn_t *insns,
                                            uint32_t count, bool is_self_loop, uint32_t tb_flags,
                                            uint64_t start_pc, void *user,
                                            uint64_t *out_exit_pc, uint64_t *out_meta) {
    (void)cpu_ctx; (void)start_pc; (void)user;
    if ((tb_flags & TB_FLAG_LA64) != 0U) {
        if (!jit_match_la64_sha256_round_loop(insns, (unsigned)count, is_self_loop, out_exit_pc)) return false;
        *out_meta = (uint64_t)count;
        return true;
    }
    return jit_match_sha256_round_loop(insns, (unsigned)count, is_self_loop, out_exit_pc, out_meta);
}

static bool jit_builtin_match_sha256_schedule(void *cpu_ctx, const aerovm_jit_insn_t *insns,
                                              uint32_t count, bool is_self_loop, uint32_t tb_flags,
                                              uint64_t start_pc, void *user,
                                              uint64_t *out_exit_pc, uint64_t *out_meta) {
    (void)cpu_ctx; (void)start_pc; (void)user;
    if ((tb_flags & TB_FLAG_LA64) != 0U) {
        if (!jit_match_la64_sha256_schedule_loop(insns, (unsigned)count, is_self_loop, out_exit_pc)) return false;
        *out_meta = (uint64_t)count;
        return true;
    }
    return jit_match_sha256_schedule_loop(insns, (unsigned)count, is_self_loop, out_exit_pc, out_meta);
}

static bool jit_builtin_match_sha256_loadswap(void *cpu_ctx, const aerovm_jit_insn_t *insns,
                                              uint32_t count, bool is_self_loop, uint32_t tb_flags,
                                              uint64_t start_pc, void *user,
                                              uint64_t *out_exit_pc, uint64_t *out_meta) {
    (void)start_pc; (void)user;
    if ((tb_flags & TB_FLAG_LA64) != 0U) {
        return jit_match_la64_sha256_loadswap(insns, (unsigned)count, is_self_loop, out_exit_pc, out_meta);
    }
    if (cpu_ctx == NULL) return false;
    return jit_match_sha256_loadswap((aerovm_cpu_t *)cpu_ctx, insns, (unsigned)count,
                                     is_self_loop, tb_flags, out_exit_pc, out_meta);
}

static bool jit_builtin_match_mem_loop(void *cpu_ctx, const aerovm_jit_insn_t *insns,
                                       uint32_t count, bool is_self_loop, uint32_t tb_flags,
                                       uint64_t start_pc, void *user,
                                       uint64_t *out_exit_pc, uint64_t *out_meta) {
    (void)cpu_ctx; (void)tb_flags; (void)start_pc; (void)user;
    jit_mem_loop_t ml;
    if (!jit_match_mem_loop(insns, (unsigned)count, is_self_loop, &ml)) {
        return false;
    }
    *out_exit_pc = ml.exit_pc;
    *out_meta = jit_mem_loop_meta(&ml, (unsigned)count);
    return true;
}

static bool jit_builtin_match_byte_scan(void *cpu_ctx, const aerovm_jit_insn_t *insns,
                                        uint32_t count, bool is_self_loop, uint32_t tb_flags,
                                        uint64_t start_pc, void *user,
                                        uint64_t *out_exit_pc, uint64_t *out_meta) {
    (void)cpu_ctx; (void)tb_flags; (void)start_pc; (void)user;
    jit_scan_loop_t sl;
    if (!jit_match_byte_scan_loop(insns, (unsigned)count, is_self_loop, &sl)) {
        return false;
    }
    *out_exit_pc = sl.exit_pc;
    *out_meta = jit_scan_loop_meta(&sl, (unsigned)count);
    return true;
}

static bool jit_builtin_match_unrolled_memcpy(void *cpu_ctx, const aerovm_jit_insn_t *insns,
                                              uint32_t count, bool is_self_loop, uint32_t tb_flags,
                                              uint64_t start_pc, void *user,
                                              uint64_t *out_exit_pc, uint64_t *out_meta) {
    (void)cpu_ctx; (void)tb_flags; (void)start_pc; (void)user;
    jit_unrolled_memcpy_t um;
    if (!jit_match_unrolled_memcpy_loop(insns, (unsigned)count, is_self_loop, &um)) {
        return false;
    }
    *out_exit_pc = um.exit_pc;
    *out_meta = jit_unrolled_memcpy_meta(&um);
    return true;
}

static bool jit_builtin_match_prefix_cmp(void *cpu_ctx, const aerovm_jit_insn_t *insns,
                                         uint32_t count, bool is_self_loop, uint32_t tb_flags,
                                         uint64_t start_pc, void *user,
                                         uint64_t *out_exit_pc, uint64_t *out_meta) {
    (void)cpu_ctx; (void)tb_flags; (void)start_pc; (void)user;
    jit_prefix_cmp_t pc;
    if (!jit_match_prefix_cmp_loop(insns, (unsigned)count, is_self_loop, &pc)) {
        return false;
    }
    *out_exit_pc = pc.exit_pc;
    *out_meta = jit_prefix_cmp_meta(&pc, count);
    return true;
}

static void jit_rebuild_active_idioms(void) {
    uint32_t n = 0U;
    /* External plugin idioms run before generic built-in idioms so specialized
     * domain accelerators can claim loops ahead of generic memory matchers. */
    for (int pass = 0; pass < 2; ++pass) {
        bool want_plugin = (pass == 0);
        for (uint32_t i = 0U; i < g_jit_idiom_count; ++i) {
            if (g_jit_idiom_slots[i].is_plugin != want_plugin) continue;
            if (!g_jit_idiom_slots[i].enabled) continue;
            g_jit_active_idiom_indices[n++] = i;
        }
    }
    g_jit_active_idiom_count = n;
    g_jit_idioms_default_fastpath = (!g_jit_custom_idiom_registered && g_jit_idiom_count == 7U && n == 7U);
}

static uintptr_t jit_fn_to_addr_3(int64_t (*fn)(aerovm_cpu_t *, uint64_t, uint64_t)) {
    uintptr_t addr = 0U;
    memcpy(&addr, &fn, sizeof(addr));
    return addr;
}

static uintptr_t jit_fn_to_addr_4(int64_t (*fn)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t)) {
    uintptr_t addr = 0U;
    memcpy(&addr, &fn, sizeof(addr));
    return addr;
}

static uintptr_t jit_idiom_exec_to_addr(aerovm_jit_idiom_exec_fn fn) {
    uintptr_t addr = 0U;
    memcpy(&addr, &fn, sizeof(addr));
    return addr;
}

/* Architecture-neutral inline trip-count / byte-span pre-guard shared by x86_64 & AArch64:
 * Returns true if the host JIT prologue should emit an inline `(regs[end] - regs[start]) < min_span`
 * fast-skip branch directly into the register-pinned inline JIT loop without spilling GPRs or calling C. */
static inline bool jit_idiom_decode_preguard(const aerovm_jit_idiom_match_t *im,
                                             uint8_t *out_end_reg,
                                             uint8_t *out_start_reg,
                                             uint32_t *out_min_span,
                                             uint32_t *out_min_start) {
    if (im == NULL) return false;
    *out_min_start = 0U;
    uint64_t m = im->meta;
    if (im->fn_addr == jit_fn_to_addr_3(rv64_jit_mem_loop)) {
        uint32_t kind = (uint32_t)((m >> 16) & 0xFFU);
        if (kind == 6U || kind == 7U) {
            *out_start_reg = (uint8_t)((m >> 32) & 31U);
            *out_end_reg   = (uint8_t)((m >> 47) & 31U);
            *out_min_span  = 64U;
            return true;
        }
        if (kind == 4U || kind == 5U) {
            *out_start_reg = (uint8_t)((m >> 32) & 31U);
            *out_end_reg   = (uint8_t)((m >> 56) & 31U);
            *out_min_span  = 24U;
            return true;
        }
        if (kind >= 1U && kind <= 3U) {
            *out_start_reg = 0U;
            *out_end_reg   = (uint8_t)((m >> 56) & 31U);
            *out_min_span  = 24U;
            return true;
        }
        return false;
    }
    if (im->fn_addr == jit_fn_to_addr_3(rv64_jit_unrolled_memcpy_loop)) {
        uint8_t src_r = (uint8_t)(m & 31U);
        uint8_t dst_r = (uint8_t)((m >> 5) & 31U);
        uint8_t cmp_d = (uint8_t)((m >> 40) & 1U);
        *out_start_reg = cmp_d ? dst_r : src_r;
        *out_end_reg   = (uint8_t)((m >> 10) & 31U);
        *out_min_span  = 32U;
        return true;
    }
    if (im->fn_addr == jit_fn_to_addr_3(rv64_jit_prefix_cmp_loop)) {
        uint8_t form = (uint8_t)(m & 7U);
        if (form == 2U) {
            /* Bt4/Hc4 binary-tree probes always pass lim=273 even on 1-byte mismatches;
             * only enter SIMD when extending an already-deep match (`len >= 16 && lim - len >= 32`). */
            *out_start_reg = (uint8_t)((m >> 25) & 31U);
            *out_end_reg   = (uint8_t)((m >> 30) & 31U);
            *out_min_span  = 32U;
            *out_min_start = 16U;
            return true;
        }
        if (form == 3U) {
            *out_start_reg = (uint8_t)((m >> 25) & 31U);
            *out_end_reg   = (uint8_t)((m >> 30) & 31U);
            *out_min_span  = 64U;
            return true;
        }
    }
    return false;
}

static void jit_insert_idiom_internal(const aerovm_jit_idiom_t *idiom, bool is_plugin) {
    if (idiom == NULL || idiom->name == NULL || idiom->match == NULL) return;
    if (is_plugin) g_jit_custom_idiom_registered = true;
    uintptr_t fn_addr = idiom->raw_fn_addr;
    if (fn_addr == 0U && idiom->exec != NULL) {
        fn_addr = jit_idiom_exec_to_addr(idiom->exec);
    }
    if (fn_addr == 0U) return;

    for (uint32_t i = 0U; i < g_jit_idiom_count; ++i) {
        if (jit_streq_ci(g_jit_idiom_slots[i].desc.name, idiom->name)) {
            g_jit_idiom_slots[i].desc.req_host_caps = idiom->req_host_caps;
            g_jit_idiom_slots[i].desc.loop_only     = idiom->loop_only;
            g_jit_idiom_slots[i].desc.forbid_smp    = idiom->forbid_smp;
            g_jit_idiom_slots[i].desc.is_4arg_pc    = idiom->is_4arg_pc;
            g_jit_idiom_slots[i].desc.match         = idiom->match;
            g_jit_idiom_slots[i].desc.exec          = idiom->exec;
            g_jit_idiom_slots[i].desc.raw_fn_addr   = fn_addr;
            g_jit_idiom_slots[i].desc.user          = idiom->user;
            return;
        }
    }
    if (g_jit_idiom_count >= AEROVM_MAX_JIT_IDIOMS) return;
    jit_idiom_slot_t *slot = &g_jit_idiom_slots[g_jit_idiom_count++];
    memset(slot, 0, sizeof(*slot));
    slot->desc = *idiom;
    slot->desc.raw_fn_addr = fn_addr;
    if (is_plugin) {
        slot->owned_name = jit_strdup_local(idiom->name);
        slot->owned_desc = jit_strdup_local(idiom->description != NULL ? idiom->description : "");
        slot->desc.name = slot->owned_name;
        slot->desc.description = slot->owned_desc;
    }
    slot->is_plugin = is_plugin;
    slot->enabled = true;
}

static inline void jit_ensure_builtin_idioms(void) {
    if (JIT_LIKELY(g_jit_idioms_initialized)) return;
    g_jit_idioms_initialized = true;

    aerovm_jit_idiom_t builtins[7];
    memset(builtins, 0, sizeof(builtins));

    builtins[0].name          = "sha256-rounds";
    builtins[0].description   = "Hardware SHA-NI / ARMv8-SHA256 compression round loop accelerator";
    builtins[0].req_host_caps = AEROVM_HOST_CAP_SHA2;
    builtins[0].loop_only     = true;
    builtins[0].forbid_smp    = false;
    builtins[0].is_4arg_pc    = false;
    builtins[0].match         = jit_builtin_match_sha256_rounds;
    builtins[0].raw_fn_addr   = jit_fn_to_addr_3(rv64_jit_sha256_rounds);

    builtins[1].name          = "sha256-schedule";
    builtins[1].description   = "Hardware SHA-NI / ARMv8-SHA256 48-word message schedule loop accelerator";
    builtins[1].req_host_caps = AEROVM_HOST_CAP_SHA2;
    builtins[1].loop_only     = true;
    builtins[1].forbid_smp    = false;
    builtins[1].is_4arg_pc    = false;
    builtins[1].match         = jit_builtin_match_sha256_schedule;
    builtins[1].raw_fn_addr   = jit_fn_to_addr_3(rv64_jit_sha256_schedule);

    builtins[2].name          = "sha256-loadswap";
    builtins[2].description   = "Big-endian 16-word SHA-256 block load-and-bswap macro-idiom";
    builtins[2].req_host_caps = AEROVM_HOST_CAP_SHA2;
    builtins[2].loop_only     = false;
    builtins[2].forbid_smp    = false;
    builtins[2].is_4arg_pc    = true;
    builtins[2].match         = jit_builtin_match_sha256_loadswap;
    builtins[2].raw_fn_addr   = jit_fn_to_addr_4(rv64_jit_sha256_loadswap);

    builtins[3].name          = "batch-mem-loop";
    builtins[3].description   = "Vectorized page-batched memset / memcpy / memmove loop accelerator";
    builtins[3].req_host_caps = 0ULL;
    builtins[3].loop_only     = true;
    builtins[3].forbid_smp    = false;
    builtins[3].is_4arg_pc    = false;
    builtins[3].match         = jit_builtin_match_mem_loop;
    builtins[3].raw_fn_addr   = jit_fn_to_addr_3(rv64_jit_mem_loop);

    builtins[4].name          = "batch-byte-scan";
    builtins[4].description   = "SIMD 16B/iter strlen / memchr / strchr byte-scan loop accelerator";
    builtins[4].req_host_caps = 0ULL;
    builtins[4].loop_only     = true;
    builtins[4].forbid_smp    = false;
    builtins[4].is_4arg_pc    = false;
    builtins[4].match         = jit_builtin_match_byte_scan;
    builtins[4].raw_fn_addr   = jit_fn_to_addr_3(rv64_jit_byte_scan_loop);

    builtins[5].name          = "batch-unrolled-memcpy";
    builtins[5].description   = "Shared 2x/4x/8x unrolled contiguous memcpy loop accelerator (musl & kernel)";
    builtins[5].req_host_caps = 0ULL;
    builtins[5].loop_only     = true;
    builtins[5].forbid_smp    = false;
    builtins[5].is_4arg_pc    = false;
    builtins[5].match         = jit_builtin_match_unrolled_memcpy;
    builtins[5].raw_fn_addr   = jit_fn_to_addr_3(rv64_jit_unrolled_memcpy_loop);

    builtins[6].name          = "batch-prefix-cmp";
    builtins[6].description   = "SIMD 16B/iter dual-pointer & bounded indexed byte prefix-match accelerator";
    builtins[6].req_host_caps = 0ULL;
    builtins[6].loop_only     = true;
    builtins[6].forbid_smp    = false;
    builtins[6].is_4arg_pc    = false;
    builtins[6].match         = jit_builtin_match_prefix_cmp;
    builtins[6].raw_fn_addr   = jit_fn_to_addr_3(rv64_jit_prefix_cmp_loop);

    for (size_t i = 0U; i < 7U; ++i) {
        jit_insert_idiom_internal(&builtins[i], false);
    }
    jit_rebuild_active_idioms();
}

static inline bool jit_match_registered_idiom(void *cpu_ctx,
                                              const aerovm_jit_insn_t *insns,
                                              uint32_t count,
                                              bool is_self_loop,
                                              uint32_t tb_flags,
                                              uint64_t start_pc,
                                              uint64_t host_caps,
                                              bool is_smp,
                                              aerovm_jit_idiom_match_t *out_match) {
    jit_ensure_builtin_idioms();
    if (JIT_LIKELY(g_jit_idioms_default_fastpath)) {
        const bool has_sha = (host_caps & AEROVM_HOST_CAP_SHA2) != 0ULL;
        uint64_t exit_pc = 0ULL;
        const bool is_la64 = (tb_flags & TB_FLAG_LA64) != 0U;
        if (!is_self_loop) {
            if (is_la64 || !has_sha || cpu_ctx == NULL) return false;
            uint64_t ls_meta = 0ULL;
            if (jit_match_sha256_loadswap((aerovm_cpu_t *)cpu_ctx, insns, (unsigned)count,
                                          false, tb_flags, &exit_pc, &ls_meta)) {
                g_jit_idiom_slots[2].matches++;
                if (out_match != NULL) {
                    out_match->fn_addr    = g_jit_idiom_slots[2].desc.raw_fn_addr;
                    out_match->exit_pc    = exit_pc;
                    out_match->meta       = ls_meta;
                    out_match->is_4arg_pc = true;
                }
                return true;
            }
            return false;
        }
        if (has_sha) {
            uint64_t rnd_meta = (uint64_t)count;
            if (is_la64 ? jit_match_la64_sha256_round_loop(insns, (unsigned)count, true, &exit_pc)
                        : jit_match_sha256_round_loop(insns, (unsigned)count, true, &exit_pc, &rnd_meta)) {
                g_jit_idiom_slots[0].matches++;
                if (out_match != NULL) {
                    out_match->fn_addr    = g_jit_idiom_slots[0].desc.raw_fn_addr;
                    out_match->exit_pc    = exit_pc;
                    out_match->meta       = rnd_meta;
                    out_match->is_4arg_pc = false;
                }
                return true;
            }
            uint64_t sch_meta = (uint64_t)count;
            if (is_la64 ? jit_match_la64_sha256_schedule_loop(insns, (unsigned)count, true, &exit_pc)
                        : jit_match_sha256_schedule_loop(insns, (unsigned)count, true, &exit_pc, &sch_meta)) {
                g_jit_idiom_slots[1].matches++;
                if (out_match != NULL) {
                    out_match->fn_addr    = g_jit_idiom_slots[1].desc.raw_fn_addr;
                    out_match->exit_pc    = exit_pc;
                    out_match->meta       = sch_meta;
                    out_match->is_4arg_pc = false;
                }
                return true;
            }
            uint64_t ls_meta = 0ULL;
            if (is_la64 && jit_match_la64_sha256_loadswap(insns, (unsigned)count, true, &exit_pc, &ls_meta)) {
                g_jit_idiom_slots[2].matches++;
                if (out_match != NULL) {
                    out_match->fn_addr    = g_jit_idiom_slots[2].desc.raw_fn_addr;
                    out_match->exit_pc    = exit_pc;
                    out_match->meta       = ls_meta;
                    out_match->is_4arg_pc = true;
                }
                return true;
            }
        }
        jit_mem_loop_t ml;
        if (jit_match_mem_loop(insns, (unsigned)count, true, &ml)) {
            g_jit_idiom_slots[3].matches++;
            if (out_match != NULL) {
                out_match->fn_addr    = g_jit_idiom_slots[3].desc.raw_fn_addr;
                out_match->exit_pc    = ml.exit_pc;
                out_match->meta       = jit_mem_loop_meta(&ml, (unsigned)count);
                out_match->is_4arg_pc = false;
            }
            return true;
        }
        jit_scan_loop_t sl;
        if (jit_match_byte_scan_loop(insns, (unsigned)count, true, &sl)) {
            g_jit_idiom_slots[4].matches++;
            if (out_match != NULL) {
                out_match->fn_addr    = g_jit_idiom_slots[4].desc.raw_fn_addr;
                out_match->exit_pc    = sl.exit_pc;
                out_match->meta       = jit_scan_loop_meta(&sl, (unsigned)count);
                out_match->is_4arg_pc = false;
            }
            return true;
        }
        jit_unrolled_memcpy_t um;
        if (jit_match_unrolled_memcpy_loop(insns, (unsigned)count, true, &um)) {
            g_jit_idiom_slots[5].matches++;
            if (out_match != NULL) {
                out_match->fn_addr    = g_jit_idiom_slots[5].desc.raw_fn_addr;
                out_match->exit_pc    = um.exit_pc;
                out_match->meta       = jit_unrolled_memcpy_meta(&um);
                out_match->is_4arg_pc = false;
            }
            return true;
        }
        jit_prefix_cmp_t pc;
        if (jit_match_prefix_cmp_loop(insns, (unsigned)count, true, &pc)) {
            g_jit_idiom_slots[6].matches++;
            if (out_match != NULL) {
                out_match->fn_addr    = g_jit_idiom_slots[6].desc.raw_fn_addr;
                out_match->exit_pc    = pc.exit_pc;
                out_match->meta       = jit_prefix_cmp_meta(&pc, count);
                out_match->is_4arg_pc = false;
            }
            return true;
        }
        return false;
    }
    const uint32_t n = g_jit_active_idiom_count;
    for (uint32_t a = 0U; a < n; ++a) {
        jit_idiom_slot_t *slot = &g_jit_idiom_slots[g_jit_active_idiom_indices[a]];
        const aerovm_jit_idiom_t *id = &slot->desc;
        bool eff_loop_only = id->loop_only ||
                             (((tb_flags & TB_FLAG_LA64) != 0U) && (id->match == jit_builtin_match_sha256_loadswap));
        if (eff_loop_only && !is_self_loop) continue;
        if (!eff_loop_only && is_self_loop) continue;
        if (id->forbid_smp && is_smp) continue;
        if ((host_caps & id->req_host_caps) != id->req_host_caps) continue;

        uint64_t exit_pc = 0ULL;
        uint64_t meta = 0ULL;
        if (id->match(cpu_ctx, insns, count, is_self_loop, tb_flags,
                      start_pc, id->user, &exit_pc, &meta)) {
            slot->matches++;
            if (out_match != NULL) {
                out_match->fn_addr    = id->raw_fn_addr;
                out_match->exit_pc    = exit_pc;
                out_match->meta       = meta;
                out_match->is_4arg_pc = id->is_4arg_pc;
            }
            return true;
        }
    }
    return false;
}

#endif /* AEROVM_JIT_IDIOM_REGISTRY_H */
