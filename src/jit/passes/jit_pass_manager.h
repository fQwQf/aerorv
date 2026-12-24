/*
 * AeroVM Trait-Gated Pluggable Pass-1.5 Optimization Pipeline Manager
 *
 * Zero-cost architecture:
 *   1. Pre-sorted dense active pass array (`g_jit_active_passes`) rebuilt only
 *      when passes are registered or toggled — zero runtime `enabled` checks.
 *   2. Single-pass `tb_traits` bitmask computed inline during Pass-1's GPR/FPR
 *      scoring loop — zero extra O(N) TB scan and zero dead `memset` on `sop[]`.
 *   3. Freestanding C11 compatible (`check_macos_hal.sh` `-ffreestanding`).
 */
#ifndef AEROVM_JIT_PASS_MANAGER_H
#define AEROVM_JIT_PASS_MANAGER_H

#include "jit_pass_helpers.h"
#include "pass_s32_domain.h"
#include "pass_upper32_elision.h"
#include "pass_fuse_rotate.h"
#include "pass_fuse_not_logic.h"
#include "pass_fuse_scaled_addr.h"
#include "pass_fuse_bitfield.h"
#include "pass_fuse_width_ext.h"
#include "pass_fuse_int_madd.h"
#include "pass_load_burst.h"
#include "pass_store_burst.h"

#include <stdlib.h>
#include <string.h>

#define AEROVM_MAX_JIT_OPT_PASSES 32U

typedef struct {
    aerovm_jit_opt_pass_t desc;
    char                  *owned_name;
    char                  *owned_desc;
    bool                   enabled;
    uint64_t               invocations;
    uint64_t               hits;
} jit_pass_slot_t;

typedef struct {
    uint64_t                req_tb_traits;
    uint64_t                req_target_caps;
    aerovm_jit_opt_pass_fn run;
    void                   *user;
    uint32_t                slot_idx;
} jit_active_pass_t;

static jit_pass_slot_t   g_jit_pass_slots[AEROVM_MAX_JIT_OPT_PASSES];
static uint32_t          g_jit_pass_count = 0U;
static jit_active_pass_t g_jit_active_passes[AEROVM_MAX_JIT_OPT_PASSES];
static uint32_t          g_jit_active_pass_count = 0U;
static bool              g_jit_passes_initialized = false;
static bool              g_jit_custom_pass_registered = false;
static bool              g_jit_passes_default_fastpath = false;

static inline char jit_ascii_lower(char c) {
    return (c >= 'A' && c <= 'Z') ? (char)(c + ('a' - 'A')) : c;
}

static inline bool jit_streq_ci(const char *a, const char *b) {
    if (a == NULL || b == NULL) return false;
    while (*a != '\0' && *b != '\0') {
        if (jit_ascii_lower(*a) != jit_ascii_lower(*b)) return false;
        a++;
        b++;
    }
    return *a == '\0' && *b == '\0';
}

static inline bool jit_strneq_ci(const char *a, size_t alen, const char *b) {
    if (a == NULL || b == NULL) return false;
    for (size_t i = 0U; i < alen; ++i) {
        if (b[i] == '\0' || jit_ascii_lower(a[i]) != jit_ascii_lower(b[i])) return false;
    }
    return b[alen] == '\0';
}

static inline char *jit_strdup_local(const char *s) {
    if (s == NULL) return NULL;
    size_t n = strlen(s) + 1U;
    char *p = (char *)malloc(n);
    if (p != NULL) memcpy(p, s, n);
    return p;
}

static void jit_rebuild_active_passes(void) {
    uint32_t n = 0U;
    for (uint32_t i = 0U; i < g_jit_pass_count; ++i) {
        if (!g_jit_pass_slots[i].enabled || g_jit_pass_slots[i].desc.run == NULL) continue;
        g_jit_active_passes[n].req_tb_traits   = g_jit_pass_slots[i].desc.req_tb_traits;
        g_jit_active_passes[n].req_target_caps = g_jit_pass_slots[i].desc.req_target_caps;
        g_jit_active_passes[n].run             = g_jit_pass_slots[i].desc.run;
        g_jit_active_passes[n].user            = g_jit_pass_slots[i].desc.user;
        g_jit_active_passes[n].slot_idx        = i;
        n++;
    }
    g_jit_active_pass_count = n;
    g_jit_passes_default_fastpath = (!g_jit_custom_pass_registered && g_jit_pass_count == 10U && n == 10U);
}

static void jit_insert_pass_internal(const aerovm_jit_opt_pass_t *pass, bool copy_strings) {
    if (pass == NULL || pass->name == NULL || pass->run == NULL) return;
    if (copy_strings) g_jit_custom_pass_registered = true;
    /* Update existing pass if same name is re-registered */
    for (uint32_t i = 0U; i < g_jit_pass_count; ++i) {
        if (jit_streq_ci(g_jit_pass_slots[i].desc.name, pass->name)) {
            g_jit_pass_slots[i].desc.phase_order     = pass->phase_order;
            g_jit_pass_slots[i].desc.req_tb_traits   = pass->req_tb_traits;
            g_jit_pass_slots[i].desc.req_target_caps = pass->req_target_caps;
            g_jit_pass_slots[i].desc.run             = pass->run;
            g_jit_pass_slots[i].desc.user            = pass->user;
            return;
        }
    }
    if (g_jit_pass_count >= AEROVM_MAX_JIT_OPT_PASSES) return;

    uint32_t pos = g_jit_pass_count;
    while (pos > 0U && g_jit_pass_slots[pos - 1U].desc.phase_order > pass->phase_order) {
        g_jit_pass_slots[pos] = g_jit_pass_slots[pos - 1U];
        pos--;
    }
    jit_pass_slot_t *slot = &g_jit_pass_slots[pos];
    memset(slot, 0, sizeof(*slot));
    slot->desc = *pass;
    if (copy_strings) {
        slot->owned_name = jit_strdup_local(pass->name);
        slot->owned_desc = jit_strdup_local(pass->description != NULL ? pass->description : "");
        slot->desc.name = slot->owned_name;
        slot->desc.description = slot->owned_desc;
    }
    slot->enabled = true;
    g_jit_pass_count++;
}

static inline void jit_ensure_builtin_passes(void) {
    if (JIT_LIKELY(g_jit_passes_initialized)) return;
    static const aerovm_jit_opt_pass_t k_builtins[] = {
        {
            "s32-domain",
            "Forward sign-extended 32-bit value domain tracking across RV64 operations",
            100U,
            AEROVM_JIT_TRAIT_LAZY_S32,
            0ULL,
            jit_pass_run_s32_domain,
            NULL
        },
        {
            "upper32-elision",
            "Backward 32-bit liveness & redundant sign-extension elision (MOVSXD / SXTW)",
            110U,
            0ULL, /* gated dynamically on LAZY_S32 | WORD_PROD */
            0ULL,
            jit_pass_run_upper32_elision,
            NULL
        },
        {
            "fuse-rotate",
            "Windowed non-adjacent SLLI+SRLI+OR/ADD/XOR -> native ROR64/ROR32 super-op",
            200U,
            AEROVM_JIT_TRAIT_IMM_SHIFT2 | AEROVM_JIT_TRAIT_LEN_GE_3,
            AEROVM_JIT_CAP_ROR,
            jit_pass_run_fuse_rotate,
            NULL
        },
        {
            "fuse-not-logic",
            "Windowed XORI -1 + AND/OR/XOR -> BMI1 ANDN / AArch64 BIC/ORN/EON super-op",
            210U,
            AEROVM_JIT_TRAIT_NOT_IMM | AEROVM_JIT_TRAIT_LEN_GE_2,
            AEROVM_JIT_CAP_NOT_COMBINE,
            jit_pass_run_fuse_not_logic,
            NULL
        },
        {
            "fuse-scaled-addr",
            "SLLI32+SRLI / ZEXT.W / BSTRPICK.D + ADD/SHnADD/ALSL.D -> scaled UXTW address",
            220U,
            AEROVM_JIT_TRAIT_SCALED_ADDR,
            AEROVM_JIT_CAP_ADDR_ZEXT,
            jit_pass_run_fuse_scaled_addr,
            NULL
        },
        {
            "fuse-bitfield",
            "Right-shift + ANDI (2^w - 1) -> single-instruction UBFX / SHR+AND32 super-op",
            230U,
            AEROVM_JIT_TRAIT_IMM_SHIFT1 | AEROVM_JIT_TRAIT_LEN_GE_2,
            AEROVM_JIT_CAP_BITFIELD_EXT,
            jit_pass_run_fuse_bitfield,
            NULL
        },
        {
            "fuse-width-ext",
            "SLLI(k) + SRLI/SRAI(k) -> single-instruction MOVZX/MOVSX / UBFX/SBFX super-op",
            240U,
            AEROVM_JIT_TRAIT_IMM_SHIFT2 | AEROVM_JIT_TRAIT_LEN_GE_2,
            AEROVM_JIT_CAP_WIDTH_EXT,
            jit_pass_run_fuse_width_ext,
            NULL
        },
        {
            "fuse-int-madd",
            "MUL/MULW + ADD/ADDW -> AArch64 4-operand integer MADD super-op",
            250U,
            AEROVM_JIT_TRAIT_MUL | AEROVM_JIT_TRAIT_LEN_GE_2,
            AEROVM_JIT_CAP_INT_MADD,
            jit_pass_run_fuse_int_madd,
            NULL
        },
        {
            "coalesce-load-burst",
            "Contiguous same-base integer load SoftMMU page-check coalescing",
            300U,
            AEROVM_JIT_TRAIT_MULTI_LOAD | AEROVM_JIT_TRAIT_LEN_GE_2,
            AEROVM_JIT_CAP_LOAD_BURST,
            jit_pass_run_load_burst,
            NULL
        },
        {
            "coalesce-store-burst",
            "Contiguous same-base integer store SoftMMU & SIMD zero-store coalescing",
            310U,
            AEROVM_JIT_TRAIT_MULTI_STORE | AEROVM_JIT_TRAIT_LEN_GE_2,
            AEROVM_JIT_CAP_STORE_BURST,
            jit_pass_run_store_burst,
            NULL
        },
    };
    g_jit_passes_initialized = true;
    for (size_t i = 0U; i < sizeof(k_builtins) / sizeof(k_builtins[0]); ++i) {
        jit_insert_pass_internal(&k_builtins[i], false);
    }
    jit_rebuild_active_passes();
}

/* Single-pass fallback trait scanner (only used if caller did not precompute
 * `tb_traits` inline during Pass-1 GPR/FPR scoring). */
static inline uint64_t jit_scan_tb_traits_fallback(const jit_insn_t *insns,
                                                   uint32_t count,
                                                   bool is_self_loop,
                                                   uint32_t *out_load_clobber_mask) {
    uint64_t traits = 0ULL;
    uint32_t clobber = 0U;
    uint32_t n_imm_shifts = 0U;
    uint32_t n_loads = 0U;
    uint32_t n_stores = 0U;
    uint32_t n_alu_imm = 0U;
    bool has_zext_w = false;

    if (is_self_loop) traits |= AEROVM_JIT_TRAIT_SELF_LOOP;
    if (count >= 2U)  traits |= AEROVM_JIT_TRAIT_LEN_GE_2;
    if (count >= 3U)  traits |= AEROVM_JIT_TRAIT_LEN_GE_3;

    for (uint32_t k = 0U; k < count; ++k) {
        const jit_insn_t *in = &insns[k];
        uint8_t op = in->opcode;
        if (op == 0x03U) {
            n_loads++;
            if (in->rd != 0U) clobber |= (1U << in->rd);
        } else if (op == 0x23U) {
            n_stores++;
        } else if (op == 0x13U) {
            if (in->f3 == 1U || in->f3 == 5U) {
                n_imm_shifts++;
            } else {
                if (in->f3 == 0U || in->f3 == 4U || in->f3 == 6U || in->f3 == 7U) {
                    n_alu_imm++;
                }
                if (in->f3 == 4U && (in->insn >> 20) == 0xFFFU) {
                    traits |= AEROVM_JIT_TRAIT_NOT_IMM;
                }
            }
        } else if (op == 0x1BU) {
            traits |= AEROVM_JIT_TRAIT_WORD_PROD;
            if (in->f3 == 1U || in->f3 == 5U) {
                n_imm_shifts++;
            } else if (in->f3 == 0U) {
                n_alu_imm++;
            }
        } else if (op == 0x3BU) {
            traits |= AEROVM_JIT_TRAIT_WORD_PROD;
            if (in->f7 == 0x01U && in->f3 == 0U) traits |= AEROVM_JIT_TRAIT_MUL;
            else if (in->f7 == 0x04U && in->f3 == 0U && in->rs2 == 0U && in->jal_link_off == 0U) has_zext_w = true;
        } else if (op == 0x33U) {
            if (in->f7 == 0x01U && in->f3 == 0U) traits |= AEROVM_JIT_TRAIT_MUL;
        } else if (op == 0x37U) {
            traits |= AEROVM_JIT_TRAIT_WORD_PROD;
        } else if (op == 0x0BU || op == 0x2BU || op == 0x5BU || op == 0x7BU) {
            traits |= AEROVM_JIT_TRAIT_CUSTOM_OP;
        }
    }
    if (n_imm_shifts >= 1U) traits |= AEROVM_JIT_TRAIT_IMM_SHIFT1;
    if (n_imm_shifts >= 2U) traits |= AEROVM_JIT_TRAIT_IMM_SHIFT2;
    if ((n_imm_shifts >= 2U && count >= 3U) || (has_zext_w && count >= 2U)) traits |= AEROVM_JIT_TRAIT_SCALED_ADDR;
    if (n_loads >= 2U)      traits |= AEROVM_JIT_TRAIT_MULTI_LOAD;
    if (n_stores >= 2U)     traits |= AEROVM_JIT_TRAIT_MULTI_STORE;
    if (n_alu_imm >= 2U)    traits |= AEROVM_JIT_TRAIT_ALU_IMM2;
    if (out_load_clobber_mask != NULL) *out_load_clobber_mask = clobber;
    return traits;
}

static const uint8_t                  k_jit_zero_u8[AEROVM_JIT_IR_MAX_INSNS];
static const aerovm_jit_load_burst_t k_jit_zero_burst[AEROVM_JIT_IR_MAX_INSNS];

static inline void jit_run_opt_pipeline(const jit_insn_t *insns, uint32_t count,
                                        const jit_target_caps_t *caps,
                                        bool lazy_s32, bool tier0,
                                        uint64_t precomputed_traits,
                                        uint32_t precomputed_clobber,
                                        bool traits_valid,
                                        jit_opt_plan_t *plan) {
    jit_ensure_builtin_passes();

    uint64_t traits;
    uint32_t clobber;
    if (JIT_LIKELY(traits_valid)) {
        traits = precomputed_traits;
        clobber = precomputed_clobber;
    } else {
        traits = jit_scan_tb_traits_fallback(insns, count, false, &clobber);
    }
    if (lazy_s32) {
        traits |= AEROVM_JIT_TRAIT_LAZY_S32;
    } else {
        traits &= ~AEROVM_JIT_TRAIT_LAZY_S32;
    }

    plan->load_clobber_mask = clobber;
    plan->tb_traits         = traits;
    plan->has_s32           = false;
    plan->has_omit_ext      = false;
    plan->has_state         = false;
    plan->has_any_superop   = false;
    plan->has_burst         = false;

    if (tier0 || count == 0U) {
        return;
    }

    aerovm_jit_opt_ctx_t ctx;
    ctx.insns     = insns;
    ctx.count     = count;
    ctx.tb_traits = traits;
    ctx.caps      = caps;
    ctx.lazy_s32  = lazy_s32;
    ctx.plan      = plan;

    const uint64_t cap_mask = caps->cap_mask;

    /* Devirtualized zero-overhead fast-path when the default 9-pass pipeline is
     * unmodified: every pass stays modular in its own file, constant-folds on
     * host `cap_mask` & `lazy_s32`, and records exact telemetry with 0 indirect calls! */
    if (JIT_LIKELY(g_jit_passes_default_fastpath)) {
        if (lazy_s32) {
            uint32_t h = jit_pass_run_s32_domain(&ctx, NULL);
            g_jit_pass_slots[0].invocations++;
            g_jit_pass_slots[0].hits += (uint64_t)h;
        }
        if ((traits & (AEROVM_JIT_TRAIT_LAZY_S32 | AEROVM_JIT_TRAIT_WORD_PROD)) != 0ULL) {
            uint32_t h = jit_pass_run_upper32_elision(&ctx, NULL);
            g_jit_pass_slots[1].invocations++;
            g_jit_pass_slots[1].hits += (uint64_t)h;
        }
        if (((cap_mask & AEROVM_JIT_CAP_ROR) != 0ULL) &&
            ((traits & (AEROVM_JIT_TRAIT_IMM_SHIFT2 | AEROVM_JIT_TRAIT_LEN_GE_3)) ==
             (AEROVM_JIT_TRAIT_IMM_SHIFT2 | AEROVM_JIT_TRAIT_LEN_GE_3))) {
            uint32_t h = jit_pass_run_fuse_rotate(&ctx, NULL);
            g_jit_pass_slots[2].invocations++;
            g_jit_pass_slots[2].hits += (uint64_t)h;
        }
        if (((cap_mask & AEROVM_JIT_CAP_NOT_COMBINE) != 0ULL) &&
            ((traits & (AEROVM_JIT_TRAIT_NOT_IMM | AEROVM_JIT_TRAIT_LEN_GE_2)) ==
             (AEROVM_JIT_TRAIT_NOT_IMM | AEROVM_JIT_TRAIT_LEN_GE_2))) {
            uint32_t h = jit_pass_run_fuse_not_logic(&ctx, NULL);
            g_jit_pass_slots[3].invocations++;
            g_jit_pass_slots[3].hits += (uint64_t)h;
        }
        if (((cap_mask & AEROVM_JIT_CAP_ADDR_ZEXT) != 0ULL) &&
            ((traits & AEROVM_JIT_TRAIT_SCALED_ADDR) != 0ULL)) {
            uint32_t h = jit_pass_run_fuse_scaled_addr(&ctx, NULL);
            g_jit_pass_slots[4].invocations++;
            g_jit_pass_slots[4].hits += (uint64_t)h;
        }
        if (((cap_mask & AEROVM_JIT_CAP_BITFIELD_EXT) != 0ULL) &&
            ((traits & (AEROVM_JIT_TRAIT_IMM_SHIFT1 | AEROVM_JIT_TRAIT_LEN_GE_2)) ==
             (AEROVM_JIT_TRAIT_IMM_SHIFT1 | AEROVM_JIT_TRAIT_LEN_GE_2))) {
            uint32_t h = jit_pass_run_fuse_bitfield(&ctx, NULL);
            g_jit_pass_slots[5].invocations++;
            g_jit_pass_slots[5].hits += (uint64_t)h;
        }
        if (((cap_mask & AEROVM_JIT_CAP_WIDTH_EXT) != 0ULL) &&
            ((traits & (AEROVM_JIT_TRAIT_IMM_SHIFT2 | AEROVM_JIT_TRAIT_LEN_GE_2)) ==
             (AEROVM_JIT_TRAIT_IMM_SHIFT2 | AEROVM_JIT_TRAIT_LEN_GE_2))) {
            uint32_t h = jit_pass_run_fuse_width_ext(&ctx, NULL);
            g_jit_pass_slots[6].invocations++;
            g_jit_pass_slots[6].hits += (uint64_t)h;
        }
        if (((cap_mask & AEROVM_JIT_CAP_INT_MADD) != 0ULL) &&
            ((traits & (AEROVM_JIT_TRAIT_MUL | AEROVM_JIT_TRAIT_LEN_GE_2)) ==
             (AEROVM_JIT_TRAIT_MUL | AEROVM_JIT_TRAIT_LEN_GE_2))) {
            uint32_t h = jit_pass_run_fuse_int_madd(&ctx, NULL);
            g_jit_pass_slots[7].invocations++;
            g_jit_pass_slots[7].hits += (uint64_t)h;
        }
        if (((cap_mask & AEROVM_JIT_CAP_LOAD_BURST) != 0ULL) &&
            ((traits & (AEROVM_JIT_TRAIT_MULTI_LOAD | AEROVM_JIT_TRAIT_LEN_GE_2)) ==
             (AEROVM_JIT_TRAIT_MULTI_LOAD | AEROVM_JIT_TRAIT_LEN_GE_2))) {
            uint32_t h = jit_pass_run_load_burst(&ctx, NULL);
            g_jit_pass_slots[8].invocations++;
            g_jit_pass_slots[8].hits += (uint64_t)h;
        }
        if (((cap_mask & AEROVM_JIT_CAP_STORE_BURST) != 0ULL) &&
            ((traits & (AEROVM_JIT_TRAIT_MULTI_STORE | AEROVM_JIT_TRAIT_LEN_GE_2)) ==
             (AEROVM_JIT_TRAIT_MULTI_STORE | AEROVM_JIT_TRAIT_LEN_GE_2))) {
            uint32_t h = jit_pass_run_store_burst(&ctx, NULL);
            g_jit_pass_slots[9].invocations++;
            g_jit_pass_slots[9].hits += (uint64_t)h;
        }
        return;
    }

    const uint32_t npasses = g_jit_active_pass_count;
    for (uint32_t p = 0U; p < npasses; ++p) {
        const jit_active_pass_t *ap = &g_jit_active_passes[p];
        if ((traits & ap->req_tb_traits) != ap->req_tb_traits) continue;
        if ((cap_mask & ap->req_target_caps) != ap->req_target_caps) continue;
        if (ap->run == jit_pass_run_upper32_elision &&
            (traits & (AEROVM_JIT_TRAIT_LAZY_S32 | AEROVM_JIT_TRAIT_WORD_PROD)) == 0ULL) {
            continue;
        }
        uint32_t h = ap->run(&ctx, ap->user);
        jit_pass_slot_t *slot = &g_jit_pass_slots[ap->slot_idx];
        slot->invocations++;
        slot->hits += (uint64_t)h;
    }
}

/* Legacy convenience wrapper when precomputed Pass-1 traits are not supplied. */
static inline void jit_build_opt_plan(const jit_insn_t *insns, unsigned count,
                                      const jit_target_caps_t *caps,
                                      bool lazy_traps, bool tier0,
                                      jit_opt_plan_t *plan) {
    jit_run_opt_pipeline(insns, (uint32_t)count, caps, lazy_traps, tier0,
                         0ULL, 0U, false, plan);
}

#endif /* AEROVM_JIT_PASS_MANAGER_H */
