#ifndef OCRISCV_CORE_ISA_PROFILES_H
#define OCRISCV_CORE_ISA_PROFILES_H

/* ============================================================================
 * Configurable RISC-V ISA Extensions, CPU Core Profiles & ISA String Codec
 * Freestanding-compatible (uses only <stdint.h>, <stddef.h>, <stdbool.h>, <string.h>).
 * ========================================================================== */

static const ocriscv_cpu_profile_t k_ocriscv_cpu_profiles[] = {
    {
        "rv64gcv",
        "Default RV64IMAFDCV + Zba/Zbb/Zbs/Zicboz/Zicond core with Sv39 MMU (VLEN=128)",
        {
            .ext_mask = OCRISCV_EXT_RV64GCV_DEFAULT,
            .priv_mask = OCRISCV_PRIV_MSU,
            .mmu_modes = OCRISCV_MMU_BARE | OCRISCV_MMU_SV39,
            .vlen_bits = 128U,
            .cbom_bytes = 64U,
            .mvendorid = 0ULL,
            .marchid = 0x4F435256ULL,
            .mimpid = 0x00010000ULL,
        },
    },
    {
        "max",
        "Maximum-capability RV64GCV + Zba/Zbb/Zbs/Zicboz/Zicond/Sstc core with Sv39/Sv48/Sv57 MMU",
        {
            .ext_mask = OCRISCV_EXT_MAX,
            .priv_mask = OCRISCV_PRIV_MSU,
            .mmu_modes = OCRISCV_MMU_BARE | OCRISCV_MMU_SV39 | OCRISCV_MMU_SV48 | OCRISCV_MMU_SV57,
            .vlen_bits = 128U,
            .cbom_bytes = 64U,
            .mvendorid = 0ULL,
            .marchid = 0x4F435256ULL,
            .mimpid = 0x00020000ULL,
        },
    },
    {
        "sifive-u74",
        "SiFive U74 application core (RV64GC + Zba/Zbb, Sv39 MMU, no RVV)",
        {
            .ext_mask = OCRISCV_EXT_G | OCRISCV_EXT_C | OCRISCV_EXT_ZBA | OCRISCV_EXT_ZBB,
            .priv_mask = OCRISCV_PRIV_MSU,
            .mmu_modes = OCRISCV_MMU_BARE | OCRISCV_MMU_SV39,
            .vlen_bits = 0U,
            .cbom_bytes = 0U,
            .mvendorid = 0x489ULL,
            .marchid = 0x8000000000000007ULL,
            .mimpid = 0x20191004ULL,
        },
    },
    {
        "thead-c906",
        "T-Head XuanTie C906 scalar Linux core (RV64GC, Sv39 MMU, XThead CSRs)",
        {
            .ext_mask = OCRISCV_EXT_G | OCRISCV_EXT_C | OCRISCV_EXT_XTHEAD,
            .priv_mask = OCRISCV_PRIV_MSU,
            .mmu_modes = OCRISCV_MMU_BARE | OCRISCV_MMU_SV39,
            .vlen_bits = 0U,
            .cbom_bytes = 64U,
            .mvendorid = 0x5B7ULL,
            .marchid = 0ULL,
            .mimpid = 0ULL,
        },
    },
    {
        "thead-c910",
        "T-Head XuanTie C910 superscalar core (RV64GCV + Zba/Zbb/Zbs/Zicboz, Sv39/Sv48 MMU, XThead CSRs)",
        {
            .ext_mask = OCRISCV_EXT_G | OCRISCV_EXT_C | OCRISCV_EXT_V |
                        OCRISCV_EXT_ZBA | OCRISCV_EXT_ZBB | OCRISCV_EXT_ZBS |
                        OCRISCV_EXT_ZICBOZ | OCRISCV_EXT_XTHEAD,
            .priv_mask = OCRISCV_PRIV_MSU,
            .mmu_modes = OCRISCV_MMU_BARE | OCRISCV_MMU_SV39 | OCRISCV_MMU_SV48,
            .vlen_bits = 128U,
            .cbom_bytes = 64U,
            .mvendorid = 0x5B7ULL,
            .marchid = 0ULL,
            .mimpid = 0x00091000ULL,
        },
    },
    {
        "rv64imac",
        "Integer embedded Linux/RTOS core (RV64IMAC, Sv39 MMU, no FPU/Vector)",
        {
            .ext_mask = OCRISCV_EXT_I | OCRISCV_EXT_M | OCRISCV_EXT_A | OCRISCV_EXT_C |
                        OCRISCV_EXT_ZICSR | OCRISCV_EXT_ZIFENCEI,
            .priv_mask = OCRISCV_PRIV_MSU,
            .mmu_modes = OCRISCV_MMU_BARE | OCRISCV_MMU_SV39,
            .vlen_bits = 0U,
            .cbom_bytes = 0U,
            .mvendorid = 0ULL,
            .marchid = 0x4F435256ULL,
            .mimpid = 0x00010000ULL,
        },
    },
    {
        "mcu-m",
        "Bare-metal M-mode microcontroller core (RV64IMC, Bare physical addressing only, no S-mode/MMU)",
        {
            .ext_mask = OCRISCV_EXT_I | OCRISCV_EXT_M | OCRISCV_EXT_C |
                        OCRISCV_EXT_ZICSR | OCRISCV_EXT_ZIFENCEI,
            .priv_mask = OCRISCV_PRIV_M | OCRISCV_PRIV_U,
            .mmu_modes = OCRISCV_MMU_BARE,
            .vlen_bits = 0U,
            .cbom_bytes = 0U,
            .mvendorid = 0ULL,
            .marchid = 0x4F434D43ULL,
            .mimpid = 0x00010000ULL,
        },
    },
};

static inline char isa_ascii_lower(char c) {
    return (c >= 'A' && c <= 'Z') ? (char)(c + ('a' - 'A')) : c;
}

static bool isa_streq_nocase(const char *a, const char *b) {
    if (a == NULL || b == NULL) return false;
    while (*a != '\0' && *b != '\0') {
        if (isa_ascii_lower(*a) != isa_ascii_lower(*b)) return false;
        a++;
        b++;
    }
    return *a == '\0' && *b == '\0';
}

static bool isa_tok_eq(const char *s, size_t len, const char *lit) {
    size_t l = strlen(lit);
    if (len != l) return false;
    for (size_t i = 0U; i < len; ++i) {
        if (isa_ascii_lower(s[i]) != isa_ascii_lower(lit[i])) return false;
    }
    return true;
}

static void rv64_normalize_isa_config(ocriscv_isa_config_t *cfg) {
    if (cfg == NULL) return;
    cfg->ext_mask |= OCRISCV_EXT_I;
    /* D requires F; V floating-point vector ops depend on F when F is enabled, VLEN=128 when V on */
    if ((cfg->ext_mask & OCRISCV_EXT_D) != 0ULL) {
        cfg->ext_mask |= OCRISCV_EXT_F;
    }
    if ((cfg->ext_mask & (OCRISCV_EXT_F | OCRISCV_EXT_D | OCRISCV_EXT_V)) != 0ULL) {
        cfg->ext_mask |= OCRISCV_EXT_ZICSR;
    }
    if ((cfg->ext_mask & OCRISCV_EXT_V) != 0ULL) {
        if (cfg->vlen_bits == 0U) cfg->vlen_bits = 128U;
    } else {
        cfg->vlen_bits = 0U;
    }
    if ((cfg->ext_mask & OCRISCV_EXT_ZICBOZ) != 0ULL) {
        if (cfg->cbom_bytes == 0U) cfg->cbom_bytes = 64U;
    } else {
        cfg->cbom_bytes = 0U;
    }
    cfg->priv_mask |= OCRISCV_PRIV_M;
    if ((cfg->priv_mask & OCRISCV_PRIV_S) == 0U) {
        cfg->mmu_modes = OCRISCV_MMU_BARE;
        cfg->ext_mask &= ~OCRISCV_EXT_SSTC;
    } else if (cfg->mmu_modes == 0U) {
        cfg->mmu_modes = OCRISCV_MMU_BARE | OCRISCV_MMU_SV39;
    } else {
        cfg->mmu_modes |= OCRISCV_MMU_BARE;
    }
}

static uint64_t rv64_compute_misa(const ocriscv_isa_config_t *cfg) {
    uint64_t m = (2ULL << 62) | (1ULL << 8); /* RV64I */
    uint64_t e = cfg->ext_mask;
    if (e & OCRISCV_EXT_A) m |= (1ULL << 0);
    if (e & OCRISCV_EXT_C) m |= (1ULL << 2);
    if (e & OCRISCV_EXT_D) m |= (1ULL << 3);
    if (e & OCRISCV_EXT_F) m |= (1ULL << 5);
    if (e & OCRISCV_EXT_M) m |= (1ULL << 12);
    if (cfg->priv_mask & OCRISCV_PRIV_S) m |= (1ULL << 18);
    if (cfg->priv_mask & OCRISCV_PRIV_U) m |= (1ULL << 20);
    if (e & OCRISCV_EXT_V) m |= (1ULL << 21);
    return m;
}

#define OCRISCV_MAX_DYN_CPU_PROFILES 32U
static ocriscv_cpu_profile_t g_dyn_cpu_profiles[OCRISCV_MAX_DYN_CPU_PROFILES];
static char g_dyn_cpu_names[OCRISCV_MAX_DYN_CPU_PROFILES][64];
static char g_dyn_cpu_descs[OCRISCV_MAX_DYN_CPU_PROFILES][192];
static size_t g_dyn_cpu_count = 0U;
static volatile int g_dyn_cpu_lock = 0;

static void isa_copy_trunc(char *dst, size_t cap, const char *src) {
    if (cap == 0U) return;
    size_t i = 0U;
    if (src != NULL) {
        while (src[i] != '\0' && i + 1U < cap) {
            dst[i] = src[i];
            i++;
        }
    }
    dst[i] = '\0';
}

bool ocriscv_register_cpu_profile(const ocriscv_cpu_profile_t *profile) {
    if (profile == NULL || profile->name == NULL || profile->name[0] == '\0') return false;
    while (__atomic_exchange_n(&g_dyn_cpu_lock, 1, __ATOMIC_ACQUIRE) != 0) {}
    ocriscv_isa_config_t norm = profile->isa;
    rv64_normalize_isa_config(&norm);
    for (size_t i = 0U; i < g_dyn_cpu_count; ++i) {
        if (isa_streq_nocase(g_dyn_cpu_profiles[i].name, profile->name)) {
            isa_copy_trunc(g_dyn_cpu_descs[i], sizeof(g_dyn_cpu_descs[i]),
                           profile->description ? profile->description : "Plugin CPU profile");
            g_dyn_cpu_profiles[i].isa = norm;
            __atomic_store_n(&g_dyn_cpu_lock, 0, __ATOMIC_RELEASE);
            return true;
        }
    }
    if (g_dyn_cpu_count >= OCRISCV_MAX_DYN_CPU_PROFILES) {
        __atomic_store_n(&g_dyn_cpu_lock, 0, __ATOMIC_RELEASE);
        return false;
    }
    size_t idx = g_dyn_cpu_count;
    isa_copy_trunc(g_dyn_cpu_names[idx], sizeof(g_dyn_cpu_names[idx]), profile->name);
    isa_copy_trunc(g_dyn_cpu_descs[idx], sizeof(g_dyn_cpu_descs[idx]),
                   profile->description ? profile->description : "Plugin CPU profile");
    g_dyn_cpu_profiles[idx].name = g_dyn_cpu_names[idx];
    g_dyn_cpu_profiles[idx].description = g_dyn_cpu_descs[idx];
    g_dyn_cpu_profiles[idx].isa = norm;
    g_dyn_cpu_count = idx + 1U;
    __atomic_store_n(&g_dyn_cpu_lock, 0, __ATOMIC_RELEASE);
    return true;
}

size_t ocriscv_cpu_profile_count(void) {
    return (sizeof(k_ocriscv_cpu_profiles) / sizeof(k_ocriscv_cpu_profiles[0])) + g_dyn_cpu_count;
}

const ocriscv_cpu_profile_t *ocriscv_cpu_profile_at(size_t index) {
    const size_t bn = sizeof(k_ocriscv_cpu_profiles) / sizeof(k_ocriscv_cpu_profiles[0]);
    if (index < bn) return &k_ocriscv_cpu_profiles[index];
    size_t di = index - bn;
    return (di < g_dyn_cpu_count) ? &g_dyn_cpu_profiles[di] : NULL;
}

const ocriscv_cpu_profile_t *ocriscv_find_cpu_profile(const char *name) {
    if (name == NULL || name[0] == '\0') return NULL;
    if (isa_streq_nocase(name, "default") || isa_streq_nocase(name, "generic")) {
        return &k_ocriscv_cpu_profiles[0];
    }
    /* Dynamic/plugin profiles take precedence so external plugins can override built-ins */
    for (size_t i = g_dyn_cpu_count; i > 0U; --i) {
        if (isa_streq_nocase(name, g_dyn_cpu_profiles[i - 1U].name)) {
            return &g_dyn_cpu_profiles[i - 1U];
        }
    }
    const size_t bn = sizeof(k_ocriscv_cpu_profiles) / sizeof(k_ocriscv_cpu_profiles[0]);
    for (size_t i = 0U; i < bn; ++i) {
        if (isa_streq_nocase(name, k_ocriscv_cpu_profiles[i].name)) {
            return &k_ocriscv_cpu_profiles[i];
        }
    }
    return NULL;
}

static bool isa_apply_token(ocriscv_isa_config_t *cfg, const char *tok, size_t len, bool enable) {
    uint64_t flag = 0ULL;
    uint32_t mmu = 0U;
    if (isa_tok_eq(tok, len, "i")) flag = OCRISCV_EXT_I;
    else if (isa_tok_eq(tok, len, "m")) flag = OCRISCV_EXT_M;
    else if (isa_tok_eq(tok, len, "a")) flag = OCRISCV_EXT_A;
    else if (isa_tok_eq(tok, len, "f")) flag = OCRISCV_EXT_F;
    else if (isa_tok_eq(tok, len, "d")) flag = OCRISCV_EXT_D;
    else if (isa_tok_eq(tok, len, "c")) flag = OCRISCV_EXT_C;
    else if (isa_tok_eq(tok, len, "v")) flag = OCRISCV_EXT_V;
    else if (isa_tok_eq(tok, len, "g")) flag = OCRISCV_EXT_G;
    else if (isa_tok_eq(tok, len, "zicsr")) flag = OCRISCV_EXT_ZICSR;
    else if (isa_tok_eq(tok, len, "zifencei")) flag = OCRISCV_EXT_ZIFENCEI;
    else if (isa_tok_eq(tok, len, "zba")) flag = OCRISCV_EXT_ZBA;
    else if (isa_tok_eq(tok, len, "zbb")) flag = OCRISCV_EXT_ZBB;
    else if (isa_tok_eq(tok, len, "zbs")) flag = OCRISCV_EXT_ZBS;
    else if (isa_tok_eq(tok, len, "zicboz")) flag = OCRISCV_EXT_ZICBOZ;
    else if (isa_tok_eq(tok, len, "zicond")) flag = OCRISCV_EXT_ZICOND;
    else if (isa_tok_eq(tok, len, "sstc")) flag = OCRISCV_EXT_SSTC;
    else if (isa_tok_eq(tok, len, "svinval")) flag = OCRISCV_EXT_SVINVAL;
    else if (isa_tok_eq(tok, len, "xthead")) flag = OCRISCV_EXT_XTHEAD;
    else if (isa_tok_eq(tok, len, "zihintpause") || isa_tok_eq(tok, len, "zihintntl")) return true;
    else if (isa_tok_eq(tok, len, "zicntr") || isa_tok_eq(tok, len, "zihpm")) {
        if (enable) cfg->ext_mask |= OCRISCV_EXT_ZICSR;
        return true;
    }
    else if (isa_tok_eq(tok, len, "sv39")) mmu = OCRISCV_MMU_SV39;
    else if (isa_tok_eq(tok, len, "sv48")) mmu = OCRISCV_MMU_SV48 | OCRISCV_MMU_SV39;
    else if (isa_tok_eq(tok, len, "sv57")) mmu = OCRISCV_MMU_SV57 | OCRISCV_MMU_SV48 | OCRISCV_MMU_SV39;
    else if (isa_tok_eq(tok, len, "nommu") || isa_tok_eq(tok, len, "bare")) {
        if (enable) cfg->mmu_modes = OCRISCV_MMU_BARE;
        return true;
    } else if (isa_tok_eq(tok, len, "s")) {
        if (enable) cfg->priv_mask |= OCRISCV_PRIV_S;
        else cfg->priv_mask &= ~OCRISCV_PRIV_S;
        return true;
    } else {
        return false;
    }

    if (flag != 0ULL) {
        if (enable) {
            cfg->ext_mask |= flag;
        } else {
            cfg->ext_mask &= ~flag;
            if ((flag & OCRISCV_EXT_F) != 0ULL) cfg->ext_mask &= ~OCRISCV_EXT_D;
        }
    }
    if (mmu != 0U) {
        if (enable) {
            cfg->priv_mask |= OCRISCV_PRIV_S;
            cfg->mmu_modes |= OCRISCV_MMU_BARE | mmu;
        } else {
            if (isa_tok_eq(tok, len, "sv57")) cfg->mmu_modes &= ~OCRISCV_MMU_SV57;
            else if (isa_tok_eq(tok, len, "sv48")) cfg->mmu_modes &= ~(OCRISCV_MMU_SV48 | OCRISCV_MMU_SV57);
            else cfg->mmu_modes = OCRISCV_MMU_BARE;
        }
    }
    return true;
}

bool ocriscv_parse_isa_string(const char *isa_str, ocriscv_isa_config_t *io_cfg) {
    if (isa_str == NULL || io_cfg == NULL || isa_str[0] == '\0') return false;
    ocriscv_isa_config_t tmp = *io_cfg;
    const char *p = isa_str;

    /* Mode A: Full ISA string starting with "rv64" (e.g. "rv64imafdcv_zba_zbb_zicond") */
    if (isa_ascii_lower(p[0]) == 'r' && isa_ascii_lower(p[1]) == 'v' &&
        p[2] == '6' && p[3] == '4') {
        p += 4;
        if (*p == '\0') return false;
        tmp.ext_mask = OCRISCV_EXT_I;
        if (tmp.priv_mask == 0U) tmp.priv_mask = OCRISCV_PRIV_MSU;
        if (tmp.mmu_modes == 0U) {
            tmp.mmu_modes = (tmp.priv_mask & OCRISCV_PRIV_S)
                                ? (OCRISCV_MMU_BARE | OCRISCV_MMU_SV39)
                                : OCRISCV_MMU_BARE;
        }
        bool any_base = false;
        while (*p != '\0' && *p != '_' && *p != ',' && *p != '+' && *p != '-') {
            char ch = isa_ascii_lower(*p++);
            any_base = true;
            switch (ch) {
                case 'i': tmp.ext_mask |= OCRISCV_EXT_I; break;
                case 'm': tmp.ext_mask |= OCRISCV_EXT_M; break;
                case 'a': tmp.ext_mask |= OCRISCV_EXT_A; break;
                case 'f': tmp.ext_mask |= OCRISCV_EXT_F | OCRISCV_EXT_ZICSR; break;
                case 'd': tmp.ext_mask |= OCRISCV_EXT_F | OCRISCV_EXT_D | OCRISCV_EXT_ZICSR; break;
                case 'c': tmp.ext_mask |= OCRISCV_EXT_C; break;
                case 'v': tmp.ext_mask |= OCRISCV_EXT_V | OCRISCV_EXT_ZICSR; break;
                case 'g': tmp.ext_mask |= OCRISCV_EXT_G; break;
                default: return false;
            }
        }
        if (!any_base) return false;
        while (*p == '_') {
            p++;
            const char *start = p;
            while (*p != '\0' && *p != '_' && *p != ',' && *p != '+' && *p != '-') p++;
            if (p == start) return false;
            if (!isa_apply_token(&tmp, start, (size_t)(p - start), true)) return false;
        }
    }

    /* Mode B: Optional comma/plus/minus modifiers (e.g. "+zicond,-v,+sv48") */
    while (*p != '\0') {
        while (*p == ',' || *p == ' ') p++;
        if (*p == '\0') break;
        bool enable = true;
        if (*p == '+') { enable = true; p++; }
        else if (*p == '-') { enable = false; p++; }
        const char *start = p;
        while (*p != '\0' && *p != ',' && *p != '+' && *p != '-' && *p != ' ') p++;
        if (p == start) return false;
        if (!isa_apply_token(&tmp, start, (size_t)(p - start), enable)) return false;
    }

    rv64_normalize_isa_config(&tmp);
    *io_cfg = tmp;
    return true;
}

static void isa_buf_append(char *buf, size_t cap, size_t *pos, const char *s) {
    while (*s != '\0') {
        if (buf != NULL && *pos + 1U < cap) {
            buf[*pos] = *s;
        }
        (*pos)++;
        s++;
    }
    if (buf != NULL && cap > 0U) {
        size_t term = (*pos < cap) ? *pos : (cap - 1U);
        buf[term] = '\0';
    }
}

size_t ocriscv_format_isa_string(const ocriscv_isa_config_t *cfg, char *buf, size_t cap) {
    if (buf != NULL && cap > 0U) buf[0] = '\0';
    if (cfg == NULL) return 0U;
    uint64_t e = cfg->ext_mask;
    size_t pos = 0U;
    isa_buf_append(buf, cap, &pos, "rv64i");
    if (e & OCRISCV_EXT_M) isa_buf_append(buf, cap, &pos, "m");
    if (e & OCRISCV_EXT_A) isa_buf_append(buf, cap, &pos, "a");
    if (e & OCRISCV_EXT_F) isa_buf_append(buf, cap, &pos, "f");
    if (e & OCRISCV_EXT_D) isa_buf_append(buf, cap, &pos, "d");
    if (e & OCRISCV_EXT_C) isa_buf_append(buf, cap, &pos, "c");
    if (e & OCRISCV_EXT_V) isa_buf_append(buf, cap, &pos, "v");
    if (e & OCRISCV_EXT_ZICSR)    isa_buf_append(buf, cap, &pos, "_zicsr");
    if (e & OCRISCV_EXT_ZIFENCEI) isa_buf_append(buf, cap, &pos, "_zifencei");
    if (e & OCRISCV_EXT_ZBA)      isa_buf_append(buf, cap, &pos, "_zba");
    if (e & OCRISCV_EXT_ZBB)      isa_buf_append(buf, cap, &pos, "_zbb");
    if (e & OCRISCV_EXT_ZBS)      isa_buf_append(buf, cap, &pos, "_zbs");
    if (e & OCRISCV_EXT_ZICBOZ)   isa_buf_append(buf, cap, &pos, "_zicboz");
    if (e & OCRISCV_EXT_ZICOND)   isa_buf_append(buf, cap, &pos, "_zicond");
    if (e & OCRISCV_EXT_SSTC)     isa_buf_append(buf, cap, &pos, "_sstc");
    if (e & OCRISCV_EXT_SVINVAL)  isa_buf_append(buf, cap, &pos, "_svinval");
    return pos;
}

const char *ocriscv_format_mmu_type(uint32_t mmu_modes) {
    if (mmu_modes & OCRISCV_MMU_SV57) return "riscv,sv57";
    if (mmu_modes & OCRISCV_MMU_SV48) return "riscv,sv48";
    if (mmu_modes & OCRISCV_MMU_SV39) return "riscv,sv39";
    return "riscv,none";
}

#endif /* OCRISCV_CORE_ISA_PROFILES_H */
