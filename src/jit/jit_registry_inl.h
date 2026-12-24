/* Pluggable JIT core services ABI, optimization pass/idiom introspection & backend registry. */
/* ============================================================================
 * Pluggable JIT Core Services ABI, Pass/Idiom Introspection & Backend Registry
 * ========================================================================== */

static void jit_core_os_publish_code(void *jit_handle, uint32_t from_off, uint32_t to_off) {
    if (jit_handle == NULL) return;
    rv64_jit_os_publish_range((rv64_jit_state_t *)jit_handle, from_off, to_off);
}

static int jit_core_step_guest_insn(void *cpu_ctx, uint32_t insn, uint64_t pc, uint8_t len) {
    return rv64_jit_step_guest_insn((aerovm_cpu_t *)cpu_ctx, insn, pc, len);
}

static const aerovm_jit_core_abi_t k_aerovm_jit_core_abi = {
    .abi_version                 = AEROVM_PLUGIN_ABI_VERSION,
    .sizeof_cpu                  = (uint32_t)sizeof(aerovm_cpu_t),
    .off_regs                    = (uint32_t)offsetof(aerovm_cpu_t, regs),
    .off_fregs                   = (uint32_t)offsetof(aerovm_cpu_t, fregs),
    .off_vregs                   = (uint32_t)offsetof(aerovm_cpu_t, vregs),
    .off_pc                      = (uint32_t)offsetof(aerovm_cpu_t, pc),
    .off_cur_va_page             = (uint32_t)offsetof(aerovm_cpu_t, cur_va_page),
    .off_privilege               = (uint32_t)offsetof(aerovm_cpu_t, privilege),
    .off_mstatus                 = (uint32_t)offsetof(aerovm_cpu_t, mstatus),
    .off_satp                    = (uint32_t)offsetof(aerovm_cpu_t, satp),
    .off_async_exit_flags        = (uint32_t)offsetof(aerovm_cpu_t, async_exit_flags),
    .off_softmmu_r_active        = (uint32_t)offsetof(aerovm_cpu_t, softmmu_r_active),
    .off_softmmu_w_fast          = (uint32_t)offsetof(aerovm_cpu_t, softmmu_w_fast),
    .off_jit_l1_cache            = (uint32_t)offsetof(aerovm_cpu_t, jit_l1_cache),
    .off_jit_l1_tag              = (uint32_t)offsetof(aerovm_cpu_t, jit_l1_tag),
    .off_jit_icache              = (uint32_t)offsetof(aerovm_cpu_t, jit_icache),
    .off_jit_exit_code           = (uint32_t)offsetof(aerovm_cpu_t, jit_exit_code),
    .off_jit_need_interp         = (uint32_t)offsetof(aerovm_cpu_t, jit_need_interp),
    .off_jit_last_patch_off      = (uint32_t)offsetof(aerovm_cpu_t, jit_last_patch_off),
    .off_jit_last_patch_flags    = (uint32_t)offsetof(aerovm_cpu_t, jit_last_patch_flags),
    .off_jit_last_patch_pa_page  = (uint32_t)offsetof(aerovm_cpu_t, jit_last_patch_pa_page),
    .off_jit_last_patch_is_cross = (uint32_t)offsetof(aerovm_cpu_t, jit_last_patch_is_cross),
    .run_opt_passes              = jit_run_opt_pipeline,
    .match_idiom                 = jit_match_registered_idiom,
    .os_publish_code             = jit_core_os_publish_code,
    .step_guest_insn             = jit_core_step_guest_insn,
};

/* Compile-time hot-prefix layout invariants:
 *   - regs[0..15] MUST sit at [rbx + 0..120] so x86-64 JIT encodes 1-byte signed disp8!
 *   - Architectural PC/VA-page/privilege & MTTCG async flags MUST remain in the hot prefix.
 *   - Cold/optional state (TLB arrays, ISA profiles, SBI v3.0, LA64 bank) MUST append after JIT hot fields. */
_Static_assert(offsetof(aerovm_cpu_t, regs) == 0U,
               "aerovm_cpu_t::regs must stay at offset 0 for compact [rbx+disp8] JIT encoding");
_Static_assert(offsetof(aerovm_cpu_t, regs) + 15U * sizeof(uint64_t) <= 127U,
               "x0..x15 must fit within x86-64 signed 8-bit displacement [-128, +127]");
_Static_assert(offsetof(aerovm_cpu_t, fregs) == 256U,
               "aerovm_cpu_t::fregs hot offset drifted");
_Static_assert(offsetof(aerovm_cpu_t, pc) == 512U,
               "aerovm_cpu_t::pc hot offset drifted");
_Static_assert(offsetof(aerovm_cpu_t, cur_va_page) == 520U,
               "aerovm_cpu_t::cur_va_page hot offset drifted");
_Static_assert(offsetof(aerovm_cpu_t, async_exit_flags) < 640U,
               "aerovm_cpu_t::async_exit_flags drifted out of hot prefix cache lines");
_Static_assert(offsetof(aerovm_cpu_t, tlb) > offsetof(aerovm_cpu_t, jit_exit_code),
               "cold TLB array must remain after hot JIT dispatch fields");
_Static_assert(offsetof(aerovm_cpu_t, sbi) > offsetof(aerovm_cpu_t, jit_exit_code),
               "cold SBI state must remain at tail of aerovm_cpu_t");
_Static_assert(offsetof(aerovm_cpu_t, la64) > offsetof(aerovm_cpu_t, jit_exit_code),
               "cold LoongArch64 state must remain at tail of aerovm_cpu_t");

static const aerovm_jit_core_abi_t *jit_get_core_abi_internal(void) {
    return &k_aerovm_jit_core_abi;
}

#define AEROVM_MAX_JIT_BACKENDS 16U

typedef struct {
    aerovm_jit_backend_t desc;
    char                 *owned_name;
    char                 *owned_arch;
    char                 *owned_desc;
    bool                  is_builtin;
} jit_backend_slot_t;

static jit_backend_slot_t g_jit_backends[AEROVM_MAX_JIT_BACKENDS];
static uint32_t           g_jit_backend_count = 0U;
static int32_t            g_active_backend_idx = -1;
static bool               g_jit_backends_initialized = false;

static void jit_ensure_builtin_backends(void) {
    if (JIT_LIKELY(g_jit_backends_initialized)) return;
    g_jit_backends_initialized = true;
#if RV_JIT_A64
    g_jit_backends[0].desc = k_aerovm_jit_backend_aarch64;
    g_jit_backends[0].is_builtin = true;
    g_jit_backend_count = 1U;
    g_active_backend_idx = 0;
#elif RV_JIT_X64
    g_jit_backends[0].desc = k_aerovm_jit_backend_x86_64;
    g_jit_backends[0].is_builtin = true;
    g_jit_backend_count = 1U;
    g_active_backend_idx = 0;
#endif
}

static const aerovm_jit_backend_t *jit_resolve_active_backend_internal(bool *out_is_builtin) {
    jit_ensure_builtin_backends();
    if (g_active_backend_idx < 0 || (uint32_t)g_active_backend_idx >= g_jit_backend_count) {
        if (out_is_builtin != NULL) *out_is_builtin = false;
        return NULL;
    }
    if (out_is_builtin != NULL) {
        *out_is_builtin = g_jit_backends[g_active_backend_idx].is_builtin;
    }
    return &g_jit_backends[g_active_backend_idx].desc;
}

bool aerovm_register_jit_backend(const aerovm_jit_backend_t *backend) {
    if (backend == NULL || backend->name == NULL || backend->name[0] == '\0' ||
        backend->init_hart == NULL || backend->compile_tb == NULL) {
        return false;
    }
    jit_ensure_builtin_backends();
    for (uint32_t i = 0U; i < g_jit_backend_count; ++i) {
        if (jit_streq_ci(g_jit_backends[i].desc.name, backend->name)) {
            if (g_jit_backends[i].is_builtin) return false;
            free(g_jit_backends[i].owned_arch);
            free(g_jit_backends[i].owned_desc);
            char *keep_name = g_jit_backends[i].owned_name;
            g_jit_backends[i].desc = *backend;
            g_jit_backends[i].owned_name = keep_name;
            g_jit_backends[i].owned_arch = jit_strdup_local(backend->host_arch != NULL ? backend->host_arch : "custom");
            g_jit_backends[i].owned_desc = jit_strdup_local(backend->description != NULL ? backend->description : "");
            g_jit_backends[i].desc.name = g_jit_backends[i].owned_name;
            g_jit_backends[i].desc.host_arch = g_jit_backends[i].owned_arch;
            g_jit_backends[i].desc.description = g_jit_backends[i].owned_desc;
            return true;
        }
    }
    if (g_jit_backend_count >= AEROVM_MAX_JIT_BACKENDS) return false;
    jit_backend_slot_t *slot = &g_jit_backends[g_jit_backend_count];
    memset(slot, 0, sizeof(*slot));
    slot->desc = *backend;
    slot->owned_name = jit_strdup_local(backend->name);
    slot->owned_arch = jit_strdup_local(backend->host_arch != NULL ? backend->host_arch : "custom");
    slot->owned_desc = jit_strdup_local(backend->description != NULL ? backend->description : "");
    slot->desc.name = slot->owned_name;
    slot->desc.host_arch = slot->owned_arch;
    slot->desc.description = slot->owned_desc;
    slot->is_builtin = false;
    if (g_active_backend_idx < 0) {
        g_active_backend_idx = (int32_t)g_jit_backend_count;
    }
    g_jit_backend_count++;
    return true;
}

size_t aerovm_jit_backend_count(void) {
    jit_ensure_builtin_backends();
    return (size_t)g_jit_backend_count;
}

const aerovm_jit_backend_t *aerovm_jit_backend_at(size_t index) {
    jit_ensure_builtin_backends();
    if (index >= (size_t)g_jit_backend_count) return NULL;
    return &g_jit_backends[index].desc;
}

const aerovm_jit_backend_t *aerovm_jit_active_backend(void) {
    return jit_resolve_active_backend_internal(NULL);
}

static bool jit_looks_like_plugin_path(const char *s) {
    if (s == NULL) return false;
    if (strchr(s, '/') != NULL || strchr(s, '\\') != NULL) return true;
    size_t n = strlen(s);
    if (n > 3U && jit_streq_ci(s + n - 3U, ".so")) return true;
    if (n > 4U && jit_streq_ci(s + n - 4U, ".dll")) return true;
    if (n > 6U && jit_streq_ci(s + n - 6U, ".dylib")) return true;
    return false;
}

bool aerovm_select_jit_backend(const char *name_or_plugin_path) {
    if (name_or_plugin_path == NULL || name_or_plugin_path[0] == '\0') return false;
    jit_ensure_builtin_backends();
    if (jit_streq_ci(name_or_plugin_path, "auto") || jit_streq_ci(name_or_plugin_path, "default")) {
        if (g_jit_backend_count == 0U) return false;
        g_active_backend_idx = 0;
        return true;
    }
    for (uint32_t i = 0U; i < g_jit_backend_count; ++i) {
        if (jit_streq_ci(g_jit_backends[i].desc.name, name_or_plugin_path)) {
            g_active_backend_idx = (int32_t)i;
            return true;
        }
    }
    if (g_jit_plugin_load_hook != NULL) {
        const char *scan = (name_or_plugin_path[0] != '\0' && name_or_plugin_path[1] == ':')
            ? (name_or_plugin_path + 2) : name_or_plugin_path;
        const char *colon = strchr(scan, ':');
        char *path_part = NULL;
        const char *arg_part = "";
        if (colon != NULL) {
            size_t pl = (size_t)(colon - name_or_plugin_path);
            path_part = (char *)malloc(pl + 1U);
            if (path_part == NULL) return false;
            memcpy(path_part, name_or_plugin_path, pl);
            path_part[pl] = '\0';
            arg_part = colon + 1;
        }
        const char *use_path = (path_part != NULL) ? path_part : name_or_plugin_path;
        bool ok = false;
        if (jit_looks_like_plugin_path(use_path)) {
            uint32_t before = g_jit_backend_count;
            if (g_jit_plugin_load_hook(use_path, arg_part)) {
                if (arg_part[0] != '\0') {
                    for (uint32_t i = 0U; i < g_jit_backend_count; ++i) {
                        if (jit_streq_ci(g_jit_backends[i].desc.name, arg_part)) {
                            g_active_backend_idx = (int32_t)i;
                            ok = true;
                            break;
                        }
                    }
                }
                if (!ok && g_jit_backend_count > before) {
                    g_active_backend_idx = (int32_t)(g_jit_backend_count - 1U);
                    ok = true;
                }
            }
        }
        free(path_part);
        if (ok) return true;
    }
    return false;
}

bool aerovm_register_jit_opt_pass(const aerovm_jit_opt_pass_t *pass) {
    if (pass == NULL || pass->name == NULL || pass->name[0] == '\0' || pass->run == NULL) {
        return false;
    }
    jit_ensure_builtin_passes();
    uint32_t before = g_jit_pass_count;
    bool existed = false;
    for (uint32_t i = 0U; i < before; ++i) {
        if (jit_streq_ci(g_jit_pass_slots[i].desc.name, pass->name)) {
            existed = true;
            break;
        }
    }
    if (!existed && before >= AEROVM_MAX_JIT_OPT_PASSES) return false;
    jit_insert_pass_internal(pass, true);
    jit_rebuild_active_passes();
    return true;
}

size_t aerovm_jit_opt_pass_count(void) {
    jit_ensure_builtin_passes();
    return (size_t)g_jit_pass_count;
}

const aerovm_jit_opt_pass_t *aerovm_jit_opt_pass_at(size_t index) {
    jit_ensure_builtin_passes();
    if (index >= (size_t)g_jit_pass_count) return NULL;
    return &g_jit_pass_slots[index].desc;
}

bool aerovm_jit_opt_pass_is_enabled(size_t index) {
    jit_ensure_builtin_passes();
    if (index >= (size_t)g_jit_pass_count) return false;
    return g_jit_pass_slots[index].enabled;
}

static bool jit_set_one_pass_token(const char *tok, size_t len, bool enabled) {
    while (len > 0U && (tok[0] == ' ' || tok[0] == '\t')) { tok++; len--; }
    while (len > 0U && (tok[len - 1U] == ' ' || tok[len - 1U] == '\t')) { len--; }
    if (len == 0U) return true;
    if (jit_strneq_ci(tok, len, "all")) {
        for (uint32_t i = 0U; i < g_jit_pass_count; ++i) {
            g_jit_pass_slots[i].enabled = enabled;
        }
        return true;
    }
    if (jit_strneq_ci(tok, len, "none")) {
        if (enabled) {
            for (uint32_t i = 0U; i < g_jit_pass_count; ++i) {
                g_jit_pass_slots[i].enabled = false;
            }
        }
        return true;
    }
    for (uint32_t i = 0U; i < g_jit_pass_count; ++i) {
        if (jit_strneq_ci(tok, len, g_jit_pass_slots[i].desc.name)) {
            g_jit_pass_slots[i].enabled = enabled;
            return true;
        }
    }
    return false;
}

bool aerovm_jit_opt_pass_set_enabled(const char *csv_names, bool enabled) {
    if (csv_names == NULL || csv_names[0] == '\0') return false;
    jit_ensure_builtin_passes();
    const char *p = csv_names;
    bool all_ok = true;
    while (*p != '\0') {
        const char *comma = strchr(p, ',');
        size_t len = (comma != NULL) ? (size_t)(comma - p) : strlen(p);
        if (!jit_set_one_pass_token(p, len, enabled)) all_ok = false;
        if (comma == NULL) break;
        p = comma + 1;
    }
    jit_rebuild_active_passes();
    return all_ok;
}

bool aerovm_jit_opt_pass_set_only_csv(const char *csv_names) {
    if (csv_names == NULL) return false;
    jit_ensure_builtin_passes();
    for (uint32_t i = 0U; i < g_jit_pass_count; ++i) {
        g_jit_pass_slots[i].enabled = false;
    }
    if (csv_names[0] == '\0' || jit_streq_ci(csv_names, "none")) {
        jit_rebuild_active_passes();
        return true;
    }
    return aerovm_jit_opt_pass_set_enabled(csv_names, true);
}

void aerovm_jit_opt_pass_stats(size_t index, uint64_t *out_invocations, uint64_t *out_hits) {
    jit_ensure_builtin_passes();
    if (index >= (size_t)g_jit_pass_count) {
        if (out_invocations != NULL) *out_invocations = 0ULL;
        if (out_hits != NULL) *out_hits = 0ULL;
        return;
    }
    if (out_invocations != NULL) *out_invocations = g_jit_pass_slots[index].invocations;
    if (out_hits != NULL) *out_hits = g_jit_pass_slots[index].hits;
}

void aerovm_jit_opt_pass_reset_stats(void) {
    jit_ensure_builtin_passes();
    for (uint32_t i = 0U; i < g_jit_pass_count; ++i) {
        g_jit_pass_slots[i].invocations = 0ULL;
        g_jit_pass_slots[i].hits = 0ULL;
    }
}

bool aerovm_register_jit_idiom(const aerovm_jit_idiom_t *idiom) {
    if (idiom == NULL || idiom->name == NULL || idiom->name[0] == '\0' || idiom->match == NULL ||
        (idiom->exec == NULL && idiom->raw_fn_addr == 0U)) {
        return false;
    }
    jit_ensure_builtin_idioms();
    uint32_t before = g_jit_idiom_count;
    bool existed = false;
    for (uint32_t i = 0U; i < before; ++i) {
        if (jit_streq_ci(g_jit_idiom_slots[i].desc.name, idiom->name)) {
            existed = true;
            break;
        }
    }
    if (!existed && before >= AEROVM_MAX_JIT_IDIOMS) return false;
    jit_insert_idiom_internal(idiom, true);
    jit_rebuild_active_idioms();
    return true;
}

size_t aerovm_jit_idiom_count(void) {
    jit_ensure_builtin_idioms();
    return (size_t)g_jit_idiom_count;
}

const aerovm_jit_idiom_t *aerovm_jit_idiom_at(size_t index) {
    jit_ensure_builtin_idioms();
    if (index >= (size_t)g_jit_idiom_count) return NULL;
    return &g_jit_idiom_slots[index].desc;
}

bool aerovm_jit_idiom_is_enabled(size_t index) {
    jit_ensure_builtin_idioms();
    if (index >= (size_t)g_jit_idiom_count) return false;
    return g_jit_idiom_slots[index].enabled;
}

static bool jit_set_one_idiom_token(const char *tok, size_t len, bool enabled) {
    while (len > 0U && (tok[0] == ' ' || tok[0] == '\t')) { tok++; len--; }
    while (len > 0U && (tok[len - 1U] == ' ' || tok[len - 1U] == '\t')) { len--; }
    if (len == 0U) return true;
    if (jit_strneq_ci(tok, len, "all")) {
        for (uint32_t i = 0U; i < g_jit_idiom_count; ++i) {
            g_jit_idiom_slots[i].enabled = enabled;
        }
        return true;
    }
    if (jit_strneq_ci(tok, len, "none")) {
        if (enabled) {
            for (uint32_t i = 0U; i < g_jit_idiom_count; ++i) {
                g_jit_idiom_slots[i].enabled = false;
            }
        }
        return true;
    }
    for (uint32_t i = 0U; i < g_jit_idiom_count; ++i) {
        if (jit_strneq_ci(tok, len, g_jit_idiom_slots[i].desc.name)) {
            g_jit_idiom_slots[i].enabled = enabled;
            return true;
        }
    }
    return false;
}

bool aerovm_jit_idiom_set_enabled(const char *csv_names, bool enabled) {
    if (csv_names == NULL || csv_names[0] == '\0') return false;
    jit_ensure_builtin_idioms();
    const char *p = csv_names;
    bool all_ok = true;
    while (*p != '\0') {
        const char *comma = strchr(p, ',');
        size_t len = (comma != NULL) ? (size_t)(comma - p) : strlen(p);
        if (!jit_set_one_idiom_token(p, len, enabled)) all_ok = false;
        if (comma == NULL) break;
        p = comma + 1;
    }
    jit_rebuild_active_idioms();
    return all_ok;
}

uint64_t aerovm_jit_idiom_matches(size_t index) {
    jit_ensure_builtin_idioms();
    if (index >= (size_t)g_jit_idiom_count) return 0ULL;
    return g_jit_idiom_slots[index].matches;
}

void aerovm_jit_idiom_reset_stats(void) {
    jit_ensure_builtin_idioms();
    for (uint32_t i = 0U; i < g_jit_idiom_count; ++i) {
        g_jit_idiom_slots[i].matches = 0ULL;
    }
}

