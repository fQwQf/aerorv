/*
 * Dynamic & Declarative Board Topology Registry for AeroVM.
 *
 * Built-in entries serve only as zero-filesystem fallback defaults; external
 * `.board` manifests, `--board-dtb` device trees, and `.so`/`.dll` plugins can
 * register or override any board at runtime without recompiling libaerovm.
 */
#include "aerovm.h"

#include <stdlib.h>
#include <string.h>

static int board_ascii_tolower(int c) {
    return (c >= 'A' && c <= 'Z') ? (c + ('a' - 'A')) : c;
}

static bool board_streq_ci(const char *a, const char *b) {
    if (a == NULL || b == NULL) return false;
    while (*a != '\0' && *b != '\0') {
        if (board_ascii_tolower((unsigned char)*a) != board_ascii_tolower((unsigned char)*b)) {
            return false;
        }
        a++;
        b++;
    }
    return *a == '\0' && *b == '\0';
}

static bool board_ends_with_ci(const char *s, const char *suf) {
    if (s == NULL || suf == NULL) return false;
    size_t sl = strlen(s), fl = strlen(suf);
    return sl >= fl && board_streq_ci(s + sl - fl, suf);
}

static char *board_strdup(const char *s) {
    if (s == NULL) return NULL;
    size_t n = strlen(s) + 1U;
    char *p = (char *)malloc(n);
    if (p != NULL) memcpy(p, s, n);
    return p;
}

static const aerovm_board_desc_t k_aerovm_builtin_boards[] = {
    {
        .name = "virt",
        .description = "QEMU-virt compatible RV64GCV platform (PLIC, CLINT, 16550A UART, Syscon, VirtIO/PCIe)",
        .default_cpu_profile = "rv64gcv",
        .hart_cpu_profiles = { NULL },
        .default_harts = 1U,
        .ram_base = 0x80000000ULL,
        .default_ram_size = 64ULL * 1024ULL * 1024ULL,
        .reset_vector = 0x80000000ULL,
        .uart_base = 0x10000000ULL,
        .features = AEROVM_BOARD_FEAT_PLIC | AEROVM_BOARD_FEAT_CLINT |
                    AEROVM_BOARD_FEAT_UART | AEROVM_BOARD_FEAT_SYSCON,
        .aux_mem_count = 0U,
    },
    {
        .name = "sifive-u",
        .description = "SiFive Freedom U740-class dual-core RV64GCB SoC (Sv39 MMU + 256 KiB L2-LIM SRAM @ 0x08000000)",
        .default_cpu_profile = "sifive-u74",
        .hart_cpu_profiles = { NULL },
        .default_harts = 2U,
        .ram_base = 0x80000000ULL,
        .default_ram_size = 256ULL * 1024ULL * 1024ULL,
        .reset_vector = 0x80000000ULL,
        .uart_base = 0x10000000ULL,
        .features = AEROVM_BOARD_FEAT_PLIC | AEROVM_BOARD_FEAT_CLINT |
                    AEROVM_BOARD_FEAT_UART | AEROVM_BOARD_FEAT_SYSCON |
                    AEROVM_BOARD_FEAT_RTC,
        .aux_mem_count = 1U,
        .aux_mem = {
            { .name = "l2-lim-sram", .base = 0x08000000ULL, .size = 256ULL * 1024ULL, .read_only = false },
        },
    },
    {
        .name = "thead-soc",
        .description = "T-Head XuanTie C910 SoC (RV64GCV + Sv48 + Sstc + XThead CSRs + 128 KiB SRAM + SoC DMA/CRC32)",
        .default_cpu_profile = "thead-c910",
        .hart_cpu_profiles = { NULL },
        .default_harts = 1U,
        .ram_base = 0x80000000ULL,
        .default_ram_size = 256ULL * 1024ULL * 1024ULL,
        .reset_vector = 0x80000000ULL,
        .uart_base = 0x10000000ULL,
        .features = AEROVM_BOARD_FEAT_PLIC | AEROVM_BOARD_FEAT_CLINT |
                    AEROVM_BOARD_FEAT_UART | AEROVM_BOARD_FEAT_SYSCON |
                    AEROVM_BOARD_FEAT_RTC  | AEROVM_BOARD_FEAT_DMA,
        .aux_mem_count = 1U,
        .aux_mem = {
            { .name = "oncore-sram", .base = 0x08000000ULL, .size = 128ULL * 1024ULL, .read_only = false },
        },
    },
    {
        .name = "duo-hetero",
        .description = "Asymmetric dual-core SoC (Hart 0: XuanTie C910 Linux/RVV, Hart 1: RV64IMAC RT monitor + shared SRAM + DMA)",
        .default_cpu_profile = "thead-c910",
        .hart_cpu_profiles = { "thead-c910", "rv64imac", NULL },
        .default_harts = 2U,
        .ram_base = 0x80000000ULL,
        .default_ram_size = 256ULL * 1024ULL * 1024ULL,
        .reset_vector = 0x80000000ULL,
        .uart_base = 0x10000000ULL,
        .features = AEROVM_BOARD_FEAT_PLIC | AEROVM_BOARD_FEAT_CLINT |
                    AEROVM_BOARD_FEAT_UART | AEROVM_BOARD_FEAT_SYSCON |
                    AEROVM_BOARD_FEAT_DMA,
        .aux_mem_count = 1U,
        .aux_mem = {
            { .name = "mailbox-sram", .base = 0x08000000ULL, .size = 256ULL * 1024ULL, .read_only = false },
        },
    },
    {
        .name = "minimal-mcu",
        .description = "Bare-metal M-mode RV64IMAC microcontroller (64 KiB BootROM @ 0x00010000 + 256 KiB TCM SRAM @ 0x08000000)",
        .default_cpu_profile = "mcu-m",
        .hart_cpu_profiles = { NULL },
        .default_harts = 1U,
        .ram_base = 0x80000000ULL,
        .default_ram_size = 4ULL * 1024ULL * 1024ULL,
        .reset_vector = 0x00010000ULL,
        .uart_base = 0x10000000ULL,
        .features = AEROVM_BOARD_FEAT_CLINT | AEROVM_BOARD_FEAT_UART |
                    AEROVM_BOARD_FEAT_SYSCON,
        .aux_mem_count = 2U,
        .aux_mem = {
            { .name = "bootrom",  .base = 0x00010000ULL, .size = 64ULL * 1024ULL,  .read_only = true  },
            { .name = "tcm-sram", .base = 0x08000000ULL, .size = 256ULL * 1024ULL, .read_only = false },
        },
    },
    {
        .name = "loongarch-virt",
        .description = "LoongArch64 (LA64 v1.10) virt platform (Loongson-3A5000 class, low-RAM 0x0, LIOINTC, 16550A UART, VirtIO/PCIe)",
        .default_cpu_profile = "la464",
        .hart_cpu_profiles = { NULL },
        .default_harts = 1U,
        .ram_base = 0x00000000ULL,
        .default_ram_size = 256ULL * 1024ULL * 1024ULL,
        .reset_vector = 0x00000000ULL,
        .uart_base = 0x10000000ULL,
        .features = AEROVM_BOARD_FEAT_PLIC | AEROVM_BOARD_FEAT_CLINT |
                    AEROVM_BOARD_FEAT_UART | AEROVM_BOARD_FEAT_SYSCON |
                    AEROVM_BOARD_FEAT_RTC,
        .aux_mem_count = 0U,
        .arch = AEROVM_ARCH_LOONGARCH64,
    },
};

#define MAX_DYNAMIC_BOARDS 64U
#define MAX_BOARD_DEV_SPECS 32U

typedef struct {
    aerovm_board_desc_t desc;
    char *owned_name;
    char *owned_desc;
    char *owned_default_cpu;
    char *owned_hart_cpus[AEROVM_BOARD_MAX_HART_PROFILES];
    char *owned_aux_names[AEROVM_BOARD_MAX_MEM_REGIONS];
    char *dev_specs[MAX_BOARD_DEV_SPECS];
    size_t dev_spec_count;
} dyn_board_slot_t;

static dyn_board_slot_t g_dyn_boards[MAX_DYNAMIC_BOARDS];
static size_t g_dyn_board_count = 0U;

static void free_dyn_slot_strings(dyn_board_slot_t *s) {
    free(s->owned_name);
    free(s->owned_desc);
    free(s->owned_default_cpu);
    for (uint32_t i = 0U; i < AEROVM_BOARD_MAX_HART_PROFILES; ++i) free(s->owned_hart_cpus[i]);
    for (uint32_t i = 0U; i < AEROVM_BOARD_MAX_MEM_REGIONS; ++i) free(s->owned_aux_names[i]);
    for (size_t i = 0U; i < s->dev_spec_count; ++i) free(s->dev_specs[i]);
    memset(s, 0, sizeof(*s));
}

bool aerovm_register_board(const aerovm_board_desc_t *board) {
    if (board == NULL || board->name == NULL || board->name[0] == '\0') return false;
    size_t slot_idx = g_dyn_board_count;
    for (size_t i = 0U; i < g_dyn_board_count; ++i) {
        if (board_streq_ci(g_dyn_boards[i].desc.name, board->name)) {
            slot_idx = i;
            break;
        }
    }
    if (slot_idx >= MAX_DYNAMIC_BOARDS) return false;

    dyn_board_slot_t *s = &g_dyn_boards[slot_idx];
    if (slot_idx < g_dyn_board_count) {
        free_dyn_slot_strings(s);
    }
    s->desc = *board;
    s->owned_name = board_strdup(board->name);
    const bool is_la64 = (board->arch == AEROVM_ARCH_LOONGARCH64);
    s->owned_desc = board_strdup(board->description ? board->description
                                 : (is_la64 ? "Custom LoongArch64 board" : "Custom RISC-V board"));
    s->owned_default_cpu = board_strdup(board->default_cpu_profile ? board->default_cpu_profile
                                        : (is_la64 ? "la464" : "rv64gcv"));
    s->desc.name = s->owned_name;
    s->desc.description = s->owned_desc;
    s->desc.default_cpu_profile = s->owned_default_cpu;

    for (uint32_t h = 0U; h < AEROVM_BOARD_MAX_HART_PROFILES; ++h) {
        s->owned_hart_cpus[h] = board->hart_cpu_profiles[h] ? board_strdup(board->hart_cpu_profiles[h]) : NULL;
        s->desc.hart_cpu_profiles[h] = s->owned_hart_cpus[h];
    }
    uint32_t am = board->aux_mem_count;
    if (am > AEROVM_BOARD_MAX_MEM_REGIONS) am = AEROVM_BOARD_MAX_MEM_REGIONS;
    s->desc.aux_mem_count = am;
    for (uint32_t m = 0U; m < am; ++m) {
        s->owned_aux_names[m] = board_strdup(board->aux_mem[m].name ? board->aux_mem[m].name : "aux-mem");
        s->desc.aux_mem[m].name = s->owned_aux_names[m];
    }
    if (s->desc.default_harts == 0U) s->desc.default_harts = 1U;
    if (s->desc.default_ram_size == 0ULL) s->desc.default_ram_size = 64ULL * 1024ULL * 1024ULL;
    if (slot_idx == g_dyn_board_count) {
        g_dyn_board_count++;
    }
    return true;
}

void aerovm_board_clear_device_specs_internal(const char *board_name) {
    for (size_t i = 0U; i < g_dyn_board_count; ++i) {
        if (board_streq_ci(g_dyn_boards[i].desc.name, board_name)) {
            for (size_t j = 0U; j < g_dyn_boards[i].dev_spec_count; ++j) {
                free(g_dyn_boards[i].dev_specs[j]);
                g_dyn_boards[i].dev_specs[j] = NULL;
            }
            g_dyn_boards[i].dev_spec_count = 0U;
            return;
        }
    }
}

bool aerovm_board_add_device_spec_internal(const char *board_name, const char *spec) {
    if (board_name == NULL || spec == NULL || spec[0] == '\0') return false;
    for (size_t i = 0U; i < g_dyn_board_count; ++i) {
        if (board_streq_ci(g_dyn_boards[i].desc.name, board_name)) {
            if (g_dyn_boards[i].dev_spec_count >= MAX_BOARD_DEV_SPECS) return false;
            char *dup = board_strdup(spec);
            if (dup == NULL) return false;
            g_dyn_boards[i].dev_specs[g_dyn_boards[i].dev_spec_count++] = dup;
            return true;
        }
    }
    return false;
}

size_t aerovm_board_count(void) {
    aerovm_discover_default_boards();
    return (sizeof(k_aerovm_builtin_boards) / sizeof(k_aerovm_builtin_boards[0])) + g_dyn_board_count;
}

const aerovm_board_desc_t *aerovm_board_at(size_t index) {
    aerovm_discover_default_boards();
    const size_t bn = sizeof(k_aerovm_builtin_boards) / sizeof(k_aerovm_builtin_boards[0]);
    if (index < bn) return &k_aerovm_builtin_boards[index];
    size_t di = index - bn;
    return (di < g_dyn_board_count) ? &g_dyn_boards[di].desc : NULL;
}

static const aerovm_board_desc_t *board_lookup_loaded(const char *name) {
    /* Dynamic/external boards take priority so users can override built-in presets without recompiling */
    for (size_t i = g_dyn_board_count; i > 0U; --i) {
        if (board_streq_ci(g_dyn_boards[i - 1U].desc.name, name)) {
            return &g_dyn_boards[i - 1U].desc;
        }
    }
    if (board_streq_ci(name, "default") || board_streq_ci(name, "qemu-virt")) {
        return &k_aerovm_builtin_boards[0];
    }
    if (board_streq_ci(name, "la64-virt") || board_streq_ci(name, "loongarch") || board_streq_ci(name, "la64")) {
        return &k_aerovm_builtin_boards[5];
    }
    const size_t bn = sizeof(k_aerovm_builtin_boards) / sizeof(k_aerovm_builtin_boards[0]);
    for (size_t i = 0U; i < bn; ++i) {
        if (board_streq_ci(k_aerovm_builtin_boards[i].name, name)) {
            return &k_aerovm_builtin_boards[i];
        }
    }
    return NULL;
}

const aerovm_board_desc_t *aerovm_board_find(const char *name) {
    if (name == NULL || name[0] == '\0') return NULL;
    /* Direct `.board` file path passed to -M / aerovm_board_find: load on demand! */
    if (board_ends_with_ci(name, ".board") || strchr(name, '/') != NULL || strchr(name, '\\') != NULL) {
        const char *loaded_name = NULL;
        if (aerovm_load_board_file(name, &loaded_name) && loaded_name != NULL) {
            return board_lookup_loaded(loaded_name);
        }
    }
    const aerovm_board_desc_t *found = board_lookup_loaded(name);
    if (found != NULL) return found;
    /* Lazy auto-discovery of external `boards/<name>.board` manifests (zero syscalls when `-M virt` hits!) */
    aerovm_discover_default_boards();
    return board_lookup_loaded(name);
}

bool aerovm_board_apply_machine(const aerovm_board_desc_t *board,
                                 aerovm_machine_t *machine,
                                 const char *cpu_override) {
    if (board == NULL || machine == NULL) return false;
    uint32_t nh = aerovm_num_harts(machine);
    if (board->arch == AEROVM_ARCH_LOONGARCH64) {
        if (aerovm_get_arch(machine) != AEROVM_ARCH_LOONGARCH64) {
            if (!aerovm_set_arch(machine, AEROVM_ARCH_LOONGARCH64)) return false;
        }
        for (uint32_t i = 0U; i < board->aux_mem_count && i < AEROVM_BOARD_MAX_MEM_REGIONS; ++i) {
            const aerovm_mem_region_desc_t *r = &board->aux_mem[i];
            if (!aerovm_machine_add_memory_region(machine, r->base, r->size, r->read_only, r->name)) {
                return false;
            }
        }
        return true;
    }

    /* Apply CPU profile(s). Keep 'virt' with no cpu_override un-customized so legacy
     * FDT emission stays byte-for-byte identical. */
    if (cpu_override != NULL && cpu_override[0] != '\0') {
        if (!aerovm_set_cpu_profile(machine, cpu_override)) return false;
    } else if (!board_streq_ci(board->name, "virt")) {
        for (uint32_t h = 0U; h < nh; ++h) {
            const char *prof = NULL;
            if (h < AEROVM_BOARD_MAX_HART_PROFILES && board->hart_cpu_profiles[h] != NULL) {
                prof = board->hart_cpu_profiles[h];
            } else {
                prof = board->default_cpu_profile;
            }
            if (prof != NULL && !aerovm_set_hart_profile(machine, h, prof)) {
                return false;
            }
        }
    }

    for (uint32_t i = 0U; i < board->aux_mem_count && i < AEROVM_BOARD_MAX_MEM_REGIONS; ++i) {
        const aerovm_mem_region_desc_t *r = &board->aux_mem[i];
        if (!aerovm_machine_add_memory_region(machine, r->base, r->size, r->read_only, r->name)) {
            return false;
        }
    }
    return true;
}

bool aerovm_board_apply_devices(const aerovm_board_desc_t *board,
                                 aerovm_machine_t *machine,
                                 aerovm_plic_t *plic) {
    if (board == NULL || machine == NULL) return false;
    for (size_t i = 0U; i < g_dyn_board_count; ++i) {
        if (board_streq_ci(g_dyn_boards[i].desc.name, board->name)) {
            for (size_t j = 0U; j < g_dyn_boards[i].dev_spec_count; ++j) {
                if (!aerovm_probe_device_spec_string(machine, plic, g_dyn_boards[i].dev_specs[j])) {
                    return false;
                }
            }
            break;
        }
    }
    return true;
}
