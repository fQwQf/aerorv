/*
 * Declarative Board Topology Registry for OC-RISC-V.
 *
 * Decouples board-level physical memory maps, per-hart CPU core profiles
 * (including asymmetric/heterogeneous SMP), reset vectors, and default SoC
 * peripherals from hardcoded CLI / launcher glue.
 */
#include "ocriscv.h"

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

static const ocriscv_board_desc_t k_ocriscv_boards[] = {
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
        .features = OCRISCV_BOARD_FEAT_PLIC | OCRISCV_BOARD_FEAT_CLINT |
                    OCRISCV_BOARD_FEAT_UART | OCRISCV_BOARD_FEAT_SYSCON,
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
        .features = OCRISCV_BOARD_FEAT_PLIC | OCRISCV_BOARD_FEAT_CLINT |
                    OCRISCV_BOARD_FEAT_UART | OCRISCV_BOARD_FEAT_SYSCON |
                    OCRISCV_BOARD_FEAT_RTC,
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
        .features = OCRISCV_BOARD_FEAT_PLIC | OCRISCV_BOARD_FEAT_CLINT |
                    OCRISCV_BOARD_FEAT_UART | OCRISCV_BOARD_FEAT_SYSCON |
                    OCRISCV_BOARD_FEAT_RTC  | OCRISCV_BOARD_FEAT_DMA,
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
        .features = OCRISCV_BOARD_FEAT_PLIC | OCRISCV_BOARD_FEAT_CLINT |
                    OCRISCV_BOARD_FEAT_UART | OCRISCV_BOARD_FEAT_SYSCON |
                    OCRISCV_BOARD_FEAT_DMA,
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
        .features = OCRISCV_BOARD_FEAT_CLINT | OCRISCV_BOARD_FEAT_UART |
                    OCRISCV_BOARD_FEAT_SYSCON,
        .aux_mem_count = 2U,
        .aux_mem = {
            { .name = "bootrom",  .base = 0x00010000ULL, .size = 64ULL * 1024ULL,  .read_only = true  },
            { .name = "tcm-sram", .base = 0x08000000ULL, .size = 256ULL * 1024ULL, .read_only = false },
        },
    },
};

size_t ocriscv_board_count(void) {
    return sizeof(k_ocriscv_boards) / sizeof(k_ocriscv_boards[0]);
}

const ocriscv_board_desc_t *ocriscv_board_at(size_t index) {
    if (index >= ocriscv_board_count()) return NULL;
    return &k_ocriscv_boards[index];
}

const ocriscv_board_desc_t *ocriscv_board_find(const char *name) {
    if (name == NULL || name[0] == '\0') return NULL;
    if (board_streq_ci(name, "default") || board_streq_ci(name, "qemu-virt")) {
        return &k_ocriscv_boards[0];
    }
    for (size_t i = 0U; i < ocriscv_board_count(); ++i) {
        if (board_streq_ci(k_ocriscv_boards[i].name, name)) {
            return &k_ocriscv_boards[i];
        }
    }
    return NULL;
}

bool ocriscv_board_apply_machine(const ocriscv_board_desc_t *board,
                                 ocriscv_machine_t *machine,
                                 const char *cpu_override) {
    if (board == NULL || machine == NULL) return false;
    uint32_t nh = ocriscv_num_harts(machine);

    /* Apply CPU profile(s). Keep 'virt' with no cpu_override un-customized so legacy
     * FDT emission stays byte-for-byte identical. */
    if (cpu_override != NULL && cpu_override[0] != '\0') {
        if (!ocriscv_set_cpu_profile(machine, cpu_override)) return false;
    } else if (!board_streq_ci(board->name, "virt")) {
        for (uint32_t h = 0U; h < nh; ++h) {
            const char *prof = NULL;
            if (h < OCRISCV_BOARD_MAX_HART_PROFILES && board->hart_cpu_profiles[h] != NULL) {
                prof = board->hart_cpu_profiles[h];
            } else {
                prof = board->default_cpu_profile;
            }
            if (prof != NULL && !ocriscv_set_hart_profile(machine, h, prof)) {
                return false;
            }
        }
    }

    for (uint32_t i = 0U; i < board->aux_mem_count && i < OCRISCV_BOARD_MAX_MEM_REGIONS; ++i) {
        const ocriscv_mem_region_desc_t *r = &board->aux_mem[i];
        if (!ocriscv_machine_add_memory_region(machine, r->base, r->size, r->read_only, r->name)) {
            return false;
        }
    }
    return true;
}
