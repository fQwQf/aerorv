#ifndef OCRISCV_PLUGIN_H
#define OCRISCV_PLUGIN_H

/*
 * Self-Contained Single-Header Dynamic Plugin SDK for OC-RISC-V (ABI v1).
 *
 * External plugins include ONLY this single header (`ocriscv_plugin.h`) — with
 * zero dependency on `ocriscv.h` or any other repository header — and compile
 * into a standalone shared library (.so / .dylib / .dll) WITHOUT linking
 * against libocriscv:
 *
 *   cc -std=c11 -O3 -shared -fPIC -I./include my_plugin.c -o my_plugin.so
 *
 * All interactions with the emulator engine go through the `ocriscv_host_api_t`
 * function table passed to `ocriscv_plugin_init()`, eliminating cross-platform
 * symbol back-linking issues on Windows PE/DLL and Unix ELF RTLD_LOCAL.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OCRISCV_PLUGIN_ABI_VERSION  1U
#define OCRISCV_PLUGIN_ENTRY_SYMBOL "ocriscv_plugin_init"

#if defined(_WIN32)
#define OCRISCV_PLUGIN_EXPORT __declspec(dllexport)
#elif defined(__GNUC__) || defined(__clang__)
#define OCRISCV_PLUGIN_EXPORT __attribute__((visibility("default")))
#else
#define OCRISCV_PLUGIN_EXPORT
#endif

typedef struct ocriscv_machine ocriscv_machine_t;
typedef struct ocriscv_plic ocriscv_plic_t;
typedef struct ocriscv_fdt_writer ocriscv_fdt_writer_t;

#ifndef OCRISCV_DEVICE_TYPES_DEFINED
#define OCRISCV_DEVICE_TYPES_DEFINED

typedef struct ocriscv_device ocriscv_device_t;

typedef struct ocriscv_device_ops {
    uint64_t (*read)(void *ctx, uint64_t offset, uint32_t width);
    void (*write)(void *ctx, uint64_t offset, uint32_t width, uint64_t value);
    void (*reset)(void *ctx);
    void (*tick)(void *ctx, uint64_t now_ns);
    /* Optional self-describing plugin hooks (leave NULL when unused): */
    void (*emit_fdt)(void *ctx, const ocriscv_device_t *dev, ocriscv_fdt_writer_t *fdt);
    bool (*save_state)(void *ctx, uint8_t **out_data, size_t *out_len);
    bool (*load_state)(void *ctx, const uint8_t *data, size_t len);
} ocriscv_device_ops_t;

struct ocriscv_device {
    const ocriscv_device_ops_t *ops;
    void *ctx;
    uint64_t base;
    uint64_t size;
    const char *name;
};

#endif /* OCRISCV_DEVICE_TYPES_DEFINED */

#ifndef OCRISCV_ISA_TYPES_DEFINED
#define OCRISCV_ISA_TYPES_DEFINED

#define OCRISCV_EXT_I          (1ULL << 0)
#define OCRISCV_EXT_M          (1ULL << 1)
#define OCRISCV_EXT_A          (1ULL << 2)
#define OCRISCV_EXT_F          (1ULL << 3)
#define OCRISCV_EXT_D          (1ULL << 4)
#define OCRISCV_EXT_C          (1ULL << 5)
#define OCRISCV_EXT_V          (1ULL << 6)
#define OCRISCV_EXT_ZICSR      (1ULL << 7)
#define OCRISCV_EXT_ZIFENCEI   (1ULL << 8)
#define OCRISCV_EXT_ZBA        (1ULL << 9)
#define OCRISCV_EXT_ZBB        (1ULL << 10)
#define OCRISCV_EXT_ZBS        (1ULL << 11)
#define OCRISCV_EXT_ZICBOZ     (1ULL << 12)
#define OCRISCV_EXT_ZICOND     (1ULL << 13)
#define OCRISCV_EXT_SSTC       (1ULL << 14)
#define OCRISCV_EXT_SVINVAL    (1ULL << 15)
#define OCRISCV_EXT_XTHEAD     (1ULL << 16)

#define OCRISCV_EXT_G (OCRISCV_EXT_I | OCRISCV_EXT_M | OCRISCV_EXT_A | OCRISCV_EXT_F | \
                       OCRISCV_EXT_D | OCRISCV_EXT_ZICSR | OCRISCV_EXT_ZIFENCEI)
#define OCRISCV_EXT_RV64GCV_DEFAULT (OCRISCV_EXT_G | OCRISCV_EXT_C | OCRISCV_EXT_V | \
                                     OCRISCV_EXT_ZBA | OCRISCV_EXT_ZBB | OCRISCV_EXT_ZBS | \
                                     OCRISCV_EXT_ZICBOZ | OCRISCV_EXT_ZICOND)
#define OCRISCV_EXT_MAX (OCRISCV_EXT_RV64GCV_DEFAULT | OCRISCV_EXT_SSTC | OCRISCV_EXT_SVINVAL)

#define OCRISCV_PRIV_M   (1U << 0)
#define OCRISCV_PRIV_S   (1U << 1)
#define OCRISCV_PRIV_U   (1U << 2)
#define OCRISCV_PRIV_MSU (OCRISCV_PRIV_M | OCRISCV_PRIV_S | OCRISCV_PRIV_U)

#define OCRISCV_MMU_BARE (1U << 0)
#define OCRISCV_MMU_SV39 (1U << 1)
#define OCRISCV_MMU_SV48 (1U << 2)
#define OCRISCV_MMU_SV57 (1U << 3)

typedef struct ocriscv_isa_config {
    uint64_t ext_mask;
    uint32_t priv_mask;
    uint32_t mmu_modes;
    uint16_t vlen_bits;
    uint16_t cbom_bytes;
    uint64_t mvendorid;
    uint64_t marchid;
    uint64_t mimpid;
} ocriscv_isa_config_t;

typedef struct ocriscv_cpu_profile {
    const char *name;
    const char *description;
    ocriscv_isa_config_t isa;
} ocriscv_cpu_profile_t;

typedef bool (*ocriscv_custom_insn_fn)(ocriscv_machine_t *machine, uint32_t hart,
                                       uint32_t insn, void *user, uint64_t *io_next_pc);
typedef bool (*ocriscv_custom_csr_read_fn)(ocriscv_machine_t *machine, uint32_t hart,
                                           uint32_t csr, int priv, void *user, uint64_t *out_value);
typedef bool (*ocriscv_custom_csr_write_fn)(ocriscv_machine_t *machine, uint32_t hart,
                                            uint32_t csr, int priv, uint64_t value, void *user);

#endif /* OCRISCV_ISA_TYPES_DEFINED */

#ifndef OCRISCV_BOARD_TYPES_DEFINED
#define OCRISCV_BOARD_TYPES_DEFINED

#define OCRISCV_BOARD_MAX_MEM_REGIONS   4U
#define OCRISCV_BOARD_MAX_HART_PROFILES 8U

#define OCRISCV_BOARD_FEAT_PLIC   (1U << 0)
#define OCRISCV_BOARD_FEAT_CLINT  (1U << 1)
#define OCRISCV_BOARD_FEAT_UART   (1U << 2)
#define OCRISCV_BOARD_FEAT_SYSCON (1U << 3)
#define OCRISCV_BOARD_FEAT_RTC    (1U << 4)
#define OCRISCV_BOARD_FEAT_FWCFG  (1U << 5)
#define OCRISCV_BOARD_FEAT_DMA    (1U << 6)
#define OCRISCV_BOARD_FEAT_PCI    (1U << 7)

typedef struct ocriscv_mem_region_desc {
    const char *name;
    uint64_t base;
    uint64_t size;
    bool read_only;
} ocriscv_mem_region_desc_t;

typedef struct ocriscv_board_desc {
    const char *name;
    const char *description;
    const char *default_cpu_profile;
    const char *hart_cpu_profiles[OCRISCV_BOARD_MAX_HART_PROFILES];
    uint32_t default_harts;
    uint64_t ram_base;
    uint64_t default_ram_size;
    uint64_t reset_vector;
    uint64_t uart_base;
    uint32_t features;
    uint32_t aux_mem_count;
    ocriscv_mem_region_desc_t aux_mem[OCRISCV_BOARD_MAX_MEM_REGIONS];
} ocriscv_board_desc_t;

#endif /* OCRISCV_BOARD_TYPES_DEFINED */

#ifndef OCRISCV_EXT_PROBE_TYPES_DEFINED
#define OCRISCV_EXT_PROBE_TYPES_DEFINED

typedef struct ocriscv_fdt_prop_view {
    const char *name;
    const uint8_t *data;
    size_t len;
} ocriscv_fdt_prop_view_t;

typedef struct ocriscv_driver_probe_ctx {
    ocriscv_machine_t *machine;
    ocriscv_plic_t *plic;
    const char *node_name;
    const char *compatible;
    uint64_t reg_base;
    uint64_t reg_size;
    int irq;
    const char *args;
    const ocriscv_fdt_prop_view_t *props;
    size_t prop_count;
} ocriscv_driver_probe_ctx_t;

typedef bool (*ocriscv_driver_probe_fn)(const ocriscv_driver_probe_ctx_t *ctx, void *driver_user);
typedef bool (*ocriscv_machine_init_fn)(ocriscv_machine_t *machine, ocriscv_plic_t *plic, void *user);

#endif /* OCRISCV_EXT_PROBE_TYPES_DEFINED */

typedef struct ocriscv_host_api {
    uint32_t abi_version;
    uint32_t struct_size;

    /* 1. Runtime registries (callable inside ocriscv_plugin_init) */
    bool (*register_driver)(const char *compatible, ocriscv_driver_probe_fn probe, void *driver_user);
    bool (*register_board)(const ocriscv_board_desc_t *board);
    bool (*register_cpu_profile)(const ocriscv_cpu_profile_t *profile);
    bool (*register_machine_init)(ocriscv_machine_init_fn fn, void *user);
    bool (*load_board_manifest)(const char *manifest_text, const char **out_board_name);

    /* 2. Machine bus, memory & custom ISA hooks (callable inside probe / machine_init) */
    bool (*add_device)(ocriscv_machine_t *machine, ocriscv_device_t *device);
    bool (*add_owned_device)(ocriscv_machine_t *machine, ocriscv_device_t *device,
                             void (*destroy_fn)(void *owner), void *owner);
    bool (*add_memory_region)(ocriscv_machine_t *machine, uint64_t base, uint64_t size,
                              bool read_only, const char *name);
    bool (*register_custom_insn)(ocriscv_machine_t *machine, uint32_t custom_slot,
                                 ocriscv_custom_insn_fn fn, void *user);
    bool (*register_custom_csr)(ocriscv_machine_t *machine,
                                ocriscv_custom_csr_read_fn read_fn,
                                ocriscv_custom_csr_write_fn write_fn,
                                void *user);

    /* 3. Physical memory DMA & PLIC interrupt lines (callable at runtime by peripherals) */
    bool (*phys_read)(const ocriscv_machine_t *machine, uint64_t phys_addr, void *dst, size_t len);
    bool (*phys_write)(ocriscv_machine_t *machine, uint64_t phys_addr, const void *src, size_t len);
    void (*set_irq_level)(ocriscv_plic_t *plic, int irq, bool high);
    uint64_t (*get_reg)(const ocriscv_machine_t *machine, uint32_t hart, uint32_t index);
    void (*set_reg)(ocriscv_machine_t *machine, uint32_t hart, uint32_t index, uint64_t value);

    /* 4. FDT property inspection (during DTB probe) & FDT emission (during dev->ops->emit_fdt) */
    bool (*fdt_prop_find)(const ocriscv_driver_probe_ctx_t *ctx, const char *name,
                          const uint8_t **out_data, size_t *out_len);
    bool (*fdt_prop_read_u32)(const ocriscv_driver_probe_ctx_t *ctx, const char *name, uint32_t *out_val);
    bool (*fdt_prop_read_u64)(const ocriscv_driver_probe_ctx_t *ctx, const char *name, uint64_t *out_val);
    const char *(*fdt_prop_read_string)(const ocriscv_driver_probe_ctx_t *ctx, const char *name);

    void (*fdt_begin_node)(ocriscv_fdt_writer_t *w, const char *name);
    void (*fdt_end_node)(ocriscv_fdt_writer_t *w);
    void (*fdt_prop_empty)(ocriscv_fdt_writer_t *w, const char *name);
    void (*fdt_prop_u32)(ocriscv_fdt_writer_t *w, const char *name, uint32_t value);
    void (*fdt_prop_u64)(ocriscv_fdt_writer_t *w, const char *name, uint64_t value);
    void (*fdt_prop_reg)(ocriscv_fdt_writer_t *w, uint64_t base, uint64_t size);
    void (*fdt_prop_plic_irq)(ocriscv_fdt_writer_t *w, uint32_t irq);
    void (*fdt_prop_string)(ocriscv_fdt_writer_t *w, const char *name, const char *value);
} ocriscv_host_api_t;

typedef bool (*ocriscv_plugin_init_fn)(const ocriscv_host_api_t *host, const char *plugin_args);

#ifdef __cplusplus
}
#endif

#endif /* OCRISCV_PLUGIN_H */
