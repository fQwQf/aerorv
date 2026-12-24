#ifndef AEROVM_VM_H
#define AEROVM_VM_H

#include "aerovm/board.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Lifecycle */
aerovm_machine_t *aerovm_create(uint64_t ram_base, uint64_t ram_size, uint32_t num_harts);
aerovm_machine_t *aerovm_create_arch(aerovm_arch_t arch, uint64_t ram_base, uint64_t ram_size, uint32_t num_harts);
aerovm_arch_t aerovm_get_arch(const aerovm_machine_t *machine);
bool aerovm_set_arch(aerovm_machine_t *machine, aerovm_arch_t arch);
const char *aerovm_arch_name(aerovm_arch_t arch);
bool aerovm_parse_arch(const char *name, aerovm_arch_t *out_arch);
uint64_t aerovm_la64_get_csr(const aerovm_machine_t *machine, uint32_t hart, uint32_t csr);
void aerovm_la64_set_csr(aerovm_machine_t *machine, uint32_t hart, uint32_t csr, uint64_t value);
uint8_t aerovm_la64_get_fcc(const aerovm_machine_t *machine, uint32_t hart);
void aerovm_la64_set_fcc(aerovm_machine_t *machine, uint32_t hart, uint8_t fcc_mask);
uint32_t aerovm_la64_get_fcsr0(const aerovm_machine_t *machine, uint32_t hart);
void aerovm_la64_set_fcsr0(aerovm_machine_t *machine, uint32_t hart, uint32_t fcsr0);
void aerovm_la64_extioi_set_irq(aerovm_machine_t *machine, uint32_t irq, bool high);
void aerovm_destroy(aerovm_machine_t *machine);
#define AEROVM_MAX_HARTS 64U
uint32_t aerovm_num_harts(const aerovm_machine_t *machine);
void aerovm_set_overcommit_hint(aerovm_machine_t *machine, bool overcommit);
bool aerovm_consume_ple_yield(aerovm_machine_t *machine, uint32_t hart);
uint32_t aerovm_host_online_cpus(void);
void aerovm_reset(aerovm_machine_t *machine, uint32_t hart, uint64_t entry_pc);

/* Sparse physical RAM access */
bool aerovm_ram_read(const aerovm_machine_t *machine, uint64_t phys_addr, void *dst, size_t len);
bool aerovm_ram_write(aerovm_machine_t *machine, uint64_t phys_addr, const void *src, size_t len);
bool aerovm_ram_zero(aerovm_machine_t *machine, uint64_t phys_addr, size_t len);
uint64_t aerovm_ram_base(const aerovm_machine_t *machine);
uint64_t aerovm_ram_size(const aerovm_machine_t *machine);
void aerovm_ram_clear(aerovm_machine_t *machine);

/* Per-hart architectural state helpers */
uint64_t aerovm_get_reg(const aerovm_machine_t *machine, uint32_t hart, uint32_t index);
void aerovm_set_reg(aerovm_machine_t *machine, uint32_t hart, uint32_t index, uint64_t value);
uint64_t aerovm_get_pc(const aerovm_machine_t *machine, uint32_t hart);
void aerovm_set_pc(aerovm_machine_t *machine, uint32_t hart, uint64_t pc);
void aerovm_set_privilege(aerovm_machine_t *machine, uint32_t hart, int privilege);

/* JIT control */
void aerovm_set_jit_enabled(aerovm_machine_t *machine, bool enabled);
bool aerovm_is_jit_active(const aerovm_machine_t *machine, uint32_t hart);
int32_t aerovm_jit_compiled_blocks(const aerovm_machine_t *machine, uint32_t hart);
uint64_t aerovm_jit_total_compiled_blocks(const aerovm_machine_t *machine, uint32_t hart);
uint64_t aerovm_jit_cache_flushes(const aerovm_machine_t *machine, uint32_t hart);
uint64_t aerovm_jit_exec_steps(const aerovm_machine_t *machine, uint32_t hart);

/* Execution and MMIO handoff */
int aerovm_run_slice(aerovm_machine_t *machine, uint32_t hart, int32_t max_steps,
                      const aerovm_clint_t *clint, aerovm_slice_result_t *out);
/* Complete a pending MMIO exit; returns true only if a fault became an unhandled trap. */
bool aerovm_complete_mmio(aerovm_machine_t *machine, uint32_t hart, uint64_t read_value,
                           bool fault, uint64_t fault_cause, uint64_t fault_tval);
void aerovm_advance_pc_after_ecall(aerovm_machine_t *machine, uint32_t hart);
void aerovm_set_mip(aerovm_machine_t *machine, uint32_t hart, uint64_t mip);
void aerovm_update_mip_bits(aerovm_machine_t *machine, uint32_t hart,
                             uint64_t set_bits, uint64_t clear_bits);
uint64_t aerovm_get_mip(const aerovm_machine_t *machine, uint32_t hart);
void aerovm_set_host_sbi_enabled(aerovm_machine_t *machine, bool enabled);
void aerovm_set_sbi_identity(aerovm_machine_t *machine, uint64_t impl_id, uint64_t impl_version);
uint64_t aerovm_get_sbi_impl_id(const aerovm_machine_t *machine);
void aerovm_sbi_stats(const aerovm_machine_t *machine, uint32_t hart,
                       uint64_t *out_fastpath_calls, uint64_t *out_slowpath_calls);
void aerovm_flush_tlb(aerovm_machine_t *machine, uint32_t hart);
void aerovm_flush_jit(aerovm_machine_t *machine, uint32_t hart);
/* Thread-safe remote TLB/JIT fence queue for MTTCG control/device code. */
uint64_t aerovm_enqueue_rfence(aerovm_machine_t *machine, uint32_t hart, uint32_t mask,
                                uint64_t va, uint64_t size);
uint64_t aerovm_rfence_ack_seq(const aerovm_machine_t *machine, uint32_t hart);
bool aerovm_poll_hart_async(aerovm_machine_t *machine, uint32_t hart);
/* Shared 10 MHz wall-clock mtimer anchor (for MTTCG / interactive real-time time). */
void aerovm_set_live_wallclock(aerovm_machine_t *machine, uint64_t anchor_mtime, bool enabled);
bool aerovm_get_live_mtime(const aerovm_machine_t *machine, uint64_t *out_mtime);
/* Freeze instruction-ticked CLINT time advancement while asynchronous host I/O is pending. */
void aerovm_set_io_time_hold(aerovm_machine_t *machine, bool hold);
bool aerovm_get_io_time_hold(const aerovm_machine_t *machine);
void aerovm_set_hart_state(aerovm_machine_t *machine, uint32_t hart, int state);
int aerovm_get_hart_state(const aerovm_machine_t *machine, uint32_t hart);
typedef void (*aerovm_hart_wake_fn)(void *user, uint32_t target_hart);
void aerovm_set_hart_wake_cb(aerovm_machine_t *machine, aerovm_hart_wake_fn fn, void *user);
void aerovm_set_mttcg_active(aerovm_machine_t *machine, bool active);
void aerovm_request_stop_all(aerovm_machine_t *machine);
void aerovm_clear_stop_all(aerovm_machine_t *machine);
bool aerovm_hart_has_wake_event(aerovm_machine_t *machine, uint32_t hart, uint64_t now_ticks);
uint64_t aerovm_hart_wake_irq_mask(const aerovm_machine_t *machine, uint32_t hart);
uint64_t aerovm_hart_next_timer_deadline(const aerovm_machine_t *machine, uint32_t hart);
/* Reset a hart into Supervisor mode with Host SBI enabled and a0=0, a1=dtb_pa. */
void aerovm_boot_supervisor(aerovm_machine_t *machine, uint32_t hart, uint64_t entry_pc,
                             uint64_t dtb_pa);

/* Optional trap-time EBREAK hook (evaluated ONLY on cold breakpoint trap exit;
 * adds zero steady-state JIT branches and zero fields to aerovm_cpu_t). */
#ifndef AEROVM_EBREAK_HOOK_DEFINED
#define AEROVM_EBREAK_HOOK_DEFINED
enum {
    AEROVM_EBREAK_PASSTHROUGH = 0, /* Deliver normal architectural breakpoint trap */
    AEROVM_EBREAK_HANDLED     = 1, /* Handled in-place (hook updated regs/pc; retire & continue) */
    AEROVM_EBREAK_HALT        = 2  /* Handled & request immediate slice/VM stop */
};
typedef int (*aerovm_ebreak_hook_fn)(aerovm_machine_t *machine, uint32_t hart,
                                      uint64_t pc, void *user);
#endif /* AEROVM_EBREAK_HOOK_DEFINED */
void aerovm_set_ebreak_hook(aerovm_machine_t *machine, aerovm_ebreak_hook_fn fn, void *user);

#ifndef AEROVM_ISA_TYPES_DEFINED
#define AEROVM_ISA_TYPES_DEFINED

/* Configurable RISC-V ISA extension bitmask (aerovm_isa_config_t::ext_mask) */
#define AEROVM_EXT_I          (1ULL << 0)
#define AEROVM_EXT_M          (1ULL << 1)
#define AEROVM_EXT_A          (1ULL << 2)
#define AEROVM_EXT_F          (1ULL << 3)
#define AEROVM_EXT_D          (1ULL << 4)
#define AEROVM_EXT_C          (1ULL << 5)
#define AEROVM_EXT_V          (1ULL << 6)
#define AEROVM_EXT_ZICSR      (1ULL << 7)
#define AEROVM_EXT_ZIFENCEI   (1ULL << 8)
#define AEROVM_EXT_ZBA        (1ULL << 9)
#define AEROVM_EXT_ZBB        (1ULL << 10)
#define AEROVM_EXT_ZBS        (1ULL << 11)
#define AEROVM_EXT_ZICBOZ     (1ULL << 12)
#define AEROVM_EXT_ZICOND     (1ULL << 13)
#define AEROVM_EXT_SSTC       (1ULL << 14)
#define AEROVM_EXT_SVINVAL    (1ULL << 15)
#define AEROVM_EXT_XTHEAD     (1ULL << 16)

#define AEROVM_EXT_G (AEROVM_EXT_I | AEROVM_EXT_M | AEROVM_EXT_A | AEROVM_EXT_F | \
                       AEROVM_EXT_D | AEROVM_EXT_ZICSR | AEROVM_EXT_ZIFENCEI)
#define AEROVM_EXT_RV64GCV_DEFAULT (AEROVM_EXT_G | AEROVM_EXT_C | AEROVM_EXT_V | \
                                     AEROVM_EXT_ZBA | AEROVM_EXT_ZBB | AEROVM_EXT_ZBS | \
                                     AEROVM_EXT_ZICBOZ | AEROVM_EXT_ZICOND)
#define AEROVM_EXT_MAX (AEROVM_EXT_RV64GCV_DEFAULT | AEROVM_EXT_SSTC | AEROVM_EXT_SVINVAL)

/* Privilege mode flags (aerovm_isa_config_t::priv_mask) */
#define AEROVM_PRIV_M   (1U << 0)
#define AEROVM_PRIV_S   (1U << 1)
#define AEROVM_PRIV_U   (1U << 2)
#define AEROVM_PRIV_MSU (AEROVM_PRIV_M | AEROVM_PRIV_S | AEROVM_PRIV_U)

/* Virtual-memory translation modes (aerovm_isa_config_t::mmu_modes) */
#define AEROVM_MMU_BARE (1U << 0)
#define AEROVM_MMU_SV39 (1U << 1)
#define AEROVM_MMU_SV48 (1U << 2)
#define AEROVM_MMU_SV57 (1U << 3)

typedef struct aerovm_isa_config {
    uint64_t ext_mask;
    uint32_t priv_mask;
    uint32_t mmu_modes;
    uint16_t vlen_bits;
    uint16_t cbom_bytes;
    uint64_t mvendorid;
    uint64_t marchid;
    uint64_t mimpid;
} aerovm_isa_config_t;

typedef struct aerovm_cpu_profile {
    const char *name;
    const char *description;
    aerovm_isa_config_t isa;
} aerovm_cpu_profile_t;

typedef struct aerovm_machine aerovm_machine_t;
typedef bool (*aerovm_custom_insn_fn)(aerovm_machine_t *machine, uint32_t hart,
                                       uint32_t insn, void *user, uint64_t *io_next_pc);
typedef bool (*aerovm_custom_csr_read_fn)(aerovm_machine_t *machine, uint32_t hart,
                                           uint32_t csr, int priv, void *user, uint64_t *out_value);
typedef bool (*aerovm_custom_csr_write_fn)(aerovm_machine_t *machine, uint32_t hart,
                                            uint32_t csr, int priv, uint64_t value, void *user);

#endif /* AEROVM_ISA_TYPES_DEFINED */

/* --- Configurable ISA Extensions, CPU Core Profiles & Custom Instructions/CSRs --- */
size_t aerovm_cpu_profile_count(void);
const aerovm_cpu_profile_t *aerovm_cpu_profile_at(size_t index);
const aerovm_cpu_profile_t *aerovm_find_cpu_profile(const char *name);
bool aerovm_register_cpu_profile(const aerovm_cpu_profile_t *profile);
bool aerovm_parse_isa_string(const char *isa_str, aerovm_isa_config_t *io_cfg);
size_t aerovm_format_isa_string(const aerovm_isa_config_t *cfg, char *buf, size_t cap);
const char *aerovm_format_mmu_type(uint32_t mmu_modes);

bool aerovm_set_hart_isa(aerovm_machine_t *machine, uint32_t hart, const aerovm_isa_config_t *cfg);
bool aerovm_get_hart_isa(const aerovm_machine_t *machine, uint32_t hart, aerovm_isa_config_t *out_cfg);
bool aerovm_set_hart_profile(aerovm_machine_t *machine, uint32_t hart, const char *profile_or_isa);
bool aerovm_set_cpu_profile(aerovm_machine_t *machine, const char *profile_or_isa);
bool aerovm_is_hart_isa_customized(const aerovm_machine_t *machine, uint32_t hart);

/* Custom opcode slots: 0 -> custom-0 (0x0B), 1 -> custom-1 (0x2B), 2 -> custom-2 (0x5B), 3 -> custom-3 (0x7B) */
bool aerovm_register_custom_insn(aerovm_machine_t *machine, uint32_t custom_slot,
                                  aerovm_custom_insn_fn fn, void *user);
bool aerovm_register_custom_csr(aerovm_machine_t *machine,
                                 aerovm_custom_csr_read_fn read_fn,
                                 aerovm_custom_csr_write_fn write_fn,
                                 void *user);
uint64_t aerovm_read_csr_debug(const aerovm_machine_t *machine, uint32_t hart, uint32_t csr);
bool aerovm_write_csr_debug(aerovm_machine_t *machine, uint32_t hart, uint32_t csr, uint64_t value);
uint64_t aerovm_get_freg(const aerovm_machine_t *machine, uint32_t hart, uint32_t index);
void aerovm_set_freg(aerovm_machine_t *machine, uint32_t hart, uint32_t index, uint64_t value);
int aerovm_get_privilege(const aerovm_machine_t *machine, uint32_t hart);
bool aerovm_debug_translate_va(const aerovm_machine_t *machine, uint32_t hart,
                                uint64_t va, uint64_t *out_pa);
bool aerovm_debug_mem_read(const aerovm_machine_t *machine, uint32_t hart,
                            uint64_t addr, void *dst, size_t len);
bool aerovm_debug_mem_write(aerovm_machine_t *machine, uint32_t hart,
                             uint64_t addr, const void *src, size_t len);

/* --- Multi-Slot Physical Memory Regions (SRAM / BootROM alongside Primary DDR) --- */
#define AEROVM_MAX_AUX_MEM_REGIONS 4U

bool aerovm_machine_add_memory_region(aerovm_machine_t *machine, uint64_t base, uint64_t size,
                                       bool read_only, const char *name);
size_t aerovm_machine_memory_region_count(const aerovm_machine_t *machine);
bool aerovm_machine_memory_region_at(const aerovm_machine_t *machine, size_t index,
                                      uint64_t *out_base, uint64_t *out_size,
                                      bool *out_read_only, const char **out_name);

/* --- Declarative Board Topologies (--machine presets) --- */
#ifndef AEROVM_BOARD_TYPES_DEFINED
#define AEROVM_BOARD_TYPES_DEFINED
#define AEROVM_BOARD_MAX_MEM_REGIONS   4U
#define AEROVM_BOARD_MAX_HART_PROFILES 8U

#define AEROVM_BOARD_FEAT_PLIC   (1U << 0)
#define AEROVM_BOARD_FEAT_CLINT  (1U << 1)
#define AEROVM_BOARD_FEAT_UART   (1U << 2)
#define AEROVM_BOARD_FEAT_SYSCON (1U << 3)
#define AEROVM_BOARD_FEAT_RTC    (1U << 4)
#define AEROVM_BOARD_FEAT_FWCFG  (1U << 5)
#define AEROVM_BOARD_FEAT_DMA    (1U << 6)
#define AEROVM_BOARD_FEAT_PCI    (1U << 7)

typedef struct aerovm_mem_region_desc {
    const char *name;
    uint64_t base;
    uint64_t size;
    bool read_only;
} aerovm_mem_region_desc_t;

typedef struct aerovm_board_desc {
    const char *name;
    const char *description;
    const char *default_cpu_profile;
    const char *hart_cpu_profiles[AEROVM_BOARD_MAX_HART_PROFILES];
    uint32_t default_harts;
    uint64_t ram_base;
    uint64_t default_ram_size;
    uint64_t reset_vector;
    uint64_t uart_base;
    uint32_t features;
    uint32_t aux_mem_count;
    aerovm_mem_region_desc_t aux_mem[AEROVM_BOARD_MAX_MEM_REGIONS];
    aerovm_arch_t arch;
} aerovm_board_desc_t;
#endif /* AEROVM_BOARD_TYPES_DEFINED */

size_t aerovm_board_count(void);
const aerovm_board_desc_t *aerovm_board_at(size_t index);
const aerovm_board_desc_t *aerovm_board_find(const char *name);
bool aerovm_register_board(const aerovm_board_desc_t *board);
bool aerovm_board_apply_machine(const aerovm_board_desc_t *board,
                                 aerovm_machine_t *machine,
                                 const char *cpu_override);
bool aerovm_board_apply_devices(const aerovm_board_desc_t *board,
                                 aerovm_machine_t *machine,
                                 aerovm_plic_t *plic);

/* --- Zero-Recompile Extensibility: `compatible` Drivers, `.board` Manifests, Reverse `.dtb` & Plugins --- */
#ifndef AEROVM_EXT_PROBE_TYPES_DEFINED
#define AEROVM_EXT_PROBE_TYPES_DEFINED
typedef struct aerovm_fdt_prop_view {
    const char *name;
    const uint8_t *data;
    size_t len;
} aerovm_fdt_prop_view_t;

typedef struct aerovm_driver_probe_ctx {
    aerovm_machine_t *machine;
    aerovm_plic_t *plic;
    const char *node_name;
    const char *compatible;
    uint64_t reg_base;
    uint64_t reg_size;
    int irq;
    const char *args;
    const aerovm_fdt_prop_view_t *props;
    size_t prop_count;
} aerovm_driver_probe_ctx_t;

typedef bool (*aerovm_driver_probe_fn)(const aerovm_driver_probe_ctx_t *ctx, void *driver_user);
typedef bool (*aerovm_machine_init_fn)(aerovm_machine_t *machine, aerovm_plic_t *plic, void *user);
#endif /* AEROVM_EXT_PROBE_TYPES_DEFINED */

bool aerovm_register_driver(const char *compatible, aerovm_driver_probe_fn probe, void *driver_user);
bool aerovm_probe_compatible_device(const aerovm_driver_probe_ctx_t *ctx);
bool aerovm_probe_device_spec_string(aerovm_machine_t *machine, aerovm_plic_t *plic, const char *spec);
size_t aerovm_driver_count(void);
const char *aerovm_driver_compatible_at(size_t index);

bool aerovm_fdt_prop_find(const aerovm_driver_probe_ctx_t *ctx, const char *name,
                           const uint8_t **out_data, size_t *out_len);
bool aerovm_fdt_prop_read_u32(const aerovm_driver_probe_ctx_t *ctx, const char *name, uint32_t *out_val);
bool aerovm_fdt_prop_read_u64(const aerovm_driver_probe_ctx_t *ctx, const char *name, uint64_t *out_val);
const char *aerovm_fdt_prop_read_string(const aerovm_driver_probe_ctx_t *ctx, const char *name);

bool aerovm_load_board_manifest(const char *manifest_text, const char **out_board_name);
bool aerovm_load_board_file(const char *path, const char **out_board_name);
size_t aerovm_load_board_dir(const char *dir_path);
void aerovm_discover_default_boards(void);

typedef struct aerovm_dtb_board_info {
    char model[128];
    char bootargs[512];
    uint64_t ram_base;
    uint64_t ram_size;
    uint64_t reset_vector;
    uint64_t uart_base;
    uint32_t num_harts;
    uint32_t features;
    char hart_isa[AEROVM_BOARD_MAX_HART_PROFILES][128];
    uint32_t aux_mem_count;
    char aux_mem_names[AEROVM_BOARD_MAX_MEM_REGIONS][64];
    aerovm_mem_region_desc_t aux_mem[AEROVM_BOARD_MAX_MEM_REGIONS];
} aerovm_dtb_board_info_t;

bool aerovm_fdt_inspect_dtb(const void *dtb, size_t dtb_len, aerovm_dtb_board_info_t *out_info);
bool aerovm_machine_apply_dtb_topology(aerovm_machine_t *machine,
                                        const aerovm_dtb_board_info_t *info,
                                        const char *cpu_override);
bool aerovm_machine_apply_dtb_devices(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                       const void *dtb, size_t dtb_len, size_t *out_probed_count);
aerovm_machine_t *aerovm_create_from_dtb(const void *dtb, size_t dtb_len,
                                           aerovm_plic_t **out_plic,
                                           const char *cpu_override);

bool aerovm_register_machine_init(aerovm_machine_init_fn fn, void *user);
bool aerovm_notify_machine_init(aerovm_machine_t *machine, aerovm_plic_t *plic);
bool aerovm_plugin_load(const char *path, const char *plugin_args);
size_t aerovm_plugin_load_dir(const char *dir_path);
size_t aerovm_plugin_count(void);

/* --- Pluggable JIT Optimization Passes, Loop Idioms & Dynamic Host Backends --- */
#ifndef AEROVM_JIT_EXT_TYPES_DEFINED
#define AEROVM_JIT_EXT_TYPES_DEFINED

#define AEROVM_JIT_IR_MAX_INSNS 256U

/* Decoded instruction classification (`aerovm_jit_insn_t::ikind`) */
#define AEROVM_IKIND_INLINE     0U
#define AEROVM_IKIND_FP_MID     1U
#define AEROVM_IKIND_SYS_HELPER 2U
#define AEROVM_IKIND_ILLEGAL    3U
#define AEROVM_IKIND_VEC_MID    4U

/* Rewritable IR slot lifecycle state (`aerovm_jit_opt_plan_t::state[i]`) */
#define AEROVM_JIT_IR_NORMAL       0U /* Unclaimed scalar instruction */
#define AEROVM_JIT_IR_DEAD_SKIP    1U /* Dead intermediate elided by a Super-Op */
#define AEROVM_JIT_IR_LIVE_TEMP    2U /* Live intermediate evaluated normally, locked from deletion */
#define AEROVM_JIT_IR_SUPEROP_HEAD 3U /* Fused Super-Op head carrying `plan->sop[i]` */

/* Target-independent Super-Op opcodes (`aerovm_jit_superop_t::kind`) */
#define AEROVM_JIT_SOP_NONE           0U
#define AEROVM_JIT_SOP_ROR            1U /* dst = ror{64,32}(src0, imm0); flags bit0 = is_w */
#define AEROVM_JIT_SOP_NOT_LOGIC      2U /* dst = src1 {^,|,&} ~src0; imm0 = f3 (4=XNOR,6=ORN,7=ANDN) */
#define AEROVM_JIT_SOP_SCALED_ADDR_UW 3U /* dst = src0(base) + (zext32(src1(idx)) << imm0(shift)) */
#define AEROVM_JIT_SOP_BITFIELD_EXT   4U /* dst = (src0 >> imm0) & ((1<<imm1)-1); flags bit0 = is_w */
#define AEROVM_JIT_SOP_WIDTH_EXT      5U /* dst = {s,z}ext(src0, imm0(width)); flags bit0 = is_arith */
#define AEROVM_JIT_SOP_INT_MADD       6U /* dst = src2(acc) + src0(a) * src1(b); flags bit0 = is_w */
#define AEROVM_JIT_SOP_ALU_IMM32      7U /* dst = src0 {+,^,|,&} simm32; imm0 = f3(0/4/6/7), flags bit0 = is_w */

/* Single-pass Pass-1 TB trait bitmask (`tb_traits` / `req_tb_traits`) */
#define AEROVM_JIT_TRAIT_LAZY_S32   (1ULL << 0)
#define AEROVM_JIT_TRAIT_WORD_PROD  (1ULL << 1)
#define AEROVM_JIT_TRAIT_IMM_SHIFT1 (1ULL << 2)
#define AEROVM_JIT_TRAIT_IMM_SHIFT2 (1ULL << 3)
#define AEROVM_JIT_TRAIT_NOT_IMM    (1ULL << 4)
#define AEROVM_JIT_TRAIT_MUL        (1ULL << 5)
#define AEROVM_JIT_TRAIT_MULTI_LOAD (1ULL << 6)
#define AEROVM_JIT_TRAIT_ALU_IMM2   (1ULL << 7)
#define AEROVM_JIT_TRAIT_SELF_LOOP  (1ULL << 8)
#define AEROVM_JIT_TRAIT_LEN_GE_2   (1ULL << 9)
#define AEROVM_JIT_TRAIT_LEN_GE_3   (1ULL << 10)
#define AEROVM_JIT_TRAIT_CUSTOM_OP   (1ULL << 11)
#define AEROVM_JIT_TRAIT_MULTI_STORE (1ULL << 12)
#define AEROVM_JIT_TRAIT_SCALED_ADDR (1ULL << 13)

/* Target backend lowering capability bitmask (`caps->cap_mask` / `req_target_caps`) */
#define AEROVM_JIT_CAP_ROR          (1ULL << 0)
#define AEROVM_JIT_CAP_NOT_COMBINE  (1ULL << 1)
#define AEROVM_JIT_CAP_ADDR_ZEXT    (1ULL << 2)
#define AEROVM_JIT_CAP_BITFIELD_EXT (1ULL << 3)
#define AEROVM_JIT_CAP_WIDTH_EXT    (1ULL << 4)
#define AEROVM_JIT_CAP_INT_MADD     (1ULL << 5)
#define AEROVM_JIT_CAP_LOAD_BURST   (1ULL << 6)
#define AEROVM_JIT_CAP_ALU_IMM32    (1ULL << 7)

/* Host CPU hardware capability flags (`arena->host_caps` / `idiom->req_host_caps`) */
#define AEROVM_HOST_CAP_BMI2        (1ULL << 0)
#define AEROVM_HOST_CAP_AVX         (1ULL << 1)
#define AEROVM_HOST_CAP_FMA3        (1ULL << 2)
#define AEROVM_HOST_CAP_SHA2        (1ULL << 3)
#define AEROVM_HOST_CAP_POPCNT      (1ULL << 4)
#define AEROVM_HOST_CAP_LZCNT       (1ULL << 5)
#define AEROVM_HOST_CAP_TZCNT       (1ULL << 6)
#define AEROVM_HOST_CAP_SIMD128     (1ULL << 7)

typedef struct aerovm_jit_insn {
    uint64_t pc;
    uint32_t insn;
    uint16_t page_off;     /* offset within cur_va_page (0..0xFFE) */
    uint16_t jal_link_off; /* offset within cur_va_page for inlined JAL link */
    uint8_t  len;
    uint8_t  opcode;
    uint8_t  rd, rs1, rs2, rs3;
    uint8_t  f3, f7;
    uint8_t  ikind;
    bool     is_inlined_jal;
} aerovm_jit_insn_t;

typedef struct aerovm_jit_superop {
    uint8_t kind;
    uint8_t dst;
    uint8_t src0;
    uint8_t src1;
    uint8_t src2;
    uint8_t imm0;
    uint8_t imm1;
    uint8_t flags;
    int32_t simm32;
} aerovm_jit_superop_t;

typedef struct aerovm_jit_load_burst {
    uint8_t  len;      /* >= 2 at burst head, 0 otherwise */
    uint8_t  member;   /* 1 for non-head members covered by an earlier burst head */
    uint8_t  base;     /* shared rs1 (1..31) */
    int16_t  min_off;  /* minimum byte offset from base */
    uint16_t span;     /* (max_last - min_off + 1), in 1..4096 */
} aerovm_jit_load_burst_t;

typedef struct aerovm_jit_target_caps {
    uint64_t cap_mask;            /* AEROVM_JIT_CAP_* bitmask */
    uint64_t ext_zero_mask;       /* bit w (1..63): single-insn zero-extract of low w bits */
    uint64_t ext_sign_mask;       /* bit w (1..63): single-insn sign-extract of low w bits */
    uint8_t  not_combine_mask;    /* bit f3 (4=XNOR, 6=ORN, 7=ANDN) */
    uint8_t  max_addr_zext_shift; /* max k for base + (zext32(idx) << k) */
} aerovm_jit_target_caps_t;

typedef struct aerovm_jit_opt_plan {
    uint32_t                 s32_before[AEROVM_JIT_IR_MAX_INSNS];
    uint8_t                  omit_ext[AEROVM_JIT_IR_MAX_INSNS];
    uint8_t                  state[AEROVM_JIT_IR_MAX_INSNS];
    aerovm_jit_superop_t    sop[AEROVM_JIT_IR_MAX_INSNS];
    aerovm_jit_load_burst_t burst[AEROVM_JIT_IR_MAX_INSNS];
    uint32_t                 load_clobber_mask;
    uint64_t                 tb_traits;
    bool                     has_s32;
    bool                     has_omit_ext;
    bool                     has_state;
    bool                     has_any_superop;
    bool                     has_burst;
} aerovm_jit_opt_plan_t;

typedef struct aerovm_jit_opt_ctx {
    const aerovm_jit_insn_t        *insns;
    uint32_t                         count;
    uint64_t                         tb_traits;
    const aerovm_jit_target_caps_t *caps;
    bool                             lazy_s32;
    aerovm_jit_opt_plan_t          *plan;
} aerovm_jit_opt_ctx_t;

typedef uint32_t (*aerovm_jit_opt_pass_fn)(aerovm_jit_opt_ctx_t *ctx, void *user);

typedef struct aerovm_jit_opt_pass {
    const char             *name;
    const char             *description;
    uint32_t                phase_order;     /* 100=dataflow, 200=ALU superops, 300=memory */
    uint64_t                req_tb_traits;   /* AEROVM_JIT_TRAIT_* fast bitmask filter */
    uint64_t                req_target_caps; /* AEROVM_JIT_CAP_* backend requirement */
    aerovm_jit_opt_pass_fn run;
    void                   *user;
} aerovm_jit_opt_pass_t;

/* Pluggable TB Loop / Macro-Idiom Native Accelerator */
typedef bool (*aerovm_jit_idiom_match_fn)(void *cpu_ctx,
                                           const aerovm_jit_insn_t *insns,
                                           uint32_t count,
                                           bool is_self_loop,
                                           uint32_t tb_flags,
                                           uint64_t start_pc,
                                           void *user,
                                           uint64_t *out_exit_pc,
                                           uint64_t *out_meta);

typedef int64_t (*aerovm_jit_idiom_exec_fn)(void *cpu_ctx, uint64_t budget, uint64_t meta);

typedef struct aerovm_jit_idiom {
    const char                *name;
    const char                *description;
    uint64_t                   req_host_caps;
    bool                       loop_only;
    bool                       forbid_smp;
    bool                       is_4arg_pc;
    aerovm_jit_idiom_match_fn match;
    aerovm_jit_idiom_exec_fn  exec;
    uintptr_t                  raw_fn_addr;
    void                      *user;
} aerovm_jit_idiom_t;

typedef struct aerovm_jit_idiom_match {
    uintptr_t fn_addr;
    uint64_t  exit_pc;
    uint64_t  meta;
    bool      is_4arg_pc;
} aerovm_jit_idiom_match_t;

/* Pass-1 Frontend summary passed uniformly to all static & dynamic JIT backends */
typedef struct aerovm_jit_tb_front {
    const aerovm_jit_insn_t *insns;
    uint16_t                  count;
    uint64_t                  start_pc;
    uint64_t                  cur_pc;
    uint64_t                  page_base_va;
    uint32_t                  ram_page_4k;
    uint32_t                  flags;
    uint32_t                  load_clobber_mask;
    uint64_t                  tb_traits;
    uint64_t                  compile_vtype_hint;
    bool                      tb_traits_valid;
    bool                      ended_with_term;
    bool                      is_cross_page_tb;
    bool                      is_self_loop;
    bool                      is_single_step;
    bool                      tb_uses_fp_flags;
    bool                      tb_writes_fp;
    bool                      has_slow_before_first_fp_write;
    uint16_t                 *gpr_score;
    const bool               *gpr_written;
    const uint16_t           *fpr_d_score;
    const bool               *fpr_d_written;
    const bool               *fpr_used_s;
    void                     *hot_tb_ptr;
} aerovm_jit_tb_front_t;

/* Dynamic Host JIT Backend Code Arena & Frozen Core ABI Descriptor */
typedef struct aerovm_jit_code_arena {
    void    *jit_handle; /* opaque rv64_jit_state_t* passed to os_publish_code */
    uint8_t *exec_base;  /* executable RX mapping base */
    uint8_t *write_base; /* writable RW alias base (equals exec_base when single-mapped) */
    uint32_t alloc_size;
    uint32_t main_cap;
    bool     is_smp;
    uint64_t host_caps;
} aerovm_jit_code_arena_t;

typedef int64_t (*aerovm_jit_enter_fn)(void *cpu_ctx, int64_t budget, void *tb_exec_entry);

typedef struct aerovm_jit_core_abi {
    uint32_t abi_version;
    uint32_t sizeof_cpu;
    uint32_t off_regs;
    uint32_t off_fregs;
    uint32_t off_vregs;
    uint32_t off_pc;
    uint32_t off_cur_va_page;
    uint32_t off_privilege;
    uint32_t off_mstatus;
    uint32_t off_satp;
    uint32_t off_async_exit_flags;
    uint32_t off_softmmu_r_active;
    uint32_t off_softmmu_w_fast;
    uint32_t off_jit_l1_cache;
    uint32_t off_jit_l1_tag;
    uint32_t off_jit_icache;
    uint32_t off_jit_exit_code;
    uint32_t off_jit_need_interp;
    uint32_t off_jit_last_patch_off;
    uint32_t off_jit_last_patch_flags;
    uint32_t off_jit_last_patch_pa_page;
    uint32_t off_jit_last_patch_is_cross;

    /* Core compiler services & C execution helpers callable by external JIT backends */
    void (*run_opt_passes)(const aerovm_jit_insn_t *insns, uint32_t count,
                           const aerovm_jit_target_caps_t *caps,
                           bool lazy_s32, bool tier0,
                           uint64_t precomputed_traits, uint32_t precomputed_clobber,
                           bool traits_valid, aerovm_jit_opt_plan_t *out_plan);
    bool (*match_idiom)(void *cpu_ctx, const aerovm_jit_insn_t *insns, uint32_t count,
                        bool is_self_loop, uint32_t tb_flags, uint64_t start_pc,
                        uint64_t host_caps, bool is_smp,
                        aerovm_jit_idiom_match_t *out_match);
    void (*os_publish_code)(void *jit_handle, uint32_t from_off, uint32_t to_off);
    int  (*step_guest_insn)(void *cpu_ctx, uint32_t insn, uint64_t pc, uint8_t len);
} aerovm_jit_core_abi_t;

typedef struct aerovm_jit_backend {
    const char *name;
    const char *host_arch;
    const char *description;
    uint16_t    max_tb_insns;
    uint16_t    retry_insns;
    uint32_t    max_tb_bytes;
    bool        supports_tier0;
    bool        allow_tail_self_loop;
    uint8_t     tier0_entry_patch_disp;

    bool (*init_hart)(const aerovm_jit_code_arena_t *arena,
                      const aerovm_jit_core_abi_t *core_abi,
                      void *backend_user,
                      uint32_t *out_trampoline_end,
                      aerovm_jit_enter_fn *out_enter_fn,
                      void **out_hart_priv);

    void (*destroy_hart)(void *hart_priv, void *backend_user);

    uint32_t (*compile_tb)(const aerovm_jit_code_arena_t *arena,
                           void *hart_priv,
                           void *cpu_ctx,
                           const aerovm_jit_tb_front_t *front,
                           uint32_t tb_start_off,
                           uint32_t tb_buf_cap,
                           bool is_tier0,
                           void *backend_user);

    void (*patch_chain)(const aerovm_jit_code_arena_t *arena,
                        void *hart_priv,
                        uint32_t patch_off,
                        uint32_t target_off,
                        void *backend_user);

    void (*patch_cross_l1_fallback)(const aerovm_jit_code_arena_t *arena,
                                    void *hart_priv,
                                    uint32_t pending_patch_off,
                                    void *backend_user);

    void *backend_user;
} aerovm_jit_backend_t;

#endif /* AEROVM_JIT_EXT_TYPES_DEFINED */

bool aerovm_register_jit_opt_pass(const aerovm_jit_opt_pass_t *pass);
size_t aerovm_jit_opt_pass_count(void);
const aerovm_jit_opt_pass_t *aerovm_jit_opt_pass_at(size_t index);
bool aerovm_jit_opt_pass_is_enabled(size_t index);
bool aerovm_jit_opt_pass_set_enabled(const char *name, bool enabled);
bool aerovm_jit_opt_pass_set_only_csv(const char *csv_names);
void aerovm_jit_opt_pass_stats(size_t index, uint64_t *out_invocations, uint64_t *out_hits);
void aerovm_jit_opt_pass_reset_stats(void);

bool aerovm_register_jit_idiom(const aerovm_jit_idiom_t *idiom);
size_t aerovm_jit_idiom_count(void);
const aerovm_jit_idiom_t *aerovm_jit_idiom_at(size_t index);
bool aerovm_jit_idiom_is_enabled(size_t index);
bool aerovm_jit_idiom_set_enabled(const char *name, bool enabled);
uint64_t aerovm_jit_idiom_matches(size_t index);
void aerovm_jit_idiom_reset_stats(void);

bool aerovm_register_jit_backend(const aerovm_jit_backend_t *backend);
size_t aerovm_jit_backend_count(void);
const aerovm_jit_backend_t *aerovm_jit_backend_at(size_t index);
const aerovm_jit_backend_t *aerovm_jit_active_backend(void);
bool aerovm_select_jit_backend(const char *name_or_plugin_path);

uint64_t *aerovm_jit_cpu_regs(void *cpu_ctx);
uint8_t *aerovm_jit_cpu_translate_ram(void *cpu_ctx, uint64_t guest_va,
                                       bool is_write, uint32_t *out_page_rem);

#ifndef AEROVM_SBI_EXT_TYPES_DEFINED
#define AEROVM_SBI_EXT_TYPES_DEFINED

/* Pluggable Custom / Vendor / Firmware RISC-V SBI v3.0 Extension Descriptor */
typedef uint64_t (*aerovm_sbi_ext_probe_fn)(aerovm_machine_t *machine, uint32_t eid, void *user);
typedef int64_t  (*aerovm_sbi_ext_handle_fn)(aerovm_machine_t *machine, uint32_t hart,
                                              uint32_t eid, uint32_t fid,
                                              const uint64_t args[6],
                                              uint64_t *out_value, void *user);

typedef struct aerovm_sbi_ext {
    const char               *name;
    uint32_t                  eid_start;
    uint32_t                  eid_end;
    aerovm_sbi_ext_probe_fn  probe;  /* Optional: NULL returns 1 in BASE probe_extension */
    aerovm_sbi_ext_handle_fn handle; /* Required: returns 0 (SBI_SUCCESS) or negative SBI_ERR_* */
    void                     *user;
} aerovm_sbi_ext_t;

#endif /* AEROVM_SBI_EXT_TYPES_DEFINED */

bool aerovm_register_sbi_extension(const aerovm_sbi_ext_t *ext);
size_t aerovm_sbi_extension_count(void);
const aerovm_sbi_ext_t *aerovm_sbi_extension_at(size_t index);


#ifdef __cplusplus
}
#endif

#endif /* AEROVM_VM_H */
