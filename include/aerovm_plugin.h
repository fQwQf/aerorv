#ifndef AEROVM_PLUGIN_H
#define AEROVM_PLUGIN_H

/*
 * Self-Contained Single-Header Dynamic Plugin SDK for AeroVM (ABI v1).
 *
 * External plugins include ONLY this single header (`aerovm_plugin.h`) — with
 * zero dependency on `aerovm.h` or any other repository header — and compile
 * into a standalone shared library (.so / .dylib / .dll) WITHOUT linking
 * against libaerovm:
 *
 *   cc -std=c11 -O3 -shared -fPIC -I./include my_plugin.c -o my_plugin.so
 *
 * Supports zero-recompile extension across both hardware and JIT compilation:
 *   - Hardware plane: `compatible` SoC peripheral drivers, `.board` topologies,
 *     CPU core profiles, custom `0x0B/0x2B/0x5B/0x7B` instructions & custom CSRs
 *   - Compiler plane: Pass-1.5 IR Super-Op optimization passes, TB loop-idiom
 *     native accelerators, and dynamic Host ISA JIT codegen backends
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AEROVM_PLUGIN_ABI_VERSION  1U
#define AEROVM_PLUGIN_ENTRY_SYMBOL "aerovm_plugin_init"

#if defined(_WIN32)
#define AEROVM_PLUGIN_EXPORT __declspec(dllexport)
#elif defined(__GNUC__) || defined(__clang__)
#define AEROVM_PLUGIN_EXPORT __attribute__((visibility("default")))
#else
#define AEROVM_PLUGIN_EXPORT
#endif

typedef struct aerovm_machine aerovm_machine_t;
typedef struct aerovm_plic aerovm_plic_t;
typedef struct aerovm_fdt_writer aerovm_fdt_writer_t;

#ifndef AEROVM_DEVICE_TYPES_DEFINED
#define AEROVM_DEVICE_TYPES_DEFINED

typedef struct aerovm_device aerovm_device_t;

typedef struct aerovm_device_ops {
    uint64_t (*read)(void *ctx, uint64_t offset, uint32_t width);
    void (*write)(void *ctx, uint64_t offset, uint32_t width, uint64_t value);
    void (*reset)(void *ctx);
    void (*tick)(void *ctx, uint64_t now_ns);
    /* Optional self-describing plugin hooks (leave NULL when unused): */
    void (*emit_fdt)(void *ctx, const aerovm_device_t *dev, aerovm_fdt_writer_t *fdt);
    bool (*save_state)(void *ctx, uint8_t **out_data, size_t *out_len);
    bool (*load_state)(void *ctx, const uint8_t *data, size_t len);
} aerovm_device_ops_t;

struct aerovm_device {
    const aerovm_device_ops_t *ops;
    void *ctx;
    uint64_t base;
    uint64_t size;
    const char *name;
};

#endif /* AEROVM_DEVICE_TYPES_DEFINED */

#ifndef AEROVM_ARCH_TYPES_DEFINED
#define AEROVM_ARCH_TYPES_DEFINED
typedef enum aerovm_arch {
    AEROVM_ARCH_RISCV64     = 0,
    AEROVM_ARCH_LOONGARCH64 = 1
} aerovm_arch_t;
#endif /* AEROVM_ARCH_TYPES_DEFINED */

#ifndef AEROVM_ISA_TYPES_DEFINED
#define AEROVM_ISA_TYPES_DEFINED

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

#define AEROVM_PRIV_M   (1U << 0)
#define AEROVM_PRIV_S   (1U << 1)
#define AEROVM_PRIV_U   (1U << 2)
#define AEROVM_PRIV_MSU (AEROVM_PRIV_M | AEROVM_PRIV_S | AEROVM_PRIV_U)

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

typedef bool (*aerovm_custom_insn_fn)(aerovm_machine_t *machine, uint32_t hart,
                                       uint32_t insn, void *user, uint64_t *io_next_pc);
typedef bool (*aerovm_custom_csr_read_fn)(aerovm_machine_t *machine, uint32_t hart,
                                           uint32_t csr, int priv, void *user, uint64_t *out_value);
typedef bool (*aerovm_custom_csr_write_fn)(aerovm_machine_t *machine, uint32_t hart,
                                            uint32_t csr, int priv, uint64_t value, void *user);

#endif /* AEROVM_ISA_TYPES_DEFINED */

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
#define AEROVM_JIT_CAP_STORE_BURST  (1ULL << 8)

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

typedef struct aerovm_host_api {
    uint32_t abi_version;
    uint32_t struct_size;

    /* 1. Runtime hardware registries (callable inside aerovm_plugin_init) */
    bool (*register_driver)(const char *compatible, aerovm_driver_probe_fn probe, void *driver_user);
    bool (*register_board)(const aerovm_board_desc_t *board);
    bool (*register_cpu_profile)(const aerovm_cpu_profile_t *profile);
    bool (*register_machine_init)(aerovm_machine_init_fn fn, void *user);
    bool (*load_board_manifest)(const char *manifest_text, const char **out_board_name);

    /* 2. Machine bus, memory & custom ISA hooks (callable inside probe / machine_init) */
    bool (*add_device)(aerovm_machine_t *machine, aerovm_device_t *device);
    bool (*add_owned_device)(aerovm_machine_t *machine, aerovm_device_t *device,
                             void (*destroy_fn)(void *owner), void *owner);
    bool (*add_memory_region)(aerovm_machine_t *machine, uint64_t base, uint64_t size,
                              bool read_only, const char *name);
    bool (*register_custom_insn)(aerovm_machine_t *machine, uint32_t custom_slot,
                                 aerovm_custom_insn_fn fn, void *user);
    bool (*register_custom_csr)(aerovm_machine_t *machine,
                                aerovm_custom_csr_read_fn read_fn,
                                aerovm_custom_csr_write_fn write_fn,
                                void *user);

    /* 3. Physical memory DMA & PLIC interrupt lines (callable at runtime by peripherals) */
    bool (*phys_read)(const aerovm_machine_t *machine, uint64_t phys_addr, void *dst, size_t len);
    bool (*phys_write)(aerovm_machine_t *machine, uint64_t phys_addr, const void *src, size_t len);
    void (*set_irq_level)(aerovm_plic_t *plic, int irq, bool high);
    uint64_t (*get_reg)(const aerovm_machine_t *machine, uint32_t hart, uint32_t index);
    void (*set_reg)(aerovm_machine_t *machine, uint32_t hart, uint32_t index, uint64_t value);

    /* 4. FDT property inspection (during DTB probe) & FDT emission (during dev->ops->emit_fdt) */
    bool (*fdt_prop_find)(const aerovm_driver_probe_ctx_t *ctx, const char *name,
                          const uint8_t **out_data, size_t *out_len);
    bool (*fdt_prop_read_u32)(const aerovm_driver_probe_ctx_t *ctx, const char *name, uint32_t *out_val);
    bool (*fdt_prop_read_u64)(const aerovm_driver_probe_ctx_t *ctx, const char *name, uint64_t *out_val);
    const char *(*fdt_prop_read_string)(const aerovm_driver_probe_ctx_t *ctx, const char *name);

    void (*fdt_begin_node)(aerovm_fdt_writer_t *w, const char *name);
    void (*fdt_end_node)(aerovm_fdt_writer_t *w);
    void (*fdt_prop_empty)(aerovm_fdt_writer_t *w, const char *name);
    void (*fdt_prop_u32)(aerovm_fdt_writer_t *w, const char *name, uint32_t value);
    void (*fdt_prop_u64)(aerovm_fdt_writer_t *w, const char *name, uint64_t value);
    void (*fdt_prop_reg)(aerovm_fdt_writer_t *w, uint64_t base, uint64_t size);
    void (*fdt_prop_plic_irq)(aerovm_fdt_writer_t *w, uint32_t irq);
    void (*fdt_prop_string)(aerovm_fdt_writer_t *w, const char *name, const char *value);

    /* 5. Pluggable JIT Optimizer Passes, Loop Idioms & Dynamic Host JIT Backends */
    bool (*register_jit_opt_pass)(const aerovm_jit_opt_pass_t *pass);
    bool (*register_jit_idiom)(const aerovm_jit_idiom_t *idiom);
    bool (*register_jit_backend)(const aerovm_jit_backend_t *backend);
    uint64_t *(*jit_cpu_regs)(void *cpu_ctx);
    uint8_t *(*jit_cpu_translate_ram)(void *cpu_ctx, uint64_t guest_va,
                                      bool is_write, uint32_t *out_page_rem);

    /* 6. Pluggable Custom / Vendor RISC-V SBI v3.0 Extensions */
    bool (*register_sbi_extension)(const aerovm_sbi_ext_t *ext);
} aerovm_host_api_t;

typedef bool (*aerovm_plugin_init_fn)(const aerovm_host_api_t *host, const char *plugin_args);

#ifdef __cplusplus
}
#endif

#endif /* AEROVM_PLUGIN_H */
