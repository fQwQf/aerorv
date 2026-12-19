#ifndef OCRISCV_H
#define OCRISCV_H

/* Pure C core API for the OC-RISC-V RV64GC emulator (no JVM/JNI dependency).
 * Link with libocriscv.a or libocriscv.so and optionally enable the built-in
 * optimizing JIT (enabled by default for each created hart). */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ocriscv_h264.h"
#include "ocriscv_opus.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ocriscv_machine ocriscv_machine_t;

typedef struct ocriscv_clint {
    uint64_t mtime;
    uint64_t mtimecmp;
    uint64_t stimecmp;
    int sbi_timer_armed;
    int msip;
    int64_t ticks_per_256_insns; /* < 0 selects live 10 MHz wall-clock time */
} ocriscv_clint_t;

typedef struct ocriscv_slice_result {
    int exit_code;
    int64_t steps_executed;
    uint64_t trap_cause;
    uint64_t trap_tval;
    uint64_t mmio_phys_addr;
    uint32_t mmio_width;
    uint64_t mmio_write_val;
    uint64_t new_mtime;
    uint64_t mip;
    uint64_t stimecmp;
    int timer_valid;
    int sbi_timer_armed;
    int fast_uart_tx;
    uint64_t state_dirty;
} ocriscv_slice_result_t;

/* Exit codes returned by ocriscv_run_slice(). */
#define OCRISCV_EXIT_BUDGET         0
#define OCRISCV_EXIT_ECALL          1
#define OCRISCV_EXIT_SBI_ECALL      2
#define OCRISCV_EXIT_WFI            3
#define OCRISCV_EXIT_UNHANDLED_TRAP 4
#define OCRISCV_EXIT_MMIO_READ      5
#define OCRISCV_EXIT_MMIO_WRITE     6

/* Cross-hart remote fence request bits for ocriscv_enqueue_rfence(). */
#define OCRISCV_RFENCE_FENCE_I         (1U << 0)
#define OCRISCV_RFENCE_SFENCE_VMA_ALL  (1U << 1)
#define OCRISCV_RFENCE_SFENCE_VMA_VA   (1U << 2)

/* Pure-C FDT v17 builder configuration for the QEMU-virt-compatible platform. */
#define OCRISCV_FDT_VIRTIO_NET       (1U << 0)
#define OCRISCV_FDT_VIRTIO_CONSOLE   (1U << 1)
#define OCRISCV_FDT_VIRTIO_INPUT     (1U << 2)
#define OCRISCV_FDT_VIRTIO_GPU       (1U << 3)
#define OCRISCV_FDT_GFX_ACCEL        (1U << 4)
#define OCRISCV_FDT_OC_BRIDGE        (1U << 5)
#define OCRISCV_FDT_VIRTIO_SCSI      (1U << 6)
#define OCRISCV_FDT_VIRTIO_SOUND     (1U << 7)
#define OCRISCV_FDT_ISA_SB16         (1U << 8)
#define OCRISCV_FDT_EDK2             (1U << 9)
#define OCRISCV_FDT_PFLASH           (1U << 10)
#define OCRISCV_FDT_FW_CFG           (1U << 11)
#define OCRISCV_FDT_GOLDFISH_RTC     (1U << 12)
#define OCRISCV_FDT_PCI_ECAM         (1U << 13)

typedef struct ocriscv_fdt_config {
    uint64_t ram_base;
    uint64_t ram_size;
    uint64_t initrd_start;
    uint64_t initrd_end;
    const char *bootargs;       /* UTF-8, may be NULL */
    int32_t virtio_blk_count;
    uint32_t flags;             /* OCRISCV_FDT_* */
    uint64_t framebuffer_base;
    uint32_t framebuffer_width;
    uint32_t framebuffer_height;
    uint32_t num_harts;         /* clamped to 1..8 */
    const uint8_t *rng_seed;    /* 64 bytes, or NULL for built-in seed */
} ocriscv_fdt_config_t;

typedef struct ocriscv_machine ocriscv_machine_t;
typedef struct ocriscv_fdt_writer ocriscv_fdt_writer_t;

/* Public FDT v17 node/property writer helpers for self-describing device plugins. */
void ocriscv_fdt_begin_node(ocriscv_fdt_writer_t *w, const char *name);
void ocriscv_fdt_end_node(ocriscv_fdt_writer_t *w);
void ocriscv_fdt_prop_empty(ocriscv_fdt_writer_t *w, const char *name);
void ocriscv_fdt_prop_u32(ocriscv_fdt_writer_t *w, const char *name, uint32_t value);
void ocriscv_fdt_prop_u64(ocriscv_fdt_writer_t *w, const char *name, uint64_t value);
void ocriscv_fdt_prop_u32_array(ocriscv_fdt_writer_t *w, const char *name, const uint32_t *vals, size_t count);
void ocriscv_fdt_prop_u64_array(ocriscv_fdt_writer_t *w, const char *name, const uint64_t *vals, size_t count);
void ocriscv_fdt_prop_reg(ocriscv_fdt_writer_t *w, uint64_t base, uint64_t size);
void ocriscv_fdt_prop_plic_irq(ocriscv_fdt_writer_t *w, uint32_t irq);
void ocriscv_fdt_prop_string(ocriscv_fdt_writer_t *w, const char *name, const char *value);
void ocriscv_fdt_prop_string_list(ocriscv_fdt_writer_t *w, const char *name, const char *const *vals, size_t count);

/* Build an FDT v17 blob. Returns a malloc'd buffer (caller frees) or NULL.
 * ocriscv_fdt_build_for_machine additionally emits per-hart ISA/MMU traits and
 * invokes emit_fdt() on every attached plugin peripheral. */
uint8_t *ocriscv_fdt_build(const ocriscv_fdt_config_t *config, size_t *out_len);
uint8_t *ocriscv_fdt_build_for_machine(const ocriscv_machine_t *machine,
                                       const ocriscv_fdt_config_t *config, size_t *out_len);

/* Pure-C SiFive PLIC core (QEMU virt: 63 sources, 2 contexts per hart). */
#define OCRISCV_PLIC_NUM_SOURCES 64
#define OCRISCV_PLIC_MAX_HARTS   8
#define OCRISCV_PLIC_BASE_ADDR   0x0C000000ULL
#define OCRISCV_PLIC_SIZE        0x04000000ULL
#define OCRISCV_MIP_SEIP         (1ULL << 9)
#define OCRISCV_MIP_MEIP         (1ULL << 11)

typedef struct ocriscv_plic ocriscv_plic_t;

ocriscv_plic_t *ocriscv_plic_create(int num_harts);
void ocriscv_plic_destroy(ocriscv_plic_t *plic);
int ocriscv_plic_num_harts(const ocriscv_plic_t *plic);
int ocriscv_plic_num_contexts(const ocriscv_plic_t *plic);
uint64_t ocriscv_plic_state_version(const ocriscv_plic_t *plic);
void ocriscv_plic_note_attach(ocriscv_plic_t *plic);
void ocriscv_plic_set_irq_level(ocriscv_plic_t *plic, int irq, bool high);
bool ocriscv_plic_is_irq_pending(const ocriscv_plic_t *plic, int irq);
bool ocriscv_plic_irq_level(const ocriscv_plic_t *plic, int irq);
bool ocriscv_plic_has_pending_for_context(const ocriscv_plic_t *plic, int ctx);
uint64_t ocriscv_plic_pending_mip_bits(const ocriscv_plic_t *plic, int hart);
uint64_t ocriscv_plic_last_mip_bits(const ocriscv_plic_t *plic, int hart);
void ocriscv_plic_set_last_mip_bits(ocriscv_plic_t *plic, int hart, uint64_t bits);
uint32_t ocriscv_plic_read8(ocriscv_plic_t *plic, uint64_t offset);
uint32_t ocriscv_plic_read16(ocriscv_plic_t *plic, uint64_t offset);
uint32_t ocriscv_plic_read32(ocriscv_plic_t *plic, uint64_t offset);
uint64_t ocriscv_plic_read64(ocriscv_plic_t *plic, uint64_t offset);
void ocriscv_plic_write8(ocriscv_plic_t *plic, uint64_t offset, uint32_t value);
void ocriscv_plic_write16(ocriscv_plic_t *plic, uint64_t offset, uint32_t value);
void ocriscv_plic_write32(ocriscv_plic_t *plic, uint64_t offset, uint32_t value);
void ocriscv_plic_write64(ocriscv_plic_t *plic, uint64_t offset, uint64_t value);
void ocriscv_plic_reset(ocriscv_plic_t *plic);
void ocriscv_plic_export_state(const ocriscv_plic_t *plic, uint32_t priorities[64],
                               uint64_t enables[16], uint32_t thresholds[16],
                               uint64_t *levels, uint64_t *pending, uint64_t *claimed);
void ocriscv_plic_import_state(ocriscv_plic_t *plic, const uint32_t priorities[64],
                               const uint64_t enables[16], const uint32_t thresholds[16],
                               uint64_t levels, uint64_t pending, uint64_t claimed);

/* ============================================================================
 * Pure-C platform device model / machine bus API
 *
 * All guest-facing hardware and host-service cores are implemented in C here
 * and exposed through this ABI so both the standalone C client and thin JNI
 * bindings share one authoritative implementation.
 * ========================================================================== */
typedef struct ocriscv_machine ocriscv_machine_t;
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

bool ocriscv_machine_add_device(ocriscv_machine_t *machine, ocriscv_device_t *device);
bool ocriscv_machine_add_owned_device(ocriscv_machine_t *machine, ocriscv_device_t *device,
                                      void (*destroy_fn)(void *owner), void *owner);
bool ocriscv_machine_remove_device(ocriscv_machine_t *machine, const ocriscv_device_t *device);
void ocriscv_machine_reset_devices(ocriscv_machine_t *machine);
void ocriscv_machine_tick_devices(ocriscv_machine_t *machine, uint64_t now_ns);
bool ocriscv_machine_mmio_read(ocriscv_machine_t *machine, uint64_t phys_addr,
                              uint32_t width, uint64_t *out_value);
bool ocriscv_machine_mmio_write(ocriscv_machine_t *machine, uint64_t phys_addr,
                               uint32_t width, uint64_t value);
size_t ocriscv_machine_device_count(const ocriscv_machine_t *machine);
ocriscv_device_t *ocriscv_machine_device_at(const ocriscv_machine_t *machine, size_t index);

/* Generic host-backed MMIO memory/register window (allocates zeroed buffer if host_ptr == NULL). */
typedef struct ocriscv_host_region ocriscv_host_region_t;
ocriscv_host_region_t *ocriscv_host_region_create(void *host_ptr, uint64_t phys_base,
                                                  uint64_t size, bool read_only,
                                                  const char *name);
void ocriscv_host_region_destroy(ocriscv_host_region_t *region);
ocriscv_device_t *ocriscv_host_region_device(ocriscv_host_region_t *region);
void *ocriscv_host_region_data(ocriscv_host_region_t *region);

/* Canonical plugin peripheral reference: SoC DMA + IEEE-802.3 CRC32 engine (0x10014000, IRQ 22) */
#define OCRISCV_SOC_DMA_BASE_ADDR       0x10014000ULL
#define OCRISCV_SOC_DMA_SIZE            0x1000ULL
#define OCRISCV_SOC_DMA_DEFAULT_IRQ     22
#define OCRISCV_SOC_DMA_MAGIC           0x4F43444DU /* "OCDM" */
#define OCRISCV_SOC_DMA_REG_MAGIC       0x00U
#define OCRISCV_SOC_DMA_REG_VERSION     0x04U
#define OCRISCV_SOC_DMA_REG_SRC_LO      0x08U
#define OCRISCV_SOC_DMA_REG_SRC_HI      0x0CU
#define OCRISCV_SOC_DMA_REG_DST_LO      0x10U
#define OCRISCV_SOC_DMA_REG_DST_HI      0x14U
#define OCRISCV_SOC_DMA_REG_LEN         0x18U
#define OCRISCV_SOC_DMA_REG_FILL        0x1CU
#define OCRISCV_SOC_DMA_REG_CTRL        0x20U
#define OCRISCV_SOC_DMA_REG_STATUS      0x24U
#define OCRISCV_SOC_DMA_REG_CRC_RESULT  0x28U
#define OCRISCV_SOC_DMA_REG_XFER_COUNT  0x2CU
#define OCRISCV_SOC_DMA_OP_MEMCPY       0U
#define OCRISCV_SOC_DMA_OP_MEMSET       1U
#define OCRISCV_SOC_DMA_OP_CRC32        2U
#define OCRISCV_SOC_DMA_CTRL_START      (1U << 0)
#define OCRISCV_SOC_DMA_CTRL_OP(op)     (((uint32_t)(op) & 0x3U) << 1)
#define OCRISCV_SOC_DMA_CTRL_IRQ_EN     (1U << 3)
#define OCRISCV_SOC_DMA_CTRL_IRQ_ACK    (1U << 4)
#define OCRISCV_SOC_DMA_STATUS_DONE     (1U << 0)
#define OCRISCV_SOC_DMA_STATUS_ERR      (1U << 1)
#define OCRISCV_SOC_DMA_STATUS_IRQ_PENDING (1U << 2)
typedef struct ocriscv_soc_dma ocriscv_soc_dma_t;
ocriscv_soc_dma_t *ocriscv_soc_dma_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                          int irq, uint64_t base_addr);
void ocriscv_soc_dma_destroy(ocriscv_soc_dma_t *dma);
ocriscv_device_t *ocriscv_soc_dma_device(ocriscv_soc_dma_t *dma);
uint32_t ocriscv_soc_dma_xfer_count(const ocriscv_soc_dma_t *dma);
uint32_t ocriscv_soc_dma_last_crc32(const ocriscv_soc_dma_t *dma);

/* UART16550 (QEMU virt 0x10000000, IRQ 10) */
#define OCRISCV_UART_BASE_ADDR 0x10000000ULL
#define OCRISCV_UART_SIZE      0x1000ULL
#define OCRISCV_UART_IRQ       10
typedef struct ocriscv_uart ocriscv_uart_t;
typedef void (*ocriscv_uart_tx_fn)(void *user, uint8_t ch);
typedef void (*ocriscv_uart_query_fn)(void *user);

ocriscv_uart_t *ocriscv_uart_create(ocriscv_plic_t *plic, int irq, uint64_t base_addr);
void ocriscv_uart_destroy(ocriscv_uart_t *uart);
ocriscv_device_t *ocriscv_uart_device(ocriscv_uart_t *uart);
void ocriscv_uart_set_tx_callback(ocriscv_uart_t *uart, ocriscv_uart_tx_fn fn, void *user);
void ocriscv_uart_set_tx_query_callback(ocriscv_uart_t *uart, ocriscv_uart_query_fn fn, void *user);
void ocriscv_uart_set_irq(ocriscv_uart_t *uart, ocriscv_plic_t *plic, int irq);
bool ocriscv_uart_push_rx(ocriscv_uart_t *uart, uint32_t byte);
size_t ocriscv_uart_push_rx_bytes(ocriscv_uart_t *uart, const void *data, size_t len);
int ocriscv_uart_poll_rx(ocriscv_uart_t *uart);
size_t ocriscv_uart_rx_count(const ocriscv_uart_t *uart);
size_t ocriscv_uart_tx_count(const ocriscv_uart_t *uart);
size_t ocriscv_uart_available_rx_space(const ocriscv_uart_t *uart);
size_t ocriscv_uart_drain_tx(ocriscv_uart_t *uart, void *dst, size_t cap);
bool ocriscv_uart_is_fast_tx_safe(const ocriscv_uart_t *uart);
bool ocriscv_uart_irq_asserted(const ocriscv_uart_t *uart);
uint64_t ocriscv_uart_state_version(const ocriscv_uart_t *uart);
void ocriscv_uart_sbi_putchar(ocriscv_uart_t *uart, uint8_t ch);
int ocriscv_uart_sbi_getchar(ocriscv_uart_t *uart);
typedef struct ocriscv_uart_state {
    int ier, lcr, mcr, scr, dll, dlm;
    bool fifo_enabled, tx_irq_pending;
    uint8_t *rx_data; size_t rx_len;
    uint8_t *tx_data; size_t tx_len;
} ocriscv_uart_state_t;
bool ocriscv_uart_is_rx_irq_enabled(const ocriscv_uart_t *uart);
bool ocriscv_uart_host_write(ocriscv_uart_t *uart, const void *data, size_t len);
bool ocriscv_uart_take_query_event(ocriscv_uart_t *uart);
bool ocriscv_uart_export_state(const ocriscv_uart_t *uart, ocriscv_uart_state_t *out);
void ocriscv_uart_state_free(ocriscv_uart_state_t *state);
bool ocriscv_uart_import_state(ocriscv_uart_t *uart, const ocriscv_uart_state_t *state);

/* SiFive test / Syscon finisher (0x100000) */
#define OCRISCV_SYSCON_BASE_ADDR 0x00100000ULL
#define OCRISCV_SYSCON_SIZE      0x1000ULL
#define OCRISCV_SYSCON_ACTION_NONE     0
#define OCRISCV_SYSCON_ACTION_SHUTDOWN 1
#define OCRISCV_SYSCON_ACTION_REBOOT   2
typedef struct ocriscv_syscon ocriscv_syscon_t;
ocriscv_syscon_t *ocriscv_syscon_create(void);
void ocriscv_syscon_destroy(ocriscv_syscon_t *syscon);
ocriscv_device_t *ocriscv_syscon_device(ocriscv_syscon_t *syscon);
int ocriscv_syscon_requested_action(const ocriscv_syscon_t *syscon);
void ocriscv_syscon_clear_action(ocriscv_syscon_t *syscon);

/* CLINT (0x2000000, 10 MHz) */
#define OCRISCV_CLINT_BASE_ADDR 0x02000000ULL
#define OCRISCV_CLINT_SIZE      0x00010000ULL
typedef struct ocriscv_clint_dev ocriscv_clint_dev_t;
ocriscv_clint_dev_t *ocriscv_clint_dev_create(uint32_t num_harts);
void ocriscv_clint_dev_destroy(ocriscv_clint_dev_t *clint);
ocriscv_device_t *ocriscv_clint_dev_device(ocriscv_clint_dev_t *clint);
ocriscv_clint_t *ocriscv_clint_dev_hart_params(ocriscv_clint_dev_t *clint, uint32_t hart);
uint64_t ocriscv_clint_dev_get_mtime(const ocriscv_clint_dev_t *clint);
uint64_t ocriscv_clint_dev_get_mtimecmp(const ocriscv_clint_dev_t *clint, uint32_t hart);
uint64_t ocriscv_clint_dev_get_stimecmp(const ocriscv_clint_dev_t *clint, uint32_t hart);
int ocriscv_clint_dev_get_msip(const ocriscv_clint_dev_t *clint, uint32_t hart);
bool ocriscv_clint_dev_sbi_timer_armed(const ocriscv_clint_dev_t *clint, uint32_t hart);
void ocriscv_clint_dev_set_mtime(ocriscv_clint_dev_t *clint, uint64_t mtime);
void ocriscv_clint_dev_set_mtimecmp(ocriscv_clint_dev_t *clint, uint32_t hart, uint64_t value);
void ocriscv_clint_dev_set_sbi_timer(ocriscv_clint_dev_t *clint, uint32_t hart, uint64_t stimecmp);
void ocriscv_clint_dev_set_msip(ocriscv_clint_dev_t *clint, uint32_t hart, int value);
void ocriscv_clint_dev_set_sbi_ipi(ocriscv_clint_dev_t *clint, uint32_t hart, bool pending);
bool ocriscv_clint_dev_sbi_ipi_pending(const ocriscv_clint_dev_t *clint, uint32_t hart);
void ocriscv_clint_dev_tick(ocriscv_clint_dev_t *clint, uint64_t delta_ticks);
typedef struct ocriscv_clint_state {
    uint64_t mtime;
    uint32_t num_harts;
    uint64_t mtimecmp[8];
    uint64_t stimecmp[8];
    uint8_t sbi_timer_armed[8];
    uint8_t msip[8];
    uint8_t sbi_ipi[8];
} ocriscv_clint_state_t;
void ocriscv_clint_dev_export_state(const ocriscv_clint_dev_t *clint, ocriscv_clint_state_t *out);
bool ocriscv_clint_dev_import_state(ocriscv_clint_dev_t *clint, const ocriscv_clint_state_t *st);

/* Goldfish RTC (0x101000, IRQ 19) */
#define OCRISCV_RTC_BASE_ADDR 0x00101000ULL
#define OCRISCV_RTC_SIZE      0x1000ULL
#define OCRISCV_RTC_IRQ       19
typedef uint64_t (*ocriscv_nano_clock_fn)(void *user);
typedef struct ocriscv_rtc ocriscv_rtc_t;
ocriscv_rtc_t *ocriscv_rtc_create(ocriscv_plic_t *plic, int irq,
                                  ocriscv_nano_clock_fn clock_fn, void *clock_user);
void ocriscv_rtc_destroy(ocriscv_rtc_t *rtc);
ocriscv_device_t *ocriscv_rtc_device(ocriscv_rtc_t *rtc);
void ocriscv_rtc_set_clock(ocriscv_rtc_t *rtc, ocriscv_nano_clock_fn clock_fn, void *clock_user);
void ocriscv_rtc_tick(ocriscv_rtc_t *rtc);
typedef struct ocriscv_rtc_state {
    uint64_t time_offset_ns, alarm_next_ns;
    uint32_t latched_high;
    bool alarm_running, irq_enabled, irq_pending;
} ocriscv_rtc_state_t;
void ocriscv_rtc_set_external_time(ocriscv_rtc_t *rtc, uint64_t now_ns);
uint64_t ocriscv_rtc_time_offset_ns(const ocriscv_rtc_t *rtc);
bool ocriscv_rtc_is_alarm_running(const ocriscv_rtc_t *rtc);
bool ocriscv_rtc_is_irq_enabled(const ocriscv_rtc_t *rtc);
bool ocriscv_rtc_is_irq_pending(const ocriscv_rtc_t *rtc);
void ocriscv_rtc_get_state(const ocriscv_rtc_t *rtc, ocriscv_rtc_state_t *out);
void ocriscv_rtc_set_state(ocriscv_rtc_t *rtc, const ocriscv_rtc_state_t *state);

/* QEMU fw_cfg MMIO (0x10100000, size 0x18) */
#define OCRISCV_FWCFG_BASE_ADDR 0x10100000ULL
#define OCRISCV_FWCFG_SIZE      0x18ULL
typedef struct ocriscv_fwcfg ocriscv_fwcfg_t;
ocriscv_fwcfg_t *ocriscv_fwcfg_create(ocriscv_machine_t *machine, int boot_menu_wait_ms,
                                      bool nographic, uint32_t num_harts);
void ocriscv_fwcfg_destroy(ocriscv_fwcfg_t *fwcfg);
ocriscv_device_t *ocriscv_fwcfg_device(ocriscv_fwcfg_t *fwcfg);
void ocriscv_fwcfg_set_boot_menu_wait(ocriscv_fwcfg_t *fwcfg, int wait_ms);
void ocriscv_fwcfg_set_nographic(ocriscv_fwcfg_t *fwcfg, bool nographic);
void ocriscv_fwcfg_set_num_harts(ocriscv_fwcfg_t *fwcfg, uint32_t num_harts);
int ocriscv_fwcfg_put_file(ocriscv_fwcfg_t *fwcfg, const char *name, const void *data, size_t len);
void ocriscv_fwcfg_remove_file(ocriscv_fwcfg_t *fwcfg, const char *name);
uint16_t ocriscv_fwcfg_selector(const ocriscv_fwcfg_t *fwcfg);
uint64_t ocriscv_fwcfg_data_offset(const ocriscv_fwcfg_t *fwcfg);
uint64_t ocriscv_fwcfg_dma_addr_high(const ocriscv_fwcfg_t *fwcfg);
int ocriscv_fwcfg_boot_menu_wait(const ocriscv_fwcfg_t *fwcfg);
bool ocriscv_fwcfg_nographic(const ocriscv_fwcfg_t *fwcfg);
uint32_t ocriscv_fwcfg_num_harts(const ocriscv_fwcfg_t *fwcfg);
void ocriscv_fwcfg_set_selector(ocriscv_fwcfg_t *fwcfg, uint16_t selector);
void ocriscv_fwcfg_set_data_offset(ocriscv_fwcfg_t *fwcfg, uint64_t offset);
void ocriscv_fwcfg_set_dma_addr_high(ocriscv_fwcfg_t *fwcfg, uint64_t high);

/* Linear 32bpp framebuffer MMIO (0x50000000, 16 MiB) */
#define OCRISCV_FB_BASE_ADDR 0x50000000ULL
#define OCRISCV_FB_MAX_SIZE  0x01000000ULL
#define OCRISCV_FB_MIN_WIDTH  64
#define OCRISCV_FB_MIN_HEIGHT 64
#define OCRISCV_FB_MAX_WIDTH  1920
#define OCRISCV_FB_MAX_HEIGHT 1200
#define OCRISCV_FB_TILE_SIZE  32
typedef struct ocriscv_framebuffer ocriscv_framebuffer_t;
typedef void (*ocriscv_fb_present_fn)(void *user, const uint32_t *xrgb, int width, int height,
                                      int dirty_min_y, int dirty_max_y);
ocriscv_framebuffer_t *ocriscv_framebuffer_create(ocriscv_machine_t *machine, uint64_t base_addr,
                                                   int width, int height, int aperture_bytes);
void ocriscv_framebuffer_destroy(ocriscv_framebuffer_t *fb);
ocriscv_device_t *ocriscv_framebuffer_device(ocriscv_framebuffer_t *fb);
int ocriscv_framebuffer_configure(ocriscv_framebuffer_t *fb, int width, int height, bool clear);
int ocriscv_framebuffer_width(const ocriscv_framebuffer_t *fb);
int ocriscv_framebuffer_height(const ocriscv_framebuffer_t *fb);
int ocriscv_framebuffer_aperture_bytes(const ocriscv_framebuffer_t *fb);
const uint32_t *ocriscv_framebuffer_pixels(const ocriscv_framebuffer_t *fb);
uint32_t *ocriscv_framebuffer_pixels_mut(ocriscv_framebuffer_t *fb);
void ocriscv_framebuffer_fill_rect(ocriscv_framebuffer_t *fb, int x, int y, int w, int h, uint32_t rgb24);
void ocriscv_framebuffer_mark_all_dirty(ocriscv_framebuffer_t *fb);
bool ocriscv_framebuffer_has_writes(const ocriscv_framebuffer_t *fb);
void ocriscv_framebuffer_clear_writes(ocriscv_framebuffer_t *fb);
void ocriscv_framebuffer_set_present_callback(ocriscv_framebuffer_t *fb, ocriscv_fb_present_fn fn, void *user);
int ocriscv_framebuffer_present_if_dirty(ocriscv_framebuffer_t *fb, bool force_full);
int ocriscv_framebuffer_drain_tiles(ocriscv_framebuffer_t *fb, uint64_t *out_bits, size_t max_bits);
uint64_t ocriscv_framebuffer_mmio_read(ocriscv_framebuffer_t *fb, uint64_t offset, uint32_t width);
void ocriscv_framebuffer_mmio_write(ocriscv_framebuffer_t *fb, uint64_t offset, uint32_t width, uint64_t value);

/* --- Intel StrataFlash CFI01 parallel NOR flash (PFlash0/PFlash1) --- */
#define OCRISCV_PFLASH0_BASE_ADDR 0x20000000ULL
#define OCRISCV_PFLASH1_BASE_ADDR 0x22000000ULL
#define OCRISCV_PFLASH_DEFAULT_SIZE (32U * 1024U * 1024U)
#define OCRISCV_PFLASH_PAGE_SIZE 4096U
#define OCRISCV_PFLASH_SECTOR_SIZE (256U * 1024U)
#define OCRISCV_PFLASH_ZERO_PAGE_FLAG 0x1U
#define OCRISCV_PFLASH_MODE_READ_ARRAY 0
#define OCRISCV_PFLASH_MODE_READ_ID 1
#define OCRISCV_PFLASH_MODE_CFI_QUERY 2
#define OCRISCV_PFLASH_MODE_READ_STATUS 3
typedef struct ocriscv_pflash ocriscv_pflash_t;
#define OCRISCV_PFLASH_WBUF_WORDS 32U
typedef struct ocriscv_pflash_observer {
    void *user;
    void (*on_mode)(void *user, bool array_mode);
    void (*on_bytes)(void *user, uint64_t offset, const uint8_t *data, size_t len);
    void (*on_fill)(void *user, uint64_t offset, uint64_t len, uint8_t fill);
} ocriscv_pflash_observer_t;
typedef struct ocriscv_pflash_state {
    uint32_t mode, wcycle, active_cmd, status;
    int32_t wbuf_remaining, wbuf_count;
    uint64_t wbuf_offsets[OCRISCV_PFLASH_WBUF_WORDS];
    uint64_t wbuf_values[OCRISCV_PFLASH_WBUF_WORDS];
    uint8_t wbuf_widths[OCRISCV_PFLASH_WBUF_WORDS];
    bool dirty;
} ocriscv_pflash_state_t;
ocriscv_pflash_t *ocriscv_pflash_create(ocriscv_machine_t *machine, int slot, uint64_t base_addr,
                                        uint32_t size_bytes, bool read_only, uint8_t initial_fill);
void ocriscv_pflash_destroy(ocriscv_pflash_t *pf);
ocriscv_device_t *ocriscv_pflash_device(ocriscv_pflash_t *pf);
bool ocriscv_pflash_is_array_mode(const ocriscv_pflash_t *pf);
uint32_t ocriscv_pflash_cfi_mode(const ocriscv_pflash_t *pf);
uint8_t ocriscv_pflash_status_register(const ocriscv_pflash_t *pf);
bool ocriscv_pflash_is_read_only(const ocriscv_pflash_t *pf);
uint32_t ocriscv_pflash_size(const ocriscv_pflash_t *pf);
uint32_t ocriscv_pflash_allocated_page_count(const ocriscv_pflash_t *pf);
bool ocriscv_pflash_is_dirty(const ocriscv_pflash_t *pf);
void ocriscv_pflash_clear_dirty(ocriscv_pflash_t *pf);
uint64_t ocriscv_pflash_dirty_generation(const ocriscv_pflash_t *pf);
bool ocriscv_pflash_read_raw(const ocriscv_pflash_t *pf, uint64_t offset, void *dst, size_t len);
bool ocriscv_pflash_write_raw(ocriscv_pflash_t *pf, uint64_t offset, const void *src, size_t len);
bool ocriscv_pflash_fill(ocriscv_pflash_t *pf, uint64_t offset, uint64_t len, uint8_t fill_byte);
bool ocriscv_pflash_erase_sector(ocriscv_pflash_t *pf, uint64_t sector_index);
uint32_t ocriscv_pflash_crc32(ocriscv_pflash_t *pf);
bool ocriscv_pflash_get_page(const ocriscv_pflash_t *pf, uint32_t page_index, uint8_t *dst, uint8_t *out_fill, bool *out_allocated);
bool ocriscv_pflash_load_page(ocriscv_pflash_t *pf, uint32_t page_index, const uint8_t *src);
void ocriscv_pflash_set_observer(ocriscv_pflash_t *pf, const ocriscv_pflash_observer_t *observer);
uint64_t ocriscv_pflash_last_dirty_ns(const ocriscv_pflash_t *pf);
void ocriscv_pflash_mark_dirty(ocriscv_pflash_t *pf);
bool ocriscv_pflash_clear_dirty_if_generation_matches(ocriscv_pflash_t *pf, uint64_t expected_generation);
int ocriscv_pflash_classify_page(const ocriscv_pflash_t *pf, uint32_t page_index);
void ocriscv_pflash_export_state(const ocriscv_pflash_t *pf, ocriscv_pflash_state_t *out);
void ocriscv_pflash_import_state(ocriscv_pflash_t *pf, const ocriscv_pflash_state_t *state);
bool ocriscv_pflash_import_sparse(ocriscv_pflash_t *pf, uint32_t page_count,
                                  const uint8_t *const *pages, const uint8_t *fills,
                                  bool clear_dirty, bool allow_read_only);

/* --- VirtIO-MMIO block device + host block backends --- */
#define OCRISCV_VIRTIO_BLK_BASE_ADDR 0x10001000ULL
#define OCRISCV_VIRTIO_BLK_STRIDE    0x1000ULL
#define OCRISCV_VIRTIO_BLK_SIZE      0x1000ULL
#define OCRISCV_VIRTIO_BLK_BASE_IRQ  1
#define OCRISCV_VIRTIO_BLK_MAX_SLOTS 8
typedef struct ocriscv_block_backend ocriscv_block_backend_t;
typedef struct ocriscv_virtio_block ocriscv_virtio_block_t;
ocriscv_block_backend_t *ocriscv_block_backend_file_create(const char *path, bool read_only, int64_t fixed_size);
ocriscv_block_backend_t *ocriscv_block_backend_memory_create(void *data, size_t len, bool read_only, bool take_ownership);
void ocriscv_block_backend_destroy(ocriscv_block_backend_t *backend);
uint64_t ocriscv_block_backend_size(const ocriscv_block_backend_t *backend);
bool ocriscv_block_backend_is_read_only(const ocriscv_block_backend_t *backend);
bool ocriscv_block_backend_read(ocriscv_block_backend_t *backend, uint64_t offset, void *dst, size_t len);
bool ocriscv_block_backend_write(ocriscv_block_backend_t *backend, uint64_t offset, const void *src, size_t len);
bool ocriscv_block_backend_flush(ocriscv_block_backend_t *backend);
ocriscv_block_backend_t *ocriscv_block_backend_svhd_create(const char *path, uint64_t capacity_bytes, bool read_only);
uint64_t ocriscv_block_backend_svhd_allocated_chunks(const ocriscv_block_backend_t *backend);
ocriscv_virtio_block_t *ocriscv_virtio_block_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                                     int slot_index, uint64_t base_addr, int irq,
                                                     ocriscv_block_backend_t *backend);
void ocriscv_virtio_block_destroy(ocriscv_virtio_block_t *dev);
ocriscv_device_t *ocriscv_virtio_block_device(ocriscv_virtio_block_t *dev);
void ocriscv_virtio_block_set_plic(ocriscv_virtio_block_t *dev, ocriscv_plic_t *plic, int irq);
void ocriscv_virtio_block_set_backend(ocriscv_virtio_block_t *dev, ocriscv_block_backend_t *backend);
uint64_t ocriscv_virtio_block_completed_requests(const ocriscv_virtio_block_t *dev);
typedef void (*ocriscv_virtio_block_irq_fn)(void *user, bool high);
void ocriscv_virtio_block_set_interrupt_sink(ocriscv_virtio_block_t *dev, ocriscv_virtio_block_irq_fn fn, void *user);
uint64_t ocriscv_virtio_block_read_reg(ocriscv_virtio_block_t *dev, uint64_t offset, uint32_t width);
void ocriscv_virtio_block_write_reg(ocriscv_virtio_block_t *dev, uint64_t offset, uint32_t width, uint64_t value);
void ocriscv_virtio_block_reset(ocriscv_virtio_block_t *dev);

/* --- VirtIO console / net / input devices --- */
#define OCRISCV_VIRTIO_CONSOLE_BASE_ADDR 0x1000B000ULL
#define OCRISCV_VIRTIO_CONSOLE_IRQ 12
#define OCRISCV_VIRTIO_NET_BASE_ADDR 0x10009000ULL
#define OCRISCV_VIRTIO_NET_IRQ 9
#define OCRISCV_VIRTIO_INPUT_KEYBOARD_BASE_ADDR 0x1000A000ULL
#define OCRISCV_VIRTIO_INPUT_KEYBOARD_IRQ 11
#define OCRISCV_VIRTIO_INPUT_POINTER_BASE_ADDR 0x10011000ULL
#define OCRISCV_VIRTIO_INPUT_POINTER_IRQ 18
typedef struct ocriscv_virtio_console ocriscv_virtio_console_t;
typedef void (*ocriscv_console_tx_fn)(void *user, const uint8_t *data, size_t len);
ocriscv_virtio_console_t *ocriscv_virtio_console_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                                         int irq, uint64_t base_addr, uint32_t cols, uint32_t rows);
void ocriscv_virtio_console_destroy(ocriscv_virtio_console_t *c);
ocriscv_device_t *ocriscv_virtio_console_device(ocriscv_virtio_console_t *c);
void ocriscv_virtio_console_set_tx_callback(ocriscv_virtio_console_t *c, ocriscv_console_tx_fn fn, void *user);
void ocriscv_virtio_console_set_size(ocriscv_virtio_console_t *c, uint32_t cols, uint32_t rows);
size_t ocriscv_virtio_console_push_rx(ocriscv_virtio_console_t *c, const void *data, size_t len);
size_t ocriscv_virtio_console_pending_rx(const ocriscv_virtio_console_t *c);
size_t ocriscv_virtio_console_available_rx_space(const ocriscv_virtio_console_t *c);
bool ocriscv_virtio_console_driver_ready(const ocriscv_virtio_console_t *c);

typedef struct ocriscv_net_backend {
    void *user;
    bool (*on_guest_tx)(void *user, const uint8_t *frame, size_t len);
    void (*poll)(void *user);
    bool (*has_rx)(void *user);
    size_t (*poll_rx)(void *user, uint8_t *buf, size_t cap);
    void (*reset)(void *user);
    void (*close)(void *user);
} ocriscv_net_backend_t;
typedef struct ocriscv_virtio_net ocriscv_virtio_net_t;
ocriscv_virtio_net_t *ocriscv_virtio_net_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                                 int irq, uint64_t base_addr, ocriscv_net_backend_t *backend,
                                                 const uint8_t mac[6]);
void ocriscv_virtio_net_destroy(ocriscv_virtio_net_t *n);
ocriscv_device_t *ocriscv_virtio_net_device(ocriscv_virtio_net_t *n);
void ocriscv_virtio_net_init_link_up(ocriscv_virtio_net_t *n, bool up);
void ocriscv_virtio_net_set_link_up(ocriscv_virtio_net_t *n, bool up);
bool ocriscv_virtio_net_is_link_up(const ocriscv_virtio_net_t *n);
void ocriscv_virtio_net_poll(ocriscv_virtio_net_t *n);
void ocriscv_virtio_net_get_mac(const ocriscv_virtio_net_t *n, uint8_t out[6]);
void ocriscv_virtio_net_set_mac(ocriscv_virtio_net_t *n, const uint8_t mac[6]);

#define OCRISCV_VIRTIO_GPU_BASE_ADDR 0x1000C000ULL
#define OCRISCV_VIRTIO_GPU_IRQ 13
typedef struct ocriscv_virtio_gpu ocriscv_virtio_gpu_t;
ocriscv_virtio_gpu_t *ocriscv_virtio_gpu_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                                int irq, uint64_t base_addr, uint32_t width, uint32_t height);
void ocriscv_virtio_gpu_destroy(ocriscv_virtio_gpu_t *g);
ocriscv_device_t *ocriscv_virtio_gpu_device(ocriscv_virtio_gpu_t *g);
void ocriscv_virtio_gpu_set_present_callback(ocriscv_virtio_gpu_t *g, ocriscv_fb_present_fn fn, void *user);
void ocriscv_virtio_gpu_set_display_size(ocriscv_virtio_gpu_t *g, uint32_t width, uint32_t height);
uint32_t ocriscv_virtio_gpu_display_width(const ocriscv_virtio_gpu_t *g);
uint32_t ocriscv_virtio_gpu_display_height(const ocriscv_virtio_gpu_t *g);
bool ocriscv_virtio_gpu_driver_ready(const ocriscv_virtio_gpu_t *g);
bool ocriscv_virtio_gpu_has_active_scanout(const ocriscv_virtio_gpu_t *g);
bool ocriscv_virtio_gpu_has_visible_scanout(const ocriscv_virtio_gpu_t *g);
bool ocriscv_virtio_gpu_get_scanout_pixel(const ocriscv_virtio_gpu_t *g, uint32_t x, uint32_t y, uint32_t *out);
uint32_t ocriscv_virtio_gpu_scanout_width(const ocriscv_virtio_gpu_t *g);
uint32_t ocriscv_virtio_gpu_scanout_height(const ocriscv_virtio_gpu_t *g);
const uint32_t *ocriscv_virtio_gpu_presented_pixels(const ocriscv_virtio_gpu_t *g);
uint32_t ocriscv_virtio_gpu_total_flushes(const ocriscv_virtio_gpu_t *g);
uint32_t ocriscv_virtio_gpu_total_display_queries(const ocriscv_virtio_gpu_t *g);

typedef enum ocriscv_input_role {
    OCRISCV_INPUT_KEYBOARD = 0,
    OCRISCV_INPUT_POINTER_TABLET = 1
} ocriscv_input_role_t;
typedef struct ocriscv_virtio_input ocriscv_virtio_input_t;
ocriscv_virtio_input_t *ocriscv_virtio_input_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                                     int irq, uint64_t base_addr, ocriscv_input_role_t role);
void ocriscv_virtio_input_destroy(ocriscv_virtio_input_t *in);
ocriscv_device_t *ocriscv_virtio_input_device(ocriscv_virtio_input_t *in);
bool ocriscv_virtio_input_driver_ready(const ocriscv_virtio_input_t *in);
uint32_t ocriscv_virtio_input_pending_count(const ocriscv_virtio_input_t *in);
void ocriscv_virtio_input_push_event(ocriscv_virtio_input_t *in, uint16_t type, uint16_t code, int32_t value);
void ocriscv_virtio_input_push_key(ocriscv_virtio_input_t *in, uint32_t linux_key, bool pressed);
bool ocriscv_virtio_input_is_key_pressed(const ocriscv_virtio_input_t *in, uint32_t key);
void ocriscv_virtio_input_release_all_keys(ocriscv_virtio_input_t *in);
void ocriscv_virtio_input_push_mouse_move(ocriscv_virtio_input_t *in, int32_t norm_x, int32_t norm_y);
void ocriscv_virtio_input_push_mouse_button(ocriscv_virtio_input_t *in, uint32_t linux_btn, bool pressed);
bool ocriscv_virtio_input_is_mouse_button_pressed(const ocriscv_virtio_input_t *in, uint32_t linux_btn);
void ocriscv_virtio_input_release_all_buttons(ocriscv_virtio_input_t *in);
void ocriscv_virtio_input_push_mouse_wheel(ocriscv_virtio_input_t *in, int32_t delta);
void ocriscv_virtio_input_push_mouse_hwheel(ocriscv_virtio_input_t *in, int32_t delta);
bool ocriscv_virtio_input_flush_events(ocriscv_virtio_input_t *in);

/* --- VirtIO-MMIO sound device (virtio-snd, device ID 25) --- */
#define OCRISCV_VIRTIO_SOUND_BASE_ADDR 0x10012000ULL
#define OCRISCV_VIRTIO_SOUND_IRQ 20
typedef struct ocriscv_audio_host {
    void *user;
    bool (*is_closed)(void *user);
    bool (*write_playback_le)(void *user, const void *pcm, size_t bytes, uint32_t sample_rate, uint32_t channels);
    size_t (*read_capture_le)(void *user, void *pcm, size_t bytes, uint32_t sample_rate, uint32_t channels);
    void (*set_stream_active)(void *user, bool playback, bool capture);
} ocriscv_audio_host_t;
typedef struct ocriscv_virtio_sound ocriscv_virtio_sound_t;
ocriscv_virtio_sound_t *ocriscv_virtio_sound_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                                    int irq, uint64_t base_addr, ocriscv_audio_host_t *host);
void ocriscv_virtio_sound_destroy(ocriscv_virtio_sound_t *s);
ocriscv_device_t *ocriscv_virtio_sound_device(ocriscv_virtio_sound_t *s);
void ocriscv_virtio_sound_set_host(ocriscv_virtio_sound_t *s, ocriscv_audio_host_t *host);
bool ocriscv_virtio_sound_poll(ocriscv_virtio_sound_t *s);
bool ocriscv_virtio_sound_poll_at(ocriscv_virtio_sound_t *s, uint64_t now_ns);
int ocriscv_virtio_sound_stream_state(const ocriscv_virtio_sound_t *s, int stream_id);
bool ocriscv_virtio_sound_any_stream_running(const ocriscv_virtio_sound_t *s);
bool ocriscv_virtio_sound_has_pending_transfers(const ocriscv_virtio_sound_t *s);
int ocriscv_virtio_sound_playback_volume_left(const ocriscv_virtio_sound_t *s);
int ocriscv_virtio_sound_playback_volume_right(const ocriscv_virtio_sound_t *s);
bool ocriscv_virtio_sound_playback_switch_on(const ocriscv_virtio_sound_t *s);
int ocriscv_virtio_sound_capture_volume(const ocriscv_virtio_sound_t *s);
bool ocriscv_virtio_sound_capture_switch_on(const ocriscv_virtio_sound_t *s);
uint64_t ocriscv_virtio_sound_control_requests(const ocriscv_virtio_sound_t *s);
uint64_t ocriscv_virtio_sound_tx_transfers_completed(const ocriscv_virtio_sound_t *s);
uint64_t ocriscv_virtio_sound_rx_transfers_completed(const ocriscv_virtio_sound_t *s);
uint32_t ocriscv_virtio_sound_status(const ocriscv_virtio_sound_t *s);

/* --- VirtIO-MMIO SCSI host adapter (device ID 8) --- */
#define OCRISCV_VIRTIO_SCSI_BASE_ADDR 0x10010000ULL
#define OCRISCV_VIRTIO_SCSI_IRQ 17
#define OCRISCV_SCSI_MAX_TARGETS 24
#define OCRISCV_SCSI_SECTOR_DISK 512U
#define OCRISCV_SCSI_SECTOR_OPTICAL 2048U
typedef enum ocriscv_scsi_target_kind {
    OCRISCV_SCSI_TARGET_OPTICAL = 0,
    OCRISCV_SCSI_TARGET_FLOPPY = 1,
    OCRISCV_SCSI_TARGET_HDD = 2
} ocriscv_scsi_target_kind_t;
typedef struct ocriscv_virtio_scsi ocriscv_virtio_scsi_t;
typedef void (*ocriscv_scsi_eject_fn)(void *user, int target);
ocriscv_virtio_scsi_t *ocriscv_virtio_scsi_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                                   int irq, uint64_t base_addr);
void ocriscv_virtio_scsi_destroy(ocriscv_virtio_scsi_t *s);
ocriscv_device_t *ocriscv_virtio_scsi_device(ocriscv_virtio_scsi_t *s);
void ocriscv_virtio_scsi_set_eject_callback(ocriscv_virtio_scsi_t *s, ocriscv_scsi_eject_fn fn, void *user);
bool ocriscv_virtio_scsi_attach_target(ocriscv_virtio_scsi_t *s, int target, ocriscv_scsi_target_kind_t kind,
                                        ocriscv_block_backend_t *backend, const char *product_id, const char *label,
                                        bool optical_burner, bool emit_rescan);
ocriscv_block_backend_t *ocriscv_virtio_scsi_detach_target(ocriscv_virtio_scsi_t *s, int target, bool emit_removed);
ocriscv_block_backend_t *ocriscv_virtio_scsi_replace_media(ocriscv_virtio_scsi_t *s, int target,
                                                            ocriscv_block_backend_t *new_backend,
                                                            const char *label, bool flush_event);
ocriscv_block_backend_t *ocriscv_virtio_scsi_eject_media(ocriscv_virtio_scsi_t *s, int target);
ocriscv_block_backend_t *ocriscv_virtio_scsi_get_backend(ocriscv_virtio_scsi_t *s, int target);
int ocriscv_virtio_scsi_target_count(const ocriscv_virtio_scsi_t *s);
int ocriscv_virtio_scsi_find_free_target(const ocriscv_virtio_scsi_t *s, int start_target, int end_target);
bool ocriscv_virtio_scsi_target_has_media(const ocriscv_virtio_scsi_t *s, int target);
bool ocriscv_virtio_scsi_target_read_only(const ocriscv_virtio_scsi_t *s, int target);
const char *ocriscv_virtio_scsi_target_product_id(const ocriscv_virtio_scsi_t *s, int target);
void ocriscv_virtio_scsi_enqueue_event(ocriscv_virtio_scsi_t *s, uint32_t event_type, int target, int lun, uint32_t reason);
void ocriscv_virtio_scsi_push_event(ocriscv_virtio_scsi_t *s, uint32_t event_type, int target, int lun, uint32_t reason);
void ocriscv_virtio_scsi_poll_events(ocriscv_virtio_scsi_t *s);
void ocriscv_virtio_scsi_poll(ocriscv_virtio_scsi_t *s);
int ocriscv_virtio_scsi_pending_event_count(const ocriscv_virtio_scsi_t *s);
bool ocriscv_virtio_scsi_pop_guest_eject(ocriscv_virtio_scsi_t *s, int *out_target);
bool ocriscv_virtio_scsi_driver_ready(const ocriscv_virtio_scsi_t *s);
uint32_t ocriscv_virtio_scsi_interrupt_status(const ocriscv_virtio_scsi_t *s);
uint32_t ocriscv_virtio_scsi_status(const ocriscv_virtio_scsi_t *s);

/* --- Hardware 2D Graphics Accelerator + VirtIO OCG1 graphics channel --- */
#define OCRISCV_GFX_ACCEL_BASE_ADDR 0x1000E000ULL
#define OCRISCV_GFX_ACCEL_IRQ 15
#define OCRISCV_GFX_CHANNEL_BASE_ADDR 0x1000F000ULL
#define OCRISCV_GFX_CHANNEL_IRQ 16
#define OCRISCV_GFX_MAGIC_OCG1 0x3147434FU
#define OCRISCV_GFX_PROTOCOL_VERSION 1U
#define OCRISCV_GFX_MAX_PAYLOAD_BYTES (4U * 1024U * 1024U)
#define OCRISCV_GFX_MAX_CURSOR_SIZE 64
#define OCRISCV_GFX_OP_GET_INFO 0x01U
#define OCRISCV_GFX_OP_CLEAR 0x02U
#define OCRISCV_GFX_OP_FILL_RECT 0x03U
#define OCRISCV_GFX_OP_COPY_RECT 0x04U
#define OCRISCV_GFX_OP_DRAW_LINE 0x05U
#define OCRISCV_GFX_OP_BLIT_RGBA 0x06U
#define OCRISCV_GFX_OP_DRAW_TEXT 0x07U
#define OCRISCV_GFX_OP_SET_CURSOR 0x08U
#define OCRISCV_GFX_OP_PRESENT 0x09U
#define OCRISCV_GFX_FMT_XRGB8888 0
#define OCRISCV_GFX_FMT_ARGB8888 1
#define OCRISCV_GFX_FMT_RGBA8888 2
#define OCRISCV_GFX_FMT_RGBX8888 3
#define OCRISCV_GFX_FMT_RGB565 4
#define OCRISCV_GFX_FMT_RGB24 5
#define OCRISCV_GFX_CAP_2D_ACCEL (1U << 0)
#define OCRISCV_GFX_CAP_DOUBLE_BUFFER (1U << 1)
#define OCRISCV_GFX_CAP_ALPHA_BLEND (1U << 2)
#define OCRISCV_GFX_CAP_HW_CURSOR (1U << 3)
#define OCRISCV_GFX_CAP_TEXT_8X16 (1U << 4)
#define OCRISCV_GFX_CAP_TURBO_STREAM (1U << 5)
#define OCRISCV_GFX_CAP_DMA_BLIT (1U << 6)
#define OCRISCV_GFX_CAPS_ALL 0x7FU
#define OCRISCV_GFX_ERR_OK 0
#define OCRISCV_GFX_ERR_INVALID_OP (-1)
#define OCRISCV_GFX_ERR_BAD_PAYLOAD (-2)
#define OCRISCV_GFX_ERR_OUT_OF_RANGE (-3)
#define OCRISCV_GFX_ERR_TOO_LARGE (-4)
#define OCRISCV_GFX_ERR_DMA_FAULT (-5)
#define OCRISCV_GFX_FLAG_WANT_REPLY 0x4000U
#define OCRISCV_GFX_FLAG_REPLY 0x8000U
#define OCRISCV_GFX_OPCODE_MASK 0x3FFFU
typedef struct ocriscv_gfx_accel ocriscv_gfx_accel_t;
ocriscv_gfx_accel_t *ocriscv_gfx_accel_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                               int irq, uint64_t base_addr, int width, int height);
void ocriscv_gfx_accel_destroy(ocriscv_gfx_accel_t *g);
ocriscv_device_t *ocriscv_gfx_accel_device(ocriscv_gfx_accel_t *g);
void ocriscv_gfx_accel_set_hardware_enabled(ocriscv_gfx_accel_t *g, bool enabled);
bool ocriscv_gfx_accel_is_hardware_enabled(const ocriscv_gfx_accel_t *g);
void ocriscv_gfx_accel_set_turbo_mode(ocriscv_gfx_accel_t *g, bool turbo);
bool ocriscv_gfx_accel_is_turbo_mode(const ocriscv_gfx_accel_t *g);
bool ocriscv_gfx_accel_resize(ocriscv_gfx_accel_t *g, int width, int height);
int ocriscv_gfx_accel_width(const ocriscv_gfx_accel_t *g);
int ocriscv_gfx_accel_height(const ocriscv_gfx_accel_t *g);
uint64_t ocriscv_gfx_accel_frame_count(const ocriscv_gfx_accel_t *g);
uint64_t ocriscv_gfx_accel_total_draw_ops(const ocriscv_gfx_accel_t *g);
uint64_t ocriscv_gfx_accel_total_tiles_flipped(const ocriscv_gfx_accel_t *g);
uint64_t ocriscv_gfx_accel_total_tiles_skipped(const ocriscv_gfx_accel_t *g);
int ocriscv_gfx_accel_last_present_dirty_tiles(const ocriscv_gfx_accel_t *g);
int ocriscv_gfx_accel_last_present_skipped_tiles(const ocriscv_gfx_accel_t *g);
bool ocriscv_gfx_accel_has_presented_frame(const ocriscv_gfx_accel_t *g);
bool ocriscv_gfx_accel_has_back_dirty_tiles(const ocriscv_gfx_accel_t *g);
bool ocriscv_gfx_accel_has_front_dirty_tiles(const ocriscv_gfx_accel_t *g);
void ocriscv_gfx_accel_mark_front_all_dirty(ocriscv_gfx_accel_t *g);
void ocriscv_gfx_accel_deactivate_presentation(ocriscv_gfx_accel_t *g);
int ocriscv_gfx_accel_get_back_pixel_rgb24(const ocriscv_gfx_accel_t *g, int x, int y);
int ocriscv_gfx_accel_get_front_pixel_rgb24(const ocriscv_gfx_accel_t *g, int x, int y);
const uint32_t *ocriscv_gfx_accel_back_pixels(const ocriscv_gfx_accel_t *g);
const uint32_t *ocriscv_gfx_accel_front_pixels(const ocriscv_gfx_accel_t *g);
int ocriscv_gfx_accel_last_error(const ocriscv_gfx_accel_t *g);
int ocriscv_gfx_accel_irq_status(const ocriscv_gfx_accel_t *g);
void ocriscv_gfx_accel_clear(ocriscv_gfx_accel_t *g, uint32_t argb);
void ocriscv_gfx_accel_fill_rect(ocriscv_gfx_accel_t *g, int x, int y, int w, int h, uint32_t argb, bool alpha_blend);
void ocriscv_gfx_accel_copy_rect(ocriscv_gfx_accel_t *g, int sx, int sy, int dx, int dy, int w, int h);
void ocriscv_gfx_accel_draw_line(ocriscv_gfx_accel_t *g, int x0, int y0, int x1, int y1, uint32_t argb, bool alpha_blend);
int ocriscv_gfx_accel_blit_pixels(ocriscv_gfx_accel_t *g, int dst_x, int dst_y, int w, int h,
                                  int stride_bytes, int format, const uint8_t *src, int src_len);
void ocriscv_gfx_accel_draw_text(ocriscv_gfx_accel_t *g, int x, int y, uint32_t fg_rgb,
                                 uint32_t bg_argb, int scale, const char *text);
int ocriscv_gfx_accel_set_cursor(ocriscv_gfx_accel_t *g, bool visible, int x, int y, int w, int h,
                                 int hot_x, int hot_y, const uint32_t *argb_pixels);
bool ocriscv_gfx_accel_present(ocriscv_gfx_accel_t *g, bool vsync);
void ocriscv_gfx_accel_set_present_callback(ocriscv_gfx_accel_t *g, ocriscv_fb_present_fn fn, void *user);
bool ocriscv_gfx_accel_is_cursor_visible(const ocriscv_gfx_accel_t *g);
int ocriscv_gfx_accel_cursor_x(const ocriscv_gfx_accel_t *g);
int ocriscv_gfx_accel_cursor_y(const ocriscv_gfx_accel_t *g);
int ocriscv_gfx_accel_cursor_width(const ocriscv_gfx_accel_t *g);
int ocriscv_gfx_accel_cursor_height(const ocriscv_gfx_accel_t *g);

typedef struct ocriscv_gfx_channel ocriscv_gfx_channel_t;
ocriscv_gfx_channel_t *ocriscv_gfx_channel_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                                   int irq, uint64_t base_addr, ocriscv_gfx_accel_t *accel);
void ocriscv_gfx_channel_destroy(ocriscv_gfx_channel_t *ch);
ocriscv_device_t *ocriscv_gfx_channel_device(ocriscv_gfx_channel_t *ch);
ocriscv_gfx_accel_t *ocriscv_gfx_channel_accelerator(ocriscv_gfx_channel_t *ch);
uint64_t ocriscv_gfx_channel_frames_received(const ocriscv_gfx_channel_t *ch);
uint64_t ocriscv_gfx_channel_frames_dropped(const ocriscv_gfx_channel_t *ch);
int ocriscv_gfx_channel_pending_header_bytes(const ocriscv_gfx_channel_t *ch);
int ocriscv_gfx_channel_pending_payload_bytes(const ocriscv_gfx_channel_t *ch);
uint64_t ocriscv_gfx_channel_skip_payload_remaining(const ocriscv_gfx_channel_t *ch);
bool ocriscv_gfx_channel_driver_ready(const ocriscv_gfx_channel_t *ch);
bool ocriscv_gfx_channel_device_ready(const ocriscv_gfx_channel_t *ch);
bool ocriscv_gfx_channel_port_ready(const ocriscv_gfx_channel_t *ch);
bool ocriscv_gfx_channel_port_available(const ocriscv_gfx_channel_t *ch);
bool ocriscv_gfx_channel_guest_port_open(const ocriscv_gfx_channel_t *ch);
bool ocriscv_gfx_channel_host_port_open(const ocriscv_gfx_channel_t *ch);
size_t ocriscv_gfx_channel_pending_rx_bytes(const ocriscv_gfx_channel_t *ch);
void ocriscv_gfx_channel_set_port_available(ocriscv_gfx_channel_t *ch, bool available);
void ocriscv_gfx_channel_poll(ocriscv_gfx_channel_t *ch);
void ocriscv_gfx_channel_clear_pending_rx(ocriscv_gfx_channel_t *ch);
bool ocriscv_gfx_channel_send_rx_bytes(ocriscv_gfx_channel_t *ch, const void *data, size_t len);
size_t ocriscv_gfx_build_frame(void *dst, size_t cap, uint16_t opcode, uint32_t seq, const void *payload, size_t payload_len);

/* --- OpenComputers value codec (OCV1 tagged tuple wire format) --- */
#define OCRISCV_OC_TAG_NIL 0x00
#define OCRISCV_OC_TAG_FALSE 0x01
#define OCRISCV_OC_TAG_TRUE 0x02
#define OCRISCV_OC_TAG_INT64 0x03
#define OCRISCV_OC_TAG_DOUBLE 0x04
#define OCRISCV_OC_TAG_STRING 0x05
#define OCRISCV_OC_TAG_BYTES 0x06
#define OCRISCV_OC_TAG_MAP 0x07
#define OCRISCV_OC_TAG_ARRAY 0x08
#define OCRISCV_OC_TAG_USERDATA 0x09
typedef struct ocriscv_oc_value {
    uint8_t tag;
    union {
        int64_t i64;
        double f64;
        struct { char *data; size_t len; } str;
        struct { uint8_t *data; size_t len; } bytes;
        struct { struct ocriscv_oc_value **keys; struct ocriscv_oc_value **vals; size_t count; size_t cap; } map;
        struct { struct ocriscv_oc_value **items; size_t count; size_t cap; } array;
        uint32_t handle;
    } u;
} ocriscv_oc_value_t;
typedef struct ocriscv_oc_buf { uint8_t *data; size_t len; size_t cap; } ocriscv_oc_buf_t;
ocriscv_oc_value_t *ocriscv_oc_value_nil(void);
ocriscv_oc_value_t *ocriscv_oc_value_bool(bool v);
ocriscv_oc_value_t *ocriscv_oc_value_int(int64_t v);
ocriscv_oc_value_t *ocriscv_oc_value_double(double v);
ocriscv_oc_value_t *ocriscv_oc_value_string(const char *s);
ocriscv_oc_value_t *ocriscv_oc_value_bytes(const void *data, size_t len);
ocriscv_oc_value_t *ocriscv_oc_value_array(void);
ocriscv_oc_value_t *ocriscv_oc_value_map(void);
ocriscv_oc_value_t *ocriscv_oc_value_userdata(uint32_t handle);
void ocriscv_oc_value_destroy(ocriscv_oc_value_t *v);
ocriscv_oc_value_t *ocriscv_oc_value_clone(const ocriscv_oc_value_t *v);
bool ocriscv_oc_value_array_append(ocriscv_oc_value_t *arr, ocriscv_oc_value_t *item);
bool ocriscv_oc_value_map_put(ocriscv_oc_value_t *map, ocriscv_oc_value_t *key, ocriscv_oc_value_t *val);
void ocriscv_oc_buf_free(ocriscv_oc_buf_t *buf);
bool ocriscv_oc_tuple_encode(const ocriscv_oc_value_t *const *values, size_t count, ocriscv_oc_buf_t *out);
bool ocriscv_oc_tuple_decode(const uint8_t *data, size_t len, ocriscv_oc_value_t ***out_values, size_t *out_count);
void ocriscv_oc_tuple_free(ocriscv_oc_value_t **values, size_t count);

/* --- VirtIO OCB1 OpenComputers World Bridge channel --- */
#define OCRISCV_OC_BRIDGE_BASE_ADDR 0x1000D000ULL
#define OCRISCV_OC_BRIDGE_IRQ 14
#define OCRISCV_OC_BRIDGE_MAGIC_OCB1 0x3142434FU
#define OCRISCV_OC_BRIDGE_PROTOCOL_VERSION 1U
#define OCRISCV_OC_BRIDGE_HEADER_BYTES 16U
#define OCRISCV_OC_BRIDGE_MAX_PAYLOAD_BYTES (1024U * 1024U)
#define OCRISCV_OC_BRIDGE_FLAG_REPLY 0x8000U
#define OCRISCV_OC_BRIDGE_OPCODE_MASK 0x7FFFU
#define OCRISCV_OC_OP_PING 0x01U
#define OCRISCV_OC_OP_COMPUTER_INFO 0x02U
#define OCRISCV_OC_OP_COMPUTER_BEEP 0x03U
#define OCRISCV_OC_OP_COMPUTER_POWER 0x04U
#define OCRISCV_OC_OP_COMPONENT_LIST 0x10U
#define OCRISCV_OC_OP_COMPONENT_TYPE 0x11U
#define OCRISCV_OC_OP_COMPONENT_SLOT 0x12U
#define OCRISCV_OC_OP_COMPONENT_METHODS 0x13U
#define OCRISCV_OC_OP_COMPONENT_DOC 0x14U
#define OCRISCV_OC_OP_COMPONENT_INVOKE 0x15U
#define OCRISCV_OC_OP_VALUE_INVOKE 0x16U
#define OCRISCV_OC_OP_VALUE_METHODS 0x17U
#define OCRISCV_OC_OP_VALUE_DISPOSE 0x18U
#define OCRISCV_OC_OP_VALUE_CALL 0x19U
#define OCRISCV_OC_OP_VALUE_APPLY 0x1AU
#define OCRISCV_OC_OP_VALUE_UNAPPLY 0x1BU
#define OCRISCV_OC_OP_VALUE_DOC 0x1CU
#define OCRISCV_OC_OP_SIGNAL_PULL 0x20U
#define OCRISCV_OC_OP_SIGNAL_PUSH 0x21U
#define OCRISCV_OC_OP_SIGNAL_SUBSCRIBE 0x22U
#define OCRISCV_OC_OP_SIGNAL_EVENT (OCRISCV_OC_OP_SIGNAL_SUBSCRIBE | OCRISCV_OC_BRIDGE_FLAG_REPLY)
typedef struct ocriscv_oc_bridge_host {
    void *user;
    bool (*machine_available)(void *user);
    /* Host returns owned freshly allocated values in out_results/out_count on success, or NULL
     * out_error (malloc'd string) on failure. Bridge destroys results/error after encoding. */
    bool (*dispatch)(void *user, uint16_t opcode, const ocriscv_oc_value_t *const *args, size_t argc,
                     ocriscv_oc_value_t ***out_results, size_t *out_count, char **out_error);
    bool (*signal_push)(void *user, const char *name, const ocriscv_oc_value_t *const *args, size_t argc);
    void (*beep_tone)(void *user, int freq, int duration);
    void (*beep_pattern)(void *user, const char *pattern);
    void (*power)(void *user, bool reboot);
    void (*on_close)(void *user);
} ocriscv_oc_bridge_host_t;
typedef struct ocriscv_oc_bridge ocriscv_oc_bridge_t;
ocriscv_oc_bridge_t *ocriscv_oc_bridge_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                              int irq, uint64_t base_addr, ocriscv_oc_bridge_host_t *host);
void ocriscv_oc_bridge_destroy(ocriscv_oc_bridge_t *b);
ocriscv_device_t *ocriscv_oc_bridge_device(ocriscv_oc_bridge_t *b);
void ocriscv_oc_bridge_set_host(ocriscv_oc_bridge_t *b, ocriscv_oc_bridge_host_t *host);
bool ocriscv_oc_bridge_offer_signal(ocriscv_oc_bridge_t *b, const char *name,
                                    const ocriscv_oc_value_t *const *args, size_t argc, bool flush_now);
bool ocriscv_oc_bridge_poll_expired_signal_waits(ocriscv_oc_bridge_t *b, uint64_t now_ns, bool flush_now);
uint64_t ocriscv_oc_bridge_requests_total(const ocriscv_oc_bridge_t *b);
uint64_t ocriscv_oc_bridge_direct_calls(const ocriscv_oc_bridge_t *b);
uint64_t ocriscv_oc_bridge_server_thread_calls(const ocriscv_oc_bridge_t *b);
uint64_t ocriscv_oc_bridge_errors_total(const ocriscv_oc_bridge_t *b);
uint64_t ocriscv_oc_bridge_signals_dropped(const ocriscv_oc_bridge_t *b);
uint64_t ocriscv_oc_bridge_signals_pushed_async(const ocriscv_oc_bridge_t *b);
uint64_t ocriscv_oc_bridge_frames_dropped(const ocriscv_oc_bridge_t *b);
bool ocriscv_oc_bridge_is_signal_subscribed(const ocriscv_oc_bridge_t *b);
size_t ocriscv_oc_bridge_queued_signal_count(const ocriscv_oc_bridge_t *b);
size_t ocriscv_oc_bridge_pending_signal_wait_count(const ocriscv_oc_bridge_t *b);
int ocriscv_oc_bridge_pending_header_bytes(const ocriscv_oc_bridge_t *b);
int ocriscv_oc_bridge_pending_payload_bytes(const ocriscv_oc_bridge_t *b);
bool ocriscv_oc_bridge_driver_ready(const ocriscv_oc_bridge_t *b);
bool ocriscv_oc_bridge_device_ready(const ocriscv_oc_bridge_t *b);
bool ocriscv_oc_bridge_port_ready(const ocriscv_oc_bridge_t *b);
bool ocriscv_oc_bridge_guest_port_open(const ocriscv_oc_bridge_t *b);
bool ocriscv_oc_bridge_host_port_open(const ocriscv_oc_bridge_t *b);
size_t ocriscv_oc_bridge_pending_rx_bytes(const ocriscv_oc_bridge_t *b);
void ocriscv_oc_bridge_set_port_available(ocriscv_oc_bridge_t *b, bool available);
void ocriscv_oc_bridge_poll(ocriscv_oc_bridge_t *b);
void ocriscv_oc_bridge_clear_pending_rx(ocriscv_oc_bridge_t *b);
size_t ocriscv_oc_bridge_build_frame(void *dst, size_t cap, uint16_t opcode, uint32_t req_id,
                                     const void *payload, size_t payload_len);

/* --- Generic PCIe ECAM host bridge + PCI function model --- */
#define OCRISCV_PCI_ECAM_BASE_ADDR 0x30000000ULL
#define OCRISCV_PCI_ECAM_SIZE 0x10000000ULL
#define OCRISCV_PCI_MMIO_BASE_ADDR 0x40000000ULL
#define OCRISCV_PCI_MMIO_SIZE 0x10000000ULL
#define OCRISCV_PCI_PIO_BASE_ADDR 0x03000000ULL
#define OCRISCV_PCI_PIO_SIZE 0x00010000ULL
#define OCRISCV_PCI_INTX_IRQ_BASE 32
#define OCRISCV_PCI_MAX_SLOTS 32
#define OCRISCV_PCI_CONFIGURE_SPACE_SIZE 4096U
#define OCRISCV_PCI_CMD_IO_SPACE (1U << 0)
#define OCRISCV_PCI_CMD_MEM_SPACE (1U << 1)
#define OCRISCV_PCI_CMD_BUS_MASTER (1U << 2)
#define OCRISCV_PCI_CMD_INTX_DISABLE (1U << 10)
typedef struct ocriscv_pci_bus ocriscv_pci_bus_t;
typedef struct ocriscv_pci_device ocriscv_pci_device_t;
typedef struct ocriscv_pci_device_ops {
    uint64_t (*read_bar)(void *ctx, int bar, uint64_t offset, uint32_t width);
    void (*write_bar)(void *ctx, int bar, uint64_t offset, uint32_t width, uint64_t value);
    void (*config_changed)(void *ctx, int offset, uint32_t width);
    void (*reset)(void *ctx);
} ocriscv_pci_device_ops_t;
typedef struct ocriscv_legacy_io_ops {
    void *user;
    int base_port;
    int size;
    uint64_t (*read)(void *user, int offset, uint32_t width);
    void (*write)(void *user, int offset, uint32_t width, uint64_t value);
} ocriscv_legacy_io_ops_t;
ocriscv_pci_bus_t *ocriscv_pci_bus_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic);
void ocriscv_pci_bus_destroy(ocriscv_pci_bus_t *bus);
ocriscv_device_t *ocriscv_pci_bus_ecam_device(ocriscv_pci_bus_t *bus);
ocriscv_device_t *ocriscv_pci_bus_mmio_device(ocriscv_pci_bus_t *bus);
ocriscv_device_t *ocriscv_pci_bus_io_device(ocriscv_pci_bus_t *bus);
ocriscv_pci_device_t *ocriscv_pci_device_create(uint16_t vendor_id, uint16_t device_id, uint8_t revision,
                                                  uint32_t class_code, uint16_t subsys_vendor, uint16_t subsys_id,
                                                  uint8_t interrupt_pin, const ocriscv_pci_device_ops_t *ops, void *ctx);
void ocriscv_pci_device_destroy(ocriscv_pci_device_t *dev);
void ocriscv_pci_device_define_memory_bar(ocriscv_pci_device_t *dev, int bar, uint32_t size);
void ocriscv_pci_device_define_io_bar(ocriscv_pci_device_t *dev, int bar, uint32_t size);
void ocriscv_pci_device_set_config_byte(ocriscv_pci_device_t *dev, int offset, uint8_t value);
void ocriscv_pci_device_set_config_word(ocriscv_pci_device_t *dev, int offset, uint16_t value);
void ocriscv_pci_device_set_config_dword(ocriscv_pci_device_t *dev, int offset, uint32_t value);
void ocriscv_pci_device_set_capabilities_pointer(ocriscv_pci_device_t *dev, uint8_t offset);
void ocriscv_pci_device_set_intx(ocriscv_pci_device_t *dev, bool asserted);
bool ocriscv_pci_device_intx_asserted(const ocriscv_pci_device_t *dev);
uint16_t ocriscv_pci_device_command(const ocriscv_pci_device_t *dev);
uint64_t ocriscv_pci_device_bar_address(const ocriscv_pci_device_t *dev, int bar);
uint32_t ocriscv_pci_device_bar_size(const ocriscv_pci_device_t *dev, int bar);
bool ocriscv_pci_device_bar_is_io(const ocriscv_pci_device_t *dev, int bar);
bool ocriscv_pci_bus_attach(ocriscv_pci_bus_t *bus, int slot, ocriscv_pci_device_t *dev);
ocriscv_pci_device_t *ocriscv_pci_bus_detach(ocriscv_pci_bus_t *bus, int slot);
ocriscv_pci_device_t *ocriscv_pci_bus_get_device(ocriscv_pci_bus_t *bus, int slot);
void ocriscv_pci_bus_update_intx(ocriscv_pci_bus_t *bus);
bool ocriscv_pci_bus_is_intx_line_high(const ocriscv_pci_bus_t *bus, int irq);
int ocriscv_pci_bus_intx_irq_for(int slot, int pin);
bool ocriscv_pci_bus_add_legacy_io(ocriscv_pci_bus_t *bus, const ocriscv_legacy_io_ops_t *ops);
uint64_t ocriscv_pci_bus_ecam_accesses(const ocriscv_pci_bus_t *bus);
uint64_t ocriscv_pci_bus_undecoded_mmio_accesses(const ocriscv_pci_bus_t *bus);

/* --- VirtIO 1.0 modern PCI block device (1af4:1042, BAR4) --- */
typedef struct ocriscv_virtio_pci_block ocriscv_virtio_pci_block_t;
ocriscv_virtio_pci_block_t *ocriscv_virtio_pci_block_create(ocriscv_machine_t *machine, ocriscv_pci_bus_t *bus,
                                                             int slot, ocriscv_block_backend_t *backend);
void ocriscv_virtio_pci_block_destroy(ocriscv_virtio_pci_block_t *dev);
ocriscv_pci_device_t *ocriscv_virtio_pci_block_pci_device(ocriscv_virtio_pci_block_t *dev);
ocriscv_virtio_block_t *ocriscv_virtio_pci_block_core(ocriscv_virtio_pci_block_t *dev);

/* --- Bochs VGA/VBE PCI display controller (1234:1111, BAR0 VRAM + BAR2 MMIO) --- */
typedef struct ocriscv_bochs_display ocriscv_bochs_display_t;
typedef struct ocriscv_bochs_state {
    int preferred_w, preferred_h;
    int vbe_id, vbe_xres, vbe_yres, vbe_bpp, vbe_enable, vbe_bank;
    int virt_w, virt_h, x_off, y_off;
    int unblanked;
    uint32_t qext_endian;
    int mode_set_count;
    bool os_mode_set;
} ocriscv_bochs_state_t;
typedef void (*ocriscv_bochs_mode_fn)(void *user, int width, int height, int bpp);
ocriscv_bochs_display_t *ocriscv_bochs_display_create(ocriscv_pci_bus_t *bus, int slot,
                                                       ocriscv_framebuffer_t *framebuffer,
                                                       int preferred_width, int preferred_height);
ocriscv_bochs_display_t *ocriscv_bochs_display_create_standalone(int preferred_width, int preferred_height);
void ocriscv_bochs_display_destroy(ocriscv_bochs_display_t *b);
ocriscv_pci_device_t *ocriscv_bochs_display_pci_device(ocriscv_bochs_display_t *b);
void ocriscv_bochs_display_set_mode_callback(ocriscv_bochs_display_t *b, ocriscv_bochs_mode_fn fn, void *user);
void ocriscv_bochs_display_set_os_mode_set(ocriscv_bochs_display_t *b, bool set);
bool ocriscv_bochs_display_is_os_mode_set(const ocriscv_bochs_display_t *b);
bool ocriscv_bochs_display_is_display_enabled(const ocriscv_bochs_display_t *b);
bool ocriscv_bochs_display_is_unblanked(const ocriscv_bochs_display_t *b);
int ocriscv_bochs_display_active_width(const ocriscv_bochs_display_t *b);
int ocriscv_bochs_display_active_height(const ocriscv_bochs_display_t *b);
int ocriscv_bochs_display_active_bpp(const ocriscv_bochs_display_t *b);
int ocriscv_bochs_display_mode_set_count(const ocriscv_bochs_display_t *b);
void ocriscv_bochs_display_copy_edid(const ocriscv_bochs_display_t *b, uint8_t out[128]);
void ocriscv_bochs_display_set_preferred_resolution(ocriscv_bochs_display_t *b, int width, int height);
uint64_t ocriscv_bochs_display_mmio_read(ocriscv_bochs_display_t *b, uint64_t offset, uint32_t width);
void ocriscv_bochs_display_mmio_write(ocriscv_bochs_display_t *b, uint64_t offset, uint32_t width, uint64_t value);
void ocriscv_bochs_display_reset_registers(ocriscv_bochs_display_t *b);
void ocriscv_bochs_display_get_state(const ocriscv_bochs_display_t *b, ocriscv_bochs_state_t *out);
void ocriscv_bochs_display_set_state(ocriscv_bochs_display_t *b, const ocriscv_bochs_state_t *state);

/* --- Intel AC'97 PCI audio controller (8086:2415, slot 11) --- */
#define OCRISCV_PCI_AC97_VENDOR_ID 0x8086U
#define OCRISCV_PCI_AC97_DEVICE_ID 0x2415U
#define OCRISCV_PCI_AC97_DEFAULT_SLOT 11
#define OCRISCV_PCI_AC97_BAR_NAM 0
#define OCRISCV_PCI_AC97_BAR_NABM 1
#define OCRISCV_PCI_AC97_BAR_NAM_SIZE 256U
#define OCRISCV_PCI_AC97_BAR_NABM_SIZE 64U
typedef struct ocriscv_pci_ac97 ocriscv_pci_ac97_t;
typedef uint64_t (*ocriscv_audio_clock_fn)(void *user);
ocriscv_pci_ac97_t *ocriscv_pci_ac97_create(ocriscv_pci_bus_t *bus, int slot, ocriscv_machine_t *machine,
                                             ocriscv_audio_host_t *host);
void ocriscv_pci_ac97_destroy(ocriscv_pci_ac97_t *dev);
ocriscv_pci_device_t *ocriscv_pci_ac97_pci_device(ocriscv_pci_ac97_t *dev);
void ocriscv_pci_ac97_set_host(ocriscv_pci_ac97_t *dev, ocriscv_audio_host_t *host);
void ocriscv_pci_ac97_set_clock(ocriscv_pci_ac97_t *dev, ocriscv_audio_clock_fn fn, void *user);
void ocriscv_pci_ac97_poll(ocriscv_pci_ac97_t *dev);
int ocriscv_pci_ac97_playback_sample_rate(const ocriscv_pci_ac97_t *dev);
int ocriscv_pci_ac97_capture_sample_rate(const ocriscv_pci_ac97_t *dev);
uint64_t ocriscv_pci_ac97_playback_frames_processed(const ocriscv_pci_ac97_t *dev);
uint64_t ocriscv_pci_ac97_capture_frames_processed(const ocriscv_pci_ac97_t *dev);
bool ocriscv_pci_ac97_has_active_streams(const ocriscv_pci_ac97_t *dev);

/* --- Legacy ISA Sound Blaster 16 (I/O 0x220..0x22F + MMIO 0x10013000) --- */
#define OCRISCV_SB16_BASE_ADDR 0x10013000ULL
#define OCRISCV_SB16_IRQ 21
#define OCRISCV_SB16_ISA_IO_BASE 0x0220U
#define OCRISCV_SB16_ISA_IO_SIZE 0x10U
typedef struct ocriscv_sb16 ocriscv_sb16_t;
ocriscv_sb16_t *ocriscv_sb16_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic, ocriscv_audio_host_t *host);
void ocriscv_sb16_destroy(ocriscv_sb16_t *sb);
ocriscv_device_t *ocriscv_sb16_device(ocriscv_sb16_t *sb);
bool ocriscv_sb16_register_legacy_io(ocriscv_sb16_t *sb, ocriscv_pci_bus_t *bus);
void ocriscv_sb16_set_host(ocriscv_sb16_t *sb, ocriscv_audio_host_t *host);
void ocriscv_sb16_set_clock(ocriscv_sb16_t *sb, ocriscv_audio_clock_fn fn, void *user);
void ocriscv_sb16_poll(ocriscv_sb16_t *sb);
int ocriscv_sb16_output_sample_rate(const ocriscv_sb16_t *sb);
int ocriscv_sb16_input_sample_rate(const ocriscv_sb16_t *sb);
bool ocriscv_sb16_is_speaker_enabled(const ocriscv_sb16_t *sb);
bool ocriscv_sb16_is_irq8_pending(const ocriscv_sb16_t *sb);
bool ocriscv_sb16_is_irq16_pending(const ocriscv_sb16_t *sb);
uint64_t ocriscv_sb16_playback_frames_processed(const ocriscv_sb16_t *sb);
uint64_t ocriscv_sb16_capture_frames_processed(const ocriscv_sb16_t *sb);
bool ocriscv_sb16_has_active_streams(const ocriscv_sb16_t *sb);

/* --- Intel High Definition Audio PCI controller (8086:2668, slot 11) --- */
#define OCRISCV_PCI_HDA_VENDOR_ID 0x8086U
#define OCRISCV_PCI_HDA_DEVICE_ID 0x2668U
#define OCRISCV_PCI_HDA_DEFAULT_SLOT 11
#define OCRISCV_PCI_HDA_BAR_MMIO 0
#define OCRISCV_PCI_HDA_BAR_MMIO_SIZE 16384U
typedef struct ocriscv_pci_hda ocriscv_pci_hda_t;
ocriscv_pci_hda_t *ocriscv_pci_hda_create(ocriscv_pci_bus_t *bus, int slot, ocriscv_machine_t *machine,
                                           ocriscv_audio_host_t *host);
void ocriscv_pci_hda_destroy(ocriscv_pci_hda_t *dev);
ocriscv_pci_device_t *ocriscv_pci_hda_pci_device(ocriscv_pci_hda_t *dev);
void ocriscv_pci_hda_set_host(ocriscv_pci_hda_t *dev, ocriscv_audio_host_t *host);
void ocriscv_pci_hda_set_clock(ocriscv_pci_hda_t *dev, ocriscv_audio_clock_fn fn, void *user);
void ocriscv_pci_hda_poll(ocriscv_pci_hda_t *dev);
int ocriscv_pci_hda_playback_sample_rate(const ocriscv_pci_hda_t *dev);
int ocriscv_pci_hda_capture_sample_rate(const ocriscv_pci_hda_t *dev);
uint64_t ocriscv_pci_hda_playback_frames_processed(const ocriscv_pci_hda_t *dev);
uint64_t ocriscv_pci_hda_capture_frames_processed(const ocriscv_pci_hda_t *dev);
bool ocriscv_pci_hda_has_active_streams(const ocriscv_pci_hda_t *dev);
int ocriscv_pci_hda_decode_format_sample_rate(int fmt);
int ocriscv_pci_hda_decode_format_channels(int fmt);
int ocriscv_pci_hda_decode_format_bytes_per_sample(int fmt);

/* --- Pure-C USB device cores (UAC 1.0 audio, mass-storage BOT) --- */
#define OCRISCV_USB_VID 0x0627U
#define OCRISCV_USB_AUDIO_PID 0x0003U
#define OCRISCV_USB_MSD_DISK_PID 0x0010U
#define OCRISCV_USB_MSD_CDROM_PID 0x0011U
#define OCRISCV_USB_HID_KEYBOARD_PID 0x0001U
#define OCRISCV_USB_HID_TABLET_PID 0x0002U
#define OCRISCV_USB_HID_EP1_IN_DCI 3
#define OCRISCV_USB_HID_KBD_REPORT_SIZE 8
#define OCRISCV_USB_HID_TABLET_REPORT_SIZE 6
#define OCRISCV_USB_PORT_SPEED_FULL 1
typedef struct ocriscv_usb_device ocriscv_usb_device_t;
typedef struct ocriscv_usb_audio ocriscv_usb_audio_t;
typedef struct ocriscv_usb_mass_storage ocriscv_usb_mass_storage_t;
ocriscv_usb_audio_t *ocriscv_usb_audio_create(ocriscv_audio_host_t *host);
void ocriscv_usb_audio_destroy(ocriscv_usb_audio_t *a);
ocriscv_usb_device_t *ocriscv_usb_audio_device(ocriscv_usb_audio_t *a);
void ocriscv_usb_audio_set_host(ocriscv_usb_audio_t *a, ocriscv_audio_host_t *host);
int ocriscv_usb_audio_configuration(const ocriscv_usb_audio_t *a);
int ocriscv_usb_audio_playback_alt(const ocriscv_usb_audio_t *a);
int ocriscv_usb_audio_capture_alt(const ocriscv_usb_audio_t *a);
int ocriscv_usb_audio_playback_rate(const ocriscv_usb_audio_t *a);
int ocriscv_usb_audio_capture_rate(const ocriscv_usb_audio_t *a);
int16_t ocriscv_usb_audio_speaker_vol_left(const ocriscv_usb_audio_t *a);
int16_t ocriscv_usb_audio_speaker_vol_right(const ocriscv_usb_audio_t *a);
bool ocriscv_usb_audio_speaker_muted(const ocriscv_usb_audio_t *a);
uint64_t ocriscv_usb_audio_stalled_control_transfers(const ocriscv_usb_audio_t *a);
ocriscv_usb_mass_storage_t *ocriscv_usb_mass_storage_create(ocriscv_block_backend_t *backend, uint32_t sector_size,
                                                             bool removable, bool cdrom);
void ocriscv_usb_mass_storage_destroy(ocriscv_usb_mass_storage_t *m);
ocriscv_usb_device_t *ocriscv_usb_mass_storage_device(ocriscv_usb_mass_storage_t *m);
uint64_t ocriscv_usb_mass_storage_completed_commands(const ocriscv_usb_mass_storage_t *m);
typedef struct ocriscv_usb_hid ocriscv_usb_hid_t;
ocriscv_usb_hid_t *ocriscv_usb_hid_create(bool tablet);
void ocriscv_usb_hid_destroy(ocriscv_usb_hid_t *h);
ocriscv_usb_device_t *ocriscv_usb_hid_device(ocriscv_usb_hid_t *h);
bool ocriscv_usb_hid_push_key(ocriscv_usb_hid_t *h, int hid_usage, bool pressed);
int ocriscv_usb_hid_release_all_keys(ocriscv_usb_hid_t *h);
bool ocriscv_usb_hid_is_key_pressed(const ocriscv_usb_hid_t *h, int hid_usage);
void ocriscv_usb_hid_push_mouse_move(ocriscv_usb_hid_t *h, int norm_x, int norm_y);
void ocriscv_usb_hid_push_mouse_pixel(ocriscv_usb_hid_t *h, int px, int py, int screen_w, int screen_h);
void ocriscv_usb_hid_push_mouse_button(ocriscv_usb_hid_t *h, int button, bool pressed);
int ocriscv_usb_hid_release_all_buttons(ocriscv_usb_hid_t *h);
void ocriscv_usb_hid_push_mouse_wheel(ocriscv_usb_hid_t *h, int delta);
int ocriscv_usb_hid_keyboard_leds(const ocriscv_usb_hid_t *h);
int ocriscv_usb_hid_pending_reports(const ocriscv_usb_hid_t *h);
int ocriscv_usb_hid_abs_x(const ocriscv_usb_hid_t *h);
int ocriscv_usb_hid_abs_y(const ocriscv_usb_hid_t *h);
int ocriscv_usb_hid_buttons(const ocriscv_usb_hid_t *h);
uint64_t ocriscv_usb_hid_completed_reports(const ocriscv_usb_hid_t *h);
uint64_t ocriscv_usb_hid_control_transfers(const ocriscv_usb_hid_t *h);
int ocriscv_usb_device_port_speed(const ocriscv_usb_device_t *d);
void ocriscv_usb_device_reset(ocriscv_usb_device_t *d, bool clear_host_live_state);
void ocriscv_usb_device_set_address(ocriscv_usb_device_t *d, int address);
int ocriscv_usb_device_get_address(const ocriscv_usb_device_t *d);
int ocriscv_usb_device_control(ocriscv_usb_device_t *d, int bm_request_type, int b_request, int w_value,
                               int w_index, int w_length, const uint8_t *out_data, size_t out_len,
                               uint8_t *resp, size_t resp_cap);
bool ocriscv_usb_device_is_bulk_in_ready(const ocriscv_usb_device_t *d, int dci);
bool ocriscv_usb_device_bulk_out(ocriscv_usb_device_t *d, int dci, const uint8_t *data, size_t len);
int ocriscv_usb_device_bulk_in(ocriscv_usb_device_t *d, int dci, uint8_t *dst, size_t max_len);
int ocriscv_usb_device_isoch_out(ocriscv_usb_device_t *d, int dci, const uint8_t *data, size_t len);
int ocriscv_usb_device_isoch_in(ocriscv_usb_device_t *d, int dci, uint8_t *dst, size_t max_len);
bool ocriscv_usb_device_is_isoch_active(const ocriscv_usb_device_t *d, int dci);
void ocriscv_usb_device_endpoint_reset(ocriscv_usb_device_t *d, int dci);

/* --- Pure-C xHCI USB PCI host controller (1b36:000d, slot 10) --- */
#define OCRISCV_PCI_XHCI_VENDOR_ID 0x1B36U
#define OCRISCV_PCI_XHCI_DEVICE_ID 0x000DU
#define OCRISCV_PCI_XHCI_DEFAULT_SLOT 10
#define OCRISCV_XHCI_BAR_MMIO 0
#define OCRISCV_XHCI_BAR_MMIO_SIZE 0x4000U
#define OCRISCV_XHCI_MAX_PORTS 13
typedef struct ocriscv_xhci_usb ocriscv_xhci_usb_t;
ocriscv_xhci_usb_t *ocriscv_xhci_usb_create(ocriscv_pci_bus_t *bus, int slot, ocriscv_machine_t *machine);
void ocriscv_xhci_usb_destroy(ocriscv_xhci_usb_t *x);
ocriscv_pci_device_t *ocriscv_xhci_usb_pci_device(ocriscv_xhci_usb_t *x);
void ocriscv_xhci_usb_set_clock(ocriscv_xhci_usb_t *x, ocriscv_audio_clock_fn fn, void *user);
bool ocriscv_xhci_usb_attach_port_device(ocriscv_xhci_usb_t *x, int port, ocriscv_usb_device_t *dev);
ocriscv_usb_device_t *ocriscv_xhci_usb_detach_port_device(ocriscv_xhci_usb_t *x, int port);
void ocriscv_xhci_usb_poll(ocriscv_xhci_usb_t *x);
int ocriscv_xhci_usb_event_count(const ocriscv_xhci_usb_t *x);
ocriscv_usb_hid_t *ocriscv_xhci_usb_keyboard(ocriscv_xhci_usb_t *x);
ocriscv_usb_hid_t *ocriscv_xhci_usb_tablet(ocriscv_xhci_usb_t *x);
bool ocriscv_xhci_usb_push_hid_key(ocriscv_xhci_usb_t *x, int hid_usage, bool pressed);
int ocriscv_xhci_usb_release_all_keys(ocriscv_xhci_usb_t *x);
void ocriscv_xhci_usb_push_mouse_move_pixel(ocriscv_xhci_usb_t *x, int px, int py, int screen_w, int screen_h);
void ocriscv_xhci_usb_push_mouse_button(ocriscv_xhci_usb_t *x, int button, bool pressed);
void ocriscv_xhci_usb_push_mouse_wheel(ocriscv_xhci_usb_t *x, int delta);
int ocriscv_xhci_usb_keyboard_leds(const ocriscv_xhci_usb_t *x);
uint64_t ocriscv_xhci_usb_keyboard_completed_reports(const ocriscv_xhci_usb_t *x);
uint64_t ocriscv_xhci_usb_tablet_completed_reports(const ocriscv_xhci_usb_t *x);

/* --- Pure-C Linux kernel/initrd/FDT boot loader + ISO9660 helper --- */
typedef struct ocriscv_linux_boot_config {
    const void *kernel;
    size_t kernel_len;
    const void *initrd;
    size_t initrd_len;
    const char *bootargs;
    int32_t virtio_blk_count;
    uint32_t fdt_flags;          /* OCRISCV_FDT_* */
    uint64_t framebuffer_base;
    uint32_t framebuffer_width;
    uint32_t framebuffer_height;
    uint32_t num_harts;          /* 0 => machine hart count */
    bool clear_ram;
    const uint8_t *rng_seed;     /* optional 64-byte /chosen/rng-seed, or NULL for default */
} ocriscv_linux_boot_config_t;

typedef struct ocriscv_linux_boot_result {
    uint64_t entry_pc;
    uint64_t dtb_addr;
    uint64_t initrd_start;
    uint64_t initrd_end;
    uint64_t kernel_end;
} ocriscv_linux_boot_result_t;

bool ocriscv_boot_linux_image(ocriscv_machine_t *machine, uint32_t hart,
                              const ocriscv_linux_boot_config_t *config,
                              ocriscv_linux_boot_result_t *out_result);
/* Extract a file (case-insensitive, ';1' suffix tolerated) from an ISO9660 image.
 * Returns a malloc'd buffer (caller frees) or NULL. */
uint8_t *ocriscv_iso9660_read_file(const char *iso_path, const char *iso_file, size_t *out_len);
typedef struct ocriscv_iso_entry {
    char name[256];
    bool is_dir;
    uint32_t lba;
    uint32_t size;
} ocriscv_iso_entry_t;
int ocriscv_iso9660_list(const char *iso_path, const char *dir_path, ocriscv_iso_entry_t *out, size_t max_entries);
int ocriscv_iso9660_list_backend(ocriscv_block_backend_t *backend, const char *dir_path,
                                 ocriscv_iso_entry_t *out, size_t max_entries);
uint8_t *ocriscv_iso9660_read_file_backend(ocriscv_block_backend_t *backend, const char *iso_file, size_t *out_len);

/* --- Pure-C GPT image repair/relocation after download --- */
typedef struct ocriscv_gpt_repair_result {
    bool repaired, recovered_primary_from_backup;
    bool updated_tables, updated_protective_mbr, synthesized_protective_mbr;
    uint64_t old_alternate_lba, new_alternate_lba, new_last_usable_lba;
    int partition_entries;
} ocriscv_gpt_repair_result_t;
bool ocriscv_gpt_repair_after_download(ocriscv_block_backend_t *backend, uint64_t source_virtual_size_bytes,
                                       ocriscv_gpt_repair_result_t *out);
bool ocriscv_gpt_auto_heal_on_open(ocriscv_block_backend_t *backend, ocriscv_gpt_repair_result_t *out);

/* --- Pure-C ScreenT4 Stream V3 tile codec (zlib-wrapped 32x32 tiles) --- */
#define OCRISCV_SCREEN_TILE_SIZE 32
#define OCRISCV_SCREEN_STREAM_MAX_CHUNK_PAYLOAD_BYTES 24576U
#define OCRISCV_SCREEN_STREAM_MAX_CHUNKS 512
typedef struct ocriscv_screen_stream_info {
    bool keyframe, lossy, h264;
    int op_count;
    int copy_rects, solid_tiles, pal4_tiles, pal8_tiles, xor_tiles, raw_tiles, rgb565_tiles, hash_skipped;
    int dirty_min_y, dirty_max_y;
} ocriscv_screen_stream_info_t;
uint8_t *ocriscv_screen_stream_encode(const uint32_t *cur_pixels, const uint32_t *ref_pixels,
                                      int width, int height, bool keyframe, bool allow_lossy,
                                      size_t *out_len, ocriscv_screen_stream_info_t *info);
bool ocriscv_screen_stream_validate(const uint8_t *payload, size_t len, int width, int height);
bool ocriscv_screen_stream_decode(const uint8_t *payload, size_t len, int width, int height,
                                  uint32_t *pixels, ocriscv_screen_stream_info_t *info);
int ocriscv_screen_stream_chunk_count(size_t payload_len);
int ocriscv_screen_stream_slice_chunk(const uint8_t *payload, size_t len, int index, uint8_t *out, size_t cap);

/* --- Pure-C optical disc archive core (OCDA v1 compatible) --- */
typedef struct ocriscv_optical_archive ocriscv_optical_archive_t;
typedef struct ocriscv_optical_archive_entry {
    char name[256];
    bool is_dir;
    uint64_t size, mtime;
} ocriscv_optical_archive_entry_t;
ocriscv_optical_archive_t *ocriscv_optical_archive_create(void);
void ocriscv_optical_archive_destroy(ocriscv_optical_archive_t *archive);
void ocriscv_optical_archive_erase(ocriscv_optical_archive_t *archive);
bool ocriscv_optical_archive_mkdir(ocriscv_optical_archive_t *archive, const char *path, uint64_t mtime);
bool ocriscv_optical_archive_burn_file(ocriscv_optical_archive_t *archive, const char *path, const void *data,
                                       size_t len, uint64_t mtime);
bool ocriscv_optical_archive_append_file(ocriscv_optical_archive_t *archive, const char *path, const void *data,
                                         size_t len, uint64_t mtime);
bool ocriscv_optical_archive_delete(ocriscv_optical_archive_t *archive, const char *path);
uint64_t ocriscv_optical_archive_used_bytes(const ocriscv_optical_archive_t *archive);
int ocriscv_optical_archive_file_count(const ocriscv_optical_archive_t *archive);
int ocriscv_optical_archive_dir_count(const ocriscv_optical_archive_t *archive);
bool ocriscv_optical_archive_exists(ocriscv_optical_archive_t *archive, const char *path);
bool ocriscv_optical_archive_is_dir(ocriscv_optical_archive_t *archive, const char *path);
int ocriscv_optical_archive_list(ocriscv_optical_archive_t *archive, const char *dir,
                                 ocriscv_optical_archive_entry_t *out, int max);
uint8_t *ocriscv_optical_archive_read_file(ocriscv_optical_archive_t *archive, const char *path, size_t *out_len);
uint8_t *ocriscv_optical_archive_encode(const ocriscv_optical_archive_t *archive, size_t *out_len);
bool ocriscv_optical_archive_decode(ocriscv_optical_archive_t *archive, const uint8_t *data, size_t len);
bool ocriscv_optical_archive_save_file(const ocriscv_optical_archive_t *archive, const char *path);
bool ocriscv_optical_archive_load_file(ocriscv_optical_archive_t *archive, const char *path);

/* --- Pure-C VT100/ANSI terminal screen state --- */
#define OCRISCV_TERMINAL_MAX_WIDTH 320
#define OCRISCV_TERMINAL_MAX_HEIGHT 120
#define OCRISCV_TERMINAL_ATTR_BOLD 1
#define OCRISCV_TERMINAL_ATTR_UNDERLINE 2
#define OCRISCV_TERMINAL_ATTR_ITALIC 4
#define OCRISCV_TERMINAL_ATTR_REVERSE 8
typedef struct ocriscv_term_cell {
    uint32_t codepoint, fg, bg;
    uint16_t attrs;
} ocriscv_term_cell_t;
typedef void (*ocriscv_term_reply_fn)(void *user, const uint8_t *data, size_t len);
typedef struct ocriscv_terminal ocriscv_terminal_t;
ocriscv_terminal_t *ocriscv_terminal_create(int width, int height);
void ocriscv_terminal_destroy(ocriscv_terminal_t *term);
void ocriscv_terminal_reset(ocriscv_terminal_t *term);
void ocriscv_terminal_feed(ocriscv_terminal_t *term, const uint8_t *data, size_t len);
void ocriscv_terminal_set_reply_callback(ocriscv_terminal_t *term, ocriscv_term_reply_fn fn, void *user);
int ocriscv_terminal_width(const ocriscv_terminal_t *term);
int ocriscv_terminal_height(const ocriscv_terminal_t *term);
int ocriscv_terminal_cursor_x(const ocriscv_terminal_t *term);
int ocriscv_terminal_cursor_y(const ocriscv_terminal_t *term);
bool ocriscv_terminal_cursor_visible(const ocriscv_terminal_t *term);
bool ocriscv_terminal_consume_bell(ocriscv_terminal_t *term);
bool ocriscv_terminal_is_alt_screen(const ocriscv_terminal_t *term);
bool ocriscv_terminal_application_cursor_keys(const ocriscv_terminal_t *term);
bool ocriscv_terminal_bracketed_paste(const ocriscv_terminal_t *term);
int ocriscv_terminal_mouse_mode(const ocriscv_terminal_t *term);
int ocriscv_terminal_mouse_encoding(const ocriscv_terminal_t *term);
const char *ocriscv_terminal_title(const ocriscv_terminal_t *term);
bool ocriscv_terminal_cell(const ocriscv_terminal_t *term, int x, int y, ocriscv_term_cell_t *out);
/* special: 0=printable codepoint, 1..4=up/down/right/left, 5=Home,6=End,7=Ins,8=Del,9=PgUp,10=PgDn
 * mods: bit0 shift, bit1 ctrl, bit2 alt */
int ocriscv_terminal_encode_key(const ocriscv_terminal_t *term, uint32_t codepoint, int special, int mods,
                                uint8_t *out, size_t cap);
int ocriscv_terminal_encode_mouse(const ocriscv_terminal_t *term, int button, int x, int y, bool press,
                                  bool release, int mods, uint8_t *out, size_t cap);

/* Full terminal state (parity with Java OcConsoleBridge), dirty/scroll metadata, grid import/export. */
typedef struct ocriscv_terminal_state {
    int width, height, physical_width, physical_height;
    bool allow_guest_resize, guest_window_resized;
    int cursor_x, cursor_y;
    bool pending_wrap;
    int saved_cursor_x, saved_cursor_y;
    bool saved_pending_wrap;
    uint32_t saved_fg, saved_bg;
    int saved_fg_palette_idx;
    bool saved_bold, saved_reverse, saved_origin_mode, saved_auto_wrap;
    bool saved_g0_line_drawing, saved_g1_line_drawing, saved_shift_out;
    int scroll_top, scroll_bottom;
    uint32_t current_fg, current_bg;
    int current_fg_palette_idx;
    bool bold, reverse, origin_mode, auto_wrap;
    bool application_cursor_keys, bracketed_paste;
    int mouse_tracking_mode, mouse_encoding_mode;
    bool g0_line_drawing, g1_line_drawing, shift_out;
    uint32_t last_printed_char;
    bool cursor_visible, bell_pending, using_alt_screen;
    uint64_t dirty_rows_lo, dirty_rows_hi;
    int pending_full_scroll_up;
    uint64_t total_full_scroll_up_count, scroll_epoch, grid_generation;
    int saved_main_width, saved_main_height;
    int prev_rendered_cursor_x, prev_rendered_cursor_y;
    bool prev_rendered_cursor_visible;
} ocriscv_terminal_state_t;
void ocriscv_terminal_set_allow_guest_resize(ocriscv_terminal_t *term, bool allow);
void ocriscv_terminal_restore_physical_size(ocriscv_terminal_t *term);
void ocriscv_terminal_resize(ocriscv_terminal_t *term, int new_width, int new_height);
void ocriscv_terminal_mark_all_dirty(ocriscv_terminal_t *term);
void ocriscv_terminal_get_state(const ocriscv_terminal_t *term, ocriscv_terminal_state_t *out);
void ocriscv_terminal_sync_render_state(ocriscv_terminal_t *term, uint64_t dirty_lo, uint64_t dirty_hi,
                                        int pending_scroll, uint64_t total_scroll,
                                        uint64_t scroll_epoch, uint64_t grid_generation,
                                        int prev_cursor_x, int prev_cursor_y, bool prev_cursor_visible);
bool ocriscv_terminal_export_grid(const ocriscv_terminal_t *term, uint32_t *chars, uint32_t *fg, uint32_t *bg);
bool ocriscv_terminal_export_saved_main(const ocriscv_terminal_t *term, uint32_t *chars, uint32_t *fg,
                                        uint32_t *bg, int *out_width, int *out_height);
bool ocriscv_terminal_import_state(ocriscv_terminal_t *term, const ocriscv_terminal_state_t *st,
                                   const uint32_t *chars, const uint32_t *fg, const uint32_t *bg,
                                   const uint32_t *main_chars, const uint32_t *main_fg,
                                   const uint32_t *main_bg);
/* OpenComputers key_down translation (LWJGL charCode/keyCode) matching OcConsoleBridge.feedKeyDown. */
int ocriscv_terminal_encode_key_event(const ocriscv_terminal_t *term, int char_code, int key_code,
                                      uint8_t *out, size_t cap);
/* action: 1=press, 2=release, 3=drag, 4=move, 5=wheel delta; col/row are 1-based xterm coordinates. */
int ocriscv_terminal_encode_mouse_action(const ocriscv_terminal_t *term, int action, int mc_button,
                                         int col, int row, int delta, int mods,
                                         uint8_t *out, size_t cap);

/* --- Pure-C UEFI firmware helpers: PE32+ loader, FAT ESP reader, GPT/MBR/El Torito scanner --- */
#define OCRISCV_PE_MAX_SECTIONS 16
#define OCRISCV_FIRMWARE_MAX_PARTITIONS 64
#define OCRISCV_PART_EL_TORITO 0
#define OCRISCV_PART_GPT 1
#define OCRISCV_PART_MBR 2
typedef struct ocriscv_pe_section {
    uint32_t virtual_size, virtual_address, raw_size, raw_ptr;
} ocriscv_pe_section_t;
typedef struct ocriscv_pe32plus_info {
    uint64_t image_base;
    uint32_t entry_rva, size_of_image, size_of_headers, section_alignment;
    uint16_t subsystem, section_count;
    uint32_t reloc_rva, reloc_size;
    ocriscv_pe_section_t sections[OCRISCV_PE_MAX_SECTIONS];
} ocriscv_pe32plus_info_t;
typedef struct ocriscv_pe_load_result {
    uint64_t load_address, image_size, entry_pc;
    uint16_t subsystem;
} ocriscv_pe_load_result_t;
bool ocriscv_pe32plus_inspect(const uint8_t *data, size_t len, ocriscv_pe32plus_info_t *out);
bool ocriscv_pe32plus_is_riscv64(const uint8_t *data, size_t len);
bool ocriscv_pe32plus_load(ocriscv_machine_t *machine, const uint8_t *data, size_t len, uint64_t load_addr,
                           ocriscv_pe_load_result_t *out);
typedef struct ocriscv_fat_fs ocriscv_fat_fs_t;
typedef struct ocriscv_fat_entry {
    char name[256];
    bool directory;
    uint32_t first_cluster, size, modified_time;
} ocriscv_fat_entry_t;
ocriscv_fat_fs_t *ocriscv_fat_open_backend(ocriscv_block_backend_t *backend);
ocriscv_fat_fs_t *ocriscv_fat_open_range(ocriscv_block_backend_t *backend, uint64_t offset, uint64_t size);
void ocriscv_fat_close(ocriscv_fat_fs_t *fs);
int ocriscv_fat_type(const ocriscv_fat_fs_t *fs);
bool ocriscv_fat_exists(ocriscv_fat_fs_t *fs, const char *path);
bool ocriscv_fat_stat(ocriscv_fat_fs_t *fs, const char *path, ocriscv_fat_entry_t *out);
int ocriscv_fat_list(ocriscv_fat_fs_t *fs, const char *path, ocriscv_fat_entry_t *out, int max);
uint8_t *ocriscv_fat_read_file(ocriscv_fat_fs_t *fs, const char *path, uint64_t max_bytes, size_t *out_len);
typedef struct ocriscv_firmware_partition {
    int number, scheme;
    uint64_t start_lba, lba_count, byte_offset, byte_length;
    uint32_t lba_size;
    bool esp;
    uint8_t unique_guid[16];
    int mbr_signature;
} ocriscv_firmware_partition_t;
typedef struct ocriscv_firmware_scan {
    bool has_gpt, has_mbr, has_iso9660;
    ocriscv_firmware_partition_t partitions[OCRISCV_FIRMWARE_MAX_PARTITIONS];
    int partition_count, eltorito_esp, gpt_esp, mbr_esp, preferred_esp;
} ocriscv_firmware_scan_t;
typedef struct ocriscv_uefi_boot_result {
    bool loaded;
    uint64_t entry_pc, load_address, image_size;
    uint16_t subsystem;
    int partition_scheme;
} ocriscv_uefi_boot_result_t;
bool ocriscv_firmware_scan_backend(ocriscv_block_backend_t *disk, ocriscv_firmware_scan_t *out);
bool ocriscv_uefi_load_from_disk(ocriscv_machine_t *machine, ocriscv_block_backend_t *disk, uint64_t load_addr,
                                 const char *efi_path, ocriscv_uefi_boot_result_t *out);
uint8_t *ocriscv_uefi_nvram_encode(const ocriscv_pflash_t *flash, size_t *out_len);
bool ocriscv_uefi_nvram_decode(const uint8_t *data, size_t len, ocriscv_pflash_t *flash, bool require_fvh);
uint8_t *ocriscv_uefi_nvram_encode_sparse(uint32_t flash_size, uint32_t page_size,
                                          const uint8_t *tag_table, size_t tag_len,
                                          const uint8_t *literal_pages, size_t literal_len,
                                          size_t *out_len);
uint8_t *ocriscv_uefi_nvram_decode_sparse(const uint8_t *data, size_t len, uint32_t flash_size,
                                          uint32_t page_size, bool require_fvh, size_t *out_len);
bool ocriscv_uefi_nvram_save_file(const char *path, const ocriscv_pflash_t *flash);
bool ocriscv_uefi_nvram_load_file(const char *path, ocriscv_pflash_t *flash, bool require_fvh);

/* --- Pure-C user-mode network stack (ARP/IPv4/ICMP/DHCP/DNS proxy + UDP/TCP hooks) --- */
#define OCRISCV_NET_STACK_MTU 1500
#define OCRISCV_NET_STACK_MAX_FRAMES 32
typedef struct ocriscv_net_host {
    void *user;
    bool (*resolve_ipv4)(void *user, const char *hostname, uint32_t *out_ipv4_host_order);
    bool (*udp_send)(void *user, uint32_t src_ip, uint16_t src_port, uint32_t dst_ip, uint16_t dst_port,
                     const uint8_t *data, size_t len);
    bool (*tcp_send)(void *user, uint32_t src_ip, uint16_t src_port, uint32_t dst_ip, uint16_t dst_port,
                     uint8_t flags, uint32_t seq, uint32_t ack, uint16_t window,
                     const uint8_t *data, size_t len);
    void (*poll)(void *user);
} ocriscv_net_host_t;
typedef struct ocriscv_net_stack_stats {
    uint64_t frames_in, frames_out, arp_rx, arp_tx, icmp_rx, icmp_tx, dhcp_rx, dhcp_tx, dns_rx, dns_tx, udp_rx, tcp_rx, dropped;
} ocriscv_net_stack_stats_t;
typedef struct ocriscv_net_stack ocriscv_net_stack_t;
ocriscv_net_stack_t *ocriscv_net_stack_create(ocriscv_net_host_t *host, const uint8_t mac[6]);
void ocriscv_net_stack_destroy(ocriscv_net_stack_t *s);
void ocriscv_net_stack_set_host(ocriscv_net_stack_t *s, ocriscv_net_host_t *host);
void ocriscv_net_stack_config(ocriscv_net_stack_t *s, uint32_t guest_ip, uint32_t gateway_ip,
                              uint32_t subnet_mask, uint32_t dns_ip);
void ocriscv_net_stack_set_macs(ocriscv_net_stack_t *s, const uint8_t guest_mac[6], const uint8_t gateway_mac[6]);
void ocriscv_net_stack_get_mac(const ocriscv_net_stack_t *s, uint8_t out[6]);
ocriscv_net_backend_t *ocriscv_net_stack_backend(ocriscv_net_stack_t *s);
size_t ocriscv_net_stack_handle_frame(ocriscv_net_stack_t *s, const uint8_t *frame, size_t len);
bool ocriscv_net_stack_has_frame(const ocriscv_net_stack_t *s);
size_t ocriscv_net_stack_pop_frame(ocriscv_net_stack_t *s, uint8_t *buf, size_t cap);
bool ocriscv_net_stack_send_udp(ocriscv_net_stack_t *s, uint32_t src_ip, uint16_t src_port,
                                uint32_t dst_ip, uint16_t dst_port, const uint8_t *data, size_t len);
bool ocriscv_net_stack_send_tcp(ocriscv_net_stack_t *s, uint32_t src_ip, uint16_t src_port,
                                uint32_t dst_ip, uint16_t dst_port, uint8_t flags, uint32_t seq, uint32_t ack,
                                uint16_t window, const uint8_t *data, size_t len);
bool ocriscv_net_stack_send_icmp_echo_reply(ocriscv_net_stack_t *s, uint32_t src_ip, uint32_t dst_ip,
                                            uint16_t id, uint16_t seq, const uint8_t *data, size_t len);
void ocriscv_net_stack_get_stats(const ocriscv_net_stack_t *s, ocriscv_net_stack_stats_t *out);
/* Attach a POSIX host socket backend (DNS resolver, UDP datagram NAT, TCP stream proxy).
 * Returns false on platforms without host socket support. */
bool ocriscv_net_stack_attach_host_network(ocriscv_net_stack_t *stack);
uint32_t ocriscv_net_stack_get_guest_ip(const ocriscv_net_stack_t *s);
uint32_t ocriscv_net_stack_get_gateway_ip(const ocriscv_net_stack_t *s);
bool ocriscv_net_stack_send_arp_request(ocriscv_net_stack_t *s, uint32_t target_ip);
/* QEMU-compatible inbound TCP/UDP host port forwarding (e.g. "tcp::2222-:22" or "2222:22") */
bool ocriscv_net_stack_add_hostfwd(ocriscv_net_stack_t *stack, bool is_udp,
                                   uint32_t bind_ip, uint16_t host_port,
                                   uint32_t guest_ip, uint16_t guest_port,
                                   uint16_t *out_bound_port);
bool ocriscv_net_stack_parse_hostfwd(ocriscv_net_stack_t *stack, const char *spec,
                                     uint16_t *out_bound_port);
/* Linux /dev/net/tun raw L2 TAP backend */
ocriscv_net_backend_t *ocriscv_net_tap_create(const char *ifname, char *out_ifname, size_t out_cap);
void ocriscv_net_tap_destroy(ocriscv_net_backend_t *backend);

/* --- Host Directory Passthrough: In-Process VirtIO-FS (ID 26, FUSE 7.31) & VirtIO-9P (ID 9, 9P2000.L) --- */
#define OCRISCV_VIRTIO_FS_BASE_ADDR  0x10015000ULL
#define OCRISCV_VIRTIO_FS_STRIDE     0x1000ULL
#define OCRISCV_VIRTIO_FS_BASE_IRQ   23
#define OCRISCV_VIRTIO_FS_MAX_SLOTS  4
#define OCRISCV_VIRTIO_9P_BASE_ADDR  0x10019000ULL
#define OCRISCV_VIRTIO_9P_STRIDE     0x1000ULL
#define OCRISCV_VIRTIO_9P_BASE_IRQ   27
#define OCRISCV_VIRTIO_9P_MAX_SLOTS  4
typedef struct ocriscv_virtio_fs ocriscv_virtio_fs_t;
typedef struct ocriscv_virtio_9p ocriscv_virtio_9p_t;
ocriscv_virtio_fs_t *ocriscv_virtio_fs_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                              int irq, uint64_t base_addr,
                                              const char *host_dir, const char *mount_tag,
                                              bool read_only);
void ocriscv_virtio_fs_destroy(ocriscv_virtio_fs_t *fs);
ocriscv_device_t *ocriscv_virtio_fs_device(ocriscv_virtio_fs_t *fs);
ocriscv_virtio_9p_t *ocriscv_virtio_9p_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                              int irq, uint64_t base_addr,
                                              const char *host_dir, const char *mount_tag,
                                              bool read_only);
void ocriscv_virtio_9p_destroy(ocriscv_virtio_9p_t *p9);
ocriscv_device_t *ocriscv_virtio_9p_device(ocriscv_virtio_9p_t *p9);

/* --- Pure-C zlib/DEFLATE helpers (stored/fixed-Huffman compress + full inflate) --- */
uint32_t ocriscv_crc32(const void *data, size_t len);
uint8_t *ocriscv_zlib_compress_stored(const void *src, size_t len, size_t *out_len);
uint8_t *ocriscv_zlib_compress(const void *src, size_t len, size_t *out_len);
uint8_t *ocriscv_zlib_decompress(const void *data, size_t len, size_t *out_len, size_t max_out);
/* RFC1952 gzip decompression (single member, up to 512 MiB) used for compressed firmware/initrd assets. */
uint8_t *ocriscv_gzip_decompress(const void *data, size_t len, size_t *out_len);

/* --- Pure-C virtual disk image probe/open (raw, gzip, svhd, qcow2, vhd, vhdx, vmdk, vdi) --- */
typedef enum ocriscv_disk_image_format {
    OCRISCV_DISK_IMG_UNKNOWN = 0,
    OCRISCV_DISK_IMG_RAW,
    OCRISCV_DISK_IMG_GZIP,
    OCRISCV_DISK_IMG_SVHD,
    OCRISCV_DISK_IMG_QCOW2,
    OCRISCV_DISK_IMG_VHD,
    OCRISCV_DISK_IMG_VHDX,
    OCRISCV_DISK_IMG_VMDK,
    OCRISCV_DISK_IMG_VDI
} ocriscv_disk_image_format_t;
typedef struct ocriscv_disk_image_info {
    ocriscv_disk_image_format_t format;
    uint64_t virtual_size_bytes;
    bool exact_size;
    bool read_only;
} ocriscv_disk_image_info_t;
bool ocriscv_disk_image_probe(const char *path, ocriscv_disk_image_info_t *out);
ocriscv_block_backend_t *ocriscv_block_backend_open_image(const char *path, bool read_only,
                                                          ocriscv_disk_image_format_t *out_format);
const char *ocriscv_disk_image_format_name(ocriscv_disk_image_format_t format);

/* --- Pure-C host audio channel, mixer ring and IMA-ADPCM codec --- */
typedef struct ocriscv_audio_channel ocriscv_audio_channel_t;
ocriscv_audio_channel_t *ocriscv_audio_channel_create(uint32_t capacity_frames);
void ocriscv_audio_channel_destroy(ocriscv_audio_channel_t *ch);
void ocriscv_audio_channel_set_stream_active(ocriscv_audio_channel_t *ch, bool playback, bool capture);
bool ocriscv_audio_channel_is_playback_active(const ocriscv_audio_channel_t *ch);
bool ocriscv_audio_channel_is_capture_active(const ocriscv_audio_channel_t *ch);
void ocriscv_audio_channel_close(ocriscv_audio_channel_t *ch);
bool ocriscv_audio_channel_is_closed(const ocriscv_audio_channel_t *ch);
void ocriscv_audio_channel_reset(ocriscv_audio_channel_t *ch);
int ocriscv_audio_channel_write_playback_le(ocriscv_audio_channel_t *ch, const void *pcm, size_t bytes,
                                            uint32_t sample_rate, uint32_t channels);
int ocriscv_audio_channel_write_playback_frames(ocriscv_audio_channel_t *ch, const int16_t *pcm, size_t frames,
                                                 uint32_t sample_rate, uint32_t channels);
size_t ocriscv_audio_channel_read_playback_frames(ocriscv_audio_channel_t *ch, int16_t *dst_stereo, size_t max_frames);
size_t ocriscv_audio_channel_available_playback_frames(const ocriscv_audio_channel_t *ch);
int ocriscv_audio_channel_push_capture_frames(ocriscv_audio_channel_t *ch, const int16_t *pcm, size_t frames, uint32_t channels);
size_t ocriscv_audio_channel_read_capture_frames(ocriscv_audio_channel_t *ch, int16_t *dst, size_t frames,
                                                 uint32_t sample_rate, uint32_t channels);
size_t ocriscv_audio_channel_read_capture_bytes_le(ocriscv_audio_channel_t *ch, void *dst, size_t bytes,
                                                   uint32_t sample_rate, uint32_t channels);
size_t ocriscv_audio_channel_available_capture_frames(const ocriscv_audio_channel_t *ch);
bool ocriscv_audio_channel_make_host(ocriscv_audio_channel_t *ch, ocriscv_audio_host_t *out_host);
void ocriscv_audio_channel_host_bind(ocriscv_audio_channel_t *ch, ocriscv_audio_host_t *host);
int ocriscv_ima_adpcm_encoded_size(int frame_samples_per_ch, int channels);
int ocriscv_ima_adpcm_encode_frame(const int16_t *pcm, int pcm_offset, int frame_samples_per_ch, int channels,
                                   uint8_t *out, int out_cap);
int ocriscv_ima_adpcm_decode_frame(const uint8_t *in, int in_len, int frame_samples_per_ch, int channels,
                                   int16_t *pcm_out, int pcm_capacity);
int ocriscv_ima_adpcm_decode_silence(int16_t *pcm_out, int frame_samples_per_ch, int channels);

/* Pure-C platform control loop (UART16550, PLIC dispatch, CLINT time, SBI/ECALL). */
#define OCRISCV_CONTROL_DEFAULT_UART 0x10000000ULL
#define OCRISCV_CONTROL_DEFAULT_CHUNK 1048576

typedef void (*ocriscv_uart_tx_fn)(void *user, uint8_t ch);

typedef struct ocriscv_control_options {
    uint64_t uart_base;          /* UART16550 base; ignored when enable_uart is false */
    uint64_t plic_base;          /* PLIC base; ignored when enable_plic is false */
    ocriscv_plic_t *external_plic; /* optional caller-owned PLIC */
    int64_t max_steps;
    int32_t chunk_steps;         /* <=0 selects OCRISCV_CONTROL_DEFAULT_CHUNK */
    bool enable_uart;
    bool enable_plic;
    ocriscv_uart_tx_fn uart_tx;
    void *uart_user;
    /* Optional device-backed platform hooks (NULL keeps the standalone fallback). */
    ocriscv_clint_t *external_clint;
    ocriscv_clint_dev_t *external_clint_dev; /* multi-hart CLINT device (optional) */
    ocriscv_uart_t *external_uart;
    ocriscv_syscon_t *external_syscon;
    bool wfi_wait;               /* true: WFI waits/advances for timer/IRQ instead of returning */
    bool live_wallclock;         /* true: drive mtimer from shared host 10 MHz wall clock */
    bool interactive_wait;       /* true: WFI with no pending timer sleeps until host event/IRQ */
} ocriscv_control_options_t;

typedef struct ocriscv_control_result {
    int exit_code;               /* guest-visible exit status (ecall a0 & 0xff, etc.) */
    int64_t steps_executed;
    uint64_t exit_value;         /* raw a0 / ecall value */
    uint64_t trap_cause;
    uint64_t trap_tval;
    uint64_t trap_pc;
    bool max_steps_reached;
    bool unhandled_mmio;
    bool unhandled_trap;
    bool wfi;
    bool reboot;
} ocriscv_control_result_t;

typedef struct ocriscv_control ocriscv_control_t;

ocriscv_control_t *ocriscv_control_create(ocriscv_machine_t *machine,
                                          const ocriscv_control_options_t *options);
void ocriscv_control_destroy(ocriscv_control_t *control);
ocriscv_plic_t *ocriscv_control_plic(const ocriscv_control_t *control);
ocriscv_clint_t *ocriscv_control_clint(ocriscv_control_t *control);
void ocriscv_control_reset(ocriscv_control_t *control, uint64_t entry_pc);
int ocriscv_control_run(ocriscv_control_t *control, ocriscv_control_result_t *out);
/* Host-side asynchronous console/control hooks (thread-safe with a running control_run). */
void ocriscv_control_request_stop(ocriscv_control_t *control);
void ocriscv_control_set_console(ocriscv_control_t *control, ocriscv_uart_t *uart,
                                 ocriscv_virtio_console_t *vcon);
size_t ocriscv_control_inject_input(ocriscv_control_t *control, const void *data, size_t len);
size_t ocriscv_control_pending_input(const ocriscv_control_t *control);

/* GDB Remote Serial Protocol (RSP) Stub & Host Display/Network Frontends */
typedef struct ocriscv_gdb ocriscv_gdb_t;
typedef void (*ocriscv_host_poll_fn)(void *user);
void ocriscv_control_set_gdb(ocriscv_control_t *control, ocriscv_gdb_t *gdb);
void ocriscv_control_set_host_poll(ocriscv_control_t *control, ocriscv_host_poll_fn fn, void *user);

ocriscv_gdb_t *ocriscv_gdb_create(ocriscv_machine_t *machine, ocriscv_control_t *control,
                                  const char *bind_host, uint16_t port, bool freeze_on_start);
void ocriscv_gdb_destroy(ocriscv_gdb_t *g);
uint16_t ocriscv_gdb_port(const ocriscv_gdb_t *g);
bool ocriscv_gdb_needs_step_hook(const ocriscv_gdb_t *g);
int32_t ocriscv_gdb_adjust_slice_budget(ocriscv_gdb_t *g, uint32_t hart, int32_t chunk);
void ocriscv_gdb_after_slice(ocriscv_gdb_t *g, uint32_t hart, int64_t steps_executed);

/* Pure-C11 RFB 3.8 / VNC Server & Zero-Build-Dep Dynamic dlopen SDL2 Frontend */
typedef struct ocriscv_vnc_server ocriscv_vnc_server_t;
typedef struct ocriscv_sdl_frontend ocriscv_sdl_frontend_t;
bool ocriscv_vnc_parse_spec(const char *spec, char *out_host, size_t host_cap, uint16_t *out_port);
ocriscv_vnc_server_t *ocriscv_vnc_server_create(const char *bind_host, uint16_t port,
                                                ocriscv_framebuffer_t *fb,
                                                ocriscv_virtio_gpu_t *vgpu,
                                                ocriscv_virtio_input_t *kbd,
                                                ocriscv_virtio_input_t *ptr);
void ocriscv_vnc_server_destroy(ocriscv_vnc_server_t *s);
uint16_t ocriscv_vnc_server_port(const ocriscv_vnc_server_t *s);
void ocriscv_vnc_server_poll(ocriscv_vnc_server_t *s);

ocriscv_sdl_frontend_t *ocriscv_sdl_frontend_create(ocriscv_control_t *control,
                                                    ocriscv_framebuffer_t *fb,
                                                    ocriscv_virtio_gpu_t *vgpu,
                                                    ocriscv_virtio_input_t *kbd,
                                                    ocriscv_virtio_input_t *ptr,
                                                    const char *title);
void ocriscv_sdl_frontend_destroy(ocriscv_sdl_frontend_t *ui);
void ocriscv_sdl_frontend_poll(ocriscv_sdl_frontend_t *ui);
bool ocriscv_sdl_frontend_write_audio(ocriscv_sdl_frontend_t *ui, const void *pcm_s16le, size_t bytes);

/* Lifecycle */
ocriscv_machine_t *ocriscv_create(uint64_t ram_base, uint64_t ram_size, uint32_t num_harts);
void ocriscv_destroy(ocriscv_machine_t *machine);
uint32_t ocriscv_num_harts(const ocriscv_machine_t *machine);
void ocriscv_reset(ocriscv_machine_t *machine, uint32_t hart, uint64_t entry_pc);

/* Sparse physical RAM access */
bool ocriscv_ram_read(const ocriscv_machine_t *machine, uint64_t phys_addr, void *dst, size_t len);
bool ocriscv_ram_write(ocriscv_machine_t *machine, uint64_t phys_addr, const void *src, size_t len);
bool ocriscv_ram_zero(ocriscv_machine_t *machine, uint64_t phys_addr, size_t len);
uint64_t ocriscv_ram_base(const ocriscv_machine_t *machine);
uint64_t ocriscv_ram_size(const ocriscv_machine_t *machine);
void ocriscv_ram_clear(ocriscv_machine_t *machine);

/* Per-hart architectural state helpers */
uint64_t ocriscv_get_reg(const ocriscv_machine_t *machine, uint32_t hart, uint32_t index);
void ocriscv_set_reg(ocriscv_machine_t *machine, uint32_t hart, uint32_t index, uint64_t value);
uint64_t ocriscv_get_pc(const ocriscv_machine_t *machine, uint32_t hart);
void ocriscv_set_pc(ocriscv_machine_t *machine, uint32_t hart, uint64_t pc);
void ocriscv_set_privilege(ocriscv_machine_t *machine, uint32_t hart, int privilege);

/* JIT control */
void ocriscv_set_jit_enabled(ocriscv_machine_t *machine, bool enabled);
bool ocriscv_is_jit_active(const ocriscv_machine_t *machine, uint32_t hart);
int32_t ocriscv_jit_compiled_blocks(const ocriscv_machine_t *machine, uint32_t hart);
uint64_t ocriscv_jit_exec_steps(const ocriscv_machine_t *machine, uint32_t hart);

/* Execution and MMIO handoff */
int ocriscv_run_slice(ocriscv_machine_t *machine, uint32_t hart, int32_t max_steps,
                      const ocriscv_clint_t *clint, ocriscv_slice_result_t *out);
/* Complete a pending MMIO exit; returns true only if a fault became an unhandled trap. */
bool ocriscv_complete_mmio(ocriscv_machine_t *machine, uint32_t hart, uint64_t read_value,
                           bool fault, uint64_t fault_cause, uint64_t fault_tval);
void ocriscv_advance_pc_after_ecall(ocriscv_machine_t *machine, uint32_t hart);
void ocriscv_set_mip(ocriscv_machine_t *machine, uint32_t hart, uint64_t mip);
void ocriscv_update_mip_bits(ocriscv_machine_t *machine, uint32_t hart,
                             uint64_t set_bits, uint64_t clear_bits);
uint64_t ocriscv_get_mip(const ocriscv_machine_t *machine, uint32_t hart);
void ocriscv_set_host_sbi_enabled(ocriscv_machine_t *machine, bool enabled);
void ocriscv_set_sbi_identity(ocriscv_machine_t *machine, uint64_t impl_id, uint64_t impl_version);
uint64_t ocriscv_get_sbi_impl_id(const ocriscv_machine_t *machine);
void ocriscv_sbi_stats(const ocriscv_machine_t *machine, uint32_t hart,
                       uint64_t *out_fastpath_calls, uint64_t *out_slowpath_calls);
void ocriscv_flush_tlb(ocriscv_machine_t *machine, uint32_t hart);
void ocriscv_flush_jit(ocriscv_machine_t *machine, uint32_t hart);
/* Thread-safe remote TLB/JIT fence queue for MTTCG control/device code. */
uint64_t ocriscv_enqueue_rfence(ocriscv_machine_t *machine, uint32_t hart, uint32_t mask,
                                uint64_t va, uint64_t size);
uint64_t ocriscv_rfence_ack_seq(const ocriscv_machine_t *machine, uint32_t hart);
bool ocriscv_poll_hart_async(ocriscv_machine_t *machine, uint32_t hart);
/* Shared 10 MHz wall-clock mtimer anchor (for MTTCG / interactive real-time time). */
void ocriscv_set_live_wallclock(ocriscv_machine_t *machine, uint64_t anchor_mtime, bool enabled);
bool ocriscv_get_live_mtime(const ocriscv_machine_t *machine, uint64_t *out_mtime);
void ocriscv_set_hart_state(ocriscv_machine_t *machine, uint32_t hart, int state);
int ocriscv_get_hart_state(const ocriscv_machine_t *machine, uint32_t hart);
/* Reset a hart into Supervisor mode with Host SBI enabled and a0=0, a1=dtb_pa. */
void ocriscv_boot_supervisor(ocriscv_machine_t *machine, uint32_t hart, uint64_t entry_pc,
                             uint64_t dtb_pa);

#ifndef OCRISCV_ISA_TYPES_DEFINED
#define OCRISCV_ISA_TYPES_DEFINED

/* Configurable RISC-V ISA extension bitmask (ocriscv_isa_config_t::ext_mask) */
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

/* Privilege mode flags (ocriscv_isa_config_t::priv_mask) */
#define OCRISCV_PRIV_M   (1U << 0)
#define OCRISCV_PRIV_S   (1U << 1)
#define OCRISCV_PRIV_U   (1U << 2)
#define OCRISCV_PRIV_MSU (OCRISCV_PRIV_M | OCRISCV_PRIV_S | OCRISCV_PRIV_U)

/* Virtual-memory translation modes (ocriscv_isa_config_t::mmu_modes) */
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

typedef struct ocriscv_machine ocriscv_machine_t;
typedef bool (*ocriscv_custom_insn_fn)(ocriscv_machine_t *machine, uint32_t hart,
                                       uint32_t insn, void *user, uint64_t *io_next_pc);
typedef bool (*ocriscv_custom_csr_read_fn)(ocriscv_machine_t *machine, uint32_t hart,
                                           uint32_t csr, int priv, void *user, uint64_t *out_value);
typedef bool (*ocriscv_custom_csr_write_fn)(ocriscv_machine_t *machine, uint32_t hart,
                                            uint32_t csr, int priv, uint64_t value, void *user);

#endif /* OCRISCV_ISA_TYPES_DEFINED */

/* --- Configurable ISA Extensions, CPU Core Profiles & Custom Instructions/CSRs --- */
size_t ocriscv_cpu_profile_count(void);
const ocriscv_cpu_profile_t *ocriscv_cpu_profile_at(size_t index);
const ocriscv_cpu_profile_t *ocriscv_find_cpu_profile(const char *name);
bool ocriscv_register_cpu_profile(const ocriscv_cpu_profile_t *profile);
bool ocriscv_parse_isa_string(const char *isa_str, ocriscv_isa_config_t *io_cfg);
size_t ocriscv_format_isa_string(const ocriscv_isa_config_t *cfg, char *buf, size_t cap);
const char *ocriscv_format_mmu_type(uint32_t mmu_modes);

bool ocriscv_set_hart_isa(ocriscv_machine_t *machine, uint32_t hart, const ocriscv_isa_config_t *cfg);
bool ocriscv_get_hart_isa(const ocriscv_machine_t *machine, uint32_t hart, ocriscv_isa_config_t *out_cfg);
bool ocriscv_set_hart_profile(ocriscv_machine_t *machine, uint32_t hart, const char *profile_or_isa);
bool ocriscv_set_cpu_profile(ocriscv_machine_t *machine, const char *profile_or_isa);
bool ocriscv_is_hart_isa_customized(const ocriscv_machine_t *machine, uint32_t hart);

/* Custom opcode slots: 0 -> custom-0 (0x0B), 1 -> custom-1 (0x2B), 2 -> custom-2 (0x5B), 3 -> custom-3 (0x7B) */
bool ocriscv_register_custom_insn(ocriscv_machine_t *machine, uint32_t custom_slot,
                                  ocriscv_custom_insn_fn fn, void *user);
bool ocriscv_register_custom_csr(ocriscv_machine_t *machine,
                                 ocriscv_custom_csr_read_fn read_fn,
                                 ocriscv_custom_csr_write_fn write_fn,
                                 void *user);
uint64_t ocriscv_read_csr_debug(const ocriscv_machine_t *machine, uint32_t hart, uint32_t csr);
bool ocriscv_write_csr_debug(ocriscv_machine_t *machine, uint32_t hart, uint32_t csr, uint64_t value);
uint64_t ocriscv_get_freg(const ocriscv_machine_t *machine, uint32_t hart, uint32_t index);
void ocriscv_set_freg(ocriscv_machine_t *machine, uint32_t hart, uint32_t index, uint64_t value);
int ocriscv_get_privilege(const ocriscv_machine_t *machine, uint32_t hart);
bool ocriscv_debug_translate_va(const ocriscv_machine_t *machine, uint32_t hart,
                                uint64_t va, uint64_t *out_pa);
bool ocriscv_debug_mem_read(const ocriscv_machine_t *machine, uint32_t hart,
                            uint64_t addr, void *dst, size_t len);
bool ocriscv_debug_mem_write(ocriscv_machine_t *machine, uint32_t hart,
                             uint64_t addr, const void *src, size_t len);

/* --- Multi-Slot Physical Memory Regions (SRAM / BootROM alongside Primary DDR) --- */
#define OCRISCV_MAX_AUX_MEM_REGIONS 4U

bool ocriscv_machine_add_memory_region(ocriscv_machine_t *machine, uint64_t base, uint64_t size,
                                       bool read_only, const char *name);
size_t ocriscv_machine_memory_region_count(const ocriscv_machine_t *machine);
bool ocriscv_machine_memory_region_at(const ocriscv_machine_t *machine, size_t index,
                                      uint64_t *out_base, uint64_t *out_size,
                                      bool *out_read_only, const char **out_name);

/* --- Declarative Board Topologies (--machine presets) --- */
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

size_t ocriscv_board_count(void);
const ocriscv_board_desc_t *ocriscv_board_at(size_t index);
const ocriscv_board_desc_t *ocriscv_board_find(const char *name);
bool ocriscv_register_board(const ocriscv_board_desc_t *board);
bool ocriscv_board_apply_machine(const ocriscv_board_desc_t *board,
                                 ocriscv_machine_t *machine,
                                 const char *cpu_override);
bool ocriscv_board_apply_devices(const ocriscv_board_desc_t *board,
                                 ocriscv_machine_t *machine,
                                 ocriscv_plic_t *plic);

/* --- Zero-Recompile Extensibility: `compatible` Drivers, `.board` Manifests, Reverse `.dtb` & Plugins --- */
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

bool ocriscv_register_driver(const char *compatible, ocriscv_driver_probe_fn probe, void *driver_user);
bool ocriscv_probe_compatible_device(const ocriscv_driver_probe_ctx_t *ctx);
bool ocriscv_probe_device_spec_string(ocriscv_machine_t *machine, ocriscv_plic_t *plic, const char *spec);
size_t ocriscv_driver_count(void);
const char *ocriscv_driver_compatible_at(size_t index);

bool ocriscv_fdt_prop_find(const ocriscv_driver_probe_ctx_t *ctx, const char *name,
                           const uint8_t **out_data, size_t *out_len);
bool ocriscv_fdt_prop_read_u32(const ocriscv_driver_probe_ctx_t *ctx, const char *name, uint32_t *out_val);
bool ocriscv_fdt_prop_read_u64(const ocriscv_driver_probe_ctx_t *ctx, const char *name, uint64_t *out_val);
const char *ocriscv_fdt_prop_read_string(const ocriscv_driver_probe_ctx_t *ctx, const char *name);

bool ocriscv_load_board_manifest(const char *manifest_text, const char **out_board_name);
bool ocriscv_load_board_file(const char *path, const char **out_board_name);
size_t ocriscv_load_board_dir(const char *dir_path);
void ocriscv_discover_default_boards(void);

typedef struct ocriscv_dtb_board_info {
    char model[128];
    char bootargs[512];
    uint64_t ram_base;
    uint64_t ram_size;
    uint64_t reset_vector;
    uint64_t uart_base;
    uint32_t num_harts;
    uint32_t features;
    char hart_isa[OCRISCV_BOARD_MAX_HART_PROFILES][128];
    uint32_t aux_mem_count;
    char aux_mem_names[OCRISCV_BOARD_MAX_MEM_REGIONS][64];
    ocriscv_mem_region_desc_t aux_mem[OCRISCV_BOARD_MAX_MEM_REGIONS];
} ocriscv_dtb_board_info_t;

bool ocriscv_fdt_inspect_dtb(const void *dtb, size_t dtb_len, ocriscv_dtb_board_info_t *out_info);
bool ocriscv_machine_apply_dtb_topology(ocriscv_machine_t *machine,
                                        const ocriscv_dtb_board_info_t *info,
                                        const char *cpu_override);
bool ocriscv_machine_apply_dtb_devices(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                       const void *dtb, size_t dtb_len, size_t *out_probed_count);
ocriscv_machine_t *ocriscv_create_from_dtb(const void *dtb, size_t dtb_len,
                                           ocriscv_plic_t **out_plic,
                                           const char *cpu_override);

bool ocriscv_register_machine_init(ocriscv_machine_init_fn fn, void *user);
bool ocriscv_notify_machine_init(ocriscv_machine_t *machine, ocriscv_plic_t *plic);
bool ocriscv_plugin_load(const char *path, const char *plugin_args);
size_t ocriscv_plugin_load_dir(const char *dir_path);
size_t ocriscv_plugin_count(void);

/* --- Pluggable JIT Optimization Passes, Loop Idioms & Dynamic Host Backends --- */
#ifndef OCRISCV_JIT_EXT_TYPES_DEFINED
#define OCRISCV_JIT_EXT_TYPES_DEFINED

#define OCRISCV_JIT_IR_MAX_INSNS 256U

/* Decoded instruction classification (`ocriscv_jit_insn_t::ikind`) */
#define OCRISCV_IKIND_INLINE     0U
#define OCRISCV_IKIND_FP_MID     1U
#define OCRISCV_IKIND_SYS_HELPER 2U
#define OCRISCV_IKIND_ILLEGAL    3U
#define OCRISCV_IKIND_VEC_MID    4U

/* Rewritable IR slot lifecycle state (`ocriscv_jit_opt_plan_t::state[i]`) */
#define OCRISCV_JIT_IR_NORMAL       0U /* Unclaimed scalar instruction */
#define OCRISCV_JIT_IR_DEAD_SKIP    1U /* Dead intermediate elided by a Super-Op */
#define OCRISCV_JIT_IR_LIVE_TEMP    2U /* Live intermediate evaluated normally, locked from deletion */
#define OCRISCV_JIT_IR_SUPEROP_HEAD 3U /* Fused Super-Op head carrying `plan->sop[i]` */

/* Target-independent Super-Op opcodes (`ocriscv_jit_superop_t::kind`) */
#define OCRISCV_JIT_SOP_NONE           0U
#define OCRISCV_JIT_SOP_ROR            1U /* dst = ror{64,32}(src0, imm0); flags bit0 = is_w */
#define OCRISCV_JIT_SOP_NOT_LOGIC      2U /* dst = src1 {^,|,&} ~src0; imm0 = f3 (4=XNOR,6=ORN,7=ANDN) */
#define OCRISCV_JIT_SOP_SCALED_ADDR_UW 3U /* dst = src0(base) + (zext32(src1(idx)) << imm0(shift)) */
#define OCRISCV_JIT_SOP_BITFIELD_EXT   4U /* dst = (src0 >> imm0) & ((1<<imm1)-1); flags bit0 = is_w */
#define OCRISCV_JIT_SOP_WIDTH_EXT      5U /* dst = {s,z}ext(src0, imm0(width)); flags bit0 = is_arith */
#define OCRISCV_JIT_SOP_INT_MADD       6U /* dst = src2(acc) + src0(a) * src1(b); flags bit0 = is_w */
#define OCRISCV_JIT_SOP_ALU_IMM32      7U /* dst = src0 {+,^,|,&} simm32; imm0 = f3(0/4/6/7), flags bit0 = is_w */

/* Single-pass Pass-1 TB trait bitmask (`tb_traits` / `req_tb_traits`) */
#define OCRISCV_JIT_TRAIT_LAZY_S32   (1ULL << 0)
#define OCRISCV_JIT_TRAIT_WORD_PROD  (1ULL << 1)
#define OCRISCV_JIT_TRAIT_IMM_SHIFT1 (1ULL << 2)
#define OCRISCV_JIT_TRAIT_IMM_SHIFT2 (1ULL << 3)
#define OCRISCV_JIT_TRAIT_NOT_IMM    (1ULL << 4)
#define OCRISCV_JIT_TRAIT_MUL        (1ULL << 5)
#define OCRISCV_JIT_TRAIT_MULTI_LOAD (1ULL << 6)
#define OCRISCV_JIT_TRAIT_ALU_IMM2   (1ULL << 7)
#define OCRISCV_JIT_TRAIT_SELF_LOOP  (1ULL << 8)
#define OCRISCV_JIT_TRAIT_LEN_GE_2   (1ULL << 9)
#define OCRISCV_JIT_TRAIT_LEN_GE_3   (1ULL << 10)
#define OCRISCV_JIT_TRAIT_CUSTOM_OP  (1ULL << 11)

/* Target backend lowering capability bitmask (`caps->cap_mask` / `req_target_caps`) */
#define OCRISCV_JIT_CAP_ROR          (1ULL << 0)
#define OCRISCV_JIT_CAP_NOT_COMBINE  (1ULL << 1)
#define OCRISCV_JIT_CAP_ADDR_ZEXT    (1ULL << 2)
#define OCRISCV_JIT_CAP_BITFIELD_EXT (1ULL << 3)
#define OCRISCV_JIT_CAP_WIDTH_EXT    (1ULL << 4)
#define OCRISCV_JIT_CAP_INT_MADD     (1ULL << 5)
#define OCRISCV_JIT_CAP_LOAD_BURST   (1ULL << 6)
#define OCRISCV_JIT_CAP_ALU_IMM32    (1ULL << 7)

/* Host CPU hardware capability flags (`arena->host_caps` / `idiom->req_host_caps`) */
#define OCRISCV_HOST_CAP_BMI2        (1ULL << 0)
#define OCRISCV_HOST_CAP_AVX         (1ULL << 1)
#define OCRISCV_HOST_CAP_FMA3        (1ULL << 2)
#define OCRISCV_HOST_CAP_SHA2        (1ULL << 3)
#define OCRISCV_HOST_CAP_POPCNT      (1ULL << 4)
#define OCRISCV_HOST_CAP_LZCNT       (1ULL << 5)
#define OCRISCV_HOST_CAP_TZCNT       (1ULL << 6)
#define OCRISCV_HOST_CAP_SIMD128     (1ULL << 7)

typedef struct ocriscv_jit_insn {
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
} ocriscv_jit_insn_t;

typedef struct ocriscv_jit_superop {
    uint8_t kind;
    uint8_t dst;
    uint8_t src0;
    uint8_t src1;
    uint8_t src2;
    uint8_t imm0;
    uint8_t imm1;
    uint8_t flags;
    int32_t simm32;
} ocriscv_jit_superop_t;

typedef struct ocriscv_jit_load_burst {
    uint8_t  len;      /* >= 2 at burst head, 0 otherwise */
    uint8_t  member;   /* 1 for non-head members covered by an earlier burst head */
    uint8_t  base;     /* shared rs1 (1..31) */
    int16_t  min_off;  /* minimum byte offset from base */
    uint16_t span;     /* (max_last - min_off + 1), in 1..4096 */
} ocriscv_jit_load_burst_t;

typedef struct ocriscv_jit_target_caps {
    uint64_t cap_mask;            /* OCRISCV_JIT_CAP_* bitmask */
    uint64_t ext_zero_mask;       /* bit w (1..63): single-insn zero-extract of low w bits */
    uint64_t ext_sign_mask;       /* bit w (1..63): single-insn sign-extract of low w bits */
    uint8_t  not_combine_mask;    /* bit f3 (4=XNOR, 6=ORN, 7=ANDN) */
    uint8_t  max_addr_zext_shift; /* max k for base + (zext32(idx) << k) */
} ocriscv_jit_target_caps_t;

typedef struct ocriscv_jit_opt_plan {
    uint32_t                 s32_before[OCRISCV_JIT_IR_MAX_INSNS];
    uint8_t                  omit_ext[OCRISCV_JIT_IR_MAX_INSNS];
    uint8_t                  state[OCRISCV_JIT_IR_MAX_INSNS];
    ocriscv_jit_superop_t    sop[OCRISCV_JIT_IR_MAX_INSNS];
    ocriscv_jit_load_burst_t burst[OCRISCV_JIT_IR_MAX_INSNS];
    uint32_t                 load_clobber_mask;
    uint64_t                 tb_traits;
    bool                     has_s32;
    bool                     has_omit_ext;
    bool                     has_state;
    bool                     has_any_superop;
    bool                     has_burst;
} ocriscv_jit_opt_plan_t;

typedef struct ocriscv_jit_opt_ctx {
    const ocriscv_jit_insn_t        *insns;
    uint32_t                         count;
    uint64_t                         tb_traits;
    const ocriscv_jit_target_caps_t *caps;
    bool                             lazy_s32;
    ocriscv_jit_opt_plan_t          *plan;
} ocriscv_jit_opt_ctx_t;

typedef uint32_t (*ocriscv_jit_opt_pass_fn)(ocriscv_jit_opt_ctx_t *ctx, void *user);

typedef struct ocriscv_jit_opt_pass {
    const char             *name;
    const char             *description;
    uint32_t                phase_order;     /* 100=dataflow, 200=ALU superops, 300=memory */
    uint64_t                req_tb_traits;   /* OCRISCV_JIT_TRAIT_* fast bitmask filter */
    uint64_t                req_target_caps; /* OCRISCV_JIT_CAP_* backend requirement */
    ocriscv_jit_opt_pass_fn run;
    void                   *user;
} ocriscv_jit_opt_pass_t;

/* Pluggable TB Loop / Macro-Idiom Native Accelerator */
typedef bool (*ocriscv_jit_idiom_match_fn)(void *cpu_ctx,
                                           const ocriscv_jit_insn_t *insns,
                                           uint32_t count,
                                           bool is_self_loop,
                                           uint32_t tb_flags,
                                           uint64_t start_pc,
                                           void *user,
                                           uint64_t *out_exit_pc,
                                           uint64_t *out_meta);

typedef int64_t (*ocriscv_jit_idiom_exec_fn)(void *cpu_ctx, uint64_t budget, uint64_t meta);

typedef struct ocriscv_jit_idiom {
    const char                *name;
    const char                *description;
    uint64_t                   req_host_caps;
    bool                       loop_only;
    bool                       forbid_smp;
    bool                       is_4arg_pc;
    ocriscv_jit_idiom_match_fn match;
    ocriscv_jit_idiom_exec_fn  exec;
    uintptr_t                  raw_fn_addr;
    void                      *user;
} ocriscv_jit_idiom_t;

typedef struct ocriscv_jit_idiom_match {
    uintptr_t fn_addr;
    uint64_t  exit_pc;
    uint64_t  meta;
    bool      is_4arg_pc;
} ocriscv_jit_idiom_match_t;

/* Pass-1 Frontend summary passed uniformly to all static & dynamic JIT backends */
typedef struct ocriscv_jit_tb_front {
    const ocriscv_jit_insn_t *insns;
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
} ocriscv_jit_tb_front_t;

/* Dynamic Host JIT Backend Code Arena & Frozen Core ABI Descriptor */
typedef struct ocriscv_jit_code_arena {
    void    *jit_handle; /* opaque rv64_jit_state_t* passed to os_publish_code */
    uint8_t *exec_base;  /* executable RX mapping base */
    uint8_t *write_base; /* writable RW alias base (equals exec_base when single-mapped) */
    uint32_t alloc_size;
    uint32_t main_cap;
    bool     is_smp;
    uint64_t host_caps;
} ocriscv_jit_code_arena_t;

typedef int64_t (*ocriscv_jit_enter_fn)(void *cpu_ctx, int64_t budget, void *tb_exec_entry);

typedef struct ocriscv_jit_core_abi {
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
    void (*run_opt_passes)(const ocriscv_jit_insn_t *insns, uint32_t count,
                           const ocriscv_jit_target_caps_t *caps,
                           bool lazy_s32, bool tier0,
                           uint64_t precomputed_traits, uint32_t precomputed_clobber,
                           bool traits_valid, ocriscv_jit_opt_plan_t *out_plan);
    bool (*match_idiom)(void *cpu_ctx, const ocriscv_jit_insn_t *insns, uint32_t count,
                        bool is_self_loop, uint32_t tb_flags, uint64_t start_pc,
                        uint64_t host_caps, bool is_smp,
                        ocriscv_jit_idiom_match_t *out_match);
    void (*os_publish_code)(void *jit_handle, uint32_t from_off, uint32_t to_off);
    int  (*step_guest_insn)(void *cpu_ctx, uint32_t insn, uint64_t pc, uint8_t len);
} ocriscv_jit_core_abi_t;

typedef struct ocriscv_jit_backend {
    const char *name;
    const char *host_arch;
    const char *description;
    uint16_t    max_tb_insns;
    uint16_t    retry_insns;
    uint32_t    max_tb_bytes;
    bool        supports_tier0;
    bool        allow_tail_self_loop;
    uint8_t     tier0_entry_patch_disp;

    bool (*init_hart)(const ocriscv_jit_code_arena_t *arena,
                      const ocriscv_jit_core_abi_t *core_abi,
                      void *backend_user,
                      uint32_t *out_trampoline_end,
                      ocriscv_jit_enter_fn *out_enter_fn,
                      void **out_hart_priv);

    void (*destroy_hart)(void *hart_priv, void *backend_user);

    uint32_t (*compile_tb)(const ocriscv_jit_code_arena_t *arena,
                           void *hart_priv,
                           void *cpu_ctx,
                           const ocriscv_jit_tb_front_t *front,
                           uint32_t tb_start_off,
                           uint32_t tb_buf_cap,
                           bool is_tier0,
                           void *backend_user);

    void (*patch_chain)(const ocriscv_jit_code_arena_t *arena,
                        void *hart_priv,
                        uint32_t patch_off,
                        uint32_t target_off,
                        void *backend_user);

    void (*patch_cross_l1_fallback)(const ocriscv_jit_code_arena_t *arena,
                                    void *hart_priv,
                                    uint32_t pending_patch_off,
                                    void *backend_user);

    void *backend_user;
} ocriscv_jit_backend_t;

#endif /* OCRISCV_JIT_EXT_TYPES_DEFINED */

bool ocriscv_register_jit_opt_pass(const ocriscv_jit_opt_pass_t *pass);
size_t ocriscv_jit_opt_pass_count(void);
const ocriscv_jit_opt_pass_t *ocriscv_jit_opt_pass_at(size_t index);
bool ocriscv_jit_opt_pass_is_enabled(size_t index);
bool ocriscv_jit_opt_pass_set_enabled(const char *name, bool enabled);
bool ocriscv_jit_opt_pass_set_only_csv(const char *csv_names);
void ocriscv_jit_opt_pass_stats(size_t index, uint64_t *out_invocations, uint64_t *out_hits);
void ocriscv_jit_opt_pass_reset_stats(void);

bool ocriscv_register_jit_idiom(const ocriscv_jit_idiom_t *idiom);
size_t ocriscv_jit_idiom_count(void);
const ocriscv_jit_idiom_t *ocriscv_jit_idiom_at(size_t index);
bool ocriscv_jit_idiom_is_enabled(size_t index);
bool ocriscv_jit_idiom_set_enabled(const char *name, bool enabled);
uint64_t ocriscv_jit_idiom_matches(size_t index);
void ocriscv_jit_idiom_reset_stats(void);

bool ocriscv_register_jit_backend(const ocriscv_jit_backend_t *backend);
size_t ocriscv_jit_backend_count(void);
const ocriscv_jit_backend_t *ocriscv_jit_backend_at(size_t index);
const ocriscv_jit_backend_t *ocriscv_jit_active_backend(void);
bool ocriscv_select_jit_backend(const char *name_or_plugin_path);

uint64_t *ocriscv_jit_cpu_regs(void *cpu_ctx);
uint8_t *ocriscv_jit_cpu_translate_ram(void *cpu_ctx, uint64_t guest_va,
                                       bool is_write, uint32_t *out_page_rem);

#ifndef OCRISCV_SBI_EXT_TYPES_DEFINED
#define OCRISCV_SBI_EXT_TYPES_DEFINED

/* Pluggable Custom / Vendor / Firmware RISC-V SBI v3.0 Extension Descriptor */
typedef uint64_t (*ocriscv_sbi_ext_probe_fn)(ocriscv_machine_t *machine, uint32_t eid, void *user);
typedef int64_t  (*ocriscv_sbi_ext_handle_fn)(ocriscv_machine_t *machine, uint32_t hart,
                                              uint32_t eid, uint32_t fid,
                                              const uint64_t args[6],
                                              uint64_t *out_value, void *user);

typedef struct ocriscv_sbi_ext {
    const char               *name;
    uint32_t                  eid_start;
    uint32_t                  eid_end;
    ocriscv_sbi_ext_probe_fn  probe;  /* Optional: NULL returns 1 in BASE probe_extension */
    ocriscv_sbi_ext_handle_fn handle; /* Required: returns 0 (SBI_SUCCESS) or negative SBI_ERR_* */
    void                     *user;
} ocriscv_sbi_ext_t;

#endif /* OCRISCV_SBI_EXT_TYPES_DEFINED */

bool ocriscv_register_sbi_extension(const ocriscv_sbi_ext_t *ext);
size_t ocriscv_sbi_extension_count(void);
const ocriscv_sbi_ext_t *ocriscv_sbi_extension_at(size_t index);

/* --- Pure-C VM snapshot export/import (OCRSNAP1 container, version 2) --- */
typedef bool (*ocriscv_snapshot_save_fn)(void *user, uint8_t **out_data, size_t *out_len);
typedef bool (*ocriscv_snapshot_load_fn)(void *user, const uint8_t *data, size_t len);
/* Register a named device-state codec stored in every OCRSNAP1 v2 snapshot. */
bool ocriscv_snapshot_register(ocriscv_machine_t *machine, const char *name, void *user,
                               ocriscv_snapshot_save_fn save, ocriscv_snapshot_load_fn load);
bool ocriscv_snapshot_unregister(ocriscv_machine_t *machine, const char *name);
bool ocriscv_snapshot_register_platform_devices(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                                ocriscv_uart_t *uart, ocriscv_clint_dev_t *clint,
                                                ocriscv_rtc_t *rtc, ocriscv_bochs_display_t *bochs,
                                                ocriscv_framebuffer_t *fb);
uint8_t *ocriscv_snapshot_export(ocriscv_machine_t *machine, size_t *out_len);
bool ocriscv_snapshot_import(ocriscv_machine_t *machine, const uint8_t *data, size_t len);
bool ocriscv_snapshot_save_file(ocriscv_machine_t *machine, const char *path);
bool ocriscv_snapshot_load_file(ocriscv_machine_t *machine, const char *path);

#ifdef __cplusplus
}
#endif

#endif /* OCRISCV_H */
