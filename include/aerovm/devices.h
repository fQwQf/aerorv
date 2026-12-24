#ifndef AEROVM_DEVICES_H
#define AEROVM_DEVICES_H

#include "aerovm/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct aerovm_fdt_writer aerovm_fdt_writer_t;

typedef struct aerovm_plic aerovm_plic_t;
typedef struct aerovm_machine aerovm_machine_t;

aerovm_plic_t *aerovm_plic_create(int num_harts);
void aerovm_plic_bind_machine(aerovm_plic_t *plic, aerovm_machine_t *machine);
void aerovm_plic_destroy(aerovm_plic_t *plic);
int aerovm_plic_num_harts(const aerovm_plic_t *plic);
int aerovm_plic_num_contexts(const aerovm_plic_t *plic);
uint64_t aerovm_plic_state_version(const aerovm_plic_t *plic);
void aerovm_plic_note_attach(aerovm_plic_t *plic);
void aerovm_plic_set_irq_level(aerovm_plic_t *plic, int irq, bool high);
bool aerovm_plic_is_irq_pending(const aerovm_plic_t *plic, int irq);
bool aerovm_plic_irq_level(const aerovm_plic_t *plic, int irq);
bool aerovm_plic_has_pending_for_context(const aerovm_plic_t *plic, int ctx);
uint64_t aerovm_plic_pending_mip_bits(const aerovm_plic_t *plic, int hart);
uint64_t aerovm_plic_last_mip_bits(const aerovm_plic_t *plic, int hart);
void aerovm_plic_set_last_mip_bits(aerovm_plic_t *plic, int hart, uint64_t bits);
uint32_t aerovm_plic_read8(aerovm_plic_t *plic, uint64_t offset);
uint32_t aerovm_plic_read16(aerovm_plic_t *plic, uint64_t offset);
uint32_t aerovm_plic_read32(aerovm_plic_t *plic, uint64_t offset);
uint64_t aerovm_plic_read64(aerovm_plic_t *plic, uint64_t offset);
void aerovm_plic_write8(aerovm_plic_t *plic, uint64_t offset, uint32_t value);
void aerovm_plic_write16(aerovm_plic_t *plic, uint64_t offset, uint32_t value);
void aerovm_plic_write32(aerovm_plic_t *plic, uint64_t offset, uint32_t value);
void aerovm_plic_write64(aerovm_plic_t *plic, uint64_t offset, uint64_t value);
void aerovm_plic_reset(aerovm_plic_t *plic);
void aerovm_plic_export_state(const aerovm_plic_t *plic, uint32_t priorities[64],
                               uint64_t enables[16], uint32_t thresholds[16],
                               uint64_t *levels, uint64_t *pending, uint64_t *claimed);
void aerovm_plic_import_state(aerovm_plic_t *plic, const uint32_t priorities[64],
                               const uint64_t enables[16], const uint32_t thresholds[16],
                               uint64_t levels, uint64_t pending, uint64_t claimed);
void aerovm_plic_export_contexts(const aerovm_plic_t *plic, uint32_t priorities[64],
                                  uint64_t *enables, uint32_t *thresholds, size_t max_contexts,
                                  uint64_t *levels, uint64_t *pending, uint64_t *claimed);
void aerovm_plic_import_contexts(aerovm_plic_t *plic, const uint32_t priorities[64],
                                  const uint64_t *enables, const uint32_t *thresholds, size_t max_contexts,
                                  uint64_t levels, uint64_t pending, uint64_t claimed);

/* Loongson LIOINTC 32-source local I/O interrupt controller & LA64 low-RAM-safe SoC MMIO map */
#define AEROVM_LIOINTC_BASE_ADDR     0x1FE01400ULL
#define AEROVM_LIOINTC_SIZE          0x00000080ULL
#define AEROVM_LA64_SYSCON_BASE_ADDR 0x100E0000ULL
#define AEROVM_LA64_RTC_BASE_ADDR    0x10101000ULL
typedef struct aerovm_liointc aerovm_liointc_t;

/* ============================================================================
 * Pure-C platform device model / machine bus API
 *
 * All guest-facing hardware and host-service cores are implemented in C here
 * and exposed through this ABI so both the standalone C client and thin JNI
 * bindings share one authoritative implementation.
 * ========================================================================== */
typedef struct aerovm_machine aerovm_machine_t;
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

bool aerovm_machine_add_device(aerovm_machine_t *machine, aerovm_device_t *device);
bool aerovm_machine_add_owned_device(aerovm_machine_t *machine, aerovm_device_t *device,
                                      void (*destroy_fn)(void *owner), void *owner);
bool aerovm_machine_remove_device(aerovm_machine_t *machine, const aerovm_device_t *device);
void aerovm_machine_reset_devices(aerovm_machine_t *machine);
void aerovm_machine_tick_devices(aerovm_machine_t *machine, uint64_t now_ns);
bool aerovm_machine_mmio_read(aerovm_machine_t *machine, uint64_t phys_addr,
                              uint32_t width, uint64_t *out_value);
bool aerovm_machine_mmio_write(aerovm_machine_t *machine, uint64_t phys_addr,
                               uint32_t width, uint64_t value);
size_t aerovm_machine_device_count(const aerovm_machine_t *machine);
aerovm_device_t *aerovm_machine_device_at(const aerovm_machine_t *machine, size_t index);

/* Generic host-backed MMIO memory/register window (allocates zeroed buffer if host_ptr == NULL). */
typedef struct aerovm_host_region aerovm_host_region_t;
aerovm_host_region_t *aerovm_host_region_create(void *host_ptr, uint64_t phys_base,
                                                  uint64_t size, bool read_only,
                                                  const char *name);
void aerovm_host_region_destroy(aerovm_host_region_t *region);
aerovm_device_t *aerovm_host_region_device(aerovm_host_region_t *region);
void *aerovm_host_region_data(aerovm_host_region_t *region);

/* Canonical plugin peripheral reference: SoC DMA + IEEE-802.3 CRC32 engine (0x10014000, IRQ 22) */
#define AEROVM_SOC_DMA_BASE_ADDR       0x10014000ULL
#define AEROVM_SOC_DMA_SIZE            0x1000ULL
#define AEROVM_SOC_DMA_DEFAULT_IRQ     22
#define AEROVM_SOC_DMA_MAGIC           0x4F43444DU /* "OCDM" */
#define AEROVM_SOC_DMA_REG_MAGIC       0x00U
#define AEROVM_SOC_DMA_REG_VERSION     0x04U
#define AEROVM_SOC_DMA_REG_SRC_LO      0x08U
#define AEROVM_SOC_DMA_REG_SRC_HI      0x0CU
#define AEROVM_SOC_DMA_REG_DST_LO      0x10U
#define AEROVM_SOC_DMA_REG_DST_HI      0x14U
#define AEROVM_SOC_DMA_REG_LEN         0x18U
#define AEROVM_SOC_DMA_REG_FILL        0x1CU
#define AEROVM_SOC_DMA_REG_CTRL        0x20U
#define AEROVM_SOC_DMA_REG_STATUS      0x24U
#define AEROVM_SOC_DMA_REG_CRC_RESULT  0x28U
#define AEROVM_SOC_DMA_REG_XFER_COUNT  0x2CU
#define AEROVM_SOC_DMA_OP_MEMCPY       0U
#define AEROVM_SOC_DMA_OP_MEMSET       1U
#define AEROVM_SOC_DMA_OP_CRC32        2U
#define AEROVM_SOC_DMA_CTRL_START      (1U << 0)
#define AEROVM_SOC_DMA_CTRL_OP(op)     (((uint32_t)(op) & 0x3U) << 1)
#define AEROVM_SOC_DMA_CTRL_IRQ_EN     (1U << 3)
#define AEROVM_SOC_DMA_CTRL_IRQ_ACK    (1U << 4)
#define AEROVM_SOC_DMA_STATUS_DONE     (1U << 0)
#define AEROVM_SOC_DMA_STATUS_ERR      (1U << 1)
#define AEROVM_SOC_DMA_STATUS_IRQ_PENDING (1U << 2)
typedef struct aerovm_soc_dma aerovm_soc_dma_t;
aerovm_soc_dma_t *aerovm_soc_dma_create(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                          int irq, uint64_t base_addr);
void aerovm_soc_dma_destroy(aerovm_soc_dma_t *dma);
aerovm_device_t *aerovm_soc_dma_device(aerovm_soc_dma_t *dma);
uint32_t aerovm_soc_dma_xfer_count(const aerovm_soc_dma_t *dma);
uint32_t aerovm_soc_dma_last_crc32(const aerovm_soc_dma_t *dma);

/* UART16550 (QEMU virt 0x10000000, IRQ 10) */
#define AEROVM_UART_BASE_ADDR 0x10000000ULL
#define AEROVM_UART_SIZE      0x1000ULL
#define AEROVM_UART_IRQ       10
typedef struct aerovm_uart aerovm_uart_t;
typedef void (*aerovm_uart_tx_fn)(void *user, uint8_t ch);
typedef void (*aerovm_uart_query_fn)(void *user);

aerovm_uart_t *aerovm_uart_create(aerovm_plic_t *plic, int irq, uint64_t base_addr);
void aerovm_uart_destroy(aerovm_uart_t *uart);
aerovm_device_t *aerovm_uart_device(aerovm_uart_t *uart);
void aerovm_uart_set_tx_callback(aerovm_uart_t *uart, aerovm_uart_tx_fn fn, void *user);
void aerovm_uart_set_tx_query_callback(aerovm_uart_t *uart, aerovm_uart_query_fn fn, void *user);
void aerovm_uart_set_irq(aerovm_uart_t *uart, aerovm_plic_t *plic, int irq);
bool aerovm_uart_push_rx(aerovm_uart_t *uart, uint32_t byte);
size_t aerovm_uart_push_rx_bytes(aerovm_uart_t *uart, const void *data, size_t len);
int aerovm_uart_poll_rx(aerovm_uart_t *uart);
size_t aerovm_uart_rx_count(const aerovm_uart_t *uart);
size_t aerovm_uart_tx_count(const aerovm_uart_t *uart);
size_t aerovm_uart_available_rx_space(const aerovm_uart_t *uart);
size_t aerovm_uart_drain_tx(aerovm_uart_t *uart, void *dst, size_t cap);
bool aerovm_uart_is_fast_tx_safe(const aerovm_uart_t *uart);
bool aerovm_uart_irq_asserted(const aerovm_uart_t *uart);
uint64_t aerovm_uart_state_version(const aerovm_uart_t *uart);
void aerovm_uart_sbi_putchar(aerovm_uart_t *uart, uint8_t ch);
int aerovm_uart_sbi_getchar(aerovm_uart_t *uart);
typedef struct aerovm_uart_state {
    int ier, lcr, mcr, scr, dll, dlm;
    bool fifo_enabled, tx_irq_pending;
    uint8_t *rx_data; size_t rx_len;
    uint8_t *tx_data; size_t tx_len;
} aerovm_uart_state_t;
bool aerovm_uart_is_rx_irq_enabled(const aerovm_uart_t *uart);
bool aerovm_uart_host_write(aerovm_uart_t *uart, const void *data, size_t len);
bool aerovm_uart_take_query_event(aerovm_uart_t *uart);
bool aerovm_uart_export_state(const aerovm_uart_t *uart, aerovm_uart_state_t *out);
void aerovm_uart_state_free(aerovm_uart_state_t *state);
bool aerovm_uart_import_state(aerovm_uart_t *uart, const aerovm_uart_state_t *state);

/* SiFive test / Syscon finisher (0x100000) */
#define AEROVM_SYSCON_BASE_ADDR 0x00100000ULL
#define AEROVM_SYSCON_SIZE      0x1000ULL
#define AEROVM_SYSCON_ACTION_NONE     0
#define AEROVM_SYSCON_ACTION_SHUTDOWN 1
#define AEROVM_SYSCON_ACTION_REBOOT   2
typedef struct aerovm_syscon aerovm_syscon_t;
aerovm_liointc_t *aerovm_liointc_create(aerovm_plic_t *plic, uint64_t base_addr);
void aerovm_liointc_destroy(aerovm_liointc_t *lio);
aerovm_device_t *aerovm_liointc_device(aerovm_liointc_t *lio);

aerovm_syscon_t *aerovm_syscon_create(void);
void aerovm_syscon_destroy(aerovm_syscon_t *syscon);
aerovm_device_t *aerovm_syscon_device(aerovm_syscon_t *syscon);
int aerovm_syscon_requested_action(const aerovm_syscon_t *syscon);
void aerovm_syscon_clear_action(aerovm_syscon_t *syscon);

/* CLINT (0x2000000, 10 MHz) */
#define AEROVM_CLINT_BASE_ADDR 0x02000000ULL
#define AEROVM_CLINT_SIZE      0x00010000ULL
typedef struct aerovm_clint_dev aerovm_clint_dev_t;
aerovm_clint_dev_t *aerovm_clint_dev_create(uint32_t num_harts);
void aerovm_clint_dev_destroy(aerovm_clint_dev_t *clint);
aerovm_device_t *aerovm_clint_dev_device(aerovm_clint_dev_t *clint);
aerovm_clint_t *aerovm_clint_dev_hart_params(aerovm_clint_dev_t *clint, uint32_t hart);
uint64_t aerovm_clint_dev_get_mtime(const aerovm_clint_dev_t *clint);
uint64_t aerovm_clint_dev_get_mtimecmp(const aerovm_clint_dev_t *clint, uint32_t hart);
uint64_t aerovm_clint_dev_get_stimecmp(const aerovm_clint_dev_t *clint, uint32_t hart);
int aerovm_clint_dev_get_msip(const aerovm_clint_dev_t *clint, uint32_t hart);
bool aerovm_clint_dev_sbi_timer_armed(const aerovm_clint_dev_t *clint, uint32_t hart);
void aerovm_clint_dev_set_mtime(aerovm_clint_dev_t *clint, uint64_t mtime);
void aerovm_clint_dev_set_mtimecmp(aerovm_clint_dev_t *clint, uint32_t hart, uint64_t value);
void aerovm_clint_dev_set_sbi_timer(aerovm_clint_dev_t *clint, uint32_t hart, uint64_t stimecmp);
void aerovm_clint_dev_set_msip(aerovm_clint_dev_t *clint, uint32_t hart, int value);
void aerovm_clint_dev_set_sbi_ipi(aerovm_clint_dev_t *clint, uint32_t hart, bool pending);
bool aerovm_clint_dev_sbi_ipi_pending(const aerovm_clint_dev_t *clint, uint32_t hart);
void aerovm_clint_dev_tick(aerovm_clint_dev_t *clint, uint64_t delta_ticks);
typedef struct aerovm_clint_state {
    uint64_t mtime;
    uint32_t num_harts;
    uint64_t mtimecmp[64];
    uint64_t stimecmp[64];
    uint8_t sbi_timer_armed[64];
    uint8_t msip[64];
    uint8_t sbi_ipi[64];
} aerovm_clint_state_t;
void aerovm_clint_dev_export_state(const aerovm_clint_dev_t *clint, aerovm_clint_state_t *out);
bool aerovm_clint_dev_import_state(aerovm_clint_dev_t *clint, const aerovm_clint_state_t *st);

/* Goldfish RTC (0x101000, IRQ 19) */
#define AEROVM_RTC_BASE_ADDR 0x00101000ULL
#define AEROVM_RTC_SIZE      0x1000ULL
#define AEROVM_RTC_IRQ       19
typedef uint64_t (*aerovm_nano_clock_fn)(void *user);
typedef struct aerovm_rtc aerovm_rtc_t;
aerovm_rtc_t *aerovm_rtc_create(aerovm_plic_t *plic, int irq,
                                  aerovm_nano_clock_fn clock_fn, void *clock_user);
void aerovm_rtc_destroy(aerovm_rtc_t *rtc);
aerovm_device_t *aerovm_rtc_device(aerovm_rtc_t *rtc);
void aerovm_rtc_set_clock(aerovm_rtc_t *rtc, aerovm_nano_clock_fn clock_fn, void *clock_user);
void aerovm_rtc_tick(aerovm_rtc_t *rtc);
typedef struct aerovm_rtc_state {
    uint64_t time_offset_ns, alarm_next_ns;
    uint32_t latched_high;
    bool alarm_running, irq_enabled, irq_pending;
} aerovm_rtc_state_t;
void aerovm_rtc_set_external_time(aerovm_rtc_t *rtc, uint64_t now_ns);
uint64_t aerovm_rtc_time_offset_ns(const aerovm_rtc_t *rtc);
bool aerovm_rtc_is_alarm_running(const aerovm_rtc_t *rtc);
bool aerovm_rtc_is_irq_enabled(const aerovm_rtc_t *rtc);
bool aerovm_rtc_is_irq_pending(const aerovm_rtc_t *rtc);
void aerovm_rtc_get_state(const aerovm_rtc_t *rtc, aerovm_rtc_state_t *out);
void aerovm_rtc_set_state(aerovm_rtc_t *rtc, const aerovm_rtc_state_t *state);

/* QEMU fw_cfg MMIO (0x10100000, size 0x18) */
#define AEROVM_FWCFG_BASE_ADDR 0x10100000ULL
#define AEROVM_FWCFG_SIZE      0x18ULL
typedef struct aerovm_fwcfg aerovm_fwcfg_t;
aerovm_fwcfg_t *aerovm_fwcfg_create(aerovm_machine_t *machine, int boot_menu_wait_ms,
                                      bool nographic, uint32_t num_harts);
void aerovm_fwcfg_destroy(aerovm_fwcfg_t *fwcfg);
aerovm_device_t *aerovm_fwcfg_device(aerovm_fwcfg_t *fwcfg);
void aerovm_fwcfg_set_boot_menu_wait(aerovm_fwcfg_t *fwcfg, int wait_ms);
void aerovm_fwcfg_set_nographic(aerovm_fwcfg_t *fwcfg, bool nographic);
void aerovm_fwcfg_set_num_harts(aerovm_fwcfg_t *fwcfg, uint32_t num_harts);
int aerovm_fwcfg_put_file(aerovm_fwcfg_t *fwcfg, const char *name, const void *data, size_t len);
void aerovm_fwcfg_remove_file(aerovm_fwcfg_t *fwcfg, const char *name);
uint16_t aerovm_fwcfg_selector(const aerovm_fwcfg_t *fwcfg);
uint64_t aerovm_fwcfg_data_offset(const aerovm_fwcfg_t *fwcfg);
uint64_t aerovm_fwcfg_dma_addr_high(const aerovm_fwcfg_t *fwcfg);
int aerovm_fwcfg_boot_menu_wait(const aerovm_fwcfg_t *fwcfg);
bool aerovm_fwcfg_nographic(const aerovm_fwcfg_t *fwcfg);
uint32_t aerovm_fwcfg_num_harts(const aerovm_fwcfg_t *fwcfg);
void aerovm_fwcfg_set_selector(aerovm_fwcfg_t *fwcfg, uint16_t selector);
void aerovm_fwcfg_set_data_offset(aerovm_fwcfg_t *fwcfg, uint64_t offset);
void aerovm_fwcfg_set_dma_addr_high(aerovm_fwcfg_t *fwcfg, uint64_t high);

/* Linear 32bpp framebuffer MMIO (0x50000000, 16 MiB) */
#define AEROVM_FB_BASE_ADDR 0x50000000ULL
#define AEROVM_FB_MAX_SIZE  0x01000000ULL
#define AEROVM_FB_MIN_WIDTH  64
#define AEROVM_FB_MIN_HEIGHT 64
#define AEROVM_FB_MAX_WIDTH  1920
#define AEROVM_FB_MAX_HEIGHT 1200
#define AEROVM_FB_TILE_SIZE  32
typedef struct aerovm_framebuffer aerovm_framebuffer_t;
typedef void (*aerovm_fb_present_fn)(void *user, const uint32_t *xrgb, int width, int height,
                                      int dirty_min_y, int dirty_max_y);
aerovm_framebuffer_t *aerovm_framebuffer_create(aerovm_machine_t *machine, uint64_t base_addr,
                                                   int width, int height, int aperture_bytes);
void aerovm_framebuffer_destroy(aerovm_framebuffer_t *fb);
aerovm_device_t *aerovm_framebuffer_device(aerovm_framebuffer_t *fb);
int aerovm_framebuffer_configure(aerovm_framebuffer_t *fb, int width, int height, bool clear);
int aerovm_framebuffer_width(const aerovm_framebuffer_t *fb);
int aerovm_framebuffer_height(const aerovm_framebuffer_t *fb);
int aerovm_framebuffer_aperture_bytes(const aerovm_framebuffer_t *fb);
const uint32_t *aerovm_framebuffer_pixels(const aerovm_framebuffer_t *fb);
uint32_t *aerovm_framebuffer_pixels_mut(aerovm_framebuffer_t *fb);
void aerovm_framebuffer_fill_rect(aerovm_framebuffer_t *fb, int x, int y, int w, int h, uint32_t rgb24);
void aerovm_framebuffer_mark_all_dirty(aerovm_framebuffer_t *fb);
bool aerovm_framebuffer_has_writes(const aerovm_framebuffer_t *fb);
void aerovm_framebuffer_clear_writes(aerovm_framebuffer_t *fb);
void aerovm_framebuffer_set_present_callback(aerovm_framebuffer_t *fb, aerovm_fb_present_fn fn, void *user);
int aerovm_framebuffer_present_if_dirty(aerovm_framebuffer_t *fb, bool force_full);
int aerovm_framebuffer_drain_tiles(aerovm_framebuffer_t *fb, uint64_t *out_bits, size_t max_bits);
uint64_t aerovm_framebuffer_mmio_read(aerovm_framebuffer_t *fb, uint64_t offset, uint32_t width);
void aerovm_framebuffer_mmio_write(aerovm_framebuffer_t *fb, uint64_t offset, uint32_t width, uint64_t value);

/* --- Intel StrataFlash CFI01 parallel NOR flash (PFlash0/PFlash1) --- */
#define AEROVM_PFLASH0_BASE_ADDR 0x20000000ULL
#define AEROVM_PFLASH1_BASE_ADDR 0x22000000ULL
#define AEROVM_PFLASH_DEFAULT_SIZE (32U * 1024U * 1024U)
#define AEROVM_PFLASH_PAGE_SIZE 4096U
#define AEROVM_PFLASH_SECTOR_SIZE (256U * 1024U)
#define AEROVM_PFLASH_ZERO_PAGE_FLAG 0x1U
#define AEROVM_PFLASH_MODE_READ_ARRAY 0
#define AEROVM_PFLASH_MODE_READ_ID 1
#define AEROVM_PFLASH_MODE_CFI_QUERY 2
#define AEROVM_PFLASH_MODE_READ_STATUS 3
typedef struct aerovm_pflash aerovm_pflash_t;
#define AEROVM_PFLASH_WBUF_WORDS 32U
typedef struct aerovm_pflash_observer {
    void *user;
    void (*on_mode)(void *user, bool array_mode);
    void (*on_bytes)(void *user, uint64_t offset, const uint8_t *data, size_t len);
    void (*on_fill)(void *user, uint64_t offset, uint64_t len, uint8_t fill);
} aerovm_pflash_observer_t;
typedef struct aerovm_pflash_state {
    uint32_t mode, wcycle, active_cmd, status;
    int32_t wbuf_remaining, wbuf_count;
    uint64_t wbuf_offsets[AEROVM_PFLASH_WBUF_WORDS];
    uint64_t wbuf_values[AEROVM_PFLASH_WBUF_WORDS];
    uint8_t wbuf_widths[AEROVM_PFLASH_WBUF_WORDS];
    bool dirty;
} aerovm_pflash_state_t;
aerovm_pflash_t *aerovm_pflash_create(aerovm_machine_t *machine, int slot, uint64_t base_addr,
                                        uint32_t size_bytes, bool read_only, uint8_t initial_fill);
void aerovm_pflash_destroy(aerovm_pflash_t *pf);
aerovm_device_t *aerovm_pflash_device(aerovm_pflash_t *pf);
bool aerovm_pflash_is_array_mode(const aerovm_pflash_t *pf);
uint32_t aerovm_pflash_cfi_mode(const aerovm_pflash_t *pf);
uint8_t aerovm_pflash_status_register(const aerovm_pflash_t *pf);
bool aerovm_pflash_is_read_only(const aerovm_pflash_t *pf);
uint32_t aerovm_pflash_size(const aerovm_pflash_t *pf);
uint32_t aerovm_pflash_allocated_page_count(const aerovm_pflash_t *pf);
bool aerovm_pflash_is_dirty(const aerovm_pflash_t *pf);
void aerovm_pflash_clear_dirty(aerovm_pflash_t *pf);
uint64_t aerovm_pflash_dirty_generation(const aerovm_pflash_t *pf);
bool aerovm_pflash_read_raw(const aerovm_pflash_t *pf, uint64_t offset, void *dst, size_t len);
bool aerovm_pflash_write_raw(aerovm_pflash_t *pf, uint64_t offset, const void *src, size_t len);
bool aerovm_pflash_fill(aerovm_pflash_t *pf, uint64_t offset, uint64_t len, uint8_t fill_byte);
bool aerovm_pflash_erase_sector(aerovm_pflash_t *pf, uint64_t sector_index);
uint32_t aerovm_pflash_crc32(aerovm_pflash_t *pf);
bool aerovm_pflash_get_page(const aerovm_pflash_t *pf, uint32_t page_index, uint8_t *dst, uint8_t *out_fill, bool *out_allocated);
bool aerovm_pflash_load_page(aerovm_pflash_t *pf, uint32_t page_index, const uint8_t *src);
void aerovm_pflash_set_observer(aerovm_pflash_t *pf, const aerovm_pflash_observer_t *observer);
uint64_t aerovm_pflash_last_dirty_ns(const aerovm_pflash_t *pf);
void aerovm_pflash_mark_dirty(aerovm_pflash_t *pf);
bool aerovm_pflash_clear_dirty_if_generation_matches(aerovm_pflash_t *pf, uint64_t expected_generation);
int aerovm_pflash_classify_page(const aerovm_pflash_t *pf, uint32_t page_index);
void aerovm_pflash_export_state(const aerovm_pflash_t *pf, aerovm_pflash_state_t *out);
void aerovm_pflash_import_state(aerovm_pflash_t *pf, const aerovm_pflash_state_t *state);
bool aerovm_pflash_import_sparse(aerovm_pflash_t *pf, uint32_t page_count,
                                  const uint8_t *const *pages, const uint8_t *fills,
                                  bool clear_dirty, bool allow_read_only);

/* --- VirtIO-MMIO block device + host block backends --- */
#define AEROVM_VIRTIO_BLK_BASE_ADDR 0x10001000ULL
#define AEROVM_VIRTIO_BLK_STRIDE    0x1000ULL
#define AEROVM_VIRTIO_BLK_SIZE      0x1000ULL
#define AEROVM_VIRTIO_BLK_BASE_IRQ  1
#define AEROVM_VIRTIO_BLK_MAX_SLOTS 8
typedef struct aerovm_block_backend aerovm_block_backend_t;
typedef struct aerovm_virtio_block aerovm_virtio_block_t;
aerovm_block_backend_t *aerovm_block_backend_file_create(const char *path, bool read_only, int64_t fixed_size);
aerovm_block_backend_t *aerovm_block_backend_memory_create(void *data, size_t len, bool read_only, bool take_ownership);
void aerovm_block_backend_destroy(aerovm_block_backend_t *backend);
uint64_t aerovm_block_backend_size(const aerovm_block_backend_t *backend);
bool aerovm_block_backend_is_read_only(const aerovm_block_backend_t *backend);
bool aerovm_block_backend_read(aerovm_block_backend_t *backend, uint64_t offset, void *dst, size_t len);
bool aerovm_block_backend_write(aerovm_block_backend_t *backend, uint64_t offset, const void *src, size_t len);
bool aerovm_block_backend_flush(aerovm_block_backend_t *backend);
aerovm_block_backend_t *aerovm_block_backend_svhd_create(const char *path, uint64_t capacity_bytes, bool read_only);
uint64_t aerovm_block_backend_svhd_allocated_chunks(const aerovm_block_backend_t *backend);
aerovm_virtio_block_t *aerovm_virtio_block_create(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                                     int slot_index, uint64_t base_addr, int irq,
                                                     aerovm_block_backend_t *backend);
void aerovm_virtio_block_destroy(aerovm_virtio_block_t *dev);
aerovm_device_t *aerovm_virtio_block_device(aerovm_virtio_block_t *dev);
void aerovm_virtio_block_set_plic(aerovm_virtio_block_t *dev, aerovm_plic_t *plic, int irq);
void aerovm_virtio_block_set_backend(aerovm_virtio_block_t *dev, aerovm_block_backend_t *backend);
uint64_t aerovm_virtio_block_completed_requests(const aerovm_virtio_block_t *dev);
typedef void (*aerovm_virtio_block_irq_fn)(void *user, bool high);
void aerovm_virtio_block_set_interrupt_sink(aerovm_virtio_block_t *dev, aerovm_virtio_block_irq_fn fn, void *user);
uint64_t aerovm_virtio_block_read_reg(aerovm_virtio_block_t *dev, uint64_t offset, uint32_t width);
void aerovm_virtio_block_write_reg(aerovm_virtio_block_t *dev, uint64_t offset, uint32_t width, uint64_t value);
void aerovm_virtio_block_reset(aerovm_virtio_block_t *dev);
void aerovm_virtio_block_set_num_queues(aerovm_virtio_block_t *dev, uint16_t num_queues);
uint16_t aerovm_virtio_block_num_queues(const aerovm_virtio_block_t *dev);
uint8_t aerovm_virtio_block_writeback(const aerovm_virtio_block_t *dev);

/* --- VirtIO console / net / input devices --- */
#define AEROVM_VIRTIO_CONSOLE_BASE_ADDR 0x1000B000ULL
#define AEROVM_VIRTIO_CONSOLE_IRQ 12
#define AEROVM_VIRTIO_NET_BASE_ADDR 0x10009000ULL
#define AEROVM_VIRTIO_NET_IRQ 9
#define AEROVM_VIRTIO_INPUT_KEYBOARD_BASE_ADDR 0x1000A000ULL
#define AEROVM_VIRTIO_INPUT_KEYBOARD_IRQ 11
#define AEROVM_VIRTIO_INPUT_POINTER_BASE_ADDR 0x10011000ULL
#define AEROVM_VIRTIO_INPUT_POINTER_IRQ 18
typedef struct aerovm_virtio_console aerovm_virtio_console_t;
typedef void (*aerovm_console_tx_fn)(void *user, const uint8_t *data, size_t len);
aerovm_virtio_console_t *aerovm_virtio_console_create(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                                         int irq, uint64_t base_addr, uint32_t cols, uint32_t rows);
void aerovm_virtio_console_destroy(aerovm_virtio_console_t *c);
aerovm_device_t *aerovm_virtio_console_device(aerovm_virtio_console_t *c);
void aerovm_virtio_console_set_tx_callback(aerovm_virtio_console_t *c, aerovm_console_tx_fn fn, void *user);
void aerovm_virtio_console_set_size(aerovm_virtio_console_t *c, uint32_t cols, uint32_t rows);
size_t aerovm_virtio_console_push_rx(aerovm_virtio_console_t *c, const void *data, size_t len);
size_t aerovm_virtio_console_pending_rx(const aerovm_virtio_console_t *c);
size_t aerovm_virtio_console_available_rx_space(const aerovm_virtio_console_t *c);
bool aerovm_virtio_console_driver_ready(const aerovm_virtio_console_t *c);

typedef struct aerovm_net_backend {
    void *user;
    bool (*on_guest_tx)(void *user, const uint8_t *frame, size_t len);
    void (*poll)(void *user);
    bool (*has_rx)(void *user);
    size_t (*poll_rx)(void *user, uint8_t *buf, size_t cap);
    void (*reset)(void *user);
    void (*close)(void *user);
} aerovm_net_backend_t;
typedef struct aerovm_virtio_net aerovm_virtio_net_t;
aerovm_virtio_net_t *aerovm_virtio_net_create(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                                 int irq, uint64_t base_addr, aerovm_net_backend_t *backend,
                                                 const uint8_t mac[6]);
void aerovm_virtio_net_destroy(aerovm_virtio_net_t *n);
aerovm_device_t *aerovm_virtio_net_device(aerovm_virtio_net_t *n);
void aerovm_virtio_net_init_link_up(aerovm_virtio_net_t *n, bool up);
void aerovm_virtio_net_set_link_up(aerovm_virtio_net_t *n, bool up);
bool aerovm_virtio_net_is_link_up(const aerovm_virtio_net_t *n);
void aerovm_virtio_net_poll(aerovm_virtio_net_t *n);
void aerovm_virtio_net_get_mac(const aerovm_virtio_net_t *n, uint8_t out[6]);
void aerovm_virtio_net_set_mac(aerovm_virtio_net_t *n, const uint8_t mac[6]);

#define AEROVM_VIRTIO_GPU_BASE_ADDR 0x1000C000ULL
#define AEROVM_VIRTIO_GPU_IRQ 13
typedef struct aerovm_virtio_gpu aerovm_virtio_gpu_t;
aerovm_virtio_gpu_t *aerovm_virtio_gpu_create(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                                int irq, uint64_t base_addr, uint32_t width, uint32_t height);
void aerovm_virtio_gpu_destroy(aerovm_virtio_gpu_t *g);
aerovm_device_t *aerovm_virtio_gpu_device(aerovm_virtio_gpu_t *g);
void aerovm_virtio_gpu_set_present_callback(aerovm_virtio_gpu_t *g, aerovm_fb_present_fn fn, void *user);
void aerovm_virtio_gpu_set_display_size(aerovm_virtio_gpu_t *g, uint32_t width, uint32_t height);
uint32_t aerovm_virtio_gpu_display_width(const aerovm_virtio_gpu_t *g);
uint32_t aerovm_virtio_gpu_display_height(const aerovm_virtio_gpu_t *g);
bool aerovm_virtio_gpu_driver_ready(const aerovm_virtio_gpu_t *g);
bool aerovm_virtio_gpu_has_active_scanout(const aerovm_virtio_gpu_t *g);
bool aerovm_virtio_gpu_has_visible_scanout(const aerovm_virtio_gpu_t *g);
bool aerovm_virtio_gpu_get_scanout_pixel(const aerovm_virtio_gpu_t *g, uint32_t x, uint32_t y, uint32_t *out);
uint32_t aerovm_virtio_gpu_scanout_width(const aerovm_virtio_gpu_t *g);
uint32_t aerovm_virtio_gpu_scanout_height(const aerovm_virtio_gpu_t *g);
const uint32_t *aerovm_virtio_gpu_presented_pixels(const aerovm_virtio_gpu_t *g);
uint32_t aerovm_virtio_gpu_total_flushes(const aerovm_virtio_gpu_t *g);
uint32_t aerovm_virtio_gpu_total_display_queries(const aerovm_virtio_gpu_t *g);

typedef enum aerovm_input_role {
    AEROVM_INPUT_KEYBOARD = 0,
    AEROVM_INPUT_POINTER_TABLET = 1
} aerovm_input_role_t;
typedef struct aerovm_virtio_input aerovm_virtio_input_t;
aerovm_virtio_input_t *aerovm_virtio_input_create(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                                     int irq, uint64_t base_addr, aerovm_input_role_t role);
void aerovm_virtio_input_destroy(aerovm_virtio_input_t *in);
aerovm_device_t *aerovm_virtio_input_device(aerovm_virtio_input_t *in);
bool aerovm_virtio_input_driver_ready(const aerovm_virtio_input_t *in);
uint32_t aerovm_virtio_input_pending_count(const aerovm_virtio_input_t *in);
void aerovm_virtio_input_push_event(aerovm_virtio_input_t *in, uint16_t type, uint16_t code, int32_t value);
void aerovm_virtio_input_push_key(aerovm_virtio_input_t *in, uint32_t linux_key, bool pressed);
bool aerovm_virtio_input_is_key_pressed(const aerovm_virtio_input_t *in, uint32_t key);
void aerovm_virtio_input_release_all_keys(aerovm_virtio_input_t *in);
void aerovm_virtio_input_push_mouse_move(aerovm_virtio_input_t *in, int32_t norm_x, int32_t norm_y);
void aerovm_virtio_input_push_mouse_button(aerovm_virtio_input_t *in, uint32_t linux_btn, bool pressed);
bool aerovm_virtio_input_is_mouse_button_pressed(const aerovm_virtio_input_t *in, uint32_t linux_btn);
void aerovm_virtio_input_release_all_buttons(aerovm_virtio_input_t *in);
void aerovm_virtio_input_push_mouse_wheel(aerovm_virtio_input_t *in, int32_t delta);
void aerovm_virtio_input_push_mouse_hwheel(aerovm_virtio_input_t *in, int32_t delta);
bool aerovm_virtio_input_flush_events(aerovm_virtio_input_t *in);

/* --- VirtIO-MMIO sound device (virtio-snd, device ID 25) --- */
#define AEROVM_VIRTIO_SOUND_BASE_ADDR 0x10012000ULL
#define AEROVM_VIRTIO_SOUND_IRQ 20
typedef struct aerovm_audio_host {
    void *user;
    bool (*is_closed)(void *user);
    bool (*write_playback_le)(void *user, const void *pcm, size_t bytes, uint32_t sample_rate, uint32_t channels);
    size_t (*read_capture_le)(void *user, void *pcm, size_t bytes, uint32_t sample_rate, uint32_t channels);
    void (*set_stream_active)(void *user, bool playback, bool capture);
} aerovm_audio_host_t;
typedef struct aerovm_virtio_sound aerovm_virtio_sound_t;
aerovm_virtio_sound_t *aerovm_virtio_sound_create(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                                    int irq, uint64_t base_addr, aerovm_audio_host_t *host);
void aerovm_virtio_sound_destroy(aerovm_virtio_sound_t *s);
aerovm_device_t *aerovm_virtio_sound_device(aerovm_virtio_sound_t *s);
void aerovm_virtio_sound_set_host(aerovm_virtio_sound_t *s, aerovm_audio_host_t *host);
bool aerovm_virtio_sound_poll(aerovm_virtio_sound_t *s);
bool aerovm_virtio_sound_poll_at(aerovm_virtio_sound_t *s, uint64_t now_ns);
int aerovm_virtio_sound_stream_state(const aerovm_virtio_sound_t *s, int stream_id);
bool aerovm_virtio_sound_any_stream_running(const aerovm_virtio_sound_t *s);
bool aerovm_virtio_sound_has_pending_transfers(const aerovm_virtio_sound_t *s);
int aerovm_virtio_sound_playback_volume_left(const aerovm_virtio_sound_t *s);
int aerovm_virtio_sound_playback_volume_right(const aerovm_virtio_sound_t *s);
bool aerovm_virtio_sound_playback_switch_on(const aerovm_virtio_sound_t *s);
int aerovm_virtio_sound_capture_volume(const aerovm_virtio_sound_t *s);
bool aerovm_virtio_sound_capture_switch_on(const aerovm_virtio_sound_t *s);
uint64_t aerovm_virtio_sound_control_requests(const aerovm_virtio_sound_t *s);
uint64_t aerovm_virtio_sound_tx_transfers_completed(const aerovm_virtio_sound_t *s);
uint64_t aerovm_virtio_sound_rx_transfers_completed(const aerovm_virtio_sound_t *s);
uint32_t aerovm_virtio_sound_status(const aerovm_virtio_sound_t *s);

/* --- VirtIO-MMIO SCSI host adapter (device ID 8) --- */
#define AEROVM_VIRTIO_SCSI_BASE_ADDR 0x10010000ULL
#define AEROVM_VIRTIO_SCSI_IRQ 17
#define AEROVM_SCSI_MAX_TARGETS 24
#define AEROVM_SCSI_SECTOR_DISK 512U
#define AEROVM_SCSI_SECTOR_OPTICAL 2048U
typedef enum aerovm_scsi_target_kind {
    AEROVM_SCSI_TARGET_OPTICAL = 0,
    AEROVM_SCSI_TARGET_FLOPPY = 1,
    AEROVM_SCSI_TARGET_HDD = 2
} aerovm_scsi_target_kind_t;
typedef struct aerovm_virtio_scsi aerovm_virtio_scsi_t;
typedef void (*aerovm_scsi_eject_fn)(void *user, int target);
aerovm_virtio_scsi_t *aerovm_virtio_scsi_create(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                                   int irq, uint64_t base_addr);
void aerovm_virtio_scsi_destroy(aerovm_virtio_scsi_t *s);
aerovm_device_t *aerovm_virtio_scsi_device(aerovm_virtio_scsi_t *s);
void aerovm_virtio_scsi_set_eject_callback(aerovm_virtio_scsi_t *s, aerovm_scsi_eject_fn fn, void *user);
bool aerovm_virtio_scsi_attach_target(aerovm_virtio_scsi_t *s, int target, aerovm_scsi_target_kind_t kind,
                                        aerovm_block_backend_t *backend, const char *product_id, const char *label,
                                        bool optical_burner, bool emit_rescan);
aerovm_block_backend_t *aerovm_virtio_scsi_detach_target(aerovm_virtio_scsi_t *s, int target, bool emit_removed);
aerovm_block_backend_t *aerovm_virtio_scsi_replace_media(aerovm_virtio_scsi_t *s, int target,
                                                            aerovm_block_backend_t *new_backend,
                                                            const char *label, bool flush_event);
aerovm_block_backend_t *aerovm_virtio_scsi_eject_media(aerovm_virtio_scsi_t *s, int target);
aerovm_block_backend_t *aerovm_virtio_scsi_get_backend(aerovm_virtio_scsi_t *s, int target);
int aerovm_virtio_scsi_target_count(const aerovm_virtio_scsi_t *s);
int aerovm_virtio_scsi_find_free_target(const aerovm_virtio_scsi_t *s, int start_target, int end_target);
bool aerovm_virtio_scsi_target_has_media(const aerovm_virtio_scsi_t *s, int target);
bool aerovm_virtio_scsi_target_read_only(const aerovm_virtio_scsi_t *s, int target);
const char *aerovm_virtio_scsi_target_product_id(const aerovm_virtio_scsi_t *s, int target);
void aerovm_virtio_scsi_enqueue_event(aerovm_virtio_scsi_t *s, uint32_t event_type, int target, int lun, uint32_t reason);
void aerovm_virtio_scsi_push_event(aerovm_virtio_scsi_t *s, uint32_t event_type, int target, int lun, uint32_t reason);
void aerovm_virtio_scsi_poll_events(aerovm_virtio_scsi_t *s);
void aerovm_virtio_scsi_poll(aerovm_virtio_scsi_t *s);
int aerovm_virtio_scsi_pending_event_count(const aerovm_virtio_scsi_t *s);
bool aerovm_virtio_scsi_pop_guest_eject(aerovm_virtio_scsi_t *s, int *out_target);
bool aerovm_virtio_scsi_driver_ready(const aerovm_virtio_scsi_t *s);
uint32_t aerovm_virtio_scsi_interrupt_status(const aerovm_virtio_scsi_t *s);
uint32_t aerovm_virtio_scsi_status(const aerovm_virtio_scsi_t *s);

/* --- Hardware 2D Graphics Accelerator + VirtIO OCG1 graphics channel --- */
#define AEROVM_GFX_ACCEL_BASE_ADDR 0x1000E000ULL
#define AEROVM_GFX_ACCEL_IRQ 15
#define AEROVM_GFX_CHANNEL_BASE_ADDR 0x1000F000ULL
#define AEROVM_GFX_CHANNEL_IRQ 16
#define AEROVM_GFX_MAGIC_OCG1 0x3147434FU
#define AEROVM_GFX_PROTOCOL_VERSION 1U
#define AEROVM_GFX_MAX_PAYLOAD_BYTES (4U * 1024U * 1024U)
#define AEROVM_GFX_MAX_CURSOR_SIZE 64
#define AEROVM_GFX_OP_GET_INFO 0x01U
#define AEROVM_GFX_OP_CLEAR 0x02U
#define AEROVM_GFX_OP_FILL_RECT 0x03U
#define AEROVM_GFX_OP_COPY_RECT 0x04U
#define AEROVM_GFX_OP_DRAW_LINE 0x05U
#define AEROVM_GFX_OP_BLIT_RGBA 0x06U
#define AEROVM_GFX_OP_DRAW_TEXT 0x07U
#define AEROVM_GFX_OP_SET_CURSOR 0x08U
#define AEROVM_GFX_OP_PRESENT 0x09U
#define AEROVM_GFX_FMT_XRGB8888 0
#define AEROVM_GFX_FMT_ARGB8888 1
#define AEROVM_GFX_FMT_RGBA8888 2
#define AEROVM_GFX_FMT_RGBX8888 3
#define AEROVM_GFX_FMT_RGB565 4
#define AEROVM_GFX_FMT_RGB24 5
#define AEROVM_GFX_CAP_2D_ACCEL (1U << 0)
#define AEROVM_GFX_CAP_DOUBLE_BUFFER (1U << 1)
#define AEROVM_GFX_CAP_ALPHA_BLEND (1U << 2)
#define AEROVM_GFX_CAP_HW_CURSOR (1U << 3)
#define AEROVM_GFX_CAP_TEXT_8X16 (1U << 4)
#define AEROVM_GFX_CAP_TURBO_STREAM (1U << 5)
#define AEROVM_GFX_CAP_DMA_BLIT (1U << 6)
#define AEROVM_GFX_CAPS_ALL 0x7FU
#define AEROVM_GFX_ERR_OK 0
#define AEROVM_GFX_ERR_INVALID_OP (-1)
#define AEROVM_GFX_ERR_BAD_PAYLOAD (-2)
#define AEROVM_GFX_ERR_OUT_OF_RANGE (-3)
#define AEROVM_GFX_ERR_TOO_LARGE (-4)
#define AEROVM_GFX_ERR_DMA_FAULT (-5)
#define AEROVM_GFX_FLAG_WANT_REPLY 0x4000U
#define AEROVM_GFX_FLAG_REPLY 0x8000U
#define AEROVM_GFX_OPCODE_MASK 0x3FFFU
typedef struct aerovm_gfx_accel aerovm_gfx_accel_t;
aerovm_gfx_accel_t *aerovm_gfx_accel_create(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                               int irq, uint64_t base_addr, int width, int height);
void aerovm_gfx_accel_destroy(aerovm_gfx_accel_t *g);
aerovm_device_t *aerovm_gfx_accel_device(aerovm_gfx_accel_t *g);
void aerovm_gfx_accel_set_hardware_enabled(aerovm_gfx_accel_t *g, bool enabled);
bool aerovm_gfx_accel_is_hardware_enabled(const aerovm_gfx_accel_t *g);
void aerovm_gfx_accel_set_turbo_mode(aerovm_gfx_accel_t *g, bool turbo);
bool aerovm_gfx_accel_is_turbo_mode(const aerovm_gfx_accel_t *g);
bool aerovm_gfx_accel_resize(aerovm_gfx_accel_t *g, int width, int height);
int aerovm_gfx_accel_width(const aerovm_gfx_accel_t *g);
int aerovm_gfx_accel_height(const aerovm_gfx_accel_t *g);
uint64_t aerovm_gfx_accel_frame_count(const aerovm_gfx_accel_t *g);
uint64_t aerovm_gfx_accel_total_draw_ops(const aerovm_gfx_accel_t *g);
uint64_t aerovm_gfx_accel_total_tiles_flipped(const aerovm_gfx_accel_t *g);
uint64_t aerovm_gfx_accel_total_tiles_skipped(const aerovm_gfx_accel_t *g);
int aerovm_gfx_accel_last_present_dirty_tiles(const aerovm_gfx_accel_t *g);
int aerovm_gfx_accel_last_present_skipped_tiles(const aerovm_gfx_accel_t *g);
bool aerovm_gfx_accel_has_presented_frame(const aerovm_gfx_accel_t *g);
bool aerovm_gfx_accel_has_back_dirty_tiles(const aerovm_gfx_accel_t *g);
bool aerovm_gfx_accel_has_front_dirty_tiles(const aerovm_gfx_accel_t *g);
void aerovm_gfx_accel_mark_front_all_dirty(aerovm_gfx_accel_t *g);
void aerovm_gfx_accel_deactivate_presentation(aerovm_gfx_accel_t *g);
int aerovm_gfx_accel_get_back_pixel_rgb24(const aerovm_gfx_accel_t *g, int x, int y);
int aerovm_gfx_accel_get_front_pixel_rgb24(const aerovm_gfx_accel_t *g, int x, int y);
const uint32_t *aerovm_gfx_accel_back_pixels(const aerovm_gfx_accel_t *g);
const uint32_t *aerovm_gfx_accel_front_pixels(const aerovm_gfx_accel_t *g);
int aerovm_gfx_accel_last_error(const aerovm_gfx_accel_t *g);
int aerovm_gfx_accel_irq_status(const aerovm_gfx_accel_t *g);
void aerovm_gfx_accel_clear(aerovm_gfx_accel_t *g, uint32_t argb);
void aerovm_gfx_accel_fill_rect(aerovm_gfx_accel_t *g, int x, int y, int w, int h, uint32_t argb, bool alpha_blend);
void aerovm_gfx_accel_copy_rect(aerovm_gfx_accel_t *g, int sx, int sy, int dx, int dy, int w, int h);
void aerovm_gfx_accel_draw_line(aerovm_gfx_accel_t *g, int x0, int y0, int x1, int y1, uint32_t argb, bool alpha_blend);
int aerovm_gfx_accel_blit_pixels(aerovm_gfx_accel_t *g, int dst_x, int dst_y, int w, int h,
                                  int stride_bytes, int format, const uint8_t *src, int src_len);
void aerovm_gfx_accel_draw_text(aerovm_gfx_accel_t *g, int x, int y, uint32_t fg_rgb,
                                 uint32_t bg_argb, int scale, const char *text);
int aerovm_gfx_accel_set_cursor(aerovm_gfx_accel_t *g, bool visible, int x, int y, int w, int h,
                                 int hot_x, int hot_y, const uint32_t *argb_pixels);
bool aerovm_gfx_accel_present(aerovm_gfx_accel_t *g, bool vsync);
void aerovm_gfx_accel_set_present_callback(aerovm_gfx_accel_t *g, aerovm_fb_present_fn fn, void *user);
bool aerovm_gfx_accel_is_cursor_visible(const aerovm_gfx_accel_t *g);
int aerovm_gfx_accel_cursor_x(const aerovm_gfx_accel_t *g);
int aerovm_gfx_accel_cursor_y(const aerovm_gfx_accel_t *g);
int aerovm_gfx_accel_cursor_width(const aerovm_gfx_accel_t *g);
int aerovm_gfx_accel_cursor_height(const aerovm_gfx_accel_t *g);

typedef struct aerovm_gfx_channel aerovm_gfx_channel_t;
aerovm_gfx_channel_t *aerovm_gfx_channel_create(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                                   int irq, uint64_t base_addr, aerovm_gfx_accel_t *accel);
void aerovm_gfx_channel_destroy(aerovm_gfx_channel_t *ch);
aerovm_device_t *aerovm_gfx_channel_device(aerovm_gfx_channel_t *ch);
aerovm_gfx_accel_t *aerovm_gfx_channel_accelerator(aerovm_gfx_channel_t *ch);
uint64_t aerovm_gfx_channel_frames_received(const aerovm_gfx_channel_t *ch);
uint64_t aerovm_gfx_channel_frames_dropped(const aerovm_gfx_channel_t *ch);
int aerovm_gfx_channel_pending_header_bytes(const aerovm_gfx_channel_t *ch);
int aerovm_gfx_channel_pending_payload_bytes(const aerovm_gfx_channel_t *ch);
uint64_t aerovm_gfx_channel_skip_payload_remaining(const aerovm_gfx_channel_t *ch);
bool aerovm_gfx_channel_driver_ready(const aerovm_gfx_channel_t *ch);
bool aerovm_gfx_channel_device_ready(const aerovm_gfx_channel_t *ch);
bool aerovm_gfx_channel_port_ready(const aerovm_gfx_channel_t *ch);
bool aerovm_gfx_channel_port_available(const aerovm_gfx_channel_t *ch);
bool aerovm_gfx_channel_guest_port_open(const aerovm_gfx_channel_t *ch);
bool aerovm_gfx_channel_host_port_open(const aerovm_gfx_channel_t *ch);
size_t aerovm_gfx_channel_pending_rx_bytes(const aerovm_gfx_channel_t *ch);
void aerovm_gfx_channel_set_port_available(aerovm_gfx_channel_t *ch, bool available);
void aerovm_gfx_channel_poll(aerovm_gfx_channel_t *ch);
void aerovm_gfx_channel_clear_pending_rx(aerovm_gfx_channel_t *ch);
bool aerovm_gfx_channel_send_rx_bytes(aerovm_gfx_channel_t *ch, const void *data, size_t len);
size_t aerovm_gfx_build_frame(void *dst, size_t cap, uint16_t opcode, uint32_t seq, const void *payload, size_t payload_len);

/* --- OpenComputers value codec (OCV1 tagged tuple wire format) --- */
#define AEROVM_OC_TAG_NIL 0x00
#define AEROVM_OC_TAG_FALSE 0x01
#define AEROVM_OC_TAG_TRUE 0x02
#define AEROVM_OC_TAG_INT64 0x03
#define AEROVM_OC_TAG_DOUBLE 0x04
#define AEROVM_OC_TAG_STRING 0x05
#define AEROVM_OC_TAG_BYTES 0x06
#define AEROVM_OC_TAG_MAP 0x07
#define AEROVM_OC_TAG_ARRAY 0x08
#define AEROVM_OC_TAG_USERDATA 0x09
typedef struct aerovm_ipc_value {
    uint8_t tag;
    union {
        int64_t i64;
        double f64;
        struct { char *data; size_t len; } str;
        struct { uint8_t *data; size_t len; } bytes;
        struct { struct aerovm_ipc_value **keys; struct aerovm_ipc_value **vals; size_t count; size_t cap; } map;
        struct { struct aerovm_ipc_value **items; size_t count; size_t cap; } array;
        uint32_t handle;
    } u;
} aerovm_ipc_value_t;
typedef struct aerovm_ipc_buf { uint8_t *data; size_t len; size_t cap; } aerovm_ipc_buf_t;
aerovm_ipc_value_t *aerovm_ipc_value_nil(void);
aerovm_ipc_value_t *aerovm_ipc_value_bool(bool v);
aerovm_ipc_value_t *aerovm_ipc_value_int(int64_t v);
aerovm_ipc_value_t *aerovm_ipc_value_double(double v);
aerovm_ipc_value_t *aerovm_ipc_value_string(const char *s);
aerovm_ipc_value_t *aerovm_ipc_value_bytes(const void *data, size_t len);
aerovm_ipc_value_t *aerovm_ipc_value_array(void);
aerovm_ipc_value_t *aerovm_ipc_value_map(void);
aerovm_ipc_value_t *aerovm_ipc_value_userdata(uint32_t handle);
void aerovm_ipc_value_destroy(aerovm_ipc_value_t *v);
aerovm_ipc_value_t *aerovm_ipc_value_clone(const aerovm_ipc_value_t *v);
bool aerovm_ipc_value_array_append(aerovm_ipc_value_t *arr, aerovm_ipc_value_t *item);
bool aerovm_ipc_value_map_put(aerovm_ipc_value_t *map, aerovm_ipc_value_t *key, aerovm_ipc_value_t *val);
void aerovm_ipc_buf_free(aerovm_ipc_buf_t *buf);
bool aerovm_oc_tuple_encode(const aerovm_ipc_value_t *const *values, size_t count, aerovm_ipc_buf_t *out);
bool aerovm_oc_tuple_decode(const uint8_t *data, size_t len, aerovm_ipc_value_t ***out_values, size_t *out_count);
void aerovm_oc_tuple_free(aerovm_ipc_value_t **values, size_t count);

/* --- VirtIO OCB1 OpenComputers World Bridge channel --- */
#define AEROVM_IPC_BRIDGE_BASE_ADDR 0x1000D000ULL
#define AEROVM_IPC_BRIDGE_IRQ 14
#define AEROVM_IPC_BRIDGE_MAGIC_OCB1 0x3142434FU
#define AEROVM_IPC_BRIDGE_PROTOCOL_VERSION 1U
#define AEROVM_IPC_BRIDGE_HEADER_BYTES 16U
#define AEROVM_IPC_BRIDGE_MAX_PAYLOAD_BYTES (1024U * 1024U)
#define AEROVM_IPC_BRIDGE_FLAG_REPLY 0x8000U
#define AEROVM_IPC_BRIDGE_OPCODE_MASK 0x7FFFU
#define AEROVM_OC_OP_PING 0x01U
#define AEROVM_OC_OP_COMPUTER_INFO 0x02U
#define AEROVM_OC_OP_COMPUTER_BEEP 0x03U
#define AEROVM_OC_OP_COMPUTER_POWER 0x04U
#define AEROVM_OC_OP_COMPONENT_LIST 0x10U
#define AEROVM_OC_OP_COMPONENT_TYPE 0x11U
#define AEROVM_OC_OP_COMPONENT_SLOT 0x12U
#define AEROVM_OC_OP_COMPONENT_METHODS 0x13U
#define AEROVM_OC_OP_COMPONENT_DOC 0x14U
#define AEROVM_OC_OP_COMPONENT_INVOKE 0x15U
#define AEROVM_OC_OP_VALUE_INVOKE 0x16U
#define AEROVM_OC_OP_VALUE_METHODS 0x17U
#define AEROVM_OC_OP_VALUE_DISPOSE 0x18U
#define AEROVM_OC_OP_VALUE_CALL 0x19U
#define AEROVM_OC_OP_VALUE_APPLY 0x1AU
#define AEROVM_OC_OP_VALUE_UNAPPLY 0x1BU
#define AEROVM_OC_OP_VALUE_DOC 0x1CU
#define AEROVM_OC_OP_SIGNAL_PULL 0x20U
#define AEROVM_OC_OP_SIGNAL_PUSH 0x21U
#define AEROVM_OC_OP_SIGNAL_SUBSCRIBE 0x22U
#define AEROVM_OC_OP_SIGNAL_EVENT (AEROVM_OC_OP_SIGNAL_SUBSCRIBE | AEROVM_IPC_BRIDGE_FLAG_REPLY)
typedef struct aerovm_ipc_bridge_host {
    void *user;
    bool (*machine_available)(void *user);
    /* Host returns owned freshly allocated values in out_results/out_count on success, or NULL
     * out_error (malloc'd string) on failure. Bridge destroys results/error after encoding. */
    bool (*dispatch)(void *user, uint16_t opcode, const aerovm_ipc_value_t *const *args, size_t argc,
                     aerovm_ipc_value_t ***out_results, size_t *out_count, char **out_error);
    bool (*signal_push)(void *user, const char *name, const aerovm_ipc_value_t *const *args, size_t argc);
    void (*beep_tone)(void *user, int freq, int duration);
    void (*beep_pattern)(void *user, const char *pattern);
    void (*power)(void *user, bool reboot);
    void (*on_close)(void *user);
} aerovm_ipc_bridge_host_t;
typedef struct aerovm_ipc_bridge aerovm_ipc_bridge_t;
aerovm_ipc_bridge_t *aerovm_ipc_bridge_create(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                              int irq, uint64_t base_addr, aerovm_ipc_bridge_host_t *host);
void aerovm_ipc_bridge_destroy(aerovm_ipc_bridge_t *b);
aerovm_device_t *aerovm_ipc_bridge_device(aerovm_ipc_bridge_t *b);
void aerovm_ipc_bridge_set_host(aerovm_ipc_bridge_t *b, aerovm_ipc_bridge_host_t *host);
bool aerovm_ipc_bridge_offer_signal(aerovm_ipc_bridge_t *b, const char *name,
                                    const aerovm_ipc_value_t *const *args, size_t argc, bool flush_now);
bool aerovm_ipc_bridge_poll_expired_signal_waits(aerovm_ipc_bridge_t *b, uint64_t now_ns, bool flush_now);
uint64_t aerovm_ipc_bridge_requests_total(const aerovm_ipc_bridge_t *b);
uint64_t aerovm_ipc_bridge_direct_calls(const aerovm_ipc_bridge_t *b);
uint64_t aerovm_ipc_bridge_server_thread_calls(const aerovm_ipc_bridge_t *b);
uint64_t aerovm_ipc_bridge_errors_total(const aerovm_ipc_bridge_t *b);
uint64_t aerovm_ipc_bridge_signals_dropped(const aerovm_ipc_bridge_t *b);
uint64_t aerovm_ipc_bridge_signals_pushed_async(const aerovm_ipc_bridge_t *b);
uint64_t aerovm_ipc_bridge_frames_dropped(const aerovm_ipc_bridge_t *b);
bool aerovm_ipc_bridge_is_signal_subscribed(const aerovm_ipc_bridge_t *b);
size_t aerovm_ipc_bridge_queued_signal_count(const aerovm_ipc_bridge_t *b);
size_t aerovm_ipc_bridge_pending_signal_wait_count(const aerovm_ipc_bridge_t *b);
int aerovm_ipc_bridge_pending_header_bytes(const aerovm_ipc_bridge_t *b);
int aerovm_ipc_bridge_pending_payload_bytes(const aerovm_ipc_bridge_t *b);
bool aerovm_ipc_bridge_driver_ready(const aerovm_ipc_bridge_t *b);
bool aerovm_ipc_bridge_device_ready(const aerovm_ipc_bridge_t *b);
bool aerovm_ipc_bridge_port_ready(const aerovm_ipc_bridge_t *b);
bool aerovm_ipc_bridge_guest_port_open(const aerovm_ipc_bridge_t *b);
bool aerovm_ipc_bridge_host_port_open(const aerovm_ipc_bridge_t *b);
size_t aerovm_ipc_bridge_pending_rx_bytes(const aerovm_ipc_bridge_t *b);
void aerovm_ipc_bridge_set_port_available(aerovm_ipc_bridge_t *b, bool available);
void aerovm_ipc_bridge_poll(aerovm_ipc_bridge_t *b);
void aerovm_ipc_bridge_clear_pending_rx(aerovm_ipc_bridge_t *b);
size_t aerovm_ipc_bridge_build_frame(void *dst, size_t cap, uint16_t opcode, uint32_t req_id,
                                     const void *payload, size_t payload_len);

/* --- Generic PCIe ECAM host bridge + PCI function model --- */
#define AEROVM_PCI_ECAM_BASE_ADDR 0x30000000ULL
#define AEROVM_PCI_ECAM_SIZE 0x10000000ULL
#define AEROVM_PCI_MMIO_BASE_ADDR 0x40000000ULL
#define AEROVM_PCI_MMIO_SIZE 0x10000000ULL
#define AEROVM_PCI_PIO_BASE_ADDR 0x03000000ULL
#define AEROVM_PCI_PIO_SIZE 0x00010000ULL
#define AEROVM_PCI_INTX_IRQ_BASE 32
#define AEROVM_PCI_MAX_SLOTS 32
#define AEROVM_PCI_CONFIGURE_SPACE_SIZE 4096U
#define AEROVM_PCI_CMD_IO_SPACE (1U << 0)
#define AEROVM_PCI_CMD_MEM_SPACE (1U << 1)
#define AEROVM_PCI_CMD_BUS_MASTER (1U << 2)
#define AEROVM_PCI_CMD_INTX_DISABLE (1U << 10)
typedef struct aerovm_pci_bus aerovm_pci_bus_t;
typedef struct aerovm_pci_device aerovm_pci_device_t;
typedef struct aerovm_pci_device_ops {
    uint64_t (*read_bar)(void *ctx, int bar, uint64_t offset, uint32_t width);
    void (*write_bar)(void *ctx, int bar, uint64_t offset, uint32_t width, uint64_t value);
    void (*config_changed)(void *ctx, int offset, uint32_t width);
    void (*reset)(void *ctx);
} aerovm_pci_device_ops_t;
typedef struct aerovm_legacy_io_ops {
    void *user;
    int base_port;
    int size;
    uint64_t (*read)(void *user, int offset, uint32_t width);
    void (*write)(void *user, int offset, uint32_t width, uint64_t value);
} aerovm_legacy_io_ops_t;
aerovm_pci_bus_t *aerovm_pci_bus_create(aerovm_machine_t *machine, aerovm_plic_t *plic);
void aerovm_pci_bus_destroy(aerovm_pci_bus_t *bus);
aerovm_machine_t *aerovm_pci_bus_machine(const aerovm_pci_bus_t *bus);
aerovm_device_t *aerovm_pci_bus_ecam_device(aerovm_pci_bus_t *bus);
aerovm_device_t *aerovm_pci_bus_mmio_device(aerovm_pci_bus_t *bus);
aerovm_device_t *aerovm_pci_bus_io_device(aerovm_pci_bus_t *bus);
aerovm_pci_device_t *aerovm_pci_device_create(uint16_t vendor_id, uint16_t device_id, uint8_t revision,
                                                  uint32_t class_code, uint16_t subsys_vendor, uint16_t subsys_id,
                                                  uint8_t interrupt_pin, const aerovm_pci_device_ops_t *ops, void *ctx);
void aerovm_pci_device_destroy(aerovm_pci_device_t *dev);
void aerovm_pci_device_define_memory_bar(aerovm_pci_device_t *dev, int bar, uint32_t size);
void aerovm_pci_device_define_io_bar(aerovm_pci_device_t *dev, int bar, uint32_t size);
void aerovm_pci_device_set_config_byte(aerovm_pci_device_t *dev, int offset, uint8_t value);
void aerovm_pci_device_set_config_word(aerovm_pci_device_t *dev, int offset, uint16_t value);
void aerovm_pci_device_set_config_dword(aerovm_pci_device_t *dev, int offset, uint32_t value);
void aerovm_pci_device_set_capabilities_pointer(aerovm_pci_device_t *dev, uint8_t offset);
void aerovm_pci_device_set_intx(aerovm_pci_device_t *dev, bool asserted);
bool aerovm_pci_device_intx_asserted(const aerovm_pci_device_t *dev);
uint16_t aerovm_pci_device_command(const aerovm_pci_device_t *dev);
uint64_t aerovm_pci_device_bar_address(const aerovm_pci_device_t *dev, int bar);
uint32_t aerovm_pci_device_bar_size(const aerovm_pci_device_t *dev, int bar);
bool aerovm_pci_device_bar_is_io(const aerovm_pci_device_t *dev, int bar);
bool aerovm_pci_bus_attach(aerovm_pci_bus_t *bus, int slot, aerovm_pci_device_t *dev);
aerovm_pci_device_t *aerovm_pci_bus_detach(aerovm_pci_bus_t *bus, int slot);
aerovm_pci_device_t *aerovm_pci_bus_get_device(aerovm_pci_bus_t *bus, int slot);
void aerovm_pci_bus_update_intx(aerovm_pci_bus_t *bus);
bool aerovm_pci_bus_is_intx_line_high(const aerovm_pci_bus_t *bus, int irq);
int aerovm_pci_bus_intx_irq_for(int slot, int pin);
bool aerovm_pci_bus_add_legacy_io(aerovm_pci_bus_t *bus, const aerovm_legacy_io_ops_t *ops);
uint64_t aerovm_pci_bus_ecam_accesses(const aerovm_pci_bus_t *bus);
uint64_t aerovm_pci_bus_undecoded_mmio_accesses(const aerovm_pci_bus_t *bus);

/* --- VirtIO 1.0 modern PCI block device (1af4:1042, BAR4) --- */
typedef struct aerovm_virtio_pci_block aerovm_virtio_pci_block_t;
aerovm_virtio_pci_block_t *aerovm_virtio_pci_block_create(aerovm_machine_t *machine, aerovm_pci_bus_t *bus,
                                                             int slot, aerovm_block_backend_t *backend);
void aerovm_virtio_pci_block_destroy(aerovm_virtio_pci_block_t *dev);
aerovm_pci_device_t *aerovm_virtio_pci_block_pci_device(aerovm_virtio_pci_block_t *dev);
aerovm_virtio_block_t *aerovm_virtio_pci_block_core(aerovm_virtio_pci_block_t *dev);

/* --- Bochs VGA/VBE PCI display controller (1234:1111, BAR0 VRAM + BAR2 MMIO) --- */
typedef struct aerovm_bochs_display aerovm_bochs_display_t;
typedef struct aerovm_bochs_state {
    int preferred_w, preferred_h;
    int vbe_id, vbe_xres, vbe_yres, vbe_bpp, vbe_enable, vbe_bank;
    int virt_w, virt_h, x_off, y_off;
    int unblanked;
    uint32_t qext_endian;
    int mode_set_count;
    bool os_mode_set;
} aerovm_bochs_state_t;
typedef void (*aerovm_bochs_mode_fn)(void *user, int width, int height, int bpp);
aerovm_bochs_display_t *aerovm_bochs_display_create(aerovm_pci_bus_t *bus, int slot,
                                                       aerovm_framebuffer_t *framebuffer,
                                                       int preferred_width, int preferred_height);
aerovm_bochs_display_t *aerovm_bochs_display_create_standalone(int preferred_width, int preferred_height);
void aerovm_bochs_display_destroy(aerovm_bochs_display_t *b);
aerovm_pci_device_t *aerovm_bochs_display_pci_device(aerovm_bochs_display_t *b);
void aerovm_bochs_display_set_mode_callback(aerovm_bochs_display_t *b, aerovm_bochs_mode_fn fn, void *user);
void aerovm_bochs_display_set_os_mode_set(aerovm_bochs_display_t *b, bool set);
bool aerovm_bochs_display_is_os_mode_set(const aerovm_bochs_display_t *b);
bool aerovm_bochs_display_is_display_enabled(const aerovm_bochs_display_t *b);
bool aerovm_bochs_display_is_unblanked(const aerovm_bochs_display_t *b);
int aerovm_bochs_display_active_width(const aerovm_bochs_display_t *b);
int aerovm_bochs_display_active_height(const aerovm_bochs_display_t *b);
int aerovm_bochs_display_active_bpp(const aerovm_bochs_display_t *b);
int aerovm_bochs_display_mode_set_count(const aerovm_bochs_display_t *b);
void aerovm_bochs_display_copy_edid(const aerovm_bochs_display_t *b, uint8_t out[128]);
void aerovm_bochs_display_set_preferred_resolution(aerovm_bochs_display_t *b, int width, int height);
uint64_t aerovm_bochs_display_mmio_read(aerovm_bochs_display_t *b, uint64_t offset, uint32_t width);
void aerovm_bochs_display_mmio_write(aerovm_bochs_display_t *b, uint64_t offset, uint32_t width, uint64_t value);
void aerovm_bochs_display_reset_registers(aerovm_bochs_display_t *b);
void aerovm_bochs_display_get_state(const aerovm_bochs_display_t *b, aerovm_bochs_state_t *out);
void aerovm_bochs_display_set_state(aerovm_bochs_display_t *b, const aerovm_bochs_state_t *state);

/* --- Intel AC'97 PCI audio controller (8086:2415, slot 11) --- */
#define AEROVM_PCI_AC97_VENDOR_ID 0x8086U
#define AEROVM_PCI_AC97_DEVICE_ID 0x2415U
#define AEROVM_PCI_AC97_DEFAULT_SLOT 11
#define AEROVM_PCI_AC97_BAR_NAM 0
#define AEROVM_PCI_AC97_BAR_NABM 1
#define AEROVM_PCI_AC97_BAR_NAM_SIZE 256U
#define AEROVM_PCI_AC97_BAR_NABM_SIZE 64U
typedef struct aerovm_pci_ac97 aerovm_pci_ac97_t;
typedef uint64_t (*aerovm_audio_clock_fn)(void *user);
aerovm_pci_ac97_t *aerovm_pci_ac97_create(aerovm_pci_bus_t *bus, int slot, aerovm_machine_t *machine,
                                             aerovm_audio_host_t *host);
void aerovm_pci_ac97_destroy(aerovm_pci_ac97_t *dev);
aerovm_pci_device_t *aerovm_pci_ac97_pci_device(aerovm_pci_ac97_t *dev);
void aerovm_pci_ac97_set_host(aerovm_pci_ac97_t *dev, aerovm_audio_host_t *host);
void aerovm_pci_ac97_set_clock(aerovm_pci_ac97_t *dev, aerovm_audio_clock_fn fn, void *user);
void aerovm_pci_ac97_poll(aerovm_pci_ac97_t *dev);
int aerovm_pci_ac97_playback_sample_rate(const aerovm_pci_ac97_t *dev);
int aerovm_pci_ac97_capture_sample_rate(const aerovm_pci_ac97_t *dev);
uint64_t aerovm_pci_ac97_playback_frames_processed(const aerovm_pci_ac97_t *dev);
uint64_t aerovm_pci_ac97_capture_frames_processed(const aerovm_pci_ac97_t *dev);
bool aerovm_pci_ac97_has_active_streams(const aerovm_pci_ac97_t *dev);

/* --- Legacy ISA Sound Blaster 16 (I/O 0x220..0x22F + MMIO 0x10013000) --- */
#define AEROVM_SB16_BASE_ADDR 0x10013000ULL
#define AEROVM_SB16_IRQ 21
#define AEROVM_SB16_ISA_IO_BASE 0x0220U
#define AEROVM_SB16_ISA_IO_SIZE 0x10U
typedef struct aerovm_sb16 aerovm_sb16_t;
aerovm_sb16_t *aerovm_sb16_create(aerovm_machine_t *machine, aerovm_plic_t *plic, aerovm_audio_host_t *host);
void aerovm_sb16_destroy(aerovm_sb16_t *sb);
aerovm_device_t *aerovm_sb16_device(aerovm_sb16_t *sb);
bool aerovm_sb16_register_legacy_io(aerovm_sb16_t *sb, aerovm_pci_bus_t *bus);
void aerovm_sb16_set_host(aerovm_sb16_t *sb, aerovm_audio_host_t *host);
void aerovm_sb16_set_clock(aerovm_sb16_t *sb, aerovm_audio_clock_fn fn, void *user);
void aerovm_sb16_poll(aerovm_sb16_t *sb);
int aerovm_sb16_output_sample_rate(const aerovm_sb16_t *sb);
int aerovm_sb16_input_sample_rate(const aerovm_sb16_t *sb);
bool aerovm_sb16_is_speaker_enabled(const aerovm_sb16_t *sb);
bool aerovm_sb16_is_irq8_pending(const aerovm_sb16_t *sb);
bool aerovm_sb16_is_irq16_pending(const aerovm_sb16_t *sb);
uint64_t aerovm_sb16_playback_frames_processed(const aerovm_sb16_t *sb);
uint64_t aerovm_sb16_capture_frames_processed(const aerovm_sb16_t *sb);
bool aerovm_sb16_has_active_streams(const aerovm_sb16_t *sb);

/* --- Intel High Definition Audio PCI controller (8086:2668, slot 11) --- */
#define AEROVM_PCI_HDA_VENDOR_ID 0x8086U
#define AEROVM_PCI_HDA_DEVICE_ID 0x2668U
#define AEROVM_PCI_HDA_DEFAULT_SLOT 11
#define AEROVM_PCI_HDA_BAR_MMIO 0
#define AEROVM_PCI_HDA_BAR_MMIO_SIZE 16384U
typedef struct aerovm_pci_hda aerovm_pci_hda_t;
aerovm_pci_hda_t *aerovm_pci_hda_create(aerovm_pci_bus_t *bus, int slot, aerovm_machine_t *machine,
                                           aerovm_audio_host_t *host);
void aerovm_pci_hda_destroy(aerovm_pci_hda_t *dev);
aerovm_pci_device_t *aerovm_pci_hda_pci_device(aerovm_pci_hda_t *dev);
void aerovm_pci_hda_set_host(aerovm_pci_hda_t *dev, aerovm_audio_host_t *host);
void aerovm_pci_hda_set_clock(aerovm_pci_hda_t *dev, aerovm_audio_clock_fn fn, void *user);
void aerovm_pci_hda_poll(aerovm_pci_hda_t *dev);
int aerovm_pci_hda_playback_sample_rate(const aerovm_pci_hda_t *dev);
int aerovm_pci_hda_capture_sample_rate(const aerovm_pci_hda_t *dev);
uint64_t aerovm_pci_hda_playback_frames_processed(const aerovm_pci_hda_t *dev);
uint64_t aerovm_pci_hda_capture_frames_processed(const aerovm_pci_hda_t *dev);
bool aerovm_pci_hda_has_active_streams(const aerovm_pci_hda_t *dev);
int aerovm_pci_hda_decode_format_sample_rate(int fmt);
int aerovm_pci_hda_decode_format_channels(int fmt);
int aerovm_pci_hda_decode_format_bytes_per_sample(int fmt);

/* --- Pure-C USB device cores (UAC 1.0 audio, mass-storage BOT) --- */
#define AEROVM_USB_VID 0x0627U
#define AEROVM_USB_AUDIO_PID 0x0003U
#define AEROVM_USB_MSD_DISK_PID 0x0010U
#define AEROVM_USB_MSD_CDROM_PID 0x0011U
#define AEROVM_USB_HID_KEYBOARD_PID 0x0001U
#define AEROVM_USB_HID_TABLET_PID 0x0002U
#define AEROVM_USB_HID_EP1_IN_DCI 3
#define AEROVM_USB_HID_KBD_REPORT_SIZE 8
#define AEROVM_USB_HID_TABLET_REPORT_SIZE 6
#define AEROVM_USB_PORT_SPEED_FULL 1
typedef struct aerovm_usb_device aerovm_usb_device_t;
typedef struct aerovm_usb_audio aerovm_usb_audio_t;
typedef struct aerovm_usb_mass_storage aerovm_usb_mass_storage_t;
aerovm_usb_audio_t *aerovm_usb_audio_create(aerovm_audio_host_t *host);
void aerovm_usb_audio_destroy(aerovm_usb_audio_t *a);
aerovm_usb_device_t *aerovm_usb_audio_device(aerovm_usb_audio_t *a);
void aerovm_usb_audio_set_host(aerovm_usb_audio_t *a, aerovm_audio_host_t *host);
int aerovm_usb_audio_configuration(const aerovm_usb_audio_t *a);
int aerovm_usb_audio_playback_alt(const aerovm_usb_audio_t *a);
int aerovm_usb_audio_capture_alt(const aerovm_usb_audio_t *a);
int aerovm_usb_audio_playback_rate(const aerovm_usb_audio_t *a);
int aerovm_usb_audio_capture_rate(const aerovm_usb_audio_t *a);
int16_t aerovm_usb_audio_speaker_vol_left(const aerovm_usb_audio_t *a);
int16_t aerovm_usb_audio_speaker_vol_right(const aerovm_usb_audio_t *a);
bool aerovm_usb_audio_speaker_muted(const aerovm_usb_audio_t *a);
uint64_t aerovm_usb_audio_stalled_control_transfers(const aerovm_usb_audio_t *a);
aerovm_usb_mass_storage_t *aerovm_usb_mass_storage_create(aerovm_block_backend_t *backend, uint32_t sector_size,
                                                             bool removable, bool cdrom);
void aerovm_usb_mass_storage_destroy(aerovm_usb_mass_storage_t *m);
aerovm_usb_device_t *aerovm_usb_mass_storage_device(aerovm_usb_mass_storage_t *m);
uint64_t aerovm_usb_mass_storage_completed_commands(const aerovm_usb_mass_storage_t *m);
typedef struct aerovm_usb_hid aerovm_usb_hid_t;
aerovm_usb_hid_t *aerovm_usb_hid_create(bool tablet);
void aerovm_usb_hid_destroy(aerovm_usb_hid_t *h);
aerovm_usb_device_t *aerovm_usb_hid_device(aerovm_usb_hid_t *h);
bool aerovm_usb_hid_push_key(aerovm_usb_hid_t *h, int hid_usage, bool pressed);
int aerovm_usb_hid_release_all_keys(aerovm_usb_hid_t *h);
bool aerovm_usb_hid_is_key_pressed(const aerovm_usb_hid_t *h, int hid_usage);
void aerovm_usb_hid_push_mouse_move(aerovm_usb_hid_t *h, int norm_x, int norm_y);
void aerovm_usb_hid_push_mouse_pixel(aerovm_usb_hid_t *h, int px, int py, int screen_w, int screen_h);
void aerovm_usb_hid_push_mouse_button(aerovm_usb_hid_t *h, int button, bool pressed);
int aerovm_usb_hid_release_all_buttons(aerovm_usb_hid_t *h);
void aerovm_usb_hid_push_mouse_wheel(aerovm_usb_hid_t *h, int delta);
int aerovm_usb_hid_keyboard_leds(const aerovm_usb_hid_t *h);
int aerovm_usb_hid_pending_reports(const aerovm_usb_hid_t *h);
int aerovm_usb_hid_abs_x(const aerovm_usb_hid_t *h);
int aerovm_usb_hid_abs_y(const aerovm_usb_hid_t *h);
int aerovm_usb_hid_buttons(const aerovm_usb_hid_t *h);
uint64_t aerovm_usb_hid_completed_reports(const aerovm_usb_hid_t *h);
uint64_t aerovm_usb_hid_control_transfers(const aerovm_usb_hid_t *h);
int aerovm_usb_device_port_speed(const aerovm_usb_device_t *d);
void aerovm_usb_device_reset(aerovm_usb_device_t *d, bool clear_host_live_state);
void aerovm_usb_device_set_address(aerovm_usb_device_t *d, int address);
int aerovm_usb_device_get_address(const aerovm_usb_device_t *d);
int aerovm_usb_device_control(aerovm_usb_device_t *d, int bm_request_type, int b_request, int w_value,
                               int w_index, int w_length, const uint8_t *out_data, size_t out_len,
                               uint8_t *resp, size_t resp_cap);
bool aerovm_usb_device_is_bulk_in_ready(const aerovm_usb_device_t *d, int dci);
bool aerovm_usb_device_bulk_out(aerovm_usb_device_t *d, int dci, const uint8_t *data, size_t len);
int aerovm_usb_device_bulk_in(aerovm_usb_device_t *d, int dci, uint8_t *dst, size_t max_len);
int aerovm_usb_device_isoch_out(aerovm_usb_device_t *d, int dci, const uint8_t *data, size_t len);
int aerovm_usb_device_isoch_in(aerovm_usb_device_t *d, int dci, uint8_t *dst, size_t max_len);
bool aerovm_usb_device_is_isoch_active(const aerovm_usb_device_t *d, int dci);
void aerovm_usb_device_endpoint_reset(aerovm_usb_device_t *d, int dci);

/* --- Pure-C xHCI USB PCI host controller (1b36:000d, slot 10) --- */
#define AEROVM_PCI_XHCI_VENDOR_ID 0x1B36U
#define AEROVM_PCI_XHCI_DEVICE_ID 0x000DU
#define AEROVM_PCI_XHCI_DEFAULT_SLOT 10
#define AEROVM_XHCI_BAR_MMIO 0
#define AEROVM_XHCI_BAR_MMIO_SIZE 0x4000U
#define AEROVM_XHCI_MAX_PORTS 13
typedef struct aerovm_xhci_usb aerovm_xhci_usb_t;
aerovm_xhci_usb_t *aerovm_xhci_usb_create(aerovm_pci_bus_t *bus, int slot, aerovm_machine_t *machine);
void aerovm_xhci_usb_destroy(aerovm_xhci_usb_t *x);
aerovm_pci_device_t *aerovm_xhci_usb_pci_device(aerovm_xhci_usb_t *x);
void aerovm_xhci_usb_set_clock(aerovm_xhci_usb_t *x, aerovm_audio_clock_fn fn, void *user);
bool aerovm_xhci_usb_attach_port_device(aerovm_xhci_usb_t *x, int port, aerovm_usb_device_t *dev);
aerovm_usb_device_t *aerovm_xhci_usb_detach_port_device(aerovm_xhci_usb_t *x, int port);
void aerovm_xhci_usb_poll(aerovm_xhci_usb_t *x);
int aerovm_xhci_usb_event_count(const aerovm_xhci_usb_t *x);
aerovm_usb_hid_t *aerovm_xhci_usb_keyboard(aerovm_xhci_usb_t *x);
aerovm_usb_hid_t *aerovm_xhci_usb_tablet(aerovm_xhci_usb_t *x);
bool aerovm_xhci_usb_push_hid_key(aerovm_xhci_usb_t *x, int hid_usage, bool pressed);
int aerovm_xhci_usb_release_all_keys(aerovm_xhci_usb_t *x);
void aerovm_xhci_usb_push_mouse_move_pixel(aerovm_xhci_usb_t *x, int px, int py, int screen_w, int screen_h);
void aerovm_xhci_usb_push_mouse_button(aerovm_xhci_usb_t *x, int button, bool pressed);
void aerovm_xhci_usb_push_mouse_wheel(aerovm_xhci_usb_t *x, int delta);
int aerovm_xhci_usb_keyboard_leds(const aerovm_xhci_usb_t *x);
uint64_t aerovm_xhci_usb_keyboard_completed_reports(const aerovm_xhci_usb_t *x);
uint64_t aerovm_xhci_usb_tablet_completed_reports(const aerovm_xhci_usb_t *x);

/* --- Pure-C Linux kernel/initrd/FDT boot loader + ISO9660 helper --- */
typedef struct aerovm_linux_boot_config {
    const void *kernel;
    size_t kernel_len;
    const void *initrd;
    size_t initrd_len;
    const char *bootargs;
    int32_t virtio_blk_count;
    uint32_t fdt_flags;          /* AEROVM_FDT_* */
    uint64_t framebuffer_base;
    uint32_t framebuffer_width;
    uint32_t framebuffer_height;
    uint32_t num_harts;          /* 0 => machine hart count */
    bool clear_ram;
    const uint8_t *rng_seed;     /* optional 64-byte /chosen/rng-seed, or NULL for default */
} aerovm_linux_boot_config_t;

typedef struct aerovm_linux_boot_result {
    uint64_t entry_pc;
    uint64_t dtb_addr;
    uint64_t initrd_start;
    uint64_t initrd_end;
    uint64_t kernel_end;
} aerovm_linux_boot_result_t;

bool aerovm_boot_linux_image(aerovm_machine_t *machine, uint32_t hart,
                              const aerovm_linux_boot_config_t *config,
                              aerovm_linux_boot_result_t *out_result);

/* --- Cold-Path M-Mode Firmware Chain Loader (--bios: RustSBI / OpenSBI fw_jump & fw_dynamic) --- */
#define AEROVM_FW_DYNAMIC_INFO_MAGIC   0x4942534FULL /* 'OSBI' */
#define AEROVM_FW_DYNAMIC_INFO_VERSION 2ULL
#define AEROVM_FW_DYNAMIC_NEXT_MODE_U  0ULL
#define AEROVM_FW_DYNAMIC_NEXT_MODE_S  1ULL
#define AEROVM_FW_DYNAMIC_NEXT_MODE_M  3ULL

typedef struct aerovm_firmware_boot_config {
    const void *bios;            /* Required: M-mode firmware (ELF64, raw .bin, or zimg) */
    size_t bios_len;
    const void *kernel;          /* Optional: S-mode payload (ELF64, Linux Image/zboot, or raw .bin) */
    size_t kernel_len;
    uint64_t kernel_load_offset; /* Offset from ram_base for raw/default kernel (0 => 0x200000) */
    const void *initrd;          /* Optional initrd/initramfs */
    size_t initrd_len;
    const char *bootargs;
    int32_t virtio_blk_count;
    uint32_t fdt_flags;          /* AEROVM_FDT_* */
    uint64_t framebuffer_base;
    uint32_t framebuffer_width;
    uint32_t framebuffer_height;
    uint32_t num_harts;          /* 0 => machine hart count */
    bool clear_ram;
    const uint8_t *rng_seed;
} aerovm_firmware_boot_config_t;

typedef struct aerovm_firmware_boot_result {
    uint64_t bios_entry_pc;
    uint64_t bios_end;
    uint64_t kernel_entry_pc;
    uint64_t kernel_end;
    uint64_t dtb_addr;
    uint64_t fw_dynamic_addr;
    uint64_t initrd_start;
    uint64_t initrd_end;
} aerovm_firmware_boot_result_t;

bool aerovm_boot_firmware_chain(aerovm_machine_t *machine, uint32_t boot_hart,
                                 const aerovm_firmware_boot_config_t *config,
                                 aerovm_firmware_boot_result_t *out_result);
/* Extract a file (case-insensitive, ';1' suffix tolerated) from an ISO9660 image.
 * Returns a malloc'd buffer (caller frees) or NULL. */
uint8_t *aerovm_iso9660_read_file(const char *iso_path, const char *iso_file, size_t *out_len);
typedef struct aerovm_iso_entry {
    char name[256];
    bool is_dir;
    uint32_t lba;
    uint32_t size;
} aerovm_iso_entry_t;
int aerovm_iso9660_list(const char *iso_path, const char *dir_path, aerovm_iso_entry_t *out, size_t max_entries);
int aerovm_iso9660_list_backend(aerovm_block_backend_t *backend, const char *dir_path,
                                 aerovm_iso_entry_t *out, size_t max_entries);
uint8_t *aerovm_iso9660_read_file_backend(aerovm_block_backend_t *backend, const char *iso_file, size_t *out_len);

/* --- Pure-C GPT image repair/relocation after download --- */
typedef struct aerovm_gpt_repair_result {
    bool repaired, recovered_primary_from_backup;
    bool updated_tables, updated_protective_mbr, synthesized_protective_mbr;
    uint64_t old_alternate_lba, new_alternate_lba, new_last_usable_lba;
    int partition_entries;
} aerovm_gpt_repair_result_t;
bool aerovm_gpt_repair_after_download(aerovm_block_backend_t *backend, uint64_t source_virtual_size_bytes,
                                       aerovm_gpt_repair_result_t *out);
bool aerovm_gpt_auto_heal_on_open(aerovm_block_backend_t *backend, aerovm_gpt_repair_result_t *out);

/* --- Pure-C ScreenT4 Stream V3 tile codec (zlib-wrapped 32x32 tiles) --- */
#define AEROVM_SCREEN_TILE_SIZE 32
#define AEROVM_SCREEN_STREAM_MAX_CHUNK_PAYLOAD_BYTES 24576U
#define AEROVM_SCREEN_STREAM_MAX_CHUNKS 512
typedef struct aerovm_screen_stream_info {
    bool keyframe, lossy, h264;
    int op_count;
    int copy_rects, solid_tiles, pal4_tiles, pal8_tiles, xor_tiles, raw_tiles, rgb565_tiles, hash_skipped;
    int dirty_min_y, dirty_max_y;
} aerovm_screen_stream_info_t;
uint8_t *aerovm_screen_stream_encode(const uint32_t *cur_pixels, const uint32_t *ref_pixels,
                                      int width, int height, bool keyframe, bool allow_lossy,
                                      size_t *out_len, aerovm_screen_stream_info_t *info);
bool aerovm_screen_stream_validate(const uint8_t *payload, size_t len, int width, int height);
bool aerovm_screen_stream_decode(const uint8_t *payload, size_t len, int width, int height,
                                  uint32_t *pixels, aerovm_screen_stream_info_t *info);
int aerovm_screen_stream_chunk_count(size_t payload_len);
int aerovm_screen_stream_slice_chunk(const uint8_t *payload, size_t len, int index, uint8_t *out, size_t cap);

/* --- Pure-C optical disc archive core (OCDA v1 compatible) --- */
typedef struct aerovm_optical_archive aerovm_optical_archive_t;
typedef struct aerovm_optical_archive_entry {
    char name[256];
    bool is_dir;
    uint64_t size, mtime;
} aerovm_optical_archive_entry_t;
aerovm_optical_archive_t *aerovm_optical_archive_create(void);
void aerovm_optical_archive_destroy(aerovm_optical_archive_t *archive);
void aerovm_optical_archive_erase(aerovm_optical_archive_t *archive);
bool aerovm_optical_archive_mkdir(aerovm_optical_archive_t *archive, const char *path, uint64_t mtime);
bool aerovm_optical_archive_burn_file(aerovm_optical_archive_t *archive, const char *path, const void *data,
                                       size_t len, uint64_t mtime);
bool aerovm_optical_archive_append_file(aerovm_optical_archive_t *archive, const char *path, const void *data,
                                         size_t len, uint64_t mtime);
bool aerovm_optical_archive_delete(aerovm_optical_archive_t *archive, const char *path);
uint64_t aerovm_optical_archive_used_bytes(const aerovm_optical_archive_t *archive);
int aerovm_optical_archive_file_count(const aerovm_optical_archive_t *archive);
int aerovm_optical_archive_dir_count(const aerovm_optical_archive_t *archive);
bool aerovm_optical_archive_exists(aerovm_optical_archive_t *archive, const char *path);
bool aerovm_optical_archive_is_dir(aerovm_optical_archive_t *archive, const char *path);
int aerovm_optical_archive_list(aerovm_optical_archive_t *archive, const char *dir,
                                 aerovm_optical_archive_entry_t *out, int max);
uint8_t *aerovm_optical_archive_read_file(aerovm_optical_archive_t *archive, const char *path, size_t *out_len);
uint8_t *aerovm_optical_archive_encode(const aerovm_optical_archive_t *archive, size_t *out_len);
bool aerovm_optical_archive_decode(aerovm_optical_archive_t *archive, const uint8_t *data, size_t len);
bool aerovm_optical_archive_save_file(const aerovm_optical_archive_t *archive, const char *path);
bool aerovm_optical_archive_load_file(aerovm_optical_archive_t *archive, const char *path);

/* --- Pure-C VT100/ANSI terminal screen state --- */
#define AEROVM_TERMINAL_MAX_WIDTH 320
#define AEROVM_TERMINAL_MAX_HEIGHT 120
#define AEROVM_TERMINAL_ATTR_BOLD 1
#define AEROVM_TERMINAL_ATTR_UNDERLINE 2
#define AEROVM_TERMINAL_ATTR_ITALIC 4
#define AEROVM_TERMINAL_ATTR_REVERSE 8
typedef struct aerovm_term_cell {
    uint32_t codepoint, fg, bg;
    uint16_t attrs;
} aerovm_term_cell_t;
typedef void (*aerovm_term_reply_fn)(void *user, const uint8_t *data, size_t len);
typedef struct aerovm_terminal aerovm_terminal_t;
aerovm_terminal_t *aerovm_terminal_create(int width, int height);
void aerovm_terminal_destroy(aerovm_terminal_t *term);
void aerovm_terminal_reset(aerovm_terminal_t *term);
void aerovm_terminal_feed(aerovm_terminal_t *term, const uint8_t *data, size_t len);
void aerovm_terminal_set_reply_callback(aerovm_terminal_t *term, aerovm_term_reply_fn fn, void *user);
int aerovm_terminal_width(const aerovm_terminal_t *term);
int aerovm_terminal_height(const aerovm_terminal_t *term);
int aerovm_terminal_cursor_x(const aerovm_terminal_t *term);
int aerovm_terminal_cursor_y(const aerovm_terminal_t *term);
bool aerovm_terminal_cursor_visible(const aerovm_terminal_t *term);
bool aerovm_terminal_consume_bell(aerovm_terminal_t *term);
bool aerovm_terminal_is_alt_screen(const aerovm_terminal_t *term);
bool aerovm_terminal_application_cursor_keys(const aerovm_terminal_t *term);
bool aerovm_terminal_bracketed_paste(const aerovm_terminal_t *term);
int aerovm_terminal_mouse_mode(const aerovm_terminal_t *term);
int aerovm_terminal_mouse_encoding(const aerovm_terminal_t *term);
const char *aerovm_terminal_title(const aerovm_terminal_t *term);
bool aerovm_terminal_cell(const aerovm_terminal_t *term, int x, int y, aerovm_term_cell_t *out);
/* special: 0=printable codepoint, 1..4=up/down/right/left, 5=Home,6=End,7=Ins,8=Del,9=PgUp,10=PgDn
 * mods: bit0 shift, bit1 ctrl, bit2 alt */
int aerovm_terminal_encode_key(const aerovm_terminal_t *term, uint32_t codepoint, int special, int mods,
                                uint8_t *out, size_t cap);
int aerovm_terminal_encode_mouse(const aerovm_terminal_t *term, int button, int x, int y, bool press,
                                  bool release, int mods, uint8_t *out, size_t cap);

/* Full terminal state (parity with Java OcConsoleBridge), dirty/scroll metadata, grid import/export. */
typedef struct aerovm_terminal_state {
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
} aerovm_terminal_state_t;
void aerovm_terminal_set_allow_guest_resize(aerovm_terminal_t *term, bool allow);
void aerovm_terminal_restore_physical_size(aerovm_terminal_t *term);
void aerovm_terminal_resize(aerovm_terminal_t *term, int new_width, int new_height);
void aerovm_terminal_mark_all_dirty(aerovm_terminal_t *term);
void aerovm_terminal_get_state(const aerovm_terminal_t *term, aerovm_terminal_state_t *out);
void aerovm_terminal_sync_render_state(aerovm_terminal_t *term, uint64_t dirty_lo, uint64_t dirty_hi,
                                        int pending_scroll, uint64_t total_scroll,
                                        uint64_t scroll_epoch, uint64_t grid_generation,
                                        int prev_cursor_x, int prev_cursor_y, bool prev_cursor_visible);
bool aerovm_terminal_export_grid(const aerovm_terminal_t *term, uint32_t *chars, uint32_t *fg, uint32_t *bg);
bool aerovm_terminal_export_saved_main(const aerovm_terminal_t *term, uint32_t *chars, uint32_t *fg,
                                        uint32_t *bg, int *out_width, int *out_height);
bool aerovm_terminal_import_state(aerovm_terminal_t *term, const aerovm_terminal_state_t *st,
                                   const uint32_t *chars, const uint32_t *fg, const uint32_t *bg,
                                   const uint32_t *main_chars, const uint32_t *main_fg,
                                   const uint32_t *main_bg);
/* OpenComputers key_down translation (LWJGL charCode/keyCode) matching OcConsoleBridge.feedKeyDown. */
int aerovm_terminal_encode_key_event(const aerovm_terminal_t *term, int char_code, int key_code,
                                      uint8_t *out, size_t cap);
/* action: 1=press, 2=release, 3=drag, 4=move, 5=wheel delta; col/row are 1-based xterm coordinates. */
int aerovm_terminal_encode_mouse_action(const aerovm_terminal_t *term, int action, int mc_button,
                                         int col, int row, int delta, int mods,
                                         uint8_t *out, size_t cap);

/* --- Pure-C UEFI firmware helpers: PE32+ loader, FAT ESP reader, GPT/MBR/El Torito scanner --- */
#define AEROVM_PE_MAX_SECTIONS 16
#define AEROVM_FIRMWARE_MAX_PARTITIONS 64
#define AEROVM_PART_EL_TORITO 0
#define AEROVM_PART_GPT 1
#define AEROVM_PART_MBR 2
typedef struct aerovm_pe_section {
    uint32_t virtual_size, virtual_address, raw_size, raw_ptr;
} aerovm_pe_section_t;
typedef struct aerovm_pe32plus_info {
    uint64_t image_base;
    uint32_t entry_rva, size_of_image, size_of_headers, section_alignment;
    uint16_t subsystem, section_count;
    uint32_t reloc_rva, reloc_size;
    aerovm_pe_section_t sections[AEROVM_PE_MAX_SECTIONS];
} aerovm_pe32plus_info_t;
typedef struct aerovm_pe_load_result {
    uint64_t load_address, image_size, entry_pc;
    uint16_t subsystem;
} aerovm_pe_load_result_t;
bool aerovm_pe32plus_inspect(const uint8_t *data, size_t len, aerovm_pe32plus_info_t *out);
bool aerovm_pe32plus_is_riscv64(const uint8_t *data, size_t len);
bool aerovm_pe32plus_load(aerovm_machine_t *machine, const uint8_t *data, size_t len, uint64_t load_addr,
                           aerovm_pe_load_result_t *out);
typedef struct aerovm_fat_fs aerovm_fat_fs_t;
typedef struct aerovm_fat_entry {
    char name[256];
    bool directory;
    uint32_t first_cluster, size, modified_time;
} aerovm_fat_entry_t;
aerovm_fat_fs_t *aerovm_fat_open_backend(aerovm_block_backend_t *backend);
aerovm_fat_fs_t *aerovm_fat_open_range(aerovm_block_backend_t *backend, uint64_t offset, uint64_t size);
void aerovm_fat_close(aerovm_fat_fs_t *fs);
int aerovm_fat_type(const aerovm_fat_fs_t *fs);
bool aerovm_fat_exists(aerovm_fat_fs_t *fs, const char *path);
bool aerovm_fat_stat(aerovm_fat_fs_t *fs, const char *path, aerovm_fat_entry_t *out);
int aerovm_fat_list(aerovm_fat_fs_t *fs, const char *path, aerovm_fat_entry_t *out, int max);
uint8_t *aerovm_fat_read_file(aerovm_fat_fs_t *fs, const char *path, uint64_t max_bytes, size_t *out_len);
typedef struct aerovm_firmware_partition {
    int number, scheme;
    uint64_t start_lba, lba_count, byte_offset, byte_length;
    uint32_t lba_size;
    bool esp;
    uint8_t unique_guid[16];
    int mbr_signature;
} aerovm_firmware_partition_t;
typedef struct aerovm_firmware_scan {
    bool has_gpt, has_mbr, has_iso9660;
    aerovm_firmware_partition_t partitions[AEROVM_FIRMWARE_MAX_PARTITIONS];
    int partition_count, eltorito_esp, gpt_esp, mbr_esp, preferred_esp;
} aerovm_firmware_scan_t;
typedef struct aerovm_uefi_boot_result {
    bool loaded;
    uint64_t entry_pc, load_address, image_size;
    uint16_t subsystem;
    int partition_scheme;
} aerovm_uefi_boot_result_t;
bool aerovm_firmware_scan_backend(aerovm_block_backend_t *disk, aerovm_firmware_scan_t *out);
bool aerovm_uefi_load_from_disk(aerovm_machine_t *machine, aerovm_block_backend_t *disk, uint64_t load_addr,
                                 const char *efi_path, aerovm_uefi_boot_result_t *out);
uint8_t *aerovm_uefi_nvram_encode(const aerovm_pflash_t *flash, size_t *out_len);
bool aerovm_uefi_nvram_decode(const uint8_t *data, size_t len, aerovm_pflash_t *flash, bool require_fvh);
uint8_t *aerovm_uefi_nvram_encode_sparse(uint32_t flash_size, uint32_t page_size,
                                          const uint8_t *tag_table, size_t tag_len,
                                          const uint8_t *literal_pages, size_t literal_len,
                                          size_t *out_len);
uint8_t *aerovm_uefi_nvram_decode_sparse(const uint8_t *data, size_t len, uint32_t flash_size,
                                          uint32_t page_size, bool require_fvh, size_t *out_len);
bool aerovm_uefi_nvram_save_file(const char *path, const aerovm_pflash_t *flash);
bool aerovm_uefi_nvram_load_file(const char *path, aerovm_pflash_t *flash, bool require_fvh);

/* --- Pure-C user-mode network stack (ARP/IPv4/ICMP/DHCP/DNS proxy + UDP/TCP hooks) --- */
#define AEROVM_NET_STACK_MTU 1500
#define AEROVM_NET_STACK_MAX_FRAMES 32
typedef struct aerovm_net_host {
    void *user;
    bool (*resolve_ipv4)(void *user, const char *hostname, uint32_t *out_ipv4_host_order);
    bool (*udp_send)(void *user, uint32_t src_ip, uint16_t src_port, uint32_t dst_ip, uint16_t dst_port,
                     const uint8_t *data, size_t len);
    bool (*tcp_send)(void *user, uint32_t src_ip, uint16_t src_port, uint32_t dst_ip, uint16_t dst_port,
                     uint8_t flags, uint32_t seq, uint32_t ack, uint16_t window,
                     const uint8_t *data, size_t len);
    void (*poll)(void *user);
} aerovm_net_host_t;
typedef struct aerovm_net_stack_stats {
    uint64_t frames_in, frames_out, arp_rx, arp_tx, icmp_rx, icmp_tx, dhcp_rx, dhcp_tx, dns_rx, dns_tx, udp_rx, tcp_rx, dropped;
} aerovm_net_stack_stats_t;
typedef struct aerovm_net_stack aerovm_net_stack_t;
aerovm_net_stack_t *aerovm_net_stack_create(aerovm_net_host_t *host, const uint8_t mac[6]);
void aerovm_net_stack_destroy(aerovm_net_stack_t *s);
void aerovm_net_stack_set_host(aerovm_net_stack_t *s, aerovm_net_host_t *host);
void aerovm_net_stack_config(aerovm_net_stack_t *s, uint32_t guest_ip, uint32_t gateway_ip,
                              uint32_t subnet_mask, uint32_t dns_ip);
void aerovm_net_stack_set_macs(aerovm_net_stack_t *s, const uint8_t guest_mac[6], const uint8_t gateway_mac[6]);
void aerovm_net_stack_get_mac(const aerovm_net_stack_t *s, uint8_t out[6]);
aerovm_net_backend_t *aerovm_net_stack_backend(aerovm_net_stack_t *s);
size_t aerovm_net_stack_handle_frame(aerovm_net_stack_t *s, const uint8_t *frame, size_t len);
bool aerovm_net_stack_has_frame(const aerovm_net_stack_t *s);
size_t aerovm_net_stack_pop_frame(aerovm_net_stack_t *s, uint8_t *buf, size_t cap);
bool aerovm_net_stack_send_udp(aerovm_net_stack_t *s, uint32_t src_ip, uint16_t src_port,
                                uint32_t dst_ip, uint16_t dst_port, const uint8_t *data, size_t len);
bool aerovm_net_stack_send_tcp(aerovm_net_stack_t *s, uint32_t src_ip, uint16_t src_port,
                                uint32_t dst_ip, uint16_t dst_port, uint8_t flags, uint32_t seq, uint32_t ack,
                                uint16_t window, const uint8_t *data, size_t len);
bool aerovm_net_stack_send_icmp_echo_reply(aerovm_net_stack_t *s, uint32_t src_ip, uint32_t dst_ip,
                                            uint16_t id, uint16_t seq, const uint8_t *data, size_t len);
void aerovm_net_stack_get_stats(const aerovm_net_stack_t *s, aerovm_net_stack_stats_t *out);
/* Attach a POSIX host socket backend (DNS resolver, UDP datagram NAT, TCP stream proxy).
 * Returns false on platforms without host socket support. */
bool aerovm_net_stack_attach_host_network(aerovm_net_stack_t *stack);
uint32_t aerovm_net_stack_get_guest_ip(const aerovm_net_stack_t *s);
uint32_t aerovm_net_stack_get_gateway_ip(const aerovm_net_stack_t *s);
bool aerovm_net_stack_send_arp_request(aerovm_net_stack_t *s, uint32_t target_ip);
/* QEMU-compatible inbound TCP/UDP host port forwarding (e.g. "tcp::2222-:22" or "2222:22") */
bool aerovm_net_stack_add_hostfwd(aerovm_net_stack_t *stack, bool is_udp,
                                   uint32_t bind_ip, uint16_t host_port,
                                   uint32_t guest_ip, uint16_t guest_port,
                                   uint16_t *out_bound_port);
bool aerovm_net_stack_parse_hostfwd(aerovm_net_stack_t *stack, const char *spec,
                                     uint16_t *out_bound_port);
/* Linux /dev/net/tun raw L2 TAP backend */
aerovm_net_backend_t *aerovm_net_tap_create(const char *ifname, char *out_ifname, size_t out_cap);
void aerovm_net_tap_destroy(aerovm_net_backend_t *backend);

/* --- Host Directory Passthrough: In-Process VirtIO-FS (ID 26, FUSE 7.31) & VirtIO-9P (ID 9, 9P2000.L) --- */
#define AEROVM_VIRTIO_FS_BASE_ADDR  0x10015000ULL
#define AEROVM_VIRTIO_FS_STRIDE     0x1000ULL
#define AEROVM_VIRTIO_FS_BASE_IRQ   23
#define AEROVM_VIRTIO_FS_MAX_SLOTS  4
#define AEROVM_VIRTIO_9P_BASE_ADDR  0x10019000ULL
#define AEROVM_VIRTIO_9P_STRIDE     0x1000ULL
#define AEROVM_VIRTIO_9P_BASE_IRQ   27
#define AEROVM_VIRTIO_9P_MAX_SLOTS  4
typedef struct aerovm_virtio_fs aerovm_virtio_fs_t;
typedef struct aerovm_virtio_9p aerovm_virtio_9p_t;
aerovm_virtio_fs_t *aerovm_virtio_fs_create(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                              int irq, uint64_t base_addr,
                                              const char *host_dir, const char *mount_tag,
                                              bool read_only);
void aerovm_virtio_fs_destroy(aerovm_virtio_fs_t *fs);
aerovm_device_t *aerovm_virtio_fs_device(aerovm_virtio_fs_t *fs);
aerovm_virtio_9p_t *aerovm_virtio_9p_create(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                              int irq, uint64_t base_addr,
                                              const char *host_dir, const char *mount_tag,
                                              bool read_only);
void aerovm_virtio_9p_destroy(aerovm_virtio_9p_t *p9);
aerovm_device_t *aerovm_virtio_9p_device(aerovm_virtio_9p_t *p9);

/* --- Pure-C zlib/DEFLATE helpers (stored/fixed-Huffman compress + full inflate) --- */
uint32_t aerovm_crc32(const void *data, size_t len);
uint8_t *aerovm_zlib_compress_stored(const void *src, size_t len, size_t *out_len);
uint8_t *aerovm_zlib_compress(const void *src, size_t len, size_t *out_len);
uint8_t *aerovm_zlib_decompress(const void *data, size_t len, size_t *out_len, size_t max_out);
/* RFC1952 gzip decompression (single member, up to 512 MiB) used for compressed firmware/initrd assets. */
uint8_t *aerovm_gzip_decompress(const void *data, size_t len, size_t *out_len);

/* --- Pure-C virtual disk image probe/open (raw, gzip, svhd, qcow2, vhd, vhdx, vmdk, vdi) --- */
typedef enum aerovm_disk_image_format {
    AEROVM_DISK_IMG_UNKNOWN = 0,
    AEROVM_DISK_IMG_RAW,
    AEROVM_DISK_IMG_GZIP,
    AEROVM_DISK_IMG_SVHD,
    AEROVM_DISK_IMG_QCOW2,
    AEROVM_DISK_IMG_VHD,
    AEROVM_DISK_IMG_VHDX,
    AEROVM_DISK_IMG_VMDK,
    AEROVM_DISK_IMG_VDI
} aerovm_disk_image_format_t;
typedef struct aerovm_disk_image_info {
    aerovm_disk_image_format_t format;
    uint64_t virtual_size_bytes;
    bool exact_size;
    bool read_only;
} aerovm_disk_image_info_t;
bool aerovm_disk_image_probe(const char *path, aerovm_disk_image_info_t *out);
aerovm_block_backend_t *aerovm_block_backend_open_image(const char *path, bool read_only,
                                                          aerovm_disk_image_format_t *out_format);
const char *aerovm_disk_image_format_name(aerovm_disk_image_format_t format);

/* --- Pure-C host audio channel, mixer ring and IMA-ADPCM codec --- */
typedef struct aerovm_audio_channel aerovm_audio_channel_t;
aerovm_audio_channel_t *aerovm_audio_channel_create(uint32_t capacity_frames);
void aerovm_audio_channel_destroy(aerovm_audio_channel_t *ch);
void aerovm_audio_channel_set_stream_active(aerovm_audio_channel_t *ch, bool playback, bool capture);
bool aerovm_audio_channel_is_playback_active(const aerovm_audio_channel_t *ch);
bool aerovm_audio_channel_is_capture_active(const aerovm_audio_channel_t *ch);
void aerovm_audio_channel_close(aerovm_audio_channel_t *ch);
bool aerovm_audio_channel_is_closed(const aerovm_audio_channel_t *ch);
void aerovm_audio_channel_reset(aerovm_audio_channel_t *ch);
int aerovm_audio_channel_write_playback_le(aerovm_audio_channel_t *ch, const void *pcm, size_t bytes,
                                            uint32_t sample_rate, uint32_t channels);
int aerovm_audio_channel_write_playback_frames(aerovm_audio_channel_t *ch, const int16_t *pcm, size_t frames,
                                                 uint32_t sample_rate, uint32_t channels);
size_t aerovm_audio_channel_read_playback_frames(aerovm_audio_channel_t *ch, int16_t *dst_stereo, size_t max_frames);
size_t aerovm_audio_channel_available_playback_frames(const aerovm_audio_channel_t *ch);
int aerovm_audio_channel_push_capture_frames(aerovm_audio_channel_t *ch, const int16_t *pcm, size_t frames, uint32_t channels);
size_t aerovm_audio_channel_read_capture_frames(aerovm_audio_channel_t *ch, int16_t *dst, size_t frames,
                                                 uint32_t sample_rate, uint32_t channels);
size_t aerovm_audio_channel_read_capture_bytes_le(aerovm_audio_channel_t *ch, void *dst, size_t bytes,
                                                   uint32_t sample_rate, uint32_t channels);
size_t aerovm_audio_channel_available_capture_frames(const aerovm_audio_channel_t *ch);
bool aerovm_audio_channel_make_host(aerovm_audio_channel_t *ch, aerovm_audio_host_t *out_host);
void aerovm_audio_channel_host_bind(aerovm_audio_channel_t *ch, aerovm_audio_host_t *host);
int aerovm_ima_adpcm_encoded_size(int frame_samples_per_ch, int channels);
int aerovm_ima_adpcm_encode_frame(const int16_t *pcm, int pcm_offset, int frame_samples_per_ch, int channels,
                                   uint8_t *out, int out_cap);
int aerovm_ima_adpcm_decode_frame(const uint8_t *in, int in_len, int frame_samples_per_ch, int channels,
                                   int16_t *pcm_out, int pcm_capacity);
int aerovm_ima_adpcm_decode_silence(int16_t *pcm_out, int frame_samples_per_ch, int channels);


#ifdef __cplusplus
}
#endif

#endif /* AEROVM_DEVICES_H */
