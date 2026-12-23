#ifndef AEROVM_PLATFORM_INTERNAL_H
#define AEROVM_PLATFORM_INTERNAL_H

#include "aerovm.h"
#include <stdint.h>

uint64_t aerovm_host_monotonic_ns(void);
uint64_t aerovm_host_epoch_ns(void);
void aerovm_platform_machine_cleanup(aerovm_machine_t *machine);
void *aerovm_machine_get_platform_bus(const aerovm_machine_t *machine);
void aerovm_machine_set_platform_bus(aerovm_machine_t *machine, void *bus);
bool aerovm_machine_mmio_try_lockfree(aerovm_machine_t *machine, bool is_read,
                                      uint64_t phys_addr, uint32_t width, uint64_t write_val,
                                      uint64_t *out_read_val);

uint32_t aerovm_machine_configure_vram(aerovm_machine_t *machine, uint64_t base_addr,
                                        uint32_t width, uint32_t height, uint32_t aperture_bytes,
                                        bool clear_memory);
uint32_t *aerovm_machine_vram_pixels(aerovm_machine_t *machine, uint32_t *out_width,
                                      uint32_t *out_height, uint64_t *out_aperture_bytes);
void aerovm_machine_vram_mark_written(aerovm_machine_t *machine, bool has_writes);
bool aerovm_machine_vram_has_writes(const aerovm_machine_t *machine);
bool aerovm_machine_vram_consume_dirty(aerovm_machine_t *machine,
                                        uint64_t *out_dirty_tiles,
                                        size_t max_tile_words);
bool aerovm_machine_set_vram_alias(aerovm_machine_t *machine, uint64_t alias_base);
aerovm_machine_t *aerovm_framebuffer_machine(const aerovm_framebuffer_t *fb);

bool aerovm_machine_bind_fast_uart(aerovm_machine_t *machine, uint64_t base_addr,
                                   bool tx_enabled, bool rx_pending,
                                   void (*flush_fn)(void *ctx),
                                   void (*unbind_fn)(void *ctx),
                                   void *ctx);
void aerovm_machine_unbind_fast_uart(aerovm_machine_t *machine, void *ctx);
void aerovm_machine_set_fast_uart_state(aerovm_machine_t *machine, void *ctx,
                                        bool tx_enabled, bool rx_pending);
size_t aerovm_machine_drain_fast_uart_tx(aerovm_machine_t *machine, uint8_t *dst, size_t cap);
uint64_t aerovm_machine_fast_uart_base(const aerovm_machine_t *machine);
void aerovm_machine_flush_fast_uart(aerovm_machine_t *machine);

void aerovm_uart_bind_machine(aerovm_uart_t *uart, aerovm_machine_t *machine);
void aerovm_uart_unbind_machine(aerovm_uart_t *uart, aerovm_machine_t *machine);
void aerovm_uart_flush_fast_tx(aerovm_uart_t *uart);

bool aerovm_machine_pflash_configure(aerovm_machine_t *machine, int slot, uint64_t base,
                                      uint64_t size, const uint8_t *fill_per_64k);
void aerovm_machine_pflash_set_array(aerovm_machine_t *machine, int slot, bool array_mode);
void aerovm_machine_pflash_fill_range(aerovm_machine_t *machine, int slot, uint64_t offset,
                                       uint64_t len, uint8_t fill_byte);
void aerovm_machine_pflash_patch(aerovm_machine_t *machine, int slot, uint64_t offset,
                                  const uint8_t *data, size_t len);

#endif
