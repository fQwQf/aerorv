#ifndef OCRISCV_PLATFORM_INTERNAL_H
#define OCRISCV_PLATFORM_INTERNAL_H

#include "ocriscv.h"
#include <stdint.h>

uint64_t ocriscv_host_monotonic_ns(void);
uint64_t ocriscv_host_epoch_ns(void);
void ocriscv_platform_machine_cleanup(ocriscv_machine_t *machine);
void *ocriscv_machine_get_platform_bus(const ocriscv_machine_t *machine);
void ocriscv_machine_set_platform_bus(ocriscv_machine_t *machine, void *bus);

uint32_t ocriscv_machine_configure_vram(ocriscv_machine_t *machine, uint64_t base_addr,
                                        uint32_t width, uint32_t height, uint32_t aperture_bytes,
                                        bool clear_memory);
uint32_t *ocriscv_machine_vram_pixels(ocriscv_machine_t *machine, uint32_t *out_width,
                                      uint32_t *out_height, uint64_t *out_aperture_bytes);
void ocriscv_machine_vram_mark_written(ocriscv_machine_t *machine, bool has_writes);

bool ocriscv_machine_pflash_configure(ocriscv_machine_t *machine, int slot, uint64_t base,
                                      uint64_t size, const uint8_t *fill_per_64k);
void ocriscv_machine_pflash_set_array(ocriscv_machine_t *machine, int slot, bool array_mode);
void ocriscv_machine_pflash_fill_range(ocriscv_machine_t *machine, int slot, uint64_t offset,
                                       uint64_t len, uint8_t fill_byte);
void ocriscv_machine_pflash_patch(ocriscv_machine_t *machine, int slot, uint64_t offset,
                                  const uint8_t *data, size_t len);

#endif
