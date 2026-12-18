/* Pure-C Intel StrataFlash CFI01 parallel NOR flash with sparse 4 KiB pages. */
#include "ocriscv_platform_internal.h"
#include "ocriscv_snap_codec.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PF_PAGE_SIZE      4096U
#define PF_PAGE_SHIFT     12U
#define PF_SECTOR_SIZE    (256U * 1024U)
#define PF_CHUNK_64K      (64U * 1024U)
#define PF_WBUF_MAX_WORDS 32U
#define PF_MANUFACTURER_ID 0x89U
#define PF_DEVICE_ID       0x18U
#define PF_STATUS_READY        0x80U
#define PF_STATUS_ERASE_ERROR  0x20U
#define PF_STATUS_PROG_ERROR   0x10U
#define PF_STATUS_LOCK_ERROR   0x02U
#define PF_CMD_READ_ARRAY_FF 0xFFU
#define PF_CMD_READ_ARRAY_00 0x00U
#define PF_CMD_READ_ID       0x90U
#define PF_CMD_CFI_QUERY     0x98U
#define PF_CMD_READ_STATUS   0x70U
#define PF_CMD_CLEAR_STATUS  0x50U
#define PF_CMD_LOCK_SETUP    0x60U
#define PF_CMD_BLOCK_ERASE   0x20U
#define PF_CMD_WORD_PROGRAM  0x40U
#define PF_CMD_WORD_PROG_ALT 0x10U
#define PF_CMD_WRITE_BUFFER  0xE8U
#define PF_CMD_CONFIRM       0xD0U
#define PF_CMD_LOCK_CONFIRM  0x01U
#define PF_CMD_LOCK_DOWN     0x2FU

typedef struct ocriscv_pflash {
    ocriscv_device_t dev;
    ocriscv_machine_t *machine;
    int slot;
    uint32_t size;
    uint32_t page_count;
    bool read_only;
    uint8_t **pages;
    uint8_t *default_fill;
    uint8_t cfi_table[0x40];
    uint32_t mode;
    uint32_t wcycle;
    uint32_t active_cmd;
    uint8_t status;
    int32_t wbuf_remaining;
    int32_t wbuf_count;
    uint64_t wbuf_offsets[PF_WBUF_MAX_WORDS];
    uint64_t wbuf_values[PF_WBUF_MAX_WORDS];
    uint8_t wbuf_widths[PF_WBUF_MAX_WORDS];
    bool dirty;
    uint64_t dirty_generation;
    uint64_t last_dirty_ns;
    ocriscv_pflash_observer_t obs;
} ocriscv_pflash_t;

static inline uint32_t pf_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline uint64_t pf_le64(const uint8_t *p) {
    return (uint64_t)pf_le32(p) | ((uint64_t)pf_le32(p + 4) << 32);
}
static inline uint32_t pf_interleave(uint8_t b) {
    uint32_t v = b;
    return v | (v << 16);
}
static bool pf_validate_geometry(uint32_t size) {
    return size >= PF_SECTOR_SIZE && (size % PF_SECTOR_SIZE) == 0U && (size & (size - 1U)) == 0U;
}
static void pf_build_cfi_table(ocriscv_pflash_t *pf) {
    uint8_t *t = pf->cfi_table;
    memset(t, 0, sizeof(pf->cfi_table));
    t[0x00] = PF_MANUFACTURER_ID; t[0x01] = PF_DEVICE_ID;
    t[0x10] = 'Q'; t[0x11] = 'R'; t[0x12] = 'Y';
    t[0x13] = 0x01; t[0x14] = 0x00;
    t[0x15] = 0x31; t[0x16] = 0x00;
    t[0x17] = 0x00; t[0x18] = 0x00; t[0x19] = 0x00; t[0x1A] = 0x00;
    t[0x1B] = 0x45; t[0x1C] = 0x55; t[0x1D] = 0x00; t[0x1E] = 0x00;
    t[0x1F] = 0x01; t[0x20] = 0x01; t[0x21] = 0x01; t[0x22] = 0x00;
    t[0x23] = 0x00; t[0x24] = 0x00; t[0x25] = 0x00; t[0x26] = 0x00;
    int log2 = 0;
    uint32_t v = pf->size;
    while ((v >> 1) != 0U) { v >>= 1; log2++; }
    uint32_t num_sectors = pf->size / PF_SECTOR_SIZE;
    uint32_t sector_blocks_minus1 = num_sectors - 1U;
    uint32_t sector_units_256 = PF_SECTOR_SIZE / 256U;
    t[0x27] = (uint8_t)(log2 & 0xFF);
    t[0x28] = 0x02; t[0x29] = 0x00;
    t[0x2A] = 0x07; t[0x2B] = 0x00;
    t[0x2C] = 0x01;
    t[0x2D] = (uint8_t)(sector_blocks_minus1 & 0xFFU);
    t[0x2E] = (uint8_t)((sector_blocks_minus1 >> 8) & 0xFFU);
    t[0x2F] = (uint8_t)(sector_units_256 & 0xFFU);
    t[0x30] = (uint8_t)((sector_units_256 >> 8) & 0xFFU);
    t[0x31] = 'P'; t[0x32] = 'R'; t[0x33] = 'I'; t[0x34] = '1'; t[0x35] = '0';
    t[0x3F] = 0x01;
}
static bool pf_is_array_mode(const ocriscv_pflash_t *pf) {
    return pf->mode == OCRISCV_PFLASH_MODE_READ_ARRAY && pf->wcycle == 0U;
}
static void pf_mark_dirty(ocriscv_pflash_t *pf) {
    pf->dirty = true;
    pf->last_dirty_ns = ocriscv_host_monotonic_ns();
    pf->dirty_generation++;
}
static void pf_notify_mode(ocriscv_pflash_t *pf, bool was_array) {
    bool now_array = pf_is_array_mode(pf);
    if (was_array != now_array) {
        if (pf->machine != NULL) ocriscv_machine_pflash_set_array(pf->machine, pf->slot, now_array);
        if (pf->obs.on_mode) pf->obs.on_mode(pf->obs.user, now_array);
    }
}
static uint8_t pf_raw_byte(const ocriscv_pflash_t *pf, uint32_t off) {
    if (off >= pf->size) return 0xFFU;
    uint32_t p = off >> PF_PAGE_SHIFT;
    const uint8_t *pg = pf->pages[p];
    return pg != NULL ? pg[off & (PF_PAGE_SIZE - 1U)] : pf->default_fill[p];
}
static uint8_t *pf_writable_page(ocriscv_pflash_t *pf, uint32_t page_index) {
    uint8_t *pg = pf->pages[page_index];
    if (pg == NULL) {
        pg = (uint8_t *)malloc(PF_PAGE_SIZE);
        if (pg == NULL) return NULL;
        memset(pg, pf->default_fill[page_index], PF_PAGE_SIZE);
        pf->pages[page_index] = pg;
    }
    return pg;
}
static int pf_apply_nor(ocriscv_pflash_t *pf, uint64_t offset, uint32_t width, uint64_t value,
                        uint8_t *out_result, bool *out_changed) {
    bool changed = false;
    for (uint32_t i = 0; i < width; ++i) {
        uint64_t pos = offset + i;
        uint8_t prog = 0xFFU;
        if (pos < pf->size) {
            uint8_t nv = (uint8_t)((value >> (i * 8U)) & 0xFFU);
            uint32_t off = (uint32_t)pos;
            uint8_t old = pf_raw_byte(pf, off);
            prog = (uint8_t)(old & nv);
            if (prog != old) {
                uint32_t p = off >> PF_PAGE_SHIFT;
                uint8_t *pg = pf_writable_page(pf, p);
                if (pg == NULL) return -1;
                pg[off & (PF_PAGE_SIZE - 1U)] = prog;
                changed = true;
            }
        }
        if (out_result != NULL) out_result[i] = prog;
    }
    if (out_changed != NULL) *out_changed = changed;
    return changed ? 1 : 0;
}
static void pf_program(ocriscv_pflash_t *pf, uint64_t offset, uint32_t width, uint64_t value) {
    if (pf->read_only || width == 0U) return;
    if (width > 8U) width = 8U;
    uint8_t result[8];
    bool changed = false;
    memset(result, 0xFF, sizeof(result));
    int rc = pf_apply_nor(pf, offset, width, value, result, &changed);
    if (rc > 0 && pf->machine != NULL) ocriscv_machine_pflash_patch(pf->machine, pf->slot, offset, result, width);
    pf_mark_dirty(pf);
    if (pf->obs.on_bytes) pf->obs.on_bytes(pf->obs.user, offset, result, width);
}
static void pf_commit_write_buffer(ocriscv_pflash_t *pf) {
    if (pf->wbuf_count <= 0 || pf->read_only) return;
    int32_t count = pf->wbuf_count;
    if (count > (int32_t)PF_WBUF_MAX_WORDS) count = (int32_t)PF_WBUF_MAX_WORDS;
    bool contiguous = true;
    size_t total = 0;
    uint64_t expected = pf->wbuf_offsets[0];
    for (int32_t i = 0; i < count; ++i) {
        uint32_t w = pf->wbuf_widths[i] & 0xFFU;
        if (pf->wbuf_offsets[i] != expected) contiguous = false;
        expected += w;
        total += w;
    }
    if (contiguous && total > 0) {
        uint8_t *combined = (uint8_t *)malloc(total);
        if (combined) {
            size_t cursor = 0;
            for (int32_t i = 0; i < count; ++i) {
                uint32_t w = pf->wbuf_widths[i] & 0xFFU;
                if (w > 8U) w = 8U;
                uint8_t result[8];
                memset(result, 0xFF, sizeof(result));
                bool changed = false;
                int rc = pf_apply_nor(pf, pf->wbuf_offsets[i], w, pf->wbuf_values[i], result, &changed);
                if (rc > 0 && pf->machine != NULL) {
                    ocriscv_machine_pflash_patch(pf->machine, pf->slot, pf->wbuf_offsets[i], result, w);
                }
                if (cursor + w <= total) memcpy(combined + cursor, result, w);
                cursor += w;
            }
            pf_mark_dirty(pf);
            if (pf->obs.on_bytes) pf->obs.on_bytes(pf->obs.user, pf->wbuf_offsets[0], combined, total);
            free(combined);
            return;
        }
    }
    pf_mark_dirty(pf);
    for (int32_t i = 0; i < count; ++i) {
        uint32_t w = pf->wbuf_widths[i] & 0xFFU;
        if (w == 0U || w > 8U) continue;
        uint8_t result[8];
        memset(result, 0xFF, sizeof(result));
        bool changed = false;
        int rc = pf_apply_nor(pf, pf->wbuf_offsets[i], w, pf->wbuf_values[i], result, &changed);
        if (rc > 0 && pf->machine != NULL) {
            ocriscv_machine_pflash_patch(pf->machine, pf->slot, pf->wbuf_offsets[i], result, w);
        }
        if (pf->obs.on_bytes) pf->obs.on_bytes(pf->obs.user, pf->wbuf_offsets[i], result, w);
    }
}
static void pf_erase_sector(ocriscv_pflash_t *pf, uint64_t sector_offset) {
    if (sector_offset + PF_SECTOR_SIZE > pf->size) return;
    uint32_t first_page = (uint32_t)(sector_offset >> PF_PAGE_SHIFT);
    uint32_t pages_in_sector = PF_SECTOR_SIZE >> PF_PAGE_SHIFT;
    for (uint32_t p = first_page; p < first_page + pages_in_sector; ++p) {
        if (pf->pages[p] != NULL) {
            free(pf->pages[p]);
            pf->pages[p] = NULL;
        }
        pf->default_fill[p] = 0xFFU;
    }
    if (pf->machine != NULL) ocriscv_machine_pflash_fill_range(pf->machine, pf->slot, sector_offset, PF_SECTOR_SIZE, 0xFFU);
    pf_mark_dirty(pf);
    if (pf->obs.on_fill) pf->obs.on_fill(pf->obs.user, sector_offset, PF_SECTOR_SIZE, 0xFFU);
}
static uint64_t pf_read8_impl(const ocriscv_pflash_t *pf, uint64_t offset);
static uint32_t pf_nonarray_word32(const ocriscv_pflash_t *pf, uint64_t aligned_offset) {
    if (pf->wcycle > 0U || pf->mode == OCRISCV_PFLASH_MODE_READ_STATUS) return pf_interleave(pf->status);
    if (pf->mode == OCRISCV_PFLASH_MODE_READ_ID) {
        uint64_t block_word_off = aligned_offset & ((uint64_t)PF_SECTOR_SIZE - 1ULL);
        if (block_word_off == 0x00ULL) return pf_interleave(PF_MANUFACTURER_ID);
        if (block_word_off == 0x04ULL) return pf_interleave(PF_DEVICE_ID);
        return 0U;
    }
    if (pf->mode == OCRISCV_PFLASH_MODE_CFI_QUERY) {
        uint64_t word_idx = (aligned_offset & ((uint64_t)PF_SECTOR_SIZE - 1ULL)) >> 2;
        if (word_idx < sizeof(pf->cfi_table)) return pf_interleave(pf->cfi_table[word_idx]);
        return 0U;
    }
    return 0U;
}
static uint64_t pf_read32_impl(const ocriscv_pflash_t *pf, uint64_t offset) {
    if (offset + 4ULL > pf->size) return 0xFFFFFFFFULL;
    if (pf_is_array_mode(pf)) {
        uint32_t off = (uint32_t)offset;
        return (uint64_t)pf_raw_byte(pf, off) | ((uint64_t)pf_raw_byte(pf, off + 1U) << 8) |
               ((uint64_t)pf_raw_byte(pf, off + 2U) << 16) | ((uint64_t)pf_raw_byte(pf, off + 3U) << 24);
    }
    if ((offset & 3ULL) == 0ULL) return pf_nonarray_word32(pf, offset);
    return (uint64_t)pf_read8_impl(pf, offset) | ((uint64_t)pf_read8_impl(pf, offset + 1ULL) << 8) |
           ((uint64_t)pf_read8_impl(pf, offset + 2ULL) << 16) | ((uint64_t)pf_read8_impl(pf, offset + 3ULL) << 24);
}
static uint64_t pf_read8_impl(const ocriscv_pflash_t *pf, uint64_t offset) {
    if (offset >= pf->size) return 0xFFU;
    if (pf_is_array_mode(pf)) return pf_raw_byte(pf, (uint32_t)offset);
    uint32_t word = pf_nonarray_word32(pf, offset & ~3ULL);
    return (word >> ((offset & 3ULL) * 8ULL)) & 0xFFU;
}
static uint64_t pf_read16_impl(const ocriscv_pflash_t *pf, uint64_t offset) {
    if (offset + 2ULL > pf->size) return 0xFFFFU;
    if (pf_is_array_mode(pf)) {
        uint32_t off = (uint32_t)offset;
        return (uint64_t)pf_raw_byte(pf, off) | ((uint64_t)pf_raw_byte(pf, off + 1U) << 8);
    }
    return pf_read8_impl(pf, offset) | (pf_read8_impl(pf, offset + 1ULL) << 8);
}
static uint64_t pf_read_op(void *ctx, uint64_t off, uint32_t width) {
    const ocriscv_pflash_t *pf = (const ocriscv_pflash_t *)ctx;
    switch (width) {
    case 1: return pf_read8_impl(pf, off);
    case 2: return pf_read16_impl(pf, off);
    case 4: return pf_read32_impl(pf, off);
    case 8: {
        if (off + 8ULL > pf->size) return 0xFFFFFFFFFFFFFFFFULL;
        uint64_t lo = pf_read32_impl(pf, off) & 0xFFFFFFFFULL;
        uint64_t hi = pf_read32_impl(pf, off + 4ULL) & 0xFFFFFFFFULL;
        return lo | (hi << 32);
    }
    default: return 0ULL;
    }
}
static void pf_handle_write(ocriscv_pflash_t *pf, uint64_t offset, uint32_t width, uint64_t value) {
    if (offset >= pf->size || width == 0U || offset + width > pf->size) return;
    bool prev_array = pf_is_array_mode(pf);
    if (pf->wcycle == 0U) {
        uint8_t cmd = (uint8_t)(value & 0xFFU);
        switch (cmd) {
        case PF_CMD_READ_ARRAY_FF:
        case PF_CMD_READ_ARRAY_00:
            pf->mode = OCRISCV_PFLASH_MODE_READ_ARRAY; pf->active_cmd = 0U; pf->wcycle = 0U; break;
        case PF_CMD_READ_ID:
            pf->mode = OCRISCV_PFLASH_MODE_READ_ID; pf->active_cmd = PF_CMD_READ_ID; pf->wcycle = 0U; break;
        case PF_CMD_CFI_QUERY:
            pf->mode = OCRISCV_PFLASH_MODE_CFI_QUERY; pf->active_cmd = PF_CMD_CFI_QUERY; pf->wcycle = 0U; break;
        case PF_CMD_READ_STATUS:
            pf->mode = OCRISCV_PFLASH_MODE_READ_STATUS; pf->active_cmd = PF_CMD_READ_STATUS; pf->wcycle = 0U; break;
        case PF_CMD_CLEAR_STATUS:
            pf->status = PF_STATUS_READY; pf->mode = OCRISCV_PFLASH_MODE_READ_ARRAY; pf->active_cmd = 0U; pf->wcycle = 0U; break;
        case PF_CMD_LOCK_SETUP:
            pf->active_cmd = PF_CMD_LOCK_SETUP; pf->mode = OCRISCV_PFLASH_MODE_READ_STATUS; pf->wcycle = 1U; pf->status |= PF_STATUS_READY; break;
        case PF_CMD_BLOCK_ERASE:
            pf->active_cmd = PF_CMD_BLOCK_ERASE; pf->mode = OCRISCV_PFLASH_MODE_READ_STATUS; pf->wcycle = 1U; pf->status |= PF_STATUS_READY; break;
        case PF_CMD_WORD_PROGRAM:
        case PF_CMD_WORD_PROG_ALT:
            pf->active_cmd = PF_CMD_WORD_PROGRAM; pf->mode = OCRISCV_PFLASH_MODE_READ_STATUS; pf->wcycle = 1U; pf->status |= PF_STATUS_READY; break;
        case PF_CMD_WRITE_BUFFER:
            pf->active_cmd = PF_CMD_WRITE_BUFFER; pf->mode = OCRISCV_PFLASH_MODE_READ_STATUS; pf->wcycle = 1U;
            pf->wbuf_remaining = 0; pf->wbuf_count = 0; pf->status |= PF_STATUS_READY; break;
        default:
            pf->mode = OCRISCV_PFLASH_MODE_READ_ARRAY; pf->active_cmd = 0U; pf->wcycle = 0U; break;
        }
    } else if (pf->wcycle == 1U) {
        if (pf->active_cmd == PF_CMD_LOCK_SETUP) {
            uint8_t confirm = (uint8_t)(value & 0xFFU);
            if (confirm == PF_CMD_CONFIRM || confirm == PF_CMD_LOCK_CONFIRM || confirm == PF_CMD_LOCK_DOWN) {
                pf->status = PF_STATUS_READY; pf->mode = OCRISCV_PFLASH_MODE_READ_STATUS;
            } else if (confirm == PF_CMD_READ_ARRAY_FF) {
                pf->mode = OCRISCV_PFLASH_MODE_READ_ARRAY;
            } else {
                pf->status = PF_STATUS_READY | PF_STATUS_PROG_ERROR; pf->mode = OCRISCV_PFLASH_MODE_READ_STATUS;
            }
            pf->wcycle = 0U; pf->active_cmd = 0U;
        } else if (pf->active_cmd == PF_CMD_BLOCK_ERASE) {
            uint8_t confirm = (uint8_t)(value & 0xFFU);
            if (confirm == PF_CMD_CONFIRM) {
                if (pf->read_only) pf->status = PF_STATUS_READY | PF_STATUS_PROG_ERROR;
                else {
                    uint64_t sector_offset = offset & ~((uint64_t)PF_SECTOR_SIZE - 1ULL);
                    pf_erase_sector(pf, sector_offset);
                    pf->status = PF_STATUS_READY;
                }
                pf->mode = OCRISCV_PFLASH_MODE_READ_STATUS;
            } else if (confirm == PF_CMD_READ_ARRAY_FF) {
                pf->mode = OCRISCV_PFLASH_MODE_READ_ARRAY;
            } else {
                pf->status = PF_STATUS_READY | PF_STATUS_ERASE_ERROR | PF_STATUS_PROG_ERROR;
                pf->mode = OCRISCV_PFLASH_MODE_READ_STATUS;
            }
            pf->wcycle = 0U; pf->active_cmd = 0U;
        } else if (pf->active_cmd == PF_CMD_WORD_PROGRAM) {
            if (pf->read_only) pf->status = PF_STATUS_READY | PF_STATUS_PROG_ERROR;
            else { pf_program(pf, offset, width, value); pf->status = PF_STATUS_READY; }
            pf->wcycle = 0U; pf->active_cmd = 0U; pf->mode = OCRISCV_PFLASH_MODE_READ_STATUS;
        } else if (pf->active_cmd == PF_CMD_WRITE_BUFFER) {
            int32_t count_minus1 = (width == 1U) ? (int32_t)(value & 0xFFU) : (int32_t)(value & 0xFFFFU);
            if (count_minus1 < 0 || (uint32_t)count_minus1 >= PF_WBUF_MAX_WORDS) {
                pf->status = PF_STATUS_READY | PF_STATUS_PROG_ERROR;
                pf->wcycle = 0U; pf->active_cmd = 0U; pf->mode = OCRISCV_PFLASH_MODE_READ_STATUS;
            } else {
                pf->wbuf_remaining = count_minus1 + 1; pf->wbuf_count = 0; pf->wcycle = 2U;
            }
        } else {
            pf->wcycle = 0U; pf->active_cmd = 0U; pf->mode = OCRISCV_PFLASH_MODE_READ_ARRAY;
        }
    } else if (pf->wcycle == 2U && pf->active_cmd == PF_CMD_WRITE_BUFFER) {
        if ((uint32_t)pf->wbuf_count < PF_WBUF_MAX_WORDS) {
            int32_t i = pf->wbuf_count++;
            pf->wbuf_offsets[i] = offset;
            pf->wbuf_values[i] = value;
            pf->wbuf_widths[i] = (uint8_t)width;
        }
        pf->wbuf_remaining--;
        if (pf->wbuf_remaining <= 0) pf->wcycle = 3U;
    } else if (pf->wcycle == 3U && pf->active_cmd == PF_CMD_WRITE_BUFFER) {
        uint8_t confirm = (uint8_t)(value & 0xFFU);
        if (confirm == PF_CMD_CONFIRM) {
            if (pf->read_only) pf->status = PF_STATUS_READY | PF_STATUS_PROG_ERROR;
            else { pf_commit_write_buffer(pf); pf->status = PF_STATUS_READY; }
            pf->mode = OCRISCV_PFLASH_MODE_READ_STATUS;
        } else if (confirm == PF_CMD_READ_ARRAY_FF) {
            pf->mode = OCRISCV_PFLASH_MODE_READ_ARRAY;
        } else {
            pf->status = PF_STATUS_READY | PF_STATUS_PROG_ERROR;
            pf->mode = OCRISCV_PFLASH_MODE_READ_STATUS;
        }
        pf->wbuf_count = 0; pf->wbuf_remaining = 0; pf->wcycle = 0U; pf->active_cmd = 0U;
    } else {
        pf->wcycle = 0U; pf->active_cmd = 0U; pf->mode = OCRISCV_PFLASH_MODE_READ_ARRAY;
    }
    pf_notify_mode(pf, prev_array);
}
static void pf_write_op(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)ctx;
    if (width == 8U && pf->wcycle == 2U && pf->active_cmd == PF_CMD_WRITE_BUFFER && pf->wbuf_remaining >= 2) {
        pf_handle_write(pf, off, 4U, value & 0xFFFFFFFFULL);
        pf_handle_write(pf, off + 4ULL, 4U, value >> 32);
        return;
    }
    pf_handle_write(pf, off, width, value);
}
static void pf_reset_op(void *ctx) {
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)ctx;
    bool prev_array = pf_is_array_mode(pf);
    pf->mode = OCRISCV_PFLASH_MODE_READ_ARRAY; pf->wcycle = 0U; pf->active_cmd = 0U;
    pf->status = PF_STATUS_READY; pf->wbuf_remaining = 0; pf->wbuf_count = 0;
    memset(pf->wbuf_offsets, 0, sizeof(pf->wbuf_offsets));
    memset(pf->wbuf_values, 0, sizeof(pf->wbuf_values));
    memset(pf->wbuf_widths, 0, sizeof(pf->wbuf_widths));
    pf_notify_mode(pf, prev_array);
}
static const ocriscv_device_ops_t k_pf_ops = { .read = pf_read_op, .write = pf_write_op, .reset = pf_reset_op, .tick = NULL };

static bool pf_snap_save(void *user, uint8_t **out, size_t *out_len) {
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)user;
    if (pf == NULL || out == NULL) return false;
    snapw_t w; memset(&w, 0, sizeof(w));
    snapw_u32(&w, 0x50465331U); /* "PFS1" */
    snapw_u32(&w, pf->size);
    snapw_u32(&w, pf->page_count);
    uint8_t *tmp = (uint8_t *)malloc(PF_PAGE_SIZE);
    if (tmp == NULL) return false;
    for (uint32_t p = 0U; p < pf->page_count; ++p) {
        uint8_t fill = 0U; bool alloc = false;
        if (!ocriscv_pflash_get_page(pf, p, tmp, &fill, &alloc)) { free(tmp); free(w.data); return false; }
        snapw_u8(&w, alloc ? 1U : 0U);
        snapw_u8(&w, fill);
        if (alloc) snapw_put(&w, tmp, PF_PAGE_SIZE);
        if (w.fail) break;
    }
    free(tmp);
    ocriscv_pflash_state_t st;
    memset(&st, 0, sizeof(st));
    ocriscv_pflash_export_state(pf, &st);
    snapw_u32(&w, st.mode); snapw_u32(&w, st.wcycle); snapw_u32(&w, st.active_cmd);
    snapw_u32(&w, st.status); snapw_u32(&w, (uint32_t)st.wbuf_remaining);
    snapw_u32(&w, (uint32_t)st.wbuf_count); snapw_u8(&w, st.dirty ? 1U : 0U);
    for (uint32_t i = 0U; i < OCRISCV_PFLASH_WBUF_WORDS; ++i) {
        snapw_u64(&w, st.wbuf_offsets[i]);
        snapw_u64(&w, st.wbuf_values[i]);
        snapw_u8(&w, st.wbuf_widths[i]);
    }
    return snapw_finish(&w, out, out_len);
}
static bool pf_snap_load(void *user, const uint8_t *data, size_t len) {
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)user;
    if (pf == NULL || data == NULL) return false;
    snapr_t r; snapr_init(&r, data, len);
    if (snapr_u32(&r) != 0x50465331U) return false;
    uint32_t size = snapr_u32(&r), page_count = snapr_u32(&r);
    if (r.fail || size != pf->size || page_count != pf->page_count) return false;
    const uint8_t **pages = (const uint8_t **)calloc(page_count, sizeof(*pages));
    uint8_t **owned = (uint8_t **)calloc(page_count, sizeof(*owned));
    uint8_t *fills = (uint8_t *)malloc(page_count ? page_count : 1U);
    if (pages == NULL || owned == NULL || fills == NULL) {
        free(pages); free(owned); free(fills); return false;
    }
    bool ok = true;
    for (uint32_t p = 0U; p < page_count; ++p) {
        uint8_t marker = snapr_u8(&r), fill = snapr_u8(&r);
        fills[p] = fill;
        if (r.fail) { ok = false; break; }
        if (marker != 0U) {
            uint8_t *pg = (uint8_t *)malloc(PF_PAGE_SIZE);
            if (pg == NULL || !snapr_get(&r, pg, PF_PAGE_SIZE)) { free(pg); ok = false; break; }
            owned[p] = pg; pages[p] = pg;
        }
    }
    if (ok) {
        ocriscv_pflash_state_t st;
        memset(&st, 0, sizeof(st));
        st.mode = snapr_u32(&r); st.wcycle = snapr_u32(&r); st.active_cmd = snapr_u32(&r);
        st.status = snapr_u32(&r); st.wbuf_remaining = (int32_t)snapr_u32(&r);
        st.wbuf_count = (int32_t)snapr_u32(&r); st.dirty = snapr_u8(&r) != 0U;
        for (uint32_t i = 0U; i < OCRISCV_PFLASH_WBUF_WORDS; ++i) {
            st.wbuf_offsets[i] = snapr_u64(&r);
            st.wbuf_values[i] = snapr_u64(&r);
            st.wbuf_widths[i] = snapr_u8(&r);
        }
        if (r.fail || !ocriscv_pflash_import_sparse(pf, page_count, pages, fills, false, true)) ok = false;
        if (ok) ocriscv_pflash_import_state(pf, &st);
    }
    for (uint32_t p = 0U; p < page_count; ++p) free(owned[p]);
    free(owned); free(pages); free(fills);
    return ok;
}

ocriscv_pflash_t *ocriscv_pflash_create(ocriscv_machine_t *machine, int slot, uint64_t base_addr,
                                        uint32_t size_bytes, bool read_only, uint8_t initial_fill) {
    if (!pf_validate_geometry(size_bytes)) return NULL;
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)calloc(1, sizeof(*pf));
    if (pf == NULL) return NULL;
    pf->page_count = size_bytes >> PF_PAGE_SHIFT;
    pf->pages = (uint8_t **)calloc(pf->page_count, sizeof(uint8_t *));
    pf->default_fill = (uint8_t *)malloc(pf->page_count);
    if (pf->pages == NULL || pf->default_fill == NULL) {
        free(pf->pages); free(pf->default_fill); free(pf); return NULL;
    }
    memset(pf->default_fill, initial_fill, pf->page_count);
    pf->machine = machine; pf->slot = slot; pf->size = size_bytes;
    pf->read_only = read_only; pf->status = PF_STATUS_READY;
    pf->mode = OCRISCV_PFLASH_MODE_READ_ARRAY;
    pf_build_cfi_table(pf);
    pf->dev.ops = &k_pf_ops; pf->dev.ctx = pf; pf->dev.base = base_addr;
    pf->dev.size = size_bytes; pf->dev.name = read_only ? "pflash-ro" : "pflash";
    if (machine != NULL) {
        if (slot >= 0) {
            uint32_t num_chunks = size_bytes / PF_CHUNK_64K;
            uint8_t *fills = (uint8_t *)malloc(num_chunks > 0U ? num_chunks : 1U);
            if (fills != NULL) {
                for (uint32_t c = 0; c < num_chunks; ++c) {
                    uint32_t first = c * (PF_CHUNK_64K / PF_PAGE_SIZE);
                    bool all_zero = true;
                    for (uint32_t k = 0; k < PF_CHUNK_64K / PF_PAGE_SIZE; ++k) {
                        if (pf->default_fill[first + k] != 0U) { all_zero = false; break; }
                    }
                    fills[c] = all_zero ? 0x00U : 0xFFU;
                }
                ocriscv_machine_pflash_configure(machine, slot, base_addr, size_bytes, fills);
                if (initial_fill != 0xFFU) {
                    ocriscv_machine_pflash_fill_range(machine, slot, 0ULL, size_bytes, initial_fill);
                }
                free(fills);
            }
        }
    }
    if (machine != NULL && slot >= 0) {
        char snap_name[32];
        snprintf(snap_name, sizeof(snap_name), "pflash%d", slot);
        (void)ocriscv_snapshot_register(machine, snap_name, pf, pf_snap_save, pf_snap_load);
    }
    return pf;
}
void ocriscv_pflash_destroy(ocriscv_pflash_t *pf) {
    if (pf == NULL) return;
    if (pf->machine != NULL && pf->slot >= 0) {
        ocriscv_machine_pflash_set_array(pf->machine, pf->slot, false);
        ocriscv_machine_pflash_configure(pf->machine, pf->slot, 0ULL, 0ULL, NULL);
    }
    if (pf->pages != NULL) {
        for (uint32_t p = 0; p < pf->page_count; ++p) free(pf->pages[p]);
        free(pf->pages);
    }
    free(pf->default_fill);
    free(pf);
}
ocriscv_device_t *ocriscv_pflash_device(ocriscv_pflash_t *pf) { return pf ? &pf->dev : NULL; }
bool ocriscv_pflash_is_array_mode(const ocriscv_pflash_t *pf) { return pf != NULL && pf_is_array_mode(pf); }
uint32_t ocriscv_pflash_cfi_mode(const ocriscv_pflash_t *pf) { return pf ? pf->mode : 0U; }
uint8_t ocriscv_pflash_status_register(const ocriscv_pflash_t *pf) { return pf ? pf->status : 0U; }
bool ocriscv_pflash_is_read_only(const ocriscv_pflash_t *pf) { return pf != NULL && pf->read_only; }
uint32_t ocriscv_pflash_size(const ocriscv_pflash_t *pf) { return pf ? pf->size : 0U; }
uint32_t ocriscv_pflash_allocated_page_count(const ocriscv_pflash_t *pf) {
    if (pf == NULL) return 0U;
    uint32_t count = 0U;
    for (uint32_t p = 0; p < pf->page_count; ++p) if (pf->pages[p] != NULL) count++;
    return count;
}
bool ocriscv_pflash_is_dirty(const ocriscv_pflash_t *pf) { return pf != NULL && pf->dirty; }
void ocriscv_pflash_clear_dirty(ocriscv_pflash_t *pf) { if (pf != NULL) pf->dirty = false; }
uint64_t ocriscv_pflash_dirty_generation(const ocriscv_pflash_t *pf) { return pf ? pf->dirty_generation : 0ULL; }
bool ocriscv_pflash_read_raw(const ocriscv_pflash_t *pf, uint64_t offset, void *dst, size_t len) {
    if (pf == NULL || dst == NULL || offset > pf->size || len > pf->size - offset) return false;
    uint8_t *out = (uint8_t *)dst;
    size_t done = 0;
    while (done < len) {
        uint64_t cur = offset + done;
        uint32_t p = (uint32_t)(cur >> PF_PAGE_SHIFT);
        uint32_t in_page = (uint32_t)(cur & (PF_PAGE_SIZE - 1U));
        size_t step = PF_PAGE_SIZE - in_page;
        if (step > len - done) step = len - done;
        if (pf->pages[p] != NULL) memcpy(out + done, pf->pages[p] + in_page, step);
        else memset(out + done, pf->default_fill[p], step);
        done += step;
    }
    return true;
}
bool ocriscv_pflash_write_raw(ocriscv_pflash_t *pf, uint64_t offset, const void *src, size_t len) {
    if (pf == NULL || src == NULL || pf->read_only || offset > pf->size || len > pf->size - offset) return false;
    const uint8_t *in = (const uint8_t *)src;
    size_t done = 0;
    while (done < len) {
        uint64_t cur = offset + done;
        uint32_t p = (uint32_t)(cur >> PF_PAGE_SHIFT);
        uint32_t in_page = (uint32_t)(cur & (PF_PAGE_SIZE - 1U));
        size_t step = PF_PAGE_SIZE - in_page;
        if (step > len - done) step = len - done;
        uint8_t *pg = pf_writable_page(pf, p);
        if (pg == NULL) return false;
        memcpy(pg + in_page, in + done, step);
        done += step;
    }
    if (len > 0U) {
        if (pf->machine != NULL) ocriscv_machine_pflash_patch(pf->machine, pf->slot, offset, in, len);
        pf_mark_dirty(pf);
    }
    return true;
}
bool ocriscv_pflash_fill(ocriscv_pflash_t *pf, uint64_t offset, uint64_t len, uint8_t fill_byte) {
    if (pf == NULL || pf->read_only || offset > pf->size || len > pf->size - offset) return false;
    if (len == 0ULL) return true;
    uint64_t cur = offset, rem = len;
    while (rem > 0ULL) {
        uint32_t p = (uint32_t)(cur >> PF_PAGE_SHIFT);
        uint32_t in_page = (uint32_t)(cur & (PF_PAGE_SIZE - 1U));
        uint64_t step = PF_PAGE_SIZE - in_page;
        if (step > rem) step = rem;
        if (in_page == 0U && step == PF_PAGE_SIZE) {
            if (pf->pages[p] != NULL) { free(pf->pages[p]); pf->pages[p] = NULL; }
            pf->default_fill[p] = fill_byte;
        } else {
            uint8_t *pg = pf_writable_page(pf, p);
            if (pg == NULL) return false;
            memset(pg + in_page, fill_byte, (size_t)step);
        }
        cur += step; rem -= step;
    }
    if (pf->machine != NULL) ocriscv_machine_pflash_fill_range(pf->machine, pf->slot, offset, len, fill_byte);
    pf_mark_dirty(pf);
    return true;
}
bool ocriscv_pflash_erase_sector(ocriscv_pflash_t *pf, uint64_t sector_index) {
    if (pf == NULL || pf->read_only) return false;
    uint64_t offset = sector_index * PF_SECTOR_SIZE;
    if (offset + PF_SECTOR_SIZE > pf->size) return false;
    pf_erase_sector(pf, offset);
    return true;
}
uint32_t ocriscv_pflash_crc32(ocriscv_pflash_t *pf) {
    if (pf == NULL) return 0U;
    uint32_t crc = 0xFFFFFFFFU;
    for (uint32_t p = 0; p < pf->page_count; ++p) {
        const uint8_t *pg = pf->pages[p];
        uint8_t fill = pf->default_fill[p];
        for (uint32_t i = 0; i < PF_PAGE_SIZE; ++i) {
            uint8_t b = pg != NULL ? pg[i] : fill;
            crc ^= b;
            for (int bit = 0; bit < 8; ++bit) crc = (crc >> 1) ^ (0xEDB88320U & (uint32_t)(-(int32_t)(crc & 1U)));
        }
    }
    return ~crc;
}
bool ocriscv_pflash_get_page(const ocriscv_pflash_t *pf, uint32_t page_index, uint8_t *dst,
                             uint8_t *out_fill, bool *out_allocated) {
    if (pf == NULL || page_index >= pf->page_count) return false;
    if (out_fill != NULL) *out_fill = pf->default_fill[page_index];
    if (out_allocated != NULL) *out_allocated = pf->pages[page_index] != NULL;
    if (dst != NULL) {
        if (pf->pages[page_index] != NULL) memcpy(dst, pf->pages[page_index], PF_PAGE_SIZE);
        else memset(dst, pf->default_fill[page_index], PF_PAGE_SIZE);
    }
    return true;
}
bool ocriscv_pflash_load_page(ocriscv_pflash_t *pf, uint32_t page_index, const uint8_t *src) {
    if (pf == NULL || pf->read_only || page_index >= pf->page_count || src == NULL) return false;
    bool all_zero = true, all_ff = true;
    for (uint32_t i = 0; i < PF_PAGE_SIZE; ++i) {
        if (src[i] != 0x00U) all_zero = false;
        if (src[i] != 0xFFU) all_ff = false;
    }
    if (pf->pages[page_index] != NULL) { free(pf->pages[page_index]); pf->pages[page_index] = NULL; }
    if (all_zero) pf->default_fill[page_index] = 0x00U;
    else if (all_ff) pf->default_fill[page_index] = 0xFFU;
    else {
        uint8_t *pg = (uint8_t *)malloc(PF_PAGE_SIZE);
        if (pg == NULL) return false;
        memcpy(pg, src, PF_PAGE_SIZE);
        pf->pages[page_index] = pg;
    }
    uint64_t off = (uint64_t)page_index << PF_PAGE_SHIFT;
    if (pf->machine != NULL) {
        ocriscv_machine_pflash_fill_range(pf->machine, pf->slot, off, PF_PAGE_SIZE, pf->default_fill[page_index]);
        if (pf->pages[page_index] != NULL) ocriscv_machine_pflash_patch(pf->machine, pf->slot, off, pf->pages[page_index], PF_PAGE_SIZE);
    }
    pf_mark_dirty(pf);
    return true;
}

void ocriscv_pflash_set_observer(ocriscv_pflash_t *pf, const ocriscv_pflash_observer_t *observer) {
    if (!pf) return;
    if (observer) pf->obs = *observer;
    else memset(&pf->obs, 0, sizeof(pf->obs));
}
uint64_t ocriscv_pflash_last_dirty_ns(const ocriscv_pflash_t *pf) { return pf ? pf->last_dirty_ns : 0ULL; }
void ocriscv_pflash_mark_dirty(ocriscv_pflash_t *pf) { if (pf) pf_mark_dirty(pf); }
bool ocriscv_pflash_clear_dirty_if_generation_matches(ocriscv_pflash_t *pf, uint64_t expected_generation) {
    if (!pf) return false;
    if (pf->dirty_generation == expected_generation) {
        pf->dirty = false;
        return true;
    }
    return false;
}
int ocriscv_pflash_classify_page(const ocriscv_pflash_t *pf, uint32_t page_index) {
    if (!pf || page_index >= pf->page_count) return -1;
    const uint8_t *pg = pf->pages[page_index];
    if (pg == NULL) {
        uint8_t fill = pf->default_fill[page_index];
        return fill == 0x00U ? 0 : (fill == 0xFFU ? 1 : 2);
    }
    bool all0 = true, allFF = true;
    for (uint32_t i = 0; i < PF_PAGE_SIZE; ++i) {
        if (pg[i] != 0x00U) all0 = false;
        if (pg[i] != 0xFFU) allFF = false;
        if (!all0 && !allFF) break;
    }
    return all0 ? 0 : (allFF ? 1 : 2);
}
void ocriscv_pflash_export_state(const ocriscv_pflash_t *pf, ocriscv_pflash_state_t *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!pf) return;
    out->mode = pf->mode; out->wcycle = pf->wcycle; out->active_cmd = pf->active_cmd; out->status = pf->status;
    out->wbuf_remaining = pf->wbuf_remaining; out->wbuf_count = pf->wbuf_count;
    for (uint32_t i = 0; i < OCRISCV_PFLASH_WBUF_WORDS; ++i) {
        out->wbuf_offsets[i] = pf->wbuf_offsets[i];
        out->wbuf_values[i] = pf->wbuf_values[i];
        out->wbuf_widths[i] = pf->wbuf_widths[i];
    }
    out->dirty = pf->dirty;
}
void ocriscv_pflash_import_state(ocriscv_pflash_t *pf, const ocriscv_pflash_state_t *state) {
    if (!pf || !state) return;
    bool prev_array = pf_is_array_mode(pf);
    pf->mode = state->mode <= OCRISCV_PFLASH_MODE_READ_STATUS ? state->mode : OCRISCV_PFLASH_MODE_READ_ARRAY;
    pf->wcycle = state->wcycle <= 3U ? state->wcycle : 0U;
    pf->active_cmd = state->active_cmd & 0xFFU;
    pf->status = (uint8_t)(state->status & 0xFFU);
    pf->wbuf_remaining = state->wbuf_remaining > 0 ? state->wbuf_remaining : 0;
    int32_t cnt = state->wbuf_count;
    if (cnt < 0) cnt = 0;
    if (cnt > (int32_t)PF_WBUF_MAX_WORDS) cnt = (int32_t)PF_WBUF_MAX_WORDS;
    pf->wbuf_count = cnt;
    for (uint32_t i = 0; i < PF_WBUF_MAX_WORDS; ++i) {
        pf->wbuf_offsets[i] = i < (uint32_t)cnt ? state->wbuf_offsets[i] : 0ULL;
        pf->wbuf_values[i] = i < (uint32_t)cnt ? state->wbuf_values[i] : 0ULL;
        pf->wbuf_widths[i] = i < (uint32_t)cnt ? state->wbuf_widths[i] : 0U;
    }
    pf->dirty = !pf->read_only && state->dirty;
    if (pf->dirty) {
        pf->last_dirty_ns = ocriscv_host_monotonic_ns();
        pf->dirty_generation++;
    }
    pf_notify_mode(pf, prev_array);
}
bool ocriscv_pflash_import_sparse(ocriscv_pflash_t *pf, uint32_t page_count,
                                  const uint8_t *const *pages, const uint8_t *fills,
                                  bool clear_dirty, bool allow_read_only) {
    if (!pf || (pf->read_only && !allow_read_only) || !fills || page_count != pf->page_count) return false;
    uint8_t **new_pages = (uint8_t **)calloc(pf->page_count, sizeof(uint8_t *));
    uint8_t *new_fills = (uint8_t *)calloc(pf->page_count, 1U);
    if (!new_pages || !new_fills) { free(new_pages); free(new_fills); return false; }
    for (uint32_t p = 0; p < pf->page_count; ++p) {
        const uint8_t *src = pages ? pages[p] : NULL;
        if (!src) {
            new_fills[p] = fills[p];
            continue;
        }
        bool all0 = true, allFF = true;
        for (uint32_t i = 0; i < PF_PAGE_SIZE; ++i) {
            if (src[i] != 0x00U) all0 = false;
            if (src[i] != 0xFFU) allFF = false;
            if (!all0 && !allFF) break;
        }
        if (all0) { new_fills[p] = 0x00U; continue; }
        if (allFF) { new_fills[p] = 0xFFU; continue; }
        uint8_t *copy = (uint8_t *)malloc(PF_PAGE_SIZE);
        if (!copy) {
            for (uint32_t q = 0; q < p; ++q) free(new_pages[q]);
            free(new_pages); free(new_fills); return false;
        }
        memcpy(copy, src, PF_PAGE_SIZE);
        new_pages[p] = copy;
        new_fills[p] = fills[p];
    }
    for (uint32_t p = 0; p < pf->page_count; ++p) free(pf->pages[p]);
    free(pf->pages); free(pf->default_fill);
    pf->pages = new_pages; pf->default_fill = new_fills;
    pf->dirty_generation++;
    if (clear_dirty) pf->dirty = false;
    else { pf->dirty = true; pf->last_dirty_ns = ocriscv_host_monotonic_ns(); }
    /* Update machine mirror if attached. */
    if (pf->machine != NULL && pf->slot >= 0) {
        uint32_t p = 0;
        while (p < pf->page_count) {
            if (pf->pages[p] == NULL) {
                uint8_t fill = pf->default_fill[p];
                uint32_t start = p;
                p++;
                while (p < pf->page_count && pf->pages[p] == NULL && pf->default_fill[p] == fill) p++;
                ocriscv_machine_pflash_fill_range(pf->machine, pf->slot, (uint64_t)start << PF_PAGE_SHIFT,
                                                  (uint64_t)(p - start) << PF_PAGE_SHIFT, fill);
            } else {
                ocriscv_machine_pflash_patch(pf->machine, pf->slot, (uint64_t)p << PF_PAGE_SHIFT,
                                             pf->pages[p], PF_PAGE_SIZE);
                p++;
            }
        }
    }
    if (pf->obs.on_fill || pf->obs.on_bytes) {
        uint32_t p = 0;
        while (p < pf->page_count) {
            if (pf->pages[p] == NULL) {
                uint8_t fill = pf->default_fill[p];
                uint32_t start = p;
                p++;
                while (p < pf->page_count && pf->pages[p] == NULL && pf->default_fill[p] == fill) p++;
                if (pf->obs.on_fill) {
                    pf->obs.on_fill(pf->obs.user, (uint64_t)start << PF_PAGE_SHIFT,
                                    (uint64_t)(p - start) << PF_PAGE_SHIFT, fill);
                }
            } else {
                if (pf->obs.on_bytes) {
                    pf->obs.on_bytes(pf->obs.user, (uint64_t)p << PF_PAGE_SHIFT, pf->pages[p], PF_PAGE_SIZE);
                }
                p++;
            }
        }
    }
    return true;
}
