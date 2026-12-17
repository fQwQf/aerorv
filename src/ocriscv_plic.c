/* Pure C SiFive PLIC (QEMU virt compatible, 63 sources, 1..8 harts / 2 contexts per hart). */
#include "../include/ocriscv.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define PLIC_NUM_SOURCES 64
#define PLIC_MAX_HARTS 8
#define PLIC_NUM_CONTEXTS 16
#define PLIC_PENDING_OFFSET 0x0001000ULL
#define PLIC_PENDING_HI_OFFSET 0x0001004ULL
#define PLIC_ENABLE_BASE_OFFSET 0x0002000ULL
#define PLIC_ENABLE_CONTEXT_STRIDE 0x0000080ULL
#define PLIC_CONTEXT_BASE_OFFSET 0x00200000ULL
#define PLIC_CONTEXT_STRIDE 0x00001000ULL

struct ocriscv_plic {
    int num_harts;
    int num_contexts;
    uint32_t priorities[PLIC_NUM_SOURCES];
    uint64_t enables[PLIC_NUM_CONTEXTS];
    uint32_t thresholds[PLIC_NUM_CONTEXTS];
    uint64_t irq_levels;
    uint64_t irq_pending;
    uint64_t irq_claimed;
    uint64_t state_version;
    uint64_t last_mip[PLIC_MAX_HARTS];
};

ocriscv_plic_t *ocriscv_plic_create(int num_harts) {
    if (num_harts < 1) num_harts = 1;
    if (num_harts > PLIC_MAX_HARTS) num_harts = PLIC_MAX_HARTS;
    ocriscv_plic_t *p = (ocriscv_plic_t *)calloc(1U, sizeof(*p));
    if (p == NULL) return NULL;
    p->num_harts = num_harts;
    p->num_contexts = num_harts * 2;
    p->state_version = 1ULL;
    return p;
}

void ocriscv_plic_destroy(ocriscv_plic_t *plic) { free(plic); }
int ocriscv_plic_num_harts(const ocriscv_plic_t *plic) { return plic != NULL ? plic->num_harts : 0; }
int ocriscv_plic_num_contexts(const ocriscv_plic_t *plic) { return plic != NULL ? plic->num_contexts : 0; }
uint64_t ocriscv_plic_state_version(const ocriscv_plic_t *plic) { return plic != NULL ? plic->state_version : 0ULL; }

void ocriscv_plic_note_attach(ocriscv_plic_t *plic) {
    if (plic != NULL) plic->state_version++;
}

static int plic_find_highest_pending(const ocriscv_plic_t *plic, int ctx) {
    if (ctx < 0 || ctx >= plic->num_contexts) return 0;
    uint64_t eligible = plic->irq_pending & plic->enables[ctx] & ~1ULL;
    if (eligible == 0ULL) return 0;
    int best_irq = 0;
    uint32_t best_prio = plic->thresholds[ctx];
    for (int irq = 1; irq < PLIC_NUM_SOURCES; ++irq) {
        if ((eligible & (1ULL << irq)) == 0ULL) continue;
        uint32_t prio = plic->priorities[irq];
        if (prio != 0U && prio > best_prio) {
            best_prio = prio;
            best_irq = irq;
        }
    }
    return best_irq;
}

uint64_t ocriscv_plic_pending_mip_bits(const ocriscv_plic_t *plic, int hart) {
    if (plic == NULL || hart < 0 || hart >= plic->num_harts) return 0ULL;
    uint64_t bits = 0ULL;
    if (plic_find_highest_pending(plic, hart * 2) != 0) bits |= OCRISCV_MIP_MEIP;
    if (plic_find_highest_pending(plic, hart * 2 + 1) != 0) bits |= OCRISCV_MIP_SEIP;
    return bits;
}

uint64_t ocriscv_plic_last_mip_bits(const ocriscv_plic_t *plic, int hart) {
    if (plic == NULL || hart < 0 || hart >= plic->num_harts) return 0ULL;
    return plic->last_mip[hart];
}

void ocriscv_plic_set_last_mip_bits(ocriscv_plic_t *plic, int hart, uint64_t bits) {
    if (plic != NULL && hart >= 0 && hart < plic->num_harts) plic->last_mip[hart] = bits;
}

void ocriscv_plic_set_irq_level(ocriscv_plic_t *plic, int irq, bool high) {
    if (plic == NULL || irq < 1 || irq >= PLIC_NUM_SOURCES) return;
    uint64_t bit = 1ULL << irq;
    uint64_t old_levels = plic->irq_levels;
    uint64_t old_pending = plic->irq_pending;
    if (high) {
        plic->irq_levels |= bit;
        if ((plic->irq_claimed & bit) == 0ULL) plic->irq_pending |= bit;
    } else {
        plic->irq_levels &= ~bit;
        plic->irq_pending &= ~bit;
    }
    if (plic->irq_levels != old_levels || plic->irq_pending != old_pending) plic->state_version++;
}

bool ocriscv_plic_is_irq_pending(const ocriscv_plic_t *plic, int irq) {
    if (plic == NULL || irq < 1 || irq >= PLIC_NUM_SOURCES) return false;
    return (plic->irq_pending & (1ULL << irq)) != 0ULL;
}

bool ocriscv_plic_irq_level(const ocriscv_plic_t *plic, int irq) {
    if (plic == NULL || irq < 1 || irq >= PLIC_NUM_SOURCES) return false;
    return (plic->irq_levels & (1ULL << irq)) != 0ULL;
}

bool ocriscv_plic_has_pending_for_context(const ocriscv_plic_t *plic, int ctx) {
    return plic != NULL && plic_find_highest_pending(plic, ctx) != 0;
}

static int plic_claim(ocriscv_plic_t *plic, int ctx) {
    int irq = plic_find_highest_pending(plic, ctx);
    if (irq != 0) {
        uint64_t bit = 1ULL << irq;
        plic->irq_pending &= ~bit;
        plic->irq_claimed |= bit;
        plic->state_version++;
    }
    return irq;
}

static void plic_complete(ocriscv_plic_t *plic, int irq) {
    if (irq < 1 || irq >= PLIC_NUM_SOURCES) return;
    uint64_t bit = 1ULL << irq;
    uint64_t old_claimed = plic->irq_claimed;
    uint64_t old_pending = plic->irq_pending;
    plic->irq_claimed &= ~bit;
    if ((plic->irq_levels & bit) != 0ULL) plic->irq_pending |= bit;
    if (plic->irq_claimed != old_claimed || plic->irq_pending != old_pending) plic->state_version++;
}

uint32_t ocriscv_plic_read32(ocriscv_plic_t *plic, uint64_t offset) {
    if (plic == NULL) return 0U;
    if (offset < (uint64_t)PLIC_NUM_SOURCES * 4ULL && (offset & 3ULL) == 0ULL) {
        uint32_t irq = (uint32_t)(offset >> 2);
        return irq == 0U ? 0U : plic->priorities[irq];
    }
    if (offset == PLIC_PENDING_OFFSET) return (uint32_t)(plic->irq_pending & ~1ULL);
    if (offset == PLIC_PENDING_HI_OFFSET) return (uint32_t)(plic->irq_pending >> 32);
    if (offset >= PLIC_ENABLE_BASE_OFFSET &&
        offset < PLIC_ENABLE_BASE_OFFSET + (uint64_t)plic->num_contexts * PLIC_ENABLE_CONTEXT_STRIDE) {
        uint64_t rel = offset - PLIC_ENABLE_BASE_OFFSET;
        int ctx = (int)(rel / PLIC_ENABLE_CONTEXT_STRIDE);
        uint64_t sub = rel % PLIC_ENABLE_CONTEXT_STRIDE;
        if (sub == 0ULL) return (uint32_t)(plic->enables[ctx] & ~1ULL);
        if (sub == 4ULL) return (uint32_t)(plic->enables[ctx] >> 32);
        return 0U;
    }
    if (offset >= PLIC_CONTEXT_BASE_OFFSET &&
        offset < PLIC_CONTEXT_BASE_OFFSET + (uint64_t)plic->num_contexts * PLIC_CONTEXT_STRIDE) {
        uint64_t rel = offset - PLIC_CONTEXT_BASE_OFFSET;
        int ctx = (int)(rel / PLIC_CONTEXT_STRIDE);
        uint64_t sub = rel % PLIC_CONTEXT_STRIDE;
        if (sub == 0ULL) return plic->thresholds[ctx];
        if (sub == 4ULL) return (uint32_t)plic_claim(plic, ctx);
        return 0U;
    }
    return 0U;
}

uint32_t ocriscv_plic_read8(ocriscv_plic_t *plic, uint64_t offset) {
    uint32_t w = ocriscv_plic_read32(plic, offset & ~3ULL);
    return (w >> ((uint32_t)(offset & 3ULL) * 8U)) & 0xFFU;
}

uint32_t ocriscv_plic_read16(ocriscv_plic_t *plic, uint64_t offset) {
    uint32_t w = ocriscv_plic_read32(plic, offset & ~3ULL);
    return (w >> ((uint32_t)(offset & 2ULL) * 8U)) & 0xFFFFU;
}

uint64_t ocriscv_plic_read64(ocriscv_plic_t *plic, uint64_t offset) {
    uint64_t lo = ocriscv_plic_read32(plic, offset) & 0xFFFFFFFFULL;
    uint64_t hi = ocriscv_plic_read32(plic, offset + 4ULL) & 0xFFFFFFFFULL;
    return lo | (hi << 32);
}

void ocriscv_plic_write32(ocriscv_plic_t *plic, uint64_t offset, uint32_t value) {
    if (plic == NULL) return;
    if (offset < (uint64_t)PLIC_NUM_SOURCES * 4ULL && (offset & 3ULL) == 0ULL) {
        uint32_t irq = (uint32_t)(offset >> 2);
        if (irq > 0U) {
            if (plic->priorities[irq] != value) {
                plic->priorities[irq] = value;
                plic->state_version++;
            }
        }
        return;
    }
    if (offset >= PLIC_ENABLE_BASE_OFFSET &&
        offset < PLIC_ENABLE_BASE_OFFSET + (uint64_t)plic->num_contexts * PLIC_ENABLE_CONTEXT_STRIDE) {
        uint64_t rel = offset - PLIC_ENABLE_BASE_OFFSET;
        int ctx = (int)(rel / PLIC_ENABLE_CONTEXT_STRIDE);
        uint64_t sub = rel % PLIC_ENABLE_CONTEXT_STRIDE;
        if (sub == 0ULL || sub == 4ULL) {
            uint64_t word = (uint64_t)value;
            uint64_t old_enable = plic->enables[ctx];
            if (sub == 4ULL) {
                plic->enables[ctx] = (old_enable & 0x00000000FFFFFFFFULL) | (word << 32);
            } else {
                plic->enables[ctx] = (old_enable & 0xFFFFFFFF00000000ULL) | (word & ~1ULL);
            }
            if (plic->enables[ctx] != old_enable) plic->state_version++;
        }
        return;
    }
    if (offset >= PLIC_CONTEXT_BASE_OFFSET &&
        offset < PLIC_CONTEXT_BASE_OFFSET + (uint64_t)plic->num_contexts * PLIC_CONTEXT_STRIDE) {
        uint64_t rel = offset - PLIC_CONTEXT_BASE_OFFSET;
        int ctx = (int)(rel / PLIC_CONTEXT_STRIDE);
        uint64_t sub = rel % PLIC_CONTEXT_STRIDE;
        if (sub == 0ULL) {
            if (plic->thresholds[ctx] != value) {
                plic->thresholds[ctx] = value;
                plic->state_version++;
            }
        } else if (sub == 4ULL) {
            plic_complete(plic, (int)value);
        }
    }
}

void ocriscv_plic_write64(ocriscv_plic_t *plic, uint64_t offset, uint64_t value) {
    ocriscv_plic_write32(plic, offset, (uint32_t)value);
    ocriscv_plic_write32(plic, offset + 4ULL, (uint32_t)(value >> 32));
}

void ocriscv_plic_write8(ocriscv_plic_t *plic, uint64_t offset, uint32_t value) {
    uint64_t aligned = offset & ~3ULL;
    unsigned shift = (unsigned)((offset & 3ULL) * 8ULL);
    uint32_t mask = ~(0xFFU << shift);
    uint32_t merged = (ocriscv_plic_read32(plic, aligned) & mask) | ((value & 0xFFU) << shift);
    ocriscv_plic_write32(plic, aligned, merged);
}

void ocriscv_plic_write16(ocriscv_plic_t *plic, uint64_t offset, uint32_t value) {
    uint64_t aligned = offset & ~3ULL;
    unsigned shift = (unsigned)((offset & 2ULL) * 8ULL);
    uint32_t mask = ~(0xFFFFU << shift);
    uint32_t merged = (ocriscv_plic_read32(plic, aligned) & mask) | ((value & 0xFFFFU) << shift);
    ocriscv_plic_write32(plic, aligned, merged);
}

void ocriscv_plic_reset(ocriscv_plic_t *plic) {
    if (plic == NULL) return;
    memset(plic->priorities, 0, sizeof(plic->priorities));
    memset(plic->enables, 0, sizeof(plic->enables));
    memset(plic->thresholds, 0, sizeof(plic->thresholds));
    memset(plic->last_mip, 0, sizeof(plic->last_mip));
    plic->irq_levels = 0ULL;
    plic->irq_pending = 0ULL;
    plic->irq_claimed = 0ULL;
    plic->state_version++;
}

void ocriscv_plic_export_state(const ocriscv_plic_t *plic, uint32_t priorities[64],
                               uint64_t enables[16], uint32_t thresholds[16],
                               uint64_t *levels, uint64_t *pending, uint64_t *claimed) {
    if (plic == NULL) return;
    if (priorities != NULL) memcpy(priorities, plic->priorities, sizeof(plic->priorities));
    if (enables != NULL) memset(enables, 0, 16U * sizeof(uint64_t));
    if (enables != NULL) {
        for (int i = 0; i < plic->num_contexts; ++i) enables[i] = plic->enables[i];
    }
    if (thresholds != NULL) memset(thresholds, 0, 16U * sizeof(uint32_t));
    if (thresholds != NULL) {
        for (int i = 0; i < plic->num_contexts; ++i) thresholds[i] = plic->thresholds[i];
    }
    if (levels != NULL) *levels = plic->irq_levels;
    if (pending != NULL) *pending = plic->irq_pending;
    if (claimed != NULL) *claimed = plic->irq_claimed;
}

void ocriscv_plic_import_state(ocriscv_plic_t *plic, const uint32_t priorities[64],
                               const uint64_t enables[16], const uint32_t thresholds[16],
                               uint64_t levels, uint64_t pending, uint64_t claimed) {
    if (plic == NULL) return;
    memset(plic->priorities, 0, sizeof(plic->priorities));
    if (priorities != NULL) {
        memcpy(plic->priorities, priorities, sizeof(plic->priorities));
        plic->priorities[0] = 0U;
    }
    memset(plic->enables, 0, sizeof(plic->enables));
    memset(plic->thresholds, 0, sizeof(plic->thresholds));
    if (enables != NULL) {
        for (int i = 0; i < plic->num_contexts; ++i) plic->enables[i] = enables[i] & ~1ULL;
    }
    if (thresholds != NULL) {
        for (int i = 0; i < plic->num_contexts; ++i) plic->thresholds[i] = thresholds[i];
    }
    memset(plic->last_mip, 0, sizeof(plic->last_mip));
    plic->irq_levels = levels & ~1ULL;
    plic->irq_pending = pending & ~1ULL;
    plic->irq_claimed = claimed & ~1ULL;
    plic->state_version++;
}
