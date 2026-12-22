/* Pure C SiFive PLIC (QEMU virt compatible, 63 sources, 1..8 harts / 2 contexts per hart). */
#include "aerovm.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define PLIC_NUM_SOURCES 64
#define PLIC_MAX_HARTS 64
#define PLIC_NUM_CONTEXTS 128
#define PLIC_PENDING_OFFSET 0x0001000ULL
#define PLIC_PENDING_HI_OFFSET 0x0001004ULL
#define PLIC_ENABLE_BASE_OFFSET 0x0002000ULL
#define PLIC_ENABLE_CONTEXT_STRIDE 0x0000080ULL
#define PLIC_CONTEXT_BASE_OFFSET 0x00200000ULL
#define PLIC_CONTEXT_STRIDE 0x00001000ULL

struct aerovm_plic {
    volatile int lock;
    int num_harts;
    int num_contexts;
    aerovm_machine_t *bound_machine;
    uint32_t priorities[PLIC_NUM_SOURCES];
    uint64_t enables[PLIC_NUM_CONTEXTS];
    uint32_t thresholds[PLIC_NUM_CONTEXTS];
    uint64_t irq_levels;
    uint64_t irq_pending;
    uint64_t irq_claimed;
    uint64_t state_version;
    uint64_t last_mip[PLIC_MAX_HARTS];
    uint32_t liointc_en;
    uint32_t liointc_pol;
    uint32_t liointc_edge;
    uint32_t liointc_bounce;
    uint8_t  liointc_route[32];
};

aerovm_plic_t *aerovm_plic_create(int num_harts) {
    if (num_harts < 1) num_harts = 1;
    if (num_harts > PLIC_MAX_HARTS) num_harts = PLIC_MAX_HARTS;
    aerovm_plic_t *p = (aerovm_plic_t *)calloc(1U, sizeof(*p));
    if (p == NULL) return NULL;
    p->num_harts = num_harts;
    p->num_contexts = num_harts * 2;
    p->state_version = 1ULL;
    return p;
}

static inline void plic_lock(aerovm_plic_t *p) {
    while (__atomic_exchange_n(&p->lock, 1, __ATOMIC_ACQUIRE) != 0) {}
}
static inline void plic_unlock(aerovm_plic_t *p) {
    __atomic_store_n(&p->lock, 0, __ATOMIC_RELEASE);
}
void aerovm_plic_bind_machine(aerovm_plic_t *plic, aerovm_machine_t *machine) {
    if (plic != NULL && machine != NULL) {
        plic_lock(plic);
        plic->bound_machine = machine;
        plic_unlock(plic);
    }
}
void aerovm_plic_destroy(aerovm_plic_t *plic) { free(plic); }
int aerovm_plic_num_harts(const aerovm_plic_t *plic) { return plic != NULL ? plic->num_harts : 0; }
int aerovm_plic_num_contexts(const aerovm_plic_t *plic) { return plic != NULL ? plic->num_contexts : 0; }
uint64_t aerovm_plic_state_version(const aerovm_plic_t *plic) { return plic != NULL ? plic->state_version : 0ULL; }

void aerovm_plic_note_attach(aerovm_plic_t *plic) {
    if (plic != NULL) plic->state_version++;
}

static int plic_find_highest_pending(const aerovm_plic_t *plic, int ctx) {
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

static uint32_t liointc_core_status(const aerovm_plic_t *p, int hart) {
    if (p == NULL || hart < 0 || hart >= 4) return 0U;
    uint32_t active = (uint32_t)p->irq_levels & p->liointc_en;
    if (active == 0U) return 0U;
    uint32_t out = 0U;
    uint32_t hbit = 1U << (uint32_t)hart;
    uint32_t m = active;
    while (m != 0U) {
        uint32_t irq = (uint32_t)__builtin_ctz(m);
        m &= m - 1U;
        uint32_t cores = (uint32_t)(p->liointc_route[irq] & 0x0FU);
        if (cores == 0U) cores = 1U;
        if ((cores & hbit) != 0U) out |= (1U << irq);
    }
    return out;
}

uint64_t aerovm_plic_pending_mip_bits(const aerovm_plic_t *plic, int hart) {
    if (plic == NULL || hart < 0 || hart >= plic->num_harts) return 0ULL;
    aerovm_plic_t *mp = (aerovm_plic_t *)(uintptr_t)plic;
    plic_lock(mp);
    uint64_t bits = 0ULL;
    if (plic_find_highest_pending(plic, hart * 2) != 0) bits |= AEROVM_MIP_MEIP;
    if (plic_find_highest_pending(plic, hart * 2 + 1) != 0) bits |= AEROVM_MIP_SEIP;
    if (hart < 4 && liointc_core_status(plic, hart) != 0U) {
        bits |= AEROVM_MIP_MEIP;
    }
    plic_unlock(mp);
    return bits;
}

uint64_t aerovm_plic_last_mip_bits(const aerovm_plic_t *plic, int hart) {
    if (plic == NULL || hart < 0 || hart >= plic->num_harts) return 0ULL;
    return plic->last_mip[hart];
}

void aerovm_plic_set_last_mip_bits(aerovm_plic_t *plic, int hart, uint64_t bits) {
    if (plic != NULL && hart >= 0 && hart < plic->num_harts) plic->last_mip[hart] = bits;
}

void aerovm_plic_set_irq_level(aerovm_plic_t *plic, int irq, bool high) {
    if (plic == NULL || irq < 1 || irq >= PLIC_NUM_SOURCES) return;
    plic_lock(plic);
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
    aerovm_machine_t *bm = plic->bound_machine;
    plic_unlock(plic);
    if (bm != NULL) {
        aerovm_la64_extioi_set_irq(bm, (uint32_t)irq, high);
    }
}

bool aerovm_plic_is_irq_pending(const aerovm_plic_t *plic, int irq) {
    if (plic == NULL || irq < 1 || irq >= PLIC_NUM_SOURCES) return false;
    return (plic->irq_pending & (1ULL << irq)) != 0ULL;
}

bool aerovm_plic_irq_level(const aerovm_plic_t *plic, int irq) {
    if (plic == NULL || irq < 1 || irq >= PLIC_NUM_SOURCES) return false;
    return (plic->irq_levels & (1ULL << irq)) != 0ULL;
}

bool aerovm_plic_has_pending_for_context(const aerovm_plic_t *plic, int ctx) {
    return plic != NULL && plic_find_highest_pending(plic, ctx) != 0;
}

static int plic_claim(aerovm_plic_t *plic, int ctx) {
    int irq = plic_find_highest_pending(plic, ctx);
    if (irq != 0) {
        uint64_t bit = 1ULL << irq;
        plic->irq_pending &= ~bit;
        plic->irq_claimed |= bit;
        plic->state_version++;
    }
    return irq;
}

static void plic_complete(aerovm_plic_t *plic, int irq) {
    if (irq < 1 || irq >= PLIC_NUM_SOURCES) return;
    uint64_t bit = 1ULL << irq;
    uint64_t old_claimed = plic->irq_claimed;
    uint64_t old_pending = plic->irq_pending;
    plic->irq_claimed &= ~bit;
    if ((plic->irq_levels & bit) != 0ULL) plic->irq_pending |= bit;
    if (plic->irq_claimed != old_claimed || plic->irq_pending != old_pending) plic->state_version++;
}

static uint32_t plic_read32_unlocked(aerovm_plic_t *plic, uint64_t offset) {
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

uint32_t aerovm_plic_read32(aerovm_plic_t *plic, uint64_t offset) {
    if (plic == NULL) return 0U;
    plic_lock(plic);
    uint32_t v = plic_read32_unlocked(plic, offset);
    plic_unlock(plic);
    return v;
}

uint32_t aerovm_plic_read8(aerovm_plic_t *plic, uint64_t offset) {
    uint32_t w = aerovm_plic_read32(plic, offset & ~3ULL);
    return (w >> ((uint32_t)(offset & 3ULL) * 8U)) & 0xFFU;
}

uint32_t aerovm_plic_read16(aerovm_plic_t *plic, uint64_t offset) {
    uint32_t w = aerovm_plic_read32(plic, offset & ~3ULL);
    return (w >> ((uint32_t)(offset & 2ULL) * 8U)) & 0xFFFFU;
}

uint64_t aerovm_plic_read64(aerovm_plic_t *plic, uint64_t offset) {
    uint64_t lo = aerovm_plic_read32(plic, offset) & 0xFFFFFFFFULL;
    uint64_t hi = aerovm_plic_read32(plic, offset + 4ULL) & 0xFFFFFFFFULL;
    return lo | (hi << 32);
}

static void plic_write32_unlocked(aerovm_plic_t *plic, uint64_t offset, uint32_t value) {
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

void aerovm_plic_write32(aerovm_plic_t *plic, uint64_t offset, uint32_t value) {
    if (plic == NULL) return;
    plic_lock(plic);
    plic_write32_unlocked(plic, offset, value);
    plic_unlock(plic);
}

void aerovm_plic_write64(aerovm_plic_t *plic, uint64_t offset, uint64_t value) {
    aerovm_plic_write32(plic, offset, (uint32_t)value);
    aerovm_plic_write32(plic, offset + 4ULL, (uint32_t)(value >> 32));
}

void aerovm_plic_write8(aerovm_plic_t *plic, uint64_t offset, uint32_t value) {
    uint64_t aligned = offset & ~3ULL;
    unsigned shift = (unsigned)((offset & 3ULL) * 8ULL);
    uint32_t mask = ~(0xFFU << shift);
    uint32_t merged = (aerovm_plic_read32(plic, aligned) & mask) | ((value & 0xFFU) << shift);
    aerovm_plic_write32(plic, aligned, merged);
}

void aerovm_plic_write16(aerovm_plic_t *plic, uint64_t offset, uint32_t value) {
    uint64_t aligned = offset & ~3ULL;
    unsigned shift = (unsigned)((offset & 2ULL) * 8ULL);
    uint32_t mask = ~(0xFFFFU << shift);
    uint32_t merged = (aerovm_plic_read32(plic, aligned) & mask) | ((value & 0xFFFFU) << shift);
    aerovm_plic_write32(plic, aligned, merged);
}

void aerovm_plic_reset(aerovm_plic_t *plic) {
    if (plic == NULL) return;
    memset(plic->priorities, 0, sizeof(plic->priorities));
    memset(plic->enables, 0, sizeof(plic->enables));
    memset(plic->thresholds, 0, sizeof(plic->thresholds));
    memset(plic->last_mip, 0, sizeof(plic->last_mip));
    plic->irq_levels = 0ULL;
    plic->irq_pending = 0ULL;
    plic->irq_claimed = 0ULL;
    plic->liointc_en = 0U;
    plic->liointc_pol = 0U;
    plic->liointc_edge = 0U;
    plic->liointc_bounce = 0U;
    memset(plic->liointc_route, 0, sizeof(plic->liointc_route));
    plic->state_version++;
}

void aerovm_plic_export_contexts(const aerovm_plic_t *plic, uint32_t priorities[64],
                                  uint64_t *enables, uint32_t *thresholds, size_t max_contexts,
                                  uint64_t *levels, uint64_t *pending, uint64_t *claimed) {
    if (plic == NULL) return;
    if (priorities != NULL) memcpy(priorities, plic->priorities, sizeof(plic->priorities));
    size_t lim = (size_t)plic->num_contexts;
    if (lim > max_contexts) lim = max_contexts;
    if (enables != NULL && max_contexts > 0U) {
        memset(enables, 0, max_contexts * sizeof(uint64_t));
        for (size_t i = 0U; i < lim; ++i) enables[i] = plic->enables[i];
    }
    if (thresholds != NULL && max_contexts > 0U) {
        memset(thresholds, 0, max_contexts * sizeof(uint32_t));
        for (size_t i = 0U; i < lim; ++i) thresholds[i] = plic->thresholds[i];
    }
    if (levels != NULL) *levels = plic->irq_levels;
    if (pending != NULL) *pending = plic->irq_pending;
    if (claimed != NULL) *claimed = plic->irq_claimed;
}

void aerovm_plic_import_contexts(aerovm_plic_t *plic, const uint32_t priorities[64],
                                  const uint64_t *enables, const uint32_t *thresholds, size_t max_contexts,
                                  uint64_t levels, uint64_t pending, uint64_t claimed) {
    if (plic == NULL) return;
    memset(plic->priorities, 0, sizeof(plic->priorities));
    if (priorities != NULL) {
        memcpy(plic->priorities, priorities, sizeof(plic->priorities));
        plic->priorities[0] = 0U;
    }
    memset(plic->enables, 0, sizeof(plic->enables));
    memset(plic->thresholds, 0, sizeof(plic->thresholds));
    size_t lim = (size_t)plic->num_contexts;
    if (lim > max_contexts) lim = max_contexts;
    if (enables != NULL) {
        for (size_t i = 0U; i < lim; ++i) plic->enables[i] = enables[i] & ~1ULL;
    }
    if (thresholds != NULL) {
        for (size_t i = 0U; i < lim; ++i) plic->thresholds[i] = thresholds[i];
    }
    memset(plic->last_mip, 0, sizeof(plic->last_mip));
    plic->irq_levels = levels & ~1ULL;
    plic->irq_pending = pending & ~1ULL;
    plic->irq_claimed = claimed & ~1ULL;
    plic->state_version++;
}

void aerovm_plic_export_state(const aerovm_plic_t *plic, uint32_t priorities[64],
                               uint64_t enables[16], uint32_t thresholds[16],
                               uint64_t *levels, uint64_t *pending, uint64_t *claimed) {
    aerovm_plic_export_contexts(plic, priorities, enables, thresholds, 16U, levels, pending, claimed);
}

void aerovm_plic_import_state(aerovm_plic_t *plic, const uint32_t priorities[64],
                               const uint64_t enables[16], const uint32_t thresholds[16],
                               uint64_t levels, uint64_t pending, uint64_t claimed) {
    aerovm_plic_import_contexts(plic, priorities, enables, thresholds, 16U, levels, pending, claimed);
}

/* ========================================================================== */
/* Loongson LIOINTC 1.0/2.0 32-source MMIO Interrupt Controller               */
/* ========================================================================== */
struct aerovm_liointc {
    aerovm_device_t dev;
    aerovm_plic_t *plic;
};

static uint32_t liointc_read32(aerovm_plic_t *p, uint64_t off) {
    if (p == NULL) return 0U;
    if (off < 0x20ULL) {
        uint32_t base = (uint32_t)(off & ~3ULL);
        return (uint32_t)p->liointc_route[base] |
               ((uint32_t)p->liointc_route[base + 1U] << 8) |
               ((uint32_t)p->liointc_route[base + 2U] << 16) |
               ((uint32_t)p->liointc_route[base + 3U] << 24);
    }
    switch (off & ~3ULL) {
    case 0x20ULL: return (uint32_t)p->irq_levels & p->liointc_en;
    case 0x40ULL: return liointc_core_status(p, 0);
    case 0x48ULL: return liointc_core_status(p, 1);
    case 0x50ULL: return liointc_core_status(p, 2);
    case 0x58ULL: return liointc_core_status(p, 3);
    case 0x24ULL: return p->liointc_en;
    case 0x30ULL: return p->liointc_pol;
    case 0x34ULL: return p->liointc_edge;
    case 0x38ULL: return p->liointc_bounce;
    default:      return 0U;
    }
}

static uint64_t liointc_mmio_read(void *ctx, uint64_t off, uint32_t width) {
    aerovm_liointc_t *l = (aerovm_liointc_t *)ctx;
    if (l == NULL || l->plic == NULL) return 0ULL;
    plic_lock(l->plic);
    uint64_t ret;
    if (width == 1U && off < 0x20ULL) {
        ret = l->plic->liointc_route[off];
    } else {
        uint32_t w = liointc_read32(l->plic, off & ~3ULL);
        uint32_t sh = (uint32_t)(off & 3ULL) * 8U;
        if (width == 1U) ret = (w >> sh) & 0xFFU;
        else if (width == 2U) ret = (w >> sh) & 0xFFFFU;
        else if (width == 8U) ret = (uint64_t)w | ((uint64_t)liointc_read32(l->plic, (off & ~3ULL) + 4ULL) << 32);
        else ret = w;
    }
    plic_unlock(l->plic);
    return ret;
}

static void liointc_write32(aerovm_plic_t *p, uint64_t off, uint32_t val) {
    if (p == NULL) return;
    if (off < 0x20ULL) {
        uint32_t base = (uint32_t)(off & ~3ULL);
        p->liointc_route[base + 0U] = (uint8_t)val;
        p->liointc_route[base + 1U] = (uint8_t)(val >> 8);
        p->liointc_route[base + 2U] = (uint8_t)(val >> 16);
        p->liointc_route[base + 3U] = (uint8_t)(val >> 24);
        p->state_version++;
        return;
    }
    switch (off & ~3ULL) {
    case 0x28ULL: p->liointc_en |= val; p->state_version++; break;
    case 0x2CULL: p->liointc_en &= ~val; p->state_version++; break;
    case 0x30ULL: p->liointc_pol = val; break;
    case 0x34ULL: p->liointc_edge = val; break;
    case 0x38ULL: p->liointc_bounce = val; break;
    default: break;
    }
}

static void liointc_mmio_write(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    aerovm_liointc_t *l = (aerovm_liointc_t *)ctx;
    if (l == NULL || l->plic == NULL) return;
    plic_lock(l->plic);
    if (width == 1U && off < 0x20ULL) {
        if (l->plic->liointc_route[off] != (uint8_t)value) {
            l->plic->liointc_route[off] = (uint8_t)value;
            l->plic->state_version++;
        }
        plic_unlock(l->plic);
        return;
    }
    if (width == 4U) {
        liointc_write32(l->plic, off, (uint32_t)value);
    } else if (width == 8U) {
        liointc_write32(l->plic, off, (uint32_t)value);
        liointc_write32(l->plic, off + 4ULL, (uint32_t)(value >> 32));
    } else {
        uint64_t aligned = off & ~3ULL;
        uint32_t sh = (uint32_t)(off & 3ULL) * 8U;
        uint32_t mask = (width == 1U ? 0xFFU : 0xFFFFU) << sh;
        uint32_t cur = liointc_read32(l->plic, aligned);
        liointc_write32(l->plic, aligned, (cur & ~mask) | (((uint32_t)value << sh) & mask));
    }
    plic_unlock(l->plic);
}

static void liointc_mmio_reset(void *ctx) {
    aerovm_liointc_t *l = (aerovm_liointc_t *)ctx;
    if (l != NULL && l->plic != NULL) {
        l->plic->liointc_en = 0U;
        l->plic->liointc_pol = 0U;
        l->plic->liointc_edge = 0U;
        l->plic->liointc_bounce = 0U;
        memset(l->plic->liointc_route, 0, sizeof(l->plic->liointc_route));
    }
}

static const aerovm_device_ops_t k_liointc_ops = {
    .read = liointc_mmio_read,
    .write = liointc_mmio_write,
    .reset = liointc_mmio_reset,
    .tick = NULL
};

aerovm_liointc_t *aerovm_liointc_create(aerovm_plic_t *plic, uint64_t base_addr) {
    aerovm_liointc_t *l = (aerovm_liointc_t *)calloc(1U, sizeof(*l));
    if (l == NULL) return NULL;
    l->plic = plic;
    l->dev.ops = &k_liointc_ops;
    l->dev.ctx = l;
    l->dev.base = base_addr != 0ULL ? base_addr : AEROVM_LIOINTC_BASE_ADDR;
    l->dev.size = AEROVM_LIOINTC_SIZE;
    l->dev.name = "loongson-liointc";
    return l;
}

void aerovm_liointc_destroy(aerovm_liointc_t *lio) { free(lio); }
aerovm_device_t *aerovm_liointc_device(aerovm_liointc_t *lio) { return lio ? &lio->dev : NULL; }
