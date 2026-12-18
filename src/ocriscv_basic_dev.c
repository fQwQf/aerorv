/* Pure-C basic platform devices: Syscon, CLINT, Goldfish RTC, QEMU fw_cfg. */
#include "ocriscv_platform_internal.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/* ========================================================================== */
/* Syscon (SiFive test finisher)                                              */
/* ========================================================================== */
struct ocriscv_syscon {
    ocriscv_device_t dev;
    volatile int requested_action;
};

static uint64_t syscon_read(void *ctx, uint64_t off, uint32_t width) {
    (void)ctx; (void)off; (void)width;
    return 0ULL;
}

static void syscon_write(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    ocriscv_syscon_t *s = (ocriscv_syscon_t *)ctx;
    if (off != 0ULL) return;
    if (width == 1U) return;
    uint32_t code = (uint32_t)(value & 0xFFFFULL);
    if (code == 0x5555U || code == 0x3333U) s->requested_action = OCRISCV_SYSCON_ACTION_SHUTDOWN;
    else if (code == 0x7777U) s->requested_action = OCRISCV_SYSCON_ACTION_REBOOT;
}

static void syscon_reset(void *ctx) {
    ((ocriscv_syscon_t *)ctx)->requested_action = OCRISCV_SYSCON_ACTION_NONE;
}

static const ocriscv_device_ops_t k_syscon_ops = {
    .read = syscon_read, .write = syscon_write, .reset = syscon_reset, .tick = NULL
};

ocriscv_syscon_t *ocriscv_syscon_create(void) {
    ocriscv_syscon_t *s = (ocriscv_syscon_t *)calloc(1, sizeof(*s));
    if (s == NULL) return NULL;
    s->dev.ops = &k_syscon_ops;
    s->dev.ctx = s;
    s->dev.base = OCRISCV_SYSCON_BASE_ADDR;
    s->dev.size = OCRISCV_SYSCON_SIZE;
    s->dev.name = "syscon";
    return s;
}
void ocriscv_syscon_destroy(ocriscv_syscon_t *syscon) { free(syscon); }
ocriscv_device_t *ocriscv_syscon_device(ocriscv_syscon_t *syscon) { return syscon ? &syscon->dev : NULL; }
int ocriscv_syscon_requested_action(const ocriscv_syscon_t *syscon) {
    return syscon ? __atomic_load_n(&syscon->requested_action, __ATOMIC_ACQUIRE) : OCRISCV_SYSCON_ACTION_NONE;
}
void ocriscv_syscon_clear_action(ocriscv_syscon_t *syscon) {
    if (syscon) __atomic_store_n(&syscon->requested_action, OCRISCV_SYSCON_ACTION_NONE, __ATOMIC_RELEASE);
}

/* ========================================================================== */
/* CLINT                                                                      */
/* ========================================================================== */
#define CLINT_MSIP_OFFSET 0x0000ULL
#define CLINT_MTIMECMP_OFFSET 0x4000ULL
#define CLINT_MTIME_OFFSET 0xBFF8ULL

struct ocriscv_clint_dev {
    ocriscv_device_t dev;
    uint32_t num_harts;
    ocriscv_clint_t params[8];
    bool sbi_ipi[8];
    uint64_t state_version;
};

static uint64_t clint_read32(ocriscv_clint_dev_t *c, uint64_t off) {
    if (off >= CLINT_MSIP_OFFSET && off < CLINT_MSIP_OFFSET + (uint64_t)c->num_harts * 4ULL && (off & 3ULL) == 0ULL) {
        uint32_t h = (uint32_t)((off - CLINT_MSIP_OFFSET) >> 2);
        return (uint64_t)(c->params[h].msip & 1);
    }
    if (off >= CLINT_MTIMECMP_OFFSET && off < CLINT_MTIMECMP_OFFSET + (uint64_t)c->num_harts * 8ULL && (off & 3ULL) == 0ULL) {
        uint64_t rel = off - CLINT_MTIMECMP_OFFSET;
        uint32_t h = (uint32_t)(rel >> 3);
        bool hi = (rel & 4ULL) != 0ULL;
        uint64_t v = (uint64_t)c->params[h].mtimecmp;
        return hi ? (v >> 32) : (v & 0xFFFFFFFFULL);
    }
    if (off == CLINT_MTIME_OFFSET) return c->params[0].mtime & 0xFFFFFFFFULL;
    if (off == CLINT_MTIME_OFFSET + 4ULL) return c->params[0].mtime >> 32;
    return 0ULL;
}

static uint64_t clint_read_op(void *ctx, uint64_t off, uint32_t width) {
    ocriscv_clint_dev_t *c = (ocriscv_clint_dev_t *)ctx;
    switch (width) {
    case 1U: return (clint_read32(c, off & ~3ULL) >> ((off & 3ULL) * 8ULL)) & 0xFFULL;
    case 2U: return (clint_read32(c, off & ~3ULL) >> ((off & 2ULL) * 8ULL)) & 0xFFFFULL;
    case 4U: return clint_read32(c, off) & 0xFFFFFFFFULL;
    case 8U:
        if (off >= CLINT_MSIP_OFFSET && off < CLINT_MSIP_OFFSET + (uint64_t)c->num_harts * 4ULL && (off & 3ULL) == 0ULL) {
            uint32_t h = (uint32_t)((off - CLINT_MSIP_OFFSET) >> 2);
            return (uint64_t)(c->params[h].msip & 1);
        }
        if (off >= CLINT_MTIMECMP_OFFSET && off < CLINT_MTIMECMP_OFFSET + (uint64_t)c->num_harts * 8ULL && (off & 7ULL) == 0ULL) {
            uint32_t h = (uint32_t)((off - CLINT_MTIMECMP_OFFSET) >> 3);
            return (uint64_t)c->params[h].mtimecmp;
        }
        if (off == CLINT_MTIME_OFFSET) return c->params[0].mtime;
        return (clint_read32(c, off) & 0xFFFFFFFFULL) | ((clint_read32(c, off + 4ULL) & 0xFFFFFFFFULL) << 32);
    default: return 0ULL;
    }
}

static void clint_write32(ocriscv_clint_dev_t *c, uint64_t off, uint32_t value) {
    if (off >= CLINT_MSIP_OFFSET && off < CLINT_MSIP_OFFSET + (uint64_t)c->num_harts * 4ULL && (off & 3ULL) == 0ULL) {
        uint32_t h = (uint32_t)((off - CLINT_MSIP_OFFSET) >> 2);
        c->params[h].msip = (int)(value & 1U);
        c->state_version++;
        return;
    }
    if (off >= CLINT_MTIMECMP_OFFSET && off < CLINT_MTIMECMP_OFFSET + (uint64_t)c->num_harts * 8ULL && (off & 3ULL) == 0ULL) {
        uint64_t rel = off - CLINT_MTIMECMP_OFFSET;
        uint32_t h = (uint32_t)(rel >> 3);
        uint64_t v = (uint64_t)c->params[h].mtimecmp;
        if ((rel & 4ULL) == 0ULL) v = (v & 0xFFFFFFFF00000000ULL) | value;
        else v = (v & 0xFFFFFFFFULL) | ((uint64_t)value << 32);
        c->params[h].mtimecmp = v;
        c->state_version++;
        return;
    }
    if (off == CLINT_MTIME_OFFSET || off == CLINT_MTIME_OFFSET + 4ULL) {
        uint64_t cur = c->params[0].mtime;
        if (off == CLINT_MTIME_OFFSET) cur = (cur & 0xFFFFFFFF00000000ULL) | value;
        else cur = (cur & 0xFFFFFFFFULL) | ((uint64_t)value << 32);
        for (uint32_t h = 0; h < c->num_harts; ++h) c->params[h].mtime = cur;
        c->state_version++;
    }
}

static void clint_write_op(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    ocriscv_clint_dev_t *c = (ocriscv_clint_dev_t *)ctx;
    switch (width) {
    case 1U: {
        uint64_t aligned = off & ~3ULL;
        uint32_t shift = (uint32_t)((off & 3ULL) * 8ULL);
        uint32_t merged = (uint32_t)((clint_read32(c, aligned) & ~(0xFFULL << shift)) | ((value & 0xFFULL) << shift));
        clint_write32(c, aligned, merged);
        break;
    }
    case 2U: {
        uint64_t aligned = off & ~3ULL;
        uint32_t shift = (uint32_t)((off & 2ULL) * 8ULL);
        uint32_t merged = (uint32_t)((clint_read32(c, aligned) & ~(0xFFFFULL << shift)) | ((value & 0xFFFFULL) << shift));
        clint_write32(c, aligned, merged);
        break;
    }
    case 4U: clint_write32(c, off, (uint32_t)value); break;
    case 8U:
        if (off >= CLINT_MSIP_OFFSET && off < CLINT_MSIP_OFFSET + (uint64_t)c->num_harts * 4ULL && (off & 3ULL) == 0ULL) {
            uint32_t h = (uint32_t)((off - CLINT_MSIP_OFFSET) >> 2);
            c->params[h].msip = (int)(value & 1ULL);
            c->state_version++;
            return;
        }
        if (off >= CLINT_MTIMECMP_OFFSET && off < CLINT_MTIMECMP_OFFSET + (uint64_t)c->num_harts * 8ULL && (off & 7ULL) == 0ULL) {
            uint32_t h = (uint32_t)((off - CLINT_MTIMECMP_OFFSET) >> 3);
            c->params[h].mtimecmp = value;
            c->state_version++;
            return;
        }
        if (off == CLINT_MTIME_OFFSET) {
            for (uint32_t h = 0; h < c->num_harts; ++h) c->params[h].mtime = value;
            c->state_version++;
            return;
        }
        clint_write32(c, off, (uint32_t)value);
        clint_write32(c, off + 4ULL, (uint32_t)(value >> 32));
        break;
    default: break;
    }
}

static void clint_reset_op(void *ctx) {
    ocriscv_clint_dev_t *c = (ocriscv_clint_dev_t *)ctx;
    for (uint32_t h = 0; h < c->num_harts; ++h) {
        c->params[h].mtime = 0ULL;
        c->params[h].mtimecmp = UINT64_MAX;
        c->params[h].stimecmp = UINT64_MAX;
        c->params[h].sbi_timer_armed = 0;
        c->params[h].msip = 0;
        c->params[h].ticks_per_256_insns = 256;
        if (c->params[h].ticks_per_256_insns == 0) c->params[h].ticks_per_256_insns = 256;
        c->sbi_ipi[h] = false;
    }
    c->state_version++;
}

static const ocriscv_device_ops_t k_clint_ops = {
    .read = clint_read_op, .write = clint_write_op, .reset = clint_reset_op, .tick = NULL
};

ocriscv_clint_dev_t *ocriscv_clint_dev_create(uint32_t num_harts) {
    if (num_harts < 1U) num_harts = 1U;
    if (num_harts > 8U) num_harts = 8U;
    ocriscv_clint_dev_t *c = (ocriscv_clint_dev_t *)calloc(1, sizeof(*c));
    if (c == NULL) return NULL;
    c->num_harts = num_harts;
    c->dev.ops = &k_clint_ops;
    c->dev.ctx = c;
    c->dev.base = OCRISCV_CLINT_BASE_ADDR;
    c->dev.size = OCRISCV_CLINT_SIZE;
    c->dev.name = "clint";
    clint_reset_op(c);
    return c;
}
void ocriscv_clint_dev_destroy(ocriscv_clint_dev_t *clint) { free(clint); }
ocriscv_device_t *ocriscv_clint_dev_device(ocriscv_clint_dev_t *clint) { return clint ? &clint->dev : NULL; }
ocriscv_clint_t *ocriscv_clint_dev_hart_params(ocriscv_clint_dev_t *clint, uint32_t hart) {
    if (clint == NULL || hart >= clint->num_harts) return NULL;
    return &clint->params[hart];
}
uint64_t ocriscv_clint_dev_get_mtime(const ocriscv_clint_dev_t *c) { return c ? c->params[0].mtime : 0ULL; }
uint64_t ocriscv_clint_dev_get_mtimecmp(const ocriscv_clint_dev_t *c, uint32_t h) {
    return (c && h < c->num_harts) ? (uint64_t)c->params[h].mtimecmp : UINT64_MAX;
}
uint64_t ocriscv_clint_dev_get_stimecmp(const ocriscv_clint_dev_t *c, uint32_t h) {
    return (c && h < c->num_harts) ? (uint64_t)c->params[h].stimecmp : UINT64_MAX;
}
int ocriscv_clint_dev_get_msip(const ocriscv_clint_dev_t *c, uint32_t h) {
    return (c && h < c->num_harts) ? c->params[h].msip : 0;
}
bool ocriscv_clint_dev_sbi_timer_armed(const ocriscv_clint_dev_t *c, uint32_t h) {
    return c && h < c->num_harts && c->params[h].sbi_timer_armed != 0;
}
static void clint_set_shared_mtime(ocriscv_clint_dev_t *c, uint64_t v) {
    for (uint32_t h = 0; h < c->num_harts; ++h) c->params[h].mtime = v;
}
void ocriscv_clint_dev_set_mtime(ocriscv_clint_dev_t *c, uint64_t mtime) {
    if (c) { clint_set_shared_mtime(c, mtime); c->state_version++; }
}
void ocriscv_clint_dev_set_mtimecmp(ocriscv_clint_dev_t *c, uint32_t h, uint64_t v) {
    if (c && h < c->num_harts) { c->params[h].mtimecmp = v; c->state_version++; }
}
void ocriscv_clint_dev_set_sbi_timer(ocriscv_clint_dev_t *c, uint32_t h, uint64_t stimecmp) {
    if (c && h < c->num_harts) {
        c->params[h].stimecmp = stimecmp;
        c->params[h].sbi_timer_armed = 1;
        c->state_version++;
    }
}
void ocriscv_clint_dev_set_msip(ocriscv_clint_dev_t *c, uint32_t h, int value) {
    if (c && h < c->num_harts) { c->params[h].msip = value & 1; c->state_version++; }
}
void ocriscv_clint_dev_set_sbi_ipi(ocriscv_clint_dev_t *c, uint32_t h, bool pending) {
    if (c && h < c->num_harts) { c->sbi_ipi[h] = pending; c->state_version++; }
}
bool ocriscv_clint_dev_sbi_ipi_pending(const ocriscv_clint_dev_t *c, uint32_t h) {
    return c && h < c->num_harts && c->sbi_ipi[h];
}
void ocriscv_clint_dev_tick(ocriscv_clint_dev_t *c, uint64_t delta_ticks) {
    if (c == NULL) return;
    uint64_t v = c->params[0].mtime + delta_ticks;
    clint_set_shared_mtime(c, v);
}
void ocriscv_clint_dev_export_state(const ocriscv_clint_dev_t *c, ocriscv_clint_state_t *out) {
    if (out == NULL) return;
    memset(out, 0, sizeof(*out));
    if (c == NULL) return;
    out->num_harts = c->num_harts;
    out->mtime = c->params[0].mtime;
    for (uint32_t h = 0U; h < c->num_harts && h < 8U; ++h) {
        out->mtimecmp[h] = c->params[h].mtimecmp;
        out->stimecmp[h] = c->params[h].stimecmp;
        out->sbi_timer_armed[h] = c->params[h].sbi_timer_armed ? 1U : 0U;
        out->msip[h] = (uint8_t)(c->params[h].msip & 1);
        out->sbi_ipi[h] = c->sbi_ipi[h] ? 1U : 0U;
    }
}
bool ocriscv_clint_dev_import_state(ocriscv_clint_dev_t *c, const ocriscv_clint_state_t *st) {
    if (c == NULL || st == NULL || st->num_harts != c->num_harts) return false;
    clint_set_shared_mtime(c, st->mtime);
    for (uint32_t h = 0U; h < c->num_harts && h < 8U; ++h) {
        c->params[h].mtimecmp = st->mtimecmp[h];
        c->params[h].stimecmp = st->stimecmp[h];
        c->params[h].sbi_timer_armed = st->sbi_timer_armed[h] ? 1 : 0;
        c->params[h].msip = st->msip[h] ? 1 : 0;
        c->sbi_ipi[h] = st->sbi_ipi[h] ? 1 : 0;
    }
    c->state_version++;
    return true;
}

/* ========================================================================== */
/* Goldfish RTC                                                               */
/* ========================================================================== */
#define RTC_TIME_LOW 0x00ULL
#define RTC_TIME_HIGH 0x04ULL
#define RTC_ALARM_LOW 0x08ULL
#define RTC_ALARM_HIGH 0x0CULL
#define RTC_IRQ_ENABLED 0x10ULL
#define RTC_CLEAR_ALARM 0x14ULL
#define RTC_ALARM_STATUS 0x18ULL
#define RTC_CLEAR_INTERRUPT 0x1CULL

struct ocriscv_rtc {
    ocriscv_device_t dev;
    ocriscv_plic_t *plic;
    int irq;
    ocriscv_nano_clock_fn clock_fn;
    void *clock_user;
    uint64_t time_offset_ns;
    uint32_t latched_high;
    uint64_t alarm_next_ns;
    bool alarm_running;
    bool irq_enabled;
    bool irq_pending;
    bool external_time;
    uint64_t external_now_ns;
};

static uint64_t rtc_base_ns_locked(ocriscv_rtc_t *r) {
    if (r->external_time) return r->external_now_ns;
    return r->clock_fn ? r->clock_fn(r->clock_user) : ocriscv_host_epoch_ns();
}
static uint64_t rtc_current_ns_locked(ocriscv_rtc_t *r) {
    return rtc_base_ns_locked(r) + r->time_offset_ns;
}
static void rtc_update_irq_locked(ocriscv_rtc_t *r) {
    if (r->plic != NULL) ocriscv_plic_set_irq_level(r->plic, r->irq, r->irq_enabled && r->irq_pending);
}
void ocriscv_rtc_tick(ocriscv_rtc_t *r) {
    if (r == NULL) return;
    if (r->alarm_running && rtc_current_ns_locked(r) >= r->alarm_next_ns) {
        r->alarm_running = false;
        r->irq_pending = true;
        rtc_update_irq_locked(r);
    }
}
static uint32_t rtc_peek_word(ocriscv_rtc_t *r, uint64_t off) {
    switch (off) {
    case RTC_TIME_LOW: return (uint32_t)rtc_current_ns_locked(r);
    case RTC_TIME_HIGH: return (uint32_t)(rtc_current_ns_locked(r) >> 32);
    case RTC_ALARM_LOW: return (uint32_t)r->alarm_next_ns;
    case RTC_ALARM_HIGH: return (uint32_t)(r->alarm_next_ns >> 32);
    case RTC_IRQ_ENABLED: return r->irq_enabled ? 1U : 0U;
    default: return 0U;
    }
}
static uint32_t rtc_read32_internal(ocriscv_rtc_t *r, uint64_t off) {
    ocriscv_rtc_tick(r);
    switch (off) {
    case RTC_TIME_LOW: {
        uint64_t now = rtc_current_ns_locked(r);
        r->latched_high = (uint32_t)(now >> 32);
        return (uint32_t)now;
    }
    case RTC_TIME_HIGH: return r->latched_high;
    case RTC_ALARM_LOW: return (uint32_t)r->alarm_next_ns;
    case RTC_ALARM_HIGH: return (uint32_t)(r->alarm_next_ns >> 32);
    case RTC_IRQ_ENABLED: return r->irq_enabled ? 1U : 0U;
    case RTC_ALARM_STATUS: return r->alarm_running ? 1U : 0U;
    default: return 0U;
    }
}
static void rtc_write32_internal(ocriscv_rtc_t *r, uint64_t off, uint32_t value) {
    if (off == RTC_TIME_LOW || off == RTC_TIME_HIGH) {
        uint64_t base = rtc_base_ns_locked(r);
        uint64_t cur = base + r->time_offset_ns;
        uint64_t updated = (off == RTC_TIME_LOW)
            ? ((cur & 0xFFFFFFFF00000000ULL) | value)
            : ((cur & 0xFFFFFFFFULL) | ((uint64_t)value << 32));
        r->time_offset_ns = updated - base;
        ocriscv_rtc_tick(r);
        return;
    }
    if (off == RTC_ALARM_LOW) {
        r->alarm_next_ns = (r->alarm_next_ns & 0xFFFFFFFF00000000ULL) | value;
        r->alarm_running = true;
        ocriscv_rtc_tick(r);
        return;
    }
    if (off == RTC_ALARM_HIGH) {
        r->alarm_next_ns = (r->alarm_next_ns & 0xFFFFFFFFULL) | ((uint64_t)value << 32);
        return;
    }
    if (off == RTC_IRQ_ENABLED) {
        r->irq_enabled = (value & 1U) != 0U;
        ocriscv_rtc_tick(r);
        rtc_update_irq_locked(r);
        return;
    }
    if (off == RTC_CLEAR_ALARM) { r->alarm_running = false; return; }
    if (off == RTC_CLEAR_INTERRUPT) { r->irq_pending = false; rtc_update_irq_locked(r); return; }
}
static uint64_t rtc_read_op(void *ctx, uint64_t off, uint32_t width) {
    ocriscv_rtc_t *r = (ocriscv_rtc_t *)ctx;
    switch (width) {
    case 1U: return (rtc_read32_internal(r, off & ~3ULL) >> ((off & 3ULL) * 8ULL)) & 0xFFULL;
    case 2U: return (rtc_read32_internal(r, off & ~3ULL) >> ((off & 2ULL) * 8ULL)) & 0xFFFFULL;
    case 4U: return rtc_read32_internal(r, off);
    case 8U: {
        uint64_t lo = rtc_read32_internal(r, off) & 0xFFFFFFFFULL;
        uint64_t hi = rtc_read32_internal(r, off + 4ULL) & 0xFFFFFFFFULL;
        return lo | (hi << 32);
    }
    default: return 0ULL;
    }
}
static void rtc_write_op(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    ocriscv_rtc_t *r = (ocriscv_rtc_t *)ctx;
    switch (width) {
    case 1U: {
        uint64_t aligned = off & ~3ULL;
        uint32_t shift = (uint32_t)((off & 3ULL) * 8ULL);
        uint32_t merged = (rtc_peek_word(r, aligned) & ~(0xFFU << shift)) | (((uint32_t)value & 0xFFU) << shift);
        rtc_write32_internal(r, aligned, merged);
        break;
    }
    case 2U: {
        uint64_t aligned = off & ~3ULL;
        uint32_t shift = (uint32_t)((off & 2ULL) * 8ULL);
        uint32_t merged = (rtc_peek_word(r, aligned) & ~(0xFFFFU << shift)) | (((uint32_t)value & 0xFFFFU) << shift);
        rtc_write32_internal(r, aligned, merged);
        break;
    }
    case 4U: rtc_write32_internal(r, off, (uint32_t)value); break;
    case 8U:
        if (off == RTC_ALARM_LOW) {
            rtc_write32_internal(r, RTC_ALARM_HIGH, (uint32_t)(value >> 32));
            rtc_write32_internal(r, RTC_ALARM_LOW, (uint32_t)value);
        } else {
            rtc_write32_internal(r, off, (uint32_t)value);
            rtc_write32_internal(r, off + 4ULL, (uint32_t)(value >> 32));
        }
        break;
    default: break;
    }
}
static void rtc_reset_op(void *ctx) {
    ocriscv_rtc_t *r = (ocriscv_rtc_t *)ctx;
    r->time_offset_ns = 0;
    r->latched_high = 0;
    r->alarm_next_ns = 0;
    r->alarm_running = false;
    r->irq_enabled = false;
    r->irq_pending = false;
    rtc_update_irq_locked(r);
}
static void rtc_tick_op(void *ctx, uint64_t now_ns) {
    (void)now_ns;
    ocriscv_rtc_tick((ocriscv_rtc_t *)ctx);
}
static const ocriscv_device_ops_t k_rtc_ops = {
    .read = rtc_read_op, .write = rtc_write_op, .reset = rtc_reset_op, .tick = rtc_tick_op
};
ocriscv_rtc_t *ocriscv_rtc_create(ocriscv_plic_t *plic, int irq,
                                  ocriscv_nano_clock_fn clock_fn, void *clock_user) {
    ocriscv_rtc_t *r = (ocriscv_rtc_t *)calloc(1, sizeof(*r));
    if (r == NULL) return NULL;
    r->plic = plic;
    r->irq = irq;
    r->clock_fn = clock_fn;
    r->clock_user = clock_user;
    r->dev.ops = &k_rtc_ops;
    r->dev.ctx = r;
    r->dev.base = OCRISCV_RTC_BASE_ADDR;
    r->dev.size = OCRISCV_RTC_SIZE;
    r->dev.name = "goldfish-rtc";
    return r;
}
void ocriscv_rtc_destroy(ocriscv_rtc_t *rtc) { free(rtc); }
ocriscv_device_t *ocriscv_rtc_device(ocriscv_rtc_t *rtc) { return rtc ? &rtc->dev : NULL; }
void ocriscv_rtc_set_clock(ocriscv_rtc_t *rtc, ocriscv_nano_clock_fn fn, void *user) {
    if (rtc) { rtc->clock_fn = fn; rtc->clock_user = user; rtc->external_time = false; }
}
void ocriscv_rtc_set_external_time(ocriscv_rtc_t *rtc, uint64_t now_ns) {
    if (rtc) { rtc->external_time = true; rtc->external_now_ns = now_ns; }
}
uint64_t ocriscv_rtc_time_offset_ns(const ocriscv_rtc_t *rtc) { return rtc ? rtc->time_offset_ns : 0; }
bool ocriscv_rtc_is_alarm_running(const ocriscv_rtc_t *rtc) { return rtc && rtc->alarm_running; }
bool ocriscv_rtc_is_irq_enabled(const ocriscv_rtc_t *rtc) { return rtc && rtc->irq_enabled; }
bool ocriscv_rtc_is_irq_pending(const ocriscv_rtc_t *rtc) { return rtc && rtc->irq_pending; }
void ocriscv_rtc_get_state(const ocriscv_rtc_t *rtc, ocriscv_rtc_state_t *out) {
    if (!rtc || !out) return;
    memset(out, 0, sizeof(*out));
    out->time_offset_ns = rtc->time_offset_ns; out->alarm_next_ns = rtc->alarm_next_ns;
    out->latched_high = rtc->latched_high; out->alarm_running = rtc->alarm_running;
    out->irq_enabled = rtc->irq_enabled; out->irq_pending = rtc->irq_pending;
}
void ocriscv_rtc_set_state(ocriscv_rtc_t *rtc, const ocriscv_rtc_state_t *state) {
    if (!rtc || !state) return;
    rtc->time_offset_ns = state->time_offset_ns; rtc->alarm_next_ns = state->alarm_next_ns;
    rtc->latched_high = state->latched_high; rtc->alarm_running = state->alarm_running;
    rtc->irq_enabled = state->irq_enabled; rtc->irq_pending = state->irq_pending;
    rtc_update_irq_locked(rtc);
}

/* ========================================================================== */
/* QEMU fw_cfg MMIO + DMA                                                     */
/* ========================================================================== */
#define FWCFG_REG_DATA 0x00ULL
#define FWCFG_REG_SELECTOR 0x08ULL
#define FWCFG_REG_DMA_ADDR 0x10ULL
#define FWCFG_REG_DMA_ADDR_HI 0x10ULL
#define FWCFG_REG_DMA_ADDR_LO 0x14ULL
#define FWCFG_SIGNATURE 0x0000
#define FWCFG_ID 0x0001
#define FWCFG_NOGRAPHIC 0x0004
#define FWCFG_NB_CPUS 0x0005
#define FWCFG_MAX_CPUS 0x000F
#define FWCFG_FILE_DIR 0x0019
#define FWCFG_FILE_FIRST 0x0020
#define FWCFG_FILE_ENTRY_BYTES 64
#define FWCFG_FILE_NAME_MAX 56
#define FWCFG_DMA_CHUNK 4096

typedef struct fwcfg_file {
    char name[FWCFG_FILE_NAME_MAX];
    uint8_t *data;
    size_t len;
    struct fwcfg_file *next;
} fwcfg_file_t;

struct ocriscv_fwcfg {
    ocriscv_device_t dev;
    ocriscv_machine_t *machine;
    int boot_menu_wait_ms;
    bool nographic;
    uint32_t num_harts;
    uint16_t selector;
    uint64_t data_offset;
    uint64_t dma_addr_high;
    int pending_selector_hi;
    fwcfg_file_t *files;
    uint8_t *dir_data;
    size_t dir_len;
    /* standard entries */
    uint8_t sig[4];
    uint8_t id[4];
    uint8_t nographic_val[2];
    uint8_t nb_cpus[2];
    uint8_t max_cpus[2];
};

static uint32_t fwcfg_read_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}
static uint64_t fwcfg_read_be64(const uint8_t *p) {
    return ((uint64_t)fwcfg_read_be32(p) << 32) | (uint64_t)fwcfg_read_be32(p + 4);
}
static void fwcfg_put_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}
static void fwcfg_put_be16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v;
}
static void fwcfg_put_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
}
static void fwcfg_put_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static fwcfg_file_t *fwcfg_find_file(ocriscv_fwcfg_t *f, const char *name) {
    for (fwcfg_file_t *it = f->files; it; it = it->next) if (strcmp(it->name, name) == 0) return it;
    return NULL;
}
static void fwcfg_rebuild_dir(ocriscv_fwcfg_t *f) {
    /* sort files by name (simple insertion into sorted linked list or sort array) */
    size_t count = 0;
    for (fwcfg_file_t *it = f->files; it; it = it->next) count++;
    fwcfg_file_t **arr = count ? (fwcfg_file_t **)malloc(count * sizeof(*arr)) : NULL;
    size_t idx = 0;
    for (fwcfg_file_t *it = f->files; it; it = it->next) arr[idx++] = it;
    if (arr != NULL) {
        for (size_t i = 1; i < count; ++i) {
            fwcfg_file_t *key = arr[i];
            size_t j = i;
            while (j > 0 && strcmp(arr[j - 1]->name, key->name) > 0) {
                arr[j] = arr[j - 1];
                --j;
            }
            arr[j] = key;
        }
    }
    size_t total = 4 + count * FWCFG_FILE_ENTRY_BYTES;
    uint8_t *dir = (uint8_t *)calloc(1, total);
    if (dir == NULL) { free(arr); return; }
    fwcfg_put_be32(dir, (uint32_t)count);
    for (size_t i = 0; i < count; ++i) {
        fwcfg_file_t *it = arr[i];
        uint8_t *e = dir + 4 + i * FWCFG_FILE_ENTRY_BYTES;
        fwcfg_put_be32(e, (uint32_t)it->len);
        fwcfg_put_be16(e + 4, (uint16_t)(FWCFG_FILE_FIRST + i));
        size_t nlen = strlen(it->name);
        if (nlen > FWCFG_FILE_NAME_MAX - 1) nlen = FWCFG_FILE_NAME_MAX - 1;
        memcpy(e + 8, it->name, nlen);
    }
    free(f->dir_data);
    f->dir_data = dir;
    f->dir_len = total;
    free(arr);
}

ocriscv_fwcfg_t *ocriscv_fwcfg_create(ocriscv_machine_t *machine, int boot_menu_wait_ms,
                                      bool nographic, uint32_t num_harts) {
    ocriscv_fwcfg_t *f = (ocriscv_fwcfg_t *)calloc(1, sizeof(*f));
    if (f == NULL) return NULL;
    f->machine = machine;
    f->nographic = nographic;
    f->num_harts = num_harts < 1U ? 1U : (num_harts > 8U ? 8U : num_harts);
    if (boot_menu_wait_ms < 0) boot_menu_wait_ms = 0;
    if (boot_menu_wait_ms > 65535) boot_menu_wait_ms = 65535;
    f->boot_menu_wait_ms = boot_menu_wait_ms;
    f->pending_selector_hi = -1;
    memcpy(f->sig, "QEMU", 4);
    fwcfg_put_le32(f->id, 0x01U | 0x02U);
    fwcfg_put_le16(f->nographic_val, nographic ? 1U : 0U);
    fwcfg_put_le16(f->nb_cpus, (uint16_t)f->num_harts);
    fwcfg_put_le16(f->max_cpus, (uint16_t)f->num_harts);
    f->dev.ops = &(const ocriscv_device_ops_t){0};
    /* ops set below via static */
    f->dev.ops = NULL;
    extern const ocriscv_device_ops_t ocriscv_fwcfg_ops;
    f->dev.ops = &ocriscv_fwcfg_ops;
    f->dev.ctx = f;
    f->dev.base = OCRISCV_FWCFG_BASE_ADDR;
    f->dev.size = OCRISCV_FWCFG_SIZE;
    f->dev.name = "fw_cfg";
    uint8_t wait[2];
    fwcfg_put_le16(wait, (uint16_t)f->boot_menu_wait_ms);
    fwcfg_file_t *bm = (fwcfg_file_t *)calloc(1, sizeof(*bm));
    if (bm != NULL) {
        strcpy(bm->name, "etc/boot-menu-wait");
        bm->len = 2;
        bm->data = (uint8_t *)malloc(2);
        if (bm->data != NULL) memcpy(bm->data, wait, 2);
        f->files = bm;
    }
    fwcfg_rebuild_dir(f);
    return f;
}
void ocriscv_fwcfg_destroy(ocriscv_fwcfg_t *f) {
    if (f == NULL) return;
    fwcfg_file_t *it = f->files;
    while (it) { fwcfg_file_t *n = it->next; free(it->data); free(it); it = n; }
    free(f->dir_data);
    free(f);
}

static const uint8_t *fwcfg_selected_entry(ocriscv_fwcfg_t *f, size_t *out_len) {
    uint32_t sel = f->selector & 0x3FFFU;
    *out_len = 0;
    switch (sel) {
    case FWCFG_SIGNATURE: *out_len = 4; return f->sig;
    case FWCFG_ID: *out_len = 4; return f->id;
    case FWCFG_NOGRAPHIC: *out_len = 2; return f->nographic_val;
    case FWCFG_NB_CPUS: *out_len = 2; return f->nb_cpus;
    case FWCFG_MAX_CPUS: *out_len = 2; return f->max_cpus;
    case FWCFG_FILE_DIR: *out_len = f->dir_len; return f->dir_data;
    default: break;
    }
    if (sel >= FWCFG_FILE_FIRST) {
        size_t count = 0;
        for (fwcfg_file_t *it = f->files; it; it = it->next) count++;
        fwcfg_file_t **arr = count ? (fwcfg_file_t **)malloc(count * sizeof(*arr)) : NULL;
        if (arr != NULL) {
            size_t idx = 0;
            for (fwcfg_file_t *it = f->files; it; it = it->next) arr[idx++] = it;
            for (size_t i = 1; i < count; ++i) {
                fwcfg_file_t *key = arr[i];
                size_t j = i;
                while (j > 0 && strcmp(arr[j - 1]->name, key->name) > 0) { arr[j] = arr[j - 1]; --j; }
                arr[j] = key;
            }
            uint32_t fi = sel - FWCFG_FILE_FIRST;
            if (fi < count) {
                *out_len = arr[fi]->len;
                const uint8_t *ret = arr[fi]->data;
                free(arr);
                return ret;
            }
            free(arr);
        }
    }
    return NULL;
}
static uint8_t fwcfg_next_byte(ocriscv_fwcfg_t *f) {
    size_t len = 0;
    const uint8_t *data = fwcfg_selected_entry(f, &len);
    uint8_t b = 0;
    if (data != NULL && f->data_offset < len) b = data[f->data_offset];
    if (f->data_offset < UINT64_MAX) f->data_offset++;
    return b;
}
static void fwcfg_select(ocriscv_fwcfg_t *f, int sel) {
    f->selector = (uint16_t)(sel & 0xFFFF);
    f->data_offset = 0;
    f->pending_selector_hi = -1;
}
static bool fwcfg_ram_range_ok(ocriscv_machine_t *m, uint64_t addr, uint64_t len) {
    if (m == NULL || len > SIZE_MAX) return false;
    uint8_t dummy;
    if (len == 0ULL) return true;
    return ocriscv_ram_read(m, addr, &dummy, 1U) && ocriscv_ram_read(m, addr + len - 1ULL, &dummy, 1U);
}
static void fwcfg_write_status(ocriscv_machine_t *m, uint64_t desc_addr, uint32_t flags) {
    if (m == NULL) return;
    uint8_t b[4];
    fwcfg_put_be32(b, flags);
    ocriscv_ram_write(m, desc_addr, b, 4U);
}
static void fwcfg_execute_dma(ocriscv_fwcfg_t *f, uint64_t desc_addr) {
    if (f->machine == NULL || !fwcfg_ram_range_ok(f->machine, desc_addr, 16U)) return;
    uint8_t desc[16];
    if (!ocriscv_ram_read(f->machine, desc_addr, desc, 16U)) return;
    uint32_t control = fwcfg_read_be32(desc);
    uint64_t length = fwcfg_read_be32(desc + 4);
    uint64_t buf_addr = fwcfg_read_be64(desc + 8);
    if ((control & 0x08U) != 0U) fwcfg_select(f, (int)((control >> 16) & 0xFFFFU));
    uint32_t op = control & 0xFFFFU;
    if (length > 0ULL) {
        if ((op & 0x10U) != 0U) { /* WRITE: ignore mutation, validate/advance */
            if (!fwcfg_ram_range_ok(f->machine, buf_addr, length)) {
                fwcfg_write_status(f->machine, desc_addr, 1U);
                return;
            }
            if (UINT64_MAX - f->data_offset < length) f->data_offset = UINT64_MAX;
            else f->data_offset += length;
        } else if ((op & 0x02U) != 0U) { /* READ */
            if (!fwcfg_ram_range_ok(f->machine, buf_addr, length)) {
                fwcfg_write_status(f->machine, desc_addr, 1U);
                return;
            }
            uint64_t copied = 0;
            uint8_t chunk[FWCFG_DMA_CHUNK];
            while (copied < length) {
                uint64_t step = length - copied;
                if (step > FWCFG_DMA_CHUNK) step = FWCFG_DMA_CHUNK;
                for (uint64_t i = 0; i < step; ++i) chunk[i] = fwcfg_next_byte(f);
                if (!ocriscv_ram_write(f->machine, buf_addr + copied, chunk, (size_t)step)) {
                    fwcfg_write_status(f->machine, desc_addr, 1U);
                    return;
                }
                copied += step;
            }
        } else if ((op & 0x04U) != 0U) { /* SKIP */
            if (UINT64_MAX - f->data_offset < length) f->data_offset = UINT64_MAX;
            else f->data_offset += length;
        }
    }
    fwcfg_write_status(f->machine, desc_addr, 0U);
}

static uint8_t fwcfg_read_byte_mmio(ocriscv_fwcfg_t *f, uint64_t off) {
    if (off >= FWCFG_REG_DATA && off < FWCFG_REG_SELECTOR) return fwcfg_next_byte(f);
    if (off >= FWCFG_REG_DMA_ADDR && off < OCRISCV_FWCFG_SIZE) {
        static const uint8_t sig[8] = { 'Q','E','M','U',' ','C','F','G' };
        return sig[(size_t)(off - FWCFG_REG_DMA_ADDR)];
    }
    return 0;
}
static uint64_t fwcfg_read_op(void *ctx, uint64_t off, uint32_t width) {
    ocriscv_fwcfg_t *f = (ocriscv_fwcfg_t *)ctx;
    switch (width) {
    case 1U: return fwcfg_read_byte_mmio(f, off);
    case 2U: {
        if (off >= FWCFG_REG_DATA && off + 2 <= FWCFG_REG_SELECTOR) {
            uint32_t b0 = fwcfg_next_byte(f), b1 = fwcfg_next_byte(f);
            return b0 | (b1 << 8);
        }
        if (off >= FWCFG_REG_DMA_ADDR && off + 2 <= OCRISCV_FWCFG_SIZE) {
            uint32_t i = (uint32_t)(off - FWCFG_REG_DMA_ADDR);
            return (uint32_t)fwcfg_read_byte_mmio(f, FWCFG_REG_DMA_ADDR + i) |
                   ((uint32_t)fwcfg_read_byte_mmio(f, FWCFG_REG_DMA_ADDR + i + 1U) << 8);
        }
        return 0;
    }
    case 4U: {
        if (off >= FWCFG_REG_DATA && off + 4 <= FWCFG_REG_SELECTOR) {
            uint32_t v = 0;
            for (unsigned i = 0; i < 4; ++i) v |= (uint32_t)fwcfg_next_byte(f) << (8U * i);
            return v;
        }
        if (off >= FWCFG_REG_DMA_ADDR && off + 4 <= OCRISCV_FWCFG_SIZE) {
            uint32_t i = (uint32_t)(off - FWCFG_REG_DMA_ADDR);
            uint32_t v = 0;
            for (unsigned k = 0; k < 4; ++k) v |= (uint32_t)fwcfg_read_byte_mmio(f, FWCFG_REG_DMA_ADDR + i + k) << (8U * k);
            return v;
        }
        return 0;
    }
    case 8U: {
        if (off == FWCFG_REG_DATA) {
            uint64_t lo = fwcfg_read_op(f, FWCFG_REG_DATA, 4U) & 0xFFFFFFFFULL;
            uint64_t hi = fwcfg_read_op(f, FWCFG_REG_DATA, 4U) & 0xFFFFFFFFULL;
            return lo | (hi << 32);
        }
        if (off == FWCFG_REG_DMA_ADDR) {
            uint64_t lo = fwcfg_read_op(f, FWCFG_REG_DMA_ADDR_HI, 4U) & 0xFFFFFFFFULL;
            uint64_t hi = fwcfg_read_op(f, FWCFG_REG_DMA_ADDR_LO, 4U) & 0xFFFFFFFFULL;
            return lo | (hi << 32);
        }
        return 0;
    }
    default: return 0;
    }
}
static uint32_t bswap32_u(uint32_t v) {
    return ((v & 0xFFU) << 24) | ((v & 0xFF00U) << 8) | ((v >> 8) & 0xFF00U) | (v >> 24);
}
static uint64_t bswap64_u(uint64_t v) {
    return ((uint64_t)bswap32_u((uint32_t)v) << 32) | bswap32_u((uint32_t)(v >> 32));
}
static void fwcfg_write_op(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    ocriscv_fwcfg_t *f = (ocriscv_fwcfg_t *)ctx;
    switch (width) {
    case 1U:
        if (off == FWCFG_REG_SELECTOR) f->pending_selector_hi = (int)(value & 0xFFU);
        else if (off == FWCFG_REG_SELECTOR + 1ULL) {
            int hi = f->pending_selector_hi >= 0 ? f->pending_selector_hi : 0;
            fwcfg_select(f, (hi << 8) | (int)(value & 0xFFU));
        }
        break;
    case 2U:
        if (off == FWCFG_REG_SELECTOR) {
            int sel = (int)(((value & 0xFFU) << 8) | ((value >> 8) & 0xFFU));
            fwcfg_select(f, sel);
        }
        break;
    case 4U:
        if (off == FWCFG_REG_SELECTOR) {
            int sel = (int)(((value & 0xFFU) << 8) | ((value >> 8) & 0xFFU));
            fwcfg_select(f, sel);
        } else if (off == FWCFG_REG_DMA_ADDR_HI) {
            f->dma_addr_high = (uint64_t)bswap32_u((uint32_t)value);
        } else if (off == FWCFG_REG_DMA_ADDR_LO) {
            uint64_t low = (uint64_t)bswap32_u((uint32_t)value);
            uint64_t desc = (f->dma_addr_high << 32) | low;
            f->dma_addr_high = 0;
            fwcfg_execute_dma(f, desc);
        }
        break;
    case 8U:
        if (off == FWCFG_REG_DMA_ADDR) {
            f->dma_addr_high = 0;
            fwcfg_execute_dma(f, bswap64_u((uint64_t)value));
        }
        break;
    default: break;
    }
}
static void fwcfg_reset_op(void *ctx) {
    ocriscv_fwcfg_t *f = (ocriscv_fwcfg_t *)ctx;
    f->selector = 0;
    f->data_offset = 0;
    f->dma_addr_high = 0;
    f->pending_selector_hi = -1;
}
const ocriscv_device_ops_t ocriscv_fwcfg_ops = {
    .read = fwcfg_read_op, .write = fwcfg_write_op, .reset = fwcfg_reset_op, .tick = NULL
};
ocriscv_device_t *ocriscv_fwcfg_device(ocriscv_fwcfg_t *fwcfg) { return fwcfg ? &fwcfg->dev : NULL; }
void ocriscv_fwcfg_set_boot_menu_wait(ocriscv_fwcfg_t *f, int wait_ms) {
    if (f == NULL) return;
    if (wait_ms < 0) wait_ms = 0;
    if (wait_ms > 65535) wait_ms = 65535;
    f->boot_menu_wait_ms = wait_ms;
    fwcfg_file_t *bm = fwcfg_find_file(f, "etc/boot-menu-wait");
    if (bm == NULL) {
        bm = (fwcfg_file_t *)calloc(1, sizeof(*bm));
        if (bm == NULL) return;
        strcpy(bm->name, "etc/boot-menu-wait");
        bm->data = (uint8_t *)calloc(1, 2);
        bm->len = 2;
        bm->next = f->files;
        f->files = bm;
    }
    if (bm->data != NULL && bm->len >= 2) fwcfg_put_le16(bm->data, (uint16_t)wait_ms);
    fwcfg_rebuild_dir(f);
}
void ocriscv_fwcfg_set_nographic(ocriscv_fwcfg_t *f, bool nographic) {
    if (f == NULL) return;
    f->nographic = nographic;
    fwcfg_put_le16(f->nographic_val, nographic ? 1U : 0U);
}
void ocriscv_fwcfg_set_num_harts(ocriscv_fwcfg_t *f, uint32_t num_harts) {
    if (f == NULL) return;
    if (num_harts < 1U) num_harts = 1U;
    if (num_harts > 8U) num_harts = 8U;
    f->num_harts = num_harts;
    fwcfg_put_le16(f->nb_cpus, (uint16_t)num_harts);
    fwcfg_put_le16(f->max_cpus, (uint16_t)num_harts);
}
int ocriscv_fwcfg_put_file(ocriscv_fwcfg_t *f, const char *name, const void *data, size_t len) {
    if (f == NULL || name == NULL || name[0] == '\0' || strlen(name) >= FWCFG_FILE_NAME_MAX) return -1;
    fwcfg_file_t *it = fwcfg_find_file(f, name);
    if (it == NULL) {
        it = (fwcfg_file_t *)calloc(1, sizeof(*it));
        if (it == NULL) return -1;
        strncpy(it->name, name, sizeof(it->name) - 1);
        it->next = f->files;
        f->files = it;
    }
    uint8_t *copy = NULL;
    if (data != NULL && len > 0) {
        copy = (uint8_t *)malloc(len);
        if (copy == NULL) return -1;
        memcpy(copy, data, len);
    }
    free(it->data);
    it->data = copy;
    it->len = len;
    fwcfg_rebuild_dir(f);
    return 0;
}
void ocriscv_fwcfg_remove_file(ocriscv_fwcfg_t *f, const char *name) {
    if (f == NULL || name == NULL) return;
    fwcfg_file_t **pp = &f->files;
    while (*pp) {
        if (strcmp((*pp)->name, name) == 0) {
            fwcfg_file_t *it = *pp;
            *pp = it->next;
            free(it->data);
            free(it);
            fwcfg_rebuild_dir(f);
            return;
        }
        pp = &(*pp)->next;
    }
}
uint16_t ocriscv_fwcfg_selector(const ocriscv_fwcfg_t *f) { return f ? f->selector : 0; }
uint64_t ocriscv_fwcfg_data_offset(const ocriscv_fwcfg_t *f) { return f ? f->data_offset : 0; }
uint64_t ocriscv_fwcfg_dma_addr_high(const ocriscv_fwcfg_t *f) { return f ? f->dma_addr_high : 0; }
int ocriscv_fwcfg_boot_menu_wait(const ocriscv_fwcfg_t *f) { return f ? f->boot_menu_wait_ms : 0; }
bool ocriscv_fwcfg_nographic(const ocriscv_fwcfg_t *f) { return f && f->nographic; }
uint32_t ocriscv_fwcfg_num_harts(const ocriscv_fwcfg_t *f) { return f ? f->num_harts : 0; }
void ocriscv_fwcfg_set_selector(ocriscv_fwcfg_t *f, uint16_t selector) { if (f) { f->selector = selector; f->data_offset = 0; f->pending_selector_hi = -1; } }
void ocriscv_fwcfg_set_data_offset(ocriscv_fwcfg_t *f, uint64_t offset) { if (f) f->data_offset = offset; }
void ocriscv_fwcfg_set_dma_addr_high(ocriscv_fwcfg_t *f, uint64_t high) { if (f) f->dma_addr_high = high; }
