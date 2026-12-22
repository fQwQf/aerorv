/* Pure C FDT v17 builder for the QEMU-virt-compatible RV64GC platform. */
#include "aerovm.h"

#include <stdint.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FDT_MAGIC 0xd00dfeedU
#define FDT_BEGIN_NODE 1U
#define FDT_END_NODE 2U
#define FDT_PROP 3U
#define FDT_END 9U
#define FDT_HEADER_SIZE 40U
#define FDT_MEM_RSVMAP_SIZE 16U
#define FDT_RNG_SEED_BYTES 64U

struct aerovm_fdt_writer {
    uint8_t *struct_buf;
    size_t slen, scap;
    uint8_t *str_buf;
    size_t tlen, tcap;
    uint32_t irq_bias;
    bool oom;
};
typedef struct aerovm_fdt_writer fdt_writer_t;

static void w_reserve(uint8_t **buf, size_t *cap, size_t need) {
    if (*cap >= need) return;
    size_t nc = (*cap == 0U) ? 2048U : *cap;
    while (nc < need) nc *= 2U;
    uint8_t *p = (uint8_t *)realloc(*buf, nc);
    if (p == NULL) return;
    *buf = p;
    *cap = nc;
}

static void w_bytes(fdt_writer_t *w, const void *data, size_t len) {
    if (w->oom) return;
    w_reserve(&w->struct_buf, &w->scap, w->slen + len);
    if (w->struct_buf == NULL || w->scap < w->slen + len) {
        w->oom = true;
        return;
    }
    if (len > 0U) memcpy(w->struct_buf + w->slen, data, len);
    w->slen += len;
}

static void w_u8(fdt_writer_t *w, uint8_t v) { w_bytes(w, &v, 1U); }
static void w_be32(fdt_writer_t *w, uint32_t v) {
    uint8_t b[4] = { (uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v };
    w_bytes(w, b, 4U);
}
static void w_pad4(fdt_writer_t *w) {
    while ((w->slen & 3U) != 0U) w_u8(w, 0U);
}

static void w_begin_node(fdt_writer_t *w, const char *name) {
    w_be32(w, FDT_BEGIN_NODE);
    if (name != NULL && *name != '\0') {
        w_bytes(w, name, strlen(name));
    }
    w_u8(w, 0U);
    w_pad4(w);
}
static void w_end_node(fdt_writer_t *w) { w_be32(w, FDT_END_NODE); }

static uint32_t w_intern(fdt_writer_t *w, const char *name) {
    size_t nlen = strlen(name) + 1U;
    size_t pos = 0U;
    while (pos < w->tlen) {
        const char *s = (const char *)(w->str_buf + pos);
        size_t l = strlen(s) + 1U;
        if (l == nlen && memcmp(s, name, nlen) == 0U) return (uint32_t)pos;
        pos += l;
    }
    uint32_t off = (uint32_t)w->tlen;
    w_reserve(&w->str_buf, &w->tcap, w->tlen + nlen);
    if (w->str_buf == NULL || w->tcap < w->tlen + nlen) {
        w->oom = true;
        return 0U;
    }
    memcpy(w->str_buf + w->tlen, name, nlen);
    w->tlen += nlen;
    return off;
}

static void w_prop(fdt_writer_t *w, const char *name, const void *data, size_t len) {
    uint32_t noff = w_intern(w, name);
    w_be32(w, FDT_PROP);
    w_be32(w, (uint32_t)len);
    w_be32(w, noff);
    if (len > 0U) {
        w_bytes(w, data, len);
        w_pad4(w);
    }
}
static void w_prop_empty(fdt_writer_t *w, const char *name) { w_prop(w, name, NULL, 0U); }
static void w_prop_u32(fdt_writer_t *w, const char *name, uint32_t v) {
    uint8_t b[4] = { (uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v };
    w_prop(w, name, b, 4U);
}
static void w_prop_u64(fdt_writer_t *w, const char *name, uint64_t v) {
    uint8_t b[8];
    for (int i = 0; i < 4; ++i) {
        b[i] = (uint8_t)(v >> (56 - i * 8));
        b[4 + i] = (uint8_t)(v >> (24 - i * 8));
    }
    w_prop(w, name, b, 8U);
}
static void w_prop_u32_arr(fdt_writer_t *w, const char *name, const uint32_t *v, size_t n) {
    uint8_t *b = (uint8_t *)malloc(n * 4U);
    if (b == NULL && n > 0U) { w->oom = true; return; }
    for (size_t i = 0; i < n; ++i) {
        uint32_t x = v[i];
        b[i*4+0] = (uint8_t)(x >> 24);
        b[i*4+1] = (uint8_t)(x >> 16);
        b[i*4+2] = (uint8_t)(x >> 8);
        b[i*4+3] = (uint8_t)x;
    }
    w_prop(w, name, b, n * 4U);
    free(b);
}
static void w_prop_u64_arr(fdt_writer_t *w, const char *name, const uint64_t *v, size_t n) {
    uint8_t *b = (uint8_t *)malloc(n * 8U);
    if (b == NULL && n > 0U) { w->oom = true; return; }
    for (size_t i = 0; i < n; ++i) {
        uint64_t x = v[i];
        for (int j = 0; j < 8; ++j) b[i*8+j] = (uint8_t)(x >> (56 - j * 8));
    }
    w_prop(w, name, b, n * 8U);
    free(b);
}
static void w_prop_string(fdt_writer_t *w, const char *name, const char *s) {
    w_prop(w, name, s, strlen(s) + 1U);
}
static void w_prop_string_list(fdt_writer_t *w, const char *name, const char *const *vals, size_t n) {
    size_t len = 0U;
    for (size_t i = 0; i < n; ++i) len += strlen(vals[i]) + 1U;
    uint8_t *b = (uint8_t *)malloc(len);
    if (b == NULL) { w->oom = true; return; }
    size_t pos = 0U;
    for (size_t i = 0; i < n; ++i) {
        size_t l = strlen(vals[i]) + 1U;
        memcpy(b + pos, vals[i], l);
        pos += l;
    }
    w_prop(w, name, b, len);
    free(b);
}

void aerovm_fdt_begin_node(aerovm_fdt_writer_t *w, const char *name) {
    if (w != NULL) w_begin_node(w, name);
}
void aerovm_fdt_end_node(aerovm_fdt_writer_t *w) {
    if (w != NULL) w_end_node(w);
}
void aerovm_fdt_prop_empty(aerovm_fdt_writer_t *w, const char *name) {
    if (w != NULL && name != NULL) w_prop_empty(w, name);
}
void aerovm_fdt_prop_u32(aerovm_fdt_writer_t *w, const char *name, uint32_t value) {
    if (w != NULL && name != NULL) w_prop_u32(w, name, value);
}
void aerovm_fdt_prop_u64(aerovm_fdt_writer_t *w, const char *name, uint64_t value) {
    if (w != NULL && name != NULL) w_prop_u64(w, name, value);
}
void aerovm_fdt_prop_u32_array(aerovm_fdt_writer_t *w, const char *name,
                                const uint32_t *vals, size_t count) {
    if (w != NULL && name != NULL) w_prop_u32_arr(w, name, vals, count);
}
void aerovm_fdt_prop_u64_array(aerovm_fdt_writer_t *w, const char *name,
                                const uint64_t *vals, size_t count) {
    if (w != NULL && name != NULL) w_prop_u64_arr(w, name, vals, count);
}
void aerovm_fdt_prop_reg(aerovm_fdt_writer_t *w, uint64_t base, uint64_t size) {
    if (w == NULL) return;
    uint64_t reg[2] = { base, size };
    w_prop_u64_arr(w, "reg", reg, 2U);
}
void aerovm_fdt_prop_plic_irq(aerovm_fdt_writer_t *w, uint32_t irq) {
    if (w == NULL) return;
    w_prop_u32(w, "interrupt-parent", 2U);
    w_prop_u32(w, "interrupts", w->irq_bias + irq);
}
void aerovm_fdt_prop_string(aerovm_fdt_writer_t *w, const char *name, const char *value) {
    if (w != NULL && name != NULL && value != NULL) w_prop_string(w, name, value);
}
void aerovm_fdt_prop_string_list(aerovm_fdt_writer_t *w, const char *name,
                                  const char *const *vals, size_t count) {
    if (w != NULL && name != NULL && vals != NULL) w_prop_string_list(w, name, vals, count);
}

uint8_t *aerovm_fdt_build_for_machine(const aerovm_machine_t *machine,
                                       const aerovm_fdt_config_t *c, size_t *out_len) {
    if (out_len != NULL) *out_len = 0U;
    if (c == NULL) return NULL;
    if (c->virtio_blk_count < 0) return NULL;
    bool edk2_mode = (c->flags & AEROVM_FDT_EDK2) != 0U;
    bool emit_pflash = edk2_mode || (c->flags & AEROVM_FDT_PFLASH) != 0U;
    bool emit_fwcfg = edk2_mode || (c->flags & AEROVM_FDT_FW_CFG) != 0U;
    bool emit_rtc = edk2_mode || (c->flags & AEROVM_FDT_GOLDFISH_RTC) != 0U;
    uint32_t num_harts = c->num_harts;
    if (num_harts < 1U) num_harts = 1U;
    if (num_harts > 64U) num_harts = 64U;
    bool has_fb = (c->framebuffer_base != 0ULL && c->framebuffer_width > 0U && c->framebuffer_height > 0U);
    bool is_la64 = (machine != NULL && aerovm_get_arch(machine) == AEROVM_ARCH_LOONGARCH64);
    bool la64_low_ram = is_la64 && (c->ram_base < 0x10000000ULL);
    uint32_t irq_bias = 0U;
    const char *isa = "rv64imafdcv_zicsr_zifencei_zba_zbb_zbs_zicboz";

    fdt_writer_t w;
    memset(&w, 0, sizeof(w));
    w.irq_bias = irq_bias;
    char node[96];

    w_begin_node(&w, "");
    w_prop_u32(&w, "#address-cells", 2U);
    w_prop_u32(&w, "#size-cells", 2U);
    w_prop_string(&w, "compatible", is_la64 ? "linux,dummy-virt" : "riscv-virtio");
    w_prop_string(&w, "model", is_la64 ? "loongarch-virt,aerovm" : "riscv-virtio,aerovm");

    w_begin_node(&w, "chosen");
    if (has_fb) {
        w_prop_u32(&w, "#address-cells", 2U);
        w_prop_u32(&w, "#size-cells", 2U);
        w_prop_empty(&w, "ranges");
    }
    if (!edk2_mode && c->bootargs != NULL && c->bootargs[0] != '\0') {
        w_prop_string(&w, "bootargs", c->bootargs);
    }
    w_prop_string(&w, "stdout-path", "/soc/serial@10000000");
    if (!edk2_mode && c->initrd_end > c->initrd_start) {
        w_prop_u64(&w, "linux,initrd-start", c->initrd_start);
        w_prop_u64(&w, "linux,initrd-end", c->initrd_end);
    }
    uint8_t seed[FDT_RNG_SEED_BYTES];
    if (c->rng_seed != NULL) {
        memcpy(seed, c->rng_seed, sizeof(seed));
    } else {
        for (size_t i = 0; i < sizeof(seed); ++i) seed[i] = (uint8_t)(i * 37U + 11U);
    }
    w_prop(&w, "rng-seed", seed, sizeof(seed));
    if (has_fb) {
        uint32_t stride = c->framebuffer_width * 4U;
        uint64_t fb_bytes = (uint64_t)stride * (uint64_t)c->framebuffer_height;
        uint64_t reg_size = (fb_bytes + 4095ULL) & ~4095ULL;
        snprintf(node, sizeof(node), "framebuffer@%llx", (unsigned long long)c->framebuffer_base);
        w_begin_node(&w, node);
        w_prop_string(&w, "compatible", "simple-framebuffer");
        uint64_t reg[2] = { c->framebuffer_base, reg_size };
        w_prop_u64_arr(&w, "reg", reg, 2U);
        w_prop_u32(&w, "width", c->framebuffer_width);
        w_prop_u32(&w, "height", c->framebuffer_height);
        w_prop_u32(&w, "stride", stride);
        w_prop_string(&w, "format", "x8r8g8b8");
        w_prop_string(&w, "status", "okay");
        w_end_node(&w);
    }
    w_end_node(&w);

    if (la64_low_ram && (c->ram_base + c->ram_size) > 0x10000000ULL) {
        uint64_t low_sz = 0x10000000ULL - c->ram_base;
        uint64_t high_sz = c->ram_size - low_sz;
        snprintf(node, sizeof(node), "memory@%llx", (unsigned long long)c->ram_base);
        w_begin_node(&w, node);
        w_prop_string(&w, "device_type", "memory");
        uint64_t low_reg[2] = { c->ram_base, low_sz };
        w_prop_u64_arr(&w, "reg", low_reg, 2U);
        w_end_node(&w);

        w_begin_node(&w, "memory@90000000");
        w_prop_string(&w, "device_type", "memory");
        uint64_t high_reg[2] = { 0x90000000ULL, high_sz };
        w_prop_u64_arr(&w, "reg", high_reg, 2U);
        w_end_node(&w);
    } else {
        snprintf(node, sizeof(node), "memory@%llx", (unsigned long long)c->ram_base);
        w_begin_node(&w, node);
        w_prop_string(&w, "device_type", "memory");
        uint64_t mem_reg[2] = { c->ram_base, c->ram_size };
        w_prop_u64_arr(&w, "reg", mem_reg, 2U);
        w_end_node(&w);
    }

    if (emit_pflash) {
        w_begin_node(&w, "flash@20000000");
        w_prop_string(&w, "compatible", "cfi-flash");
        uint64_t regs[4] = { 0x20000000ULL, 32ULL * 1024ULL * 1024ULL,
                             0x22000000ULL, 32ULL * 1024ULL * 1024ULL };
        w_prop_u64_arr(&w, "reg", regs, 4U);
        w_prop_u32(&w, "bank-width", 4U);
        w_end_node(&w);
    }
    if (emit_fwcfg) {
        w_begin_node(&w, "fw-cfg@10100000");
        w_prop_string(&w, "compatible", "qemu,fw-cfg-mmio");
        uint64_t reg[2] = { 0x10100000ULL, 0x18ULL };
        w_prop_u64_arr(&w, "reg", reg, 2U);
        w_prop_empty(&w, "dma-coherent");
        w_end_node(&w);
    }

    w_begin_node(&w, "cpus");
    w_prop_u32(&w, "#address-cells", 1U);
    w_prop_u32(&w, "#size-cells", 0U);
    if (is_la64) {
        for (uint32_t h = 0; h < num_harts; ++h) {
            snprintf(node, sizeof(node), "cpu@%u", h);
            w_begin_node(&w, node);
            w_prop_string(&w, "device_type", "cpu");
            w_prop_string(&w, "compatible", "loongson,la464");
            w_prop_u32(&w, "reg", h);
            w_prop_u32(&w, "clock-frequency", 10000000U);
            w_prop_string(&w, "status", "okay");
            w_end_node(&w);
        }
        w_begin_node(&w, "interrupt-controller");
        w_prop_string(&w, "compatible", "loongson,cpu-interrupt-controller");
        w_prop_empty(&w, "interrupt-controller");
        w_prop_u32(&w, "#interrupt-cells", 1U);
        w_prop_u32(&w, "phandle", 1U);
        w_end_node(&w);
    } else {
    w_prop_u32(&w, "timebase-frequency", 10000000U);
    {
        bool emit_cboz = true;
        uint32_t cboz_bytes = 64U;
        if (machine != NULL && aerovm_is_hart_isa_customized(machine, 0U)) {
            aerovm_isa_config_t h0_isa;
            if (aerovm_get_hart_isa(machine, 0U, &h0_isa)) {
                emit_cboz = (h0_isa.ext_mask & AEROVM_EXT_ZICBOZ) != 0ULL;
                if (h0_isa.cbom_bytes > 0U) cboz_bytes = h0_isa.cbom_bytes;
            }
        }
        if (emit_cboz) w_prop_u32(&w, "riscv,cboz-block-size", cboz_bytes);
    }
    for (uint32_t h = 0; h < num_harts; ++h) {
        char hart_isa_buf[192];
        const char *hart_isa = isa;
        const char *hart_mmu = "riscv,sv39";
        if (machine != NULL && h < aerovm_num_harts(machine) &&
            aerovm_is_hart_isa_customized(machine, h)) {
            aerovm_isa_config_t hisa;
            if (aerovm_get_hart_isa(machine, h, &hisa)) {
                (void)aerovm_format_isa_string(&hisa, hart_isa_buf, sizeof(hart_isa_buf));
                hart_isa = hart_isa_buf;
                hart_mmu = aerovm_format_mmu_type(hisa.mmu_modes);
            }
        }
        snprintf(node, sizeof(node), "cpu@%u", h);
        w_begin_node(&w, node);
        if (num_harts > 1U) w_prop_u32(&w, "phandle", 1000U + h);
        w_prop_string(&w, "device_type", "cpu");
        w_prop_u32(&w, "reg", h);
        w_prop_string(&w, "status", "okay");
        w_prop_string(&w, "compatible", "riscv");
        w_prop_string(&w, "riscv,isa", hart_isa);
        w_prop_string(&w, "mmu-type", hart_mmu);
        w_begin_node(&w, "interrupt-controller");
        w_prop_u32(&w, "#interrupt-cells", 1U);
        w_prop_empty(&w, "interrupt-controller");
        w_prop_string(&w, "compatible", "riscv,cpu-intc");
        w_prop_u32(&w, "phandle", h == 0U ? 1U : 2000U + h);
        w_end_node(&w);
        w_end_node(&w);
    }
    if (num_harts > 1U) {
        w_begin_node(&w, "cpu-map");
        w_begin_node(&w, "cluster0");
        for (uint32_t h = 0; h < num_harts; ++h) {
            snprintf(node, sizeof(node), "core%u", h);
            w_begin_node(&w, node);
            w_prop_u32(&w, "cpu", 1000U + h);
            w_end_node(&w);
        }
        w_end_node(&w);
        w_end_node(&w);
    }
    } /* end !is_la64 cpus */
    w_end_node(&w);

    w_begin_node(&w, "soc");
    w_prop_u32(&w, "#address-cells", 2U);
    w_prop_u32(&w, "#size-cells", 2U);
    w_prop_string(&w, "compatible", "simple-bus");
    w_prop_empty(&w, "ranges");

    if (la64_low_ram) {
        w_begin_node(&w, "interrupt-controller@1fe01400");
        w_prop_string(&w, "compatible", "loongson,liointc-1.0");
        uint64_t lio_reg[2] = { AEROVM_LIOINTC_BASE_ADDR, AEROVM_LIOINTC_SIZE };
        w_prop_u64_arr(&w, "reg", lio_reg, 2U);
        w_prop_empty(&w, "interrupt-controller");
        w_prop_u32(&w, "#interrupt-cells", 1U);
        w_prop_u32(&w, "interrupt-parent", 1U);
        w_prop_u32(&w, "interrupts", 2U);
        w_prop_string(&w, "interrupt-names", "int0");
        uint32_t pmap[4] = { 0xFFFFFFFFU, 0U, 0U, 0U };
        w_prop_u32_arr(&w, "loongson,parent_int_map", pmap, 4U);
        w_prop_u32(&w, "phandle", 2U);
        w_end_node(&w);
    } else {
        uint32_t irq_ext[64 * 4];
        size_t irq_n = 0U;
        for (uint32_t h = 0; h < num_harts; ++h) {
            uint32_t intc = (h == 0U) ? 1U : (2000U + h);
            irq_ext[irq_n++] = intc; irq_ext[irq_n++] = 3U;
            irq_ext[irq_n++] = intc; irq_ext[irq_n++] = 7U;
        }
        w_begin_node(&w, "clint@2000000");
        const char *clint_compat[2] = { "sifive,clint0", "riscv,clint0" };
        w_prop_string_list(&w, "compatible", clint_compat, 2U);
        uint64_t clint_reg[2] = { 0x02000000ULL, 0x10000ULL };
        w_prop_u64_arr(&w, "reg", clint_reg, 2U);
        w_prop_u32_arr(&w, "interrupts-extended", irq_ext, irq_n);
        w_end_node(&w);

        irq_n = 0U;
        for (uint32_t h = 0; h < num_harts; ++h) {
            uint32_t intc = (h == 0U) ? 1U : (2000U + h);
            irq_ext[irq_n++] = intc; irq_ext[irq_n++] = 11U;
            irq_ext[irq_n++] = intc; irq_ext[irq_n++] = 9U;
        }
        w_begin_node(&w, "plic@c000000");
        const char *plic_compat[2] = { "sifive,plic-1.0.0", "riscv,plic0" };
        w_prop_string_list(&w, "compatible", plic_compat, 2U);
        uint64_t plic_reg[2] = { 0x0c000000ULL, 0x04000000ULL };
        w_prop_u64_arr(&w, "reg", plic_reg, 2U);
        w_prop_u32(&w, "#address-cells", 0U);
        w_prop_u32(&w, "#interrupt-cells", 1U);
        w_prop_empty(&w, "interrupt-controller");
        w_prop_u32_arr(&w, "interrupts-extended", irq_ext, irq_n);
        w_prop_u32(&w, "riscv,ndev", 63U);
        w_prop_u32(&w, "phandle", 2U);
        w_end_node(&w);
    }

    w_begin_node(&w, "serial@10000000");
    w_prop_string(&w, "compatible", "ns16550a");
    uint64_t uart_reg[2] = { 0x10000000ULL, 0x1000ULL };
    w_prop_u64_arr(&w, "reg", uart_reg, 2U);
    w_prop_u32(&w, "clock-frequency", 3686400U);
    w_prop_u32(&w, "reg-shift", 0U);
    w_prop_u32(&w, "reg-io-width", 1U);
    w_prop_u32(&w, "interrupt-parent", 2U);
    w_prop_u32(&w, "interrupts", irq_bias + 10U);
    w_end_node(&w);

    w_begin_node(&w, la64_low_ram ? "test@100e0000" : "test@100000");
    const char *sys_compat[3] = { "sifive,test1", "sifive,test0", "syscon" };
    w_prop_string_list(&w, "compatible", sys_compat, 3U);
    uint64_t sys_reg[2] = { la64_low_ram ? AEROVM_LA64_SYSCON_BASE_ADDR : 0x00100000ULL, 0x1000ULL };
    w_prop_u64_arr(&w, "reg", sys_reg, 2U);
    w_prop_u32(&w, "phandle", 3U);
    w_end_node(&w);

    if (emit_rtc) {
        w_begin_node(&w, la64_low_ram ? "rtc@10101000" : "rtc@101000");
        w_prop_string(&w, "compatible", "google,goldfish-rtc");
        uint64_t rtc_reg[2] = { la64_low_ram ? AEROVM_LA64_RTC_BASE_ADDR : 0x00101000ULL, 0x1000ULL };
        w_prop_u64_arr(&w, "reg", rtc_reg, 2U);
        w_prop_u32(&w, "interrupt-parent", 2U);
        w_prop_u32(&w, "interrupts", irq_bias + 19U);
        w_end_node(&w);
    }
    for (int32_t i = 0; i < c->virtio_blk_count; ++i) {
        uint64_t base = 0x10001000ULL + (uint64_t)i * 0x1000ULL;
        snprintf(node, sizeof(node), "virtio_mmio@%llx", (unsigned long long)base);
        w_begin_node(&w, node);
        w_prop_string(&w, "compatible", "virtio,mmio");
        uint64_t reg[2] = { base, 0x1000ULL };
        w_prop_u64_arr(&w, "reg", reg, 2U);
        w_prop_u32(&w, "interrupt-parent", 2U);
        w_prop_u32(&w, "interrupts", irq_bias + 1U + (uint32_t)i);
        w_end_node(&w);
    }
#define EMIT_VIRTIO_NODE(addr, irq) do { \
        snprintf(node, sizeof(node), "virtio_mmio@%llx", (unsigned long long)(addr)); \
        w_begin_node(&w, node); \
        w_prop_string(&w, "compatible", "virtio,mmio"); \
        uint64_t _reg[2] = { (uint64_t)(addr), 0x1000ULL }; \
        w_prop_u64_arr(&w, "reg", _reg, 2U); \
        w_prop_u32(&w, "interrupt-parent", 2U); \
        w_prop_u32(&w, "interrupts", irq_bias + (uint32_t)(irq)); \
        w_end_node(&w); \
    } while (0)
    if (c->flags & AEROVM_FDT_VIRTIO_NET) EMIT_VIRTIO_NODE(0x10009000ULL, 9U);
    if (c->flags & AEROVM_FDT_VIRTIO_INPUT) EMIT_VIRTIO_NODE(0x1000a000ULL, 11U);
    if (c->flags & AEROVM_FDT_VIRTIO_CONSOLE) EMIT_VIRTIO_NODE(0x1000b000ULL, 12U);
    if (c->flags & AEROVM_FDT_VIRTIO_GPU) EMIT_VIRTIO_NODE(0x1000c000ULL, 13U);
    if (c->flags & AEROVM_FDT_IPC_BRIDGE) EMIT_VIRTIO_NODE(0x1000d000ULL, 14U);
    if (c->flags & AEROVM_FDT_GFX_ACCEL) {
        w_begin_node(&w, "gfx_accel@1000e000");
        w_prop_string(&w, "compatible", "aerovm,gfx-accel");
        uint64_t greg[2] = { 0x1000e000ULL, 0x1000ULL };
        w_prop_u64_arr(&w, "reg", greg, 2U);
        w_prop_u32(&w, "interrupt-parent", 2U);
        w_prop_u32(&w, "interrupts", 15U);
        w_end_node(&w);
        EMIT_VIRTIO_NODE(0x1000f000ULL, 16U);
    }
    if (c->flags & AEROVM_FDT_VIRTIO_SCSI) EMIT_VIRTIO_NODE(0x10010000ULL, 17U);
    if (c->flags & AEROVM_FDT_VIRTIO_INPUT) EMIT_VIRTIO_NODE(0x10011000ULL, 18U);
    if (c->flags & AEROVM_FDT_VIRTIO_SOUND) EMIT_VIRTIO_NODE(0x10012000ULL, 20U);
    if (c->flags & AEROVM_FDT_ISA_SB16) {
        w_begin_node(&w, "sb16@10013000");
        const char *sb16_compat[2] = { "aerovm,sb16", "creative,sb16" };
        w_prop_string_list(&w, "compatible", sb16_compat, 2U);
        uint64_t sreg[2] = { 0x10013000ULL, 0x1000ULL };
        w_prop_u64_arr(&w, "reg", sreg, 2U);
        w_prop_u32(&w, "interrupt-parent", 2U);
        w_prop_u32(&w, "interrupts", 21U);
        w_end_node(&w);
    }
    if (c->flags & AEROVM_FDT_PCI_ECAM) {
        w_begin_node(&w, "pci@30000000");
        uint32_t mask[4] = { 0x1800U, 0U, 0U, 7U };
        w_prop_u32_arr(&w, "interrupt-map-mask", mask, 4U);
        uint32_t map[4 * 4 * 6];
        size_t mi = 0U;
        for (uint32_t slot = 0U; slot < 4U; ++slot) {
            for (uint32_t pin = 1U; pin <= 4U; ++pin) {
                map[mi++] = slot << 11;
                map[mi++] = 0U;
                map[mi++] = 0U;
                map[mi++] = pin;
                map[mi++] = 2U;
                map[mi++] = 32U + ((slot + pin - 1U) & 3U);
            }
        }
        w_prop_u32_arr(&w, "interrupt-map", map, mi);
        uint32_t ranges_j[14] = {
            0x01000000U, 0U, 0U, 0U, 0x03000000U, 0U, 0x00010000U,
            0x02000000U, 0U, 0x40000000U, 0U, 0x40000000U, 0U, 0x10000000U
        };
        w_prop_u32_arr(&w, "ranges", ranges_j, 14U);
        uint64_t ecam[2] = { 0x30000000ULL, 0x10000000ULL };
        w_prop_u64_arr(&w, "reg", ecam, 2U);
        w_prop_empty(&w, "dma-coherent");
        uint32_t bus_range[2] = { 0U, 255U };
        w_prop_u32_arr(&w, "bus-range", bus_range, 2U);
        w_prop_u32(&w, "linux,pci-domain", 0U);
        w_prop_string(&w, "device_type", "pci");
        w_prop_string(&w, "compatible", "pci-host-ecam-generic");
        w_prop_string(&w, "status", "okay");
        w_prop_u32(&w, "#size-cells", 2U);
        w_prop_u32(&w, "#interrupt-cells", 1U);
        w_prop_u32(&w, "#address-cells", 3U);
        w_end_node(&w);
    }
#undef EMIT_VIRTIO_NODE
    if (machine != NULL) {
        size_t dev_n = aerovm_machine_device_count(machine);
        for (size_t di = 0U; di < dev_n; ++di) {
            const aerovm_device_t *dev = aerovm_machine_device_at(machine, di);
            if (dev != NULL && dev->ops != NULL && dev->ops->emit_fdt != NULL) {
                dev->ops->emit_fdt(dev->ctx, dev, &w);
            }
        }
    }
    if (machine != NULL) {
        size_t aux_n = aerovm_machine_memory_region_count(machine);
        for (size_t ai = 0U; ai < aux_n; ++ai) {
            uint64_t abase = 0ULL, asize = 0ULL;
            bool aro = false;
            const char *aname = NULL;
            if (aerovm_machine_memory_region_at(machine, ai, &abase, &asize, &aro, &aname)) {
                snprintf(node, sizeof(node), "%s@%" PRIx64, aro ? "rom" : "sram", abase);
                w_begin_node(&w, node);
                w_prop_string(&w, "compatible", aro ? "mtd-rom" : "mmio-sram");
                uint64_t areg[2] = { abase, asize };
                w_prop_u64_arr(&w, "reg", areg, 2U);
                if (aname != NULL && aname[0] != '\0') {
                    w_prop_string(&w, "label", aname);
                }
                if (aro) {
                    w_prop_empty(&w, "no-map");
                }
                w_end_node(&w);
            }
        }
    }
    w_end_node(&w);

    w_begin_node(&w, "poweroff");
    w_prop_string(&w, "compatible", "syscon-poweroff");
    w_prop_u32(&w, "regmap", 3U);
    w_prop_u32(&w, "offset", 0U);
    w_prop_u32(&w, "value", 0x5555U);
    w_end_node(&w);
    w_begin_node(&w, "reboot");
    w_prop_string(&w, "compatible", "syscon-reboot");
    w_prop_u32(&w, "regmap", 3U);
    w_prop_u32(&w, "offset", 0U);
    w_prop_u32(&w, "value", 0x7777U);
    w_end_node(&w);
    w_end_node(&w);

    w_be32(&w, FDT_END);
    if (w.oom) {
        free(w.struct_buf); free(w.str_buf);
        return NULL;
    }
    size_t off_mem = FDT_HEADER_SIZE;
    size_t off_struct = off_mem + FDT_MEM_RSVMAP_SIZE;
    size_t off_strings = off_struct + w.slen;
    size_t raw_total = off_strings + w.tlen;
    size_t total = (raw_total + 7U) & ~7U;
    uint8_t *out = (uint8_t *)calloc(1U, total);
    if (out == NULL) {
        free(w.struct_buf); free(w.str_buf);
        return NULL;
    }
    #define PUT_BE32(off, v) do { \
        uint32_t _v = (uint32_t)(v); \
        out[(off)+0] = (uint8_t)(_v >> 24); out[(off)+1] = (uint8_t)(_v >> 16); \
        out[(off)+2] = (uint8_t)(_v >> 8);  out[(off)+3] = (uint8_t)_v; \
    } while (0)
    PUT_BE32(0, FDT_MAGIC);
    PUT_BE32(4, total);
    PUT_BE32(8, off_struct);
    PUT_BE32(12, off_strings);
    PUT_BE32(16, off_mem);
    PUT_BE32(20, 17U);
    PUT_BE32(24, 16U);
    PUT_BE32(28, 0U);
    PUT_BE32(32, w.tlen);
    PUT_BE32(36, w.slen);
    memcpy(out + off_struct, w.struct_buf, w.slen);
    memcpy(out + off_strings, w.str_buf, w.tlen);
    #undef PUT_BE32
    free(w.struct_buf);
    free(w.str_buf);
    if (out_len != NULL) *out_len = total;
    return out;
}

uint8_t *aerovm_fdt_build(const aerovm_fdt_config_t *c, size_t *out_len) {
    return aerovm_fdt_build_for_machine(NULL, c, out_len);
}
