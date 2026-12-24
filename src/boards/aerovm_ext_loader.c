/*
 * Zero-Recompile Extensibility Runtime for AeroVM:
 *   1. FDT `compatible` Device Driver Factory Registry (+ built-in SoC drivers)
 *   2. External `.board` Declarative Manifest Parser & Directory Auto-Discovery
 *   3. Reverse FDT v17 (`.dtb`) Topology Inspector & Device Assembler (DTB-as-Board)
 *   4. Cross-Platform Dynamic Shared-Library Plugin Loader (.so / .dylib / .dll)
 */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

#include "aerovm.h"
#include "aerovm_plugin.h"
#include "aerovm_jit.h"

#include <ctype.h>
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(_WIN32)
#include <windows.h>
#else
#include <dirent.h>
#include <dlfcn.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

/* Internal hook into aerovm_board.c for attaching declarative device specs to a board */
extern void aerovm_board_clear_device_specs_internal(const char *board_name);
extern bool aerovm_board_add_device_spec_internal(const char *board_name, const char *spec);

/* ============================================================================
 * Small Portable String & Number Helpers
 * ========================================================================== */

static int ext_tolower(int c) {
    return (c >= 'A' && c <= 'Z') ? (c + ('a' - 'A')) : c;
}

static bool ext_streq_ci(const char *a, const char *b) {
    if (a == NULL || b == NULL) return false;
    while (*a != '\0' && *b != '\0') {
        if (ext_tolower((unsigned char)*a) != ext_tolower((unsigned char)*b)) return false;
        a++;
        b++;
    }
    return *a == '\0' && *b == '\0';
}

static bool ext_ends_with_ci(const char *s, const char *suffix) {
    if (s == NULL || suffix == NULL) return false;
    size_t sl = strlen(s), fl = strlen(suffix);
    return sl >= fl && ext_streq_ci(s + sl - fl, suffix);
}

static char *ext_strdup(const char *s) {
    if (s == NULL) return NULL;
    size_t n = strlen(s) + 1U;
    char *p = (char *)malloc(n);
    if (p != NULL) memcpy(p, s, n);
    return p;
}

static char *ext_trim(char *s) {
    while (*s != '\0' && isspace((unsigned char)*s)) s++;
    size_t len = strlen(s);
    while (len > 0U && isspace((unsigned char)s[len - 1U])) {
        s[--len] = '\0';
    }
    return s;
}

/* Supports hex/dec numbers with optional K/KiB, M/MiB, G/GiB suffix */
static bool ext_parse_u64_size(const char *s, uint64_t *out) {
    if (s == NULL || *s == '\0' || out == NULL) return false;
    while (isspace((unsigned char)*s)) s++;
    if (*s == '\0') return false;
    errno = 0;
    char *end = NULL;
    unsigned long long v = strtoull(s, &end, 0);
    if (errno != 0 || end == s) return false;
    while (isspace((unsigned char)*end)) end++;
    uint64_t mul = 1ULL;
    if (*end != '\0') {
        int c = ext_tolower((unsigned char)*end);
        if (c == 'k') mul = 1024ULL;
        else if (c == 'm') mul = 1024ULL * 1024ULL;
        else if (c == 'g') mul = 1024ULL * 1024ULL * 1024ULL;
        else return false;
        end++;
        if (ext_tolower((unsigned char)*end) == 'i') end++;
        if (ext_tolower((unsigned char)*end) == 'b') end++;
        while (isspace((unsigned char)*end)) end++;
        if (*end != '\0') return false;
    }
    *out = (uint64_t)v * mul;
    return true;
}

/* ============================================================================
 * 1. FDT Property Inspection Helpers & `compatible` Driver Registry
 * ========================================================================== */

static uint32_t fdt_rd_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  | (uint32_t)p[3];
}

static uint64_t fdt_rd_be64(const uint8_t *p) {
    return ((uint64_t)fdt_rd_be32(p) << 32) | (uint64_t)fdt_rd_be32(p + 4);
}

bool aerovm_fdt_prop_find(const aerovm_driver_probe_ctx_t *ctx, const char *name,
                           const uint8_t **out_data, size_t *out_len) {
    if (out_data != NULL) *out_data = NULL;
    if (out_len != NULL) *out_len = 0U;
    if (ctx == NULL || name == NULL || ctx->props == NULL) return false;
    for (size_t i = 0U; i < ctx->prop_count; ++i) {
        if (ctx->props[i].name != NULL && strcmp(ctx->props[i].name, name) == 0) {
            if (out_data != NULL) *out_data = ctx->props[i].data;
            if (out_len != NULL) *out_len = ctx->props[i].len;
            return true;
        }
    }
    return false;
}

bool aerovm_fdt_prop_read_u32(const aerovm_driver_probe_ctx_t *ctx, const char *name, uint32_t *out_val) {
    const uint8_t *d = NULL;
    size_t l = 0U;
    if (!aerovm_fdt_prop_find(ctx, name, &d, &l) || d == NULL || l < 4U) return false;
    if (out_val != NULL) *out_val = fdt_rd_be32(d);
    return true;
}

bool aerovm_fdt_prop_read_u64(const aerovm_driver_probe_ctx_t *ctx, const char *name, uint64_t *out_val) {
    const uint8_t *d = NULL;
    size_t l = 0U;
    if (!aerovm_fdt_prop_find(ctx, name, &d, &l) || d == NULL) return false;
    if (l >= 8U) {
        if (out_val != NULL) *out_val = fdt_rd_be64(d);
        return true;
    }
    if (l >= 4U) {
        if (out_val != NULL) *out_val = (uint64_t)fdt_rd_be32(d);
        return true;
    }
    return false;
}

const char *aerovm_fdt_prop_read_string(const aerovm_driver_probe_ctx_t *ctx, const char *name) {
    const uint8_t *d = NULL;
    size_t l = 0U;
    if (!aerovm_fdt_prop_find(ctx, name, &d, &l) || d == NULL || l == 0U) return NULL;
    if (memchr(d, '\0', l) == NULL) return NULL;
    return (const char *)d;
}

typedef struct {
    char *compatible;
    aerovm_driver_probe_fn probe;
    void *user;
} driver_entry_t;

#define MAX_REGISTERED_DRIVERS 128U
static driver_entry_t g_drivers[MAX_REGISTERED_DRIVERS];
static size_t g_driver_count = 0U;
static bool g_builtin_drivers_init = false;

static bool machine_has_device_at(const aerovm_machine_t *m, uint64_t base) {
    size_t n = aerovm_machine_device_count(m);
    for (size_t i = 0U; i < n; ++i) {
        const aerovm_device_t *d = aerovm_machine_device_at(m, i);
        if (d != NULL && d->base == base) return true;
    }
    return false;
}

static bool machine_has_mem_at(const aerovm_machine_t *m, uint64_t base) {
    if (aerovm_ram_base(m) == base) return true;
    size_t n = aerovm_machine_memory_region_count(m);
    for (size_t i = 0U; i < n; ++i) {
        uint64_t rb = 0ULL, rs = 0ULL;
        if (aerovm_machine_memory_region_at(m, i, &rb, &rs, NULL, NULL) && rb == base) {
            return true;
        }
    }
    return false;
}

static void owned_soc_dma_destroy(void *p) { aerovm_soc_dma_destroy((aerovm_soc_dma_t *)p); }
static void owned_host_region_destroy(void *p) { aerovm_host_region_destroy((aerovm_host_region_t *)p); }
static void owned_uart_destroy(void *p) { aerovm_uart_destroy((aerovm_uart_t *)p); }
static void owned_rtc_destroy(void *p) { aerovm_rtc_destroy((aerovm_rtc_t *)p); }

static void secondary_uart_stdout_tx(void *user, uint8_t ch) {
    (void)user;
    fputc((int)ch, stdout);
    if (ch == '\n' || ch == '\r') fflush(stdout);
}

static bool builtin_probe_soc_dma(const aerovm_driver_probe_ctx_t *ctx, void *user) {
    (void)user;
    uint64_t base = (ctx->reg_base != 0ULL) ? ctx->reg_base : AEROVM_SOC_DMA_BASE_ADDR;
    if (machine_has_device_at(ctx->machine, base)) return true;
    int irq = (ctx->irq > 0) ? ctx->irq : AEROVM_SOC_DMA_DEFAULT_IRQ;
    aerovm_soc_dma_t *dma = aerovm_soc_dma_create(ctx->machine, ctx->plic, irq, base);
    if (dma == NULL) return false;
    if (!aerovm_machine_add_owned_device(ctx->machine, aerovm_soc_dma_device(dma),
                                          owned_soc_dma_destroy, dma)) {
        aerovm_soc_dma_destroy(dma);
        return false;
    }
    return true;
}

static bool builtin_probe_mem_region(const aerovm_driver_probe_ctx_t *ctx, void *user) {
    bool default_ro = (user != NULL);
    if (ctx->reg_size == 0ULL) return false;
    if (machine_has_mem_at(ctx->machine, ctx->reg_base) ||
        machine_has_device_at(ctx->machine, ctx->reg_base)) {
        return true;
    }
    bool ro = default_ro;
    if (aerovm_fdt_prop_find(ctx, "read-only", NULL, NULL)) ro = true;
    if (ctx->args != NULL && (strstr(ctx->args, "ro=1") != NULL || strstr(ctx->args, "readonly") != NULL)) {
        ro = true;
    }
    const char *label = aerovm_fdt_prop_read_string(ctx, "label");
    if (label == NULL || label[0] == '\0') {
        label = (ctx->node_name != NULL && ctx->node_name[0] != '\0')
                    ? ctx->node_name : (ro ? "dtb-rom" : "dtb-sram");
    }
    /* Prefer full SoftMMU/JIT-accelerated auxiliary memory slot when 4K-aligned */
    if ((ctx->reg_base & 0xFFFULL) == 0ULL && (ctx->reg_size & 0xFFFULL) == 0ULL &&
        aerovm_machine_memory_region_count(ctx->machine) < AEROVM_MAX_AUX_MEM_REGIONS) {
        if (aerovm_machine_add_memory_region(ctx->machine, ctx->reg_base, ctx->reg_size, ro, label)) {
            return true;
        }
    }
    aerovm_host_region_t *hr = aerovm_host_region_create(NULL, ctx->reg_base, ctx->reg_size, ro, label);
    if (hr == NULL) return false;
    if (!aerovm_machine_add_owned_device(ctx->machine, aerovm_host_region_device(hr),
                                          owned_host_region_destroy, hr)) {
        aerovm_host_region_destroy(hr);
        return false;
    }
    return true;
}

static bool builtin_probe_host_region(const aerovm_driver_probe_ctx_t *ctx, void *user) {
    (void)user;
    if (ctx->reg_size == 0ULL) return false;
    if (machine_has_device_at(ctx->machine, ctx->reg_base)) return true;
    bool ro = aerovm_fdt_prop_find(ctx, "read-only", NULL, NULL) ||
              (ctx->args != NULL && strstr(ctx->args, "ro=1") != NULL);
    const char *nm = (ctx->node_name != NULL && ctx->node_name[0] != '\0') ? ctx->node_name : "host-region";
    aerovm_host_region_t *hr = aerovm_host_region_create(NULL, ctx->reg_base, ctx->reg_size, ro, nm);
    if (hr == NULL) return false;
    if (!aerovm_machine_add_owned_device(ctx->machine, aerovm_host_region_device(hr),
                                          owned_host_region_destroy, hr)) {
        aerovm_host_region_destroy(hr);
        return false;
    }
    return true;
}

static bool builtin_probe_uart16550(const aerovm_driver_probe_ctx_t *ctx, void *user) {
    (void)user;
    if (ctx->reg_base == 0ULL || machine_has_device_at(ctx->machine, ctx->reg_base)) return true;
    int irq = (ctx->irq > 0) ? ctx->irq : AEROVM_UART_IRQ;
    aerovm_uart_t *u = aerovm_uart_create(ctx->plic, irq, ctx->reg_base);
    if (u == NULL) return false;
    aerovm_uart_set_tx_callback(u, secondary_uart_stdout_tx, NULL);
    if (!aerovm_machine_add_owned_device(ctx->machine, aerovm_uart_device(u),
                                          owned_uart_destroy, u)) {
        aerovm_uart_destroy(u);
        return false;
    }
    return true;
}

static bool builtin_probe_rtc(const aerovm_driver_probe_ctx_t *ctx, void *user) {
    (void)user;
    uint64_t base = (ctx->reg_base != 0ULL) ? ctx->reg_base : AEROVM_RTC_BASE_ADDR;
    if (machine_has_device_at(ctx->machine, base)) return true;
    int irq = (ctx->irq > 0) ? ctx->irq : AEROVM_RTC_IRQ;
    aerovm_rtc_t *r = aerovm_rtc_create(ctx->plic, irq, NULL, NULL);
    if (r == NULL) return false;
    aerovm_device_t *dev = aerovm_rtc_device(r);
    if (base != AEROVM_RTC_BASE_ADDR) dev->base = base;
    if (!aerovm_machine_add_owned_device(ctx->machine, dev, owned_rtc_destroy, r)) {
        aerovm_rtc_destroy(r);
        return false;
    }
    return true;
}

static void ensure_builtin_drivers(void) {
    if (g_builtin_drivers_init) return;
    g_builtin_drivers_init = true;
    rv64_jit_set_plugin_load_hook(aerovm_plugin_load);
    (void)aerovm_register_driver("aerovm,soc-dma-v1", builtin_probe_soc_dma, NULL);
    (void)aerovm_register_driver("aerovm,soc-dma", builtin_probe_soc_dma, NULL);
    (void)aerovm_register_driver("mmio-sram", builtin_probe_mem_region, NULL);
    (void)aerovm_register_driver("mtd-rom", builtin_probe_mem_region, (void *)1);
    (void)aerovm_register_driver("aerovm,host-region", builtin_probe_host_region, NULL);
    (void)aerovm_register_driver("ns16550a", builtin_probe_uart16550, NULL);
    (void)aerovm_register_driver("ns16550", builtin_probe_uart16550, NULL);
    (void)aerovm_register_driver("snps,dw-apb-uart", builtin_probe_uart16550, NULL);
    (void)aerovm_register_driver("google,goldfish-rtc", builtin_probe_rtc, NULL);
}

bool aerovm_register_driver(const char *compatible, aerovm_driver_probe_fn probe, void *driver_user) {
    ensure_builtin_drivers();
    if (compatible == NULL || compatible[0] == '\0' || probe == NULL) return false;
    for (size_t i = 0U; i < g_driver_count; ++i) {
        if (strcmp(g_drivers[i].compatible, compatible) == 0) {
            g_drivers[i].probe = probe;
            g_drivers[i].user = driver_user;
            return true;
        }
    }
    if (g_driver_count >= MAX_REGISTERED_DRIVERS) return false;
    char *dup = ext_strdup(compatible);
    if (dup == NULL) return false;
    g_drivers[g_driver_count].compatible = dup;
    g_drivers[g_driver_count].probe = probe;
    g_drivers[g_driver_count].user = driver_user;
    g_driver_count++;
    return true;
}

size_t aerovm_driver_count(void) {
    ensure_builtin_drivers();
    return g_driver_count;
}

const char *aerovm_driver_compatible_at(size_t index) {
    ensure_builtin_drivers();
    return (index < g_driver_count) ? g_drivers[index].compatible : NULL;
}

bool aerovm_probe_compatible_device(const aerovm_driver_probe_ctx_t *ctx) {
    ensure_builtin_drivers();
    if (ctx == NULL || ctx->machine == NULL || ctx->compatible == NULL) return false;
    /* Search in reverse registration order so user/plugin drivers override built-ins! */
    for (size_t idx = g_driver_count; idx > 0U; --idx) {
        const driver_entry_t *e = &g_drivers[idx - 1U];
        if (strcmp(e->compatible, ctx->compatible) == 0) {
            return e->probe(ctx, e->user);
        }
    }
    return false;
}

/* Parse a declarative device spec string:
 *   "compatible@base:size[:irq=N|:N][:args...]"
 * Example:
 *   "acme,xor-dma-v1@0x10020000:0x1000:irq=25:key=0x1234"
 */
bool aerovm_probe_device_spec_string(aerovm_machine_t *machine, aerovm_plic_t *plic, const char *spec) {
    if (machine == NULL || spec == NULL || spec[0] == '\0') return false;
    char buf[512];
    size_t sl = strlen(spec);
    if (sl >= sizeof(buf)) return false;
    memcpy(buf, spec, sl + 1U);

    char *at = strchr(buf, '@');
    if (at == NULL || at == buf) return false;
    *at = '\0';
    const char *compat = buf;
    char *rest = at + 1;

    char *c1 = strchr(rest, ':');
    if (c1 == NULL) return false;
    *c1 = '\0';
    uint64_t base = 0ULL, size = 0ULL;
    if (!ext_parse_u64_size(rest, &base)) return false;

    char *after_base = c1 + 1;
    char *c2 = strchr(after_base, ':');
    char *opt = NULL;
    if (c2 != NULL) {
        *c2 = '\0';
        opt = c2 + 1;
    }
    if (!ext_parse_u64_size(after_base, &size) || size == 0ULL) return false;

    int irq = 0;
    const char *args = NULL;
    if (opt != NULL && *opt != '\0') {
        if (strncmp(opt, "irq=", 4) == 0) {
            char *c3 = strchr(opt, ':');
            if (c3 != NULL) { *c3 = '\0'; args = c3 + 1; }
            uint64_t iv = 0ULL;
            if (ext_parse_u64_size(opt + 4, &iv)) irq = (int)iv;
        } else if (isdigit((unsigned char)opt[0])) {
            char *c3 = strchr(opt, ':');
            if (c3 != NULL) { *c3 = '\0'; args = c3 + 1; }
            uint64_t iv = 0ULL;
            if (ext_parse_u64_size(opt, &iv)) irq = (int)iv;
        } else {
            args = opt;
        }
    }

    char node_nm[128];
    const char *short_nm = strchr(compat, ',');
    short_nm = (short_nm != NULL && short_nm[1] != '\0') ? (short_nm + 1) : compat;
    snprintf(node_nm, sizeof(node_nm), "%.*s@%" PRIx64, (int)(sizeof(node_nm) - 20U), short_nm, base);

    aerovm_driver_probe_ctx_t pctx;
    memset(&pctx, 0, sizeof(pctx));
    pctx.machine = machine;
    pctx.plic = plic;
    pctx.node_name = node_nm;
    pctx.compatible = compat;
    pctx.reg_base = base;
    pctx.reg_size = size;
    pctx.irq = irq;
    pctx.args = args;
    return aerovm_probe_compatible_device(&pctx);
}

/* ============================================================================
 * 2. External `.board` Declarative Manifest Parser & Directory Auto-Discovery
 * ========================================================================== */

static uint32_t parse_features_csv(const char *val) {
    uint32_t f = 0U;
    const char *p = val;
    while (*p != '\0') {
        while (*p == ',' || *p == '|' || isspace((unsigned char)*p)) p++;
        if (*p == '\0') break;
        const char *start = p;
        while (*p != '\0' && *p != ',' && *p != '|' && !isspace((unsigned char)*p)) p++;
        size_t len = (size_t)(p - start);
        char tok[32];
        if (len > 0U && len < sizeof(tok)) {
            memcpy(tok, start, len);
            tok[len] = '\0';
            if (ext_streq_ci(tok, "plic")) f |= AEROVM_BOARD_FEAT_PLIC;
            else if (ext_streq_ci(tok, "clint")) f |= AEROVM_BOARD_FEAT_CLINT;
            else if (ext_streq_ci(tok, "uart")) f |= AEROVM_BOARD_FEAT_UART;
            else if (ext_streq_ci(tok, "syscon")) f |= AEROVM_BOARD_FEAT_SYSCON;
            else if (ext_streq_ci(tok, "rtc")) f |= AEROVM_BOARD_FEAT_RTC;
            else if (ext_streq_ci(tok, "fwcfg") || ext_streq_ci(tok, "fw_cfg")) f |= AEROVM_BOARD_FEAT_FWCFG;
            else if (ext_streq_ci(tok, "dma")) f |= AEROVM_BOARD_FEAT_DMA;
            else if (ext_streq_ci(tok, "pci") || ext_streq_ci(tok, "pcie")) f |= AEROVM_BOARD_FEAT_PCI;
            else if (ext_streq_ci(tok, "none")) f = 0U;
        }
    }
    return f;
}

/* Parse `[label@]base:size` for sram = ... / rom = ... */
static bool parse_aux_mem_line(const char *val, bool ro,
                               char *name_out, size_t name_cap,
                               uint64_t *out_base, uint64_t *out_size) {
    char tmp[256];
    size_t vl = strlen(val);
    if (vl == 0U || vl >= sizeof(tmp)) return false;
    memcpy(tmp, val, vl + 1U);

    const char *addr_part = tmp;
    char *at = strchr(tmp, '@');
    if (at != NULL) {
        *at = '\0';
        char *nm = ext_trim(tmp);
        snprintf(name_out, name_cap, "%s", nm[0] ? nm : (ro ? "rom" : "sram"));
        addr_part = at + 1;
    } else {
        snprintf(name_out, name_cap, "%s", ro ? "rom" : "sram");
    }
    const char *sep = strchr(addr_part, ':');
    if (sep == NULL) sep = strchr(addr_part, ',');
    if (sep == NULL) return false;
    char lhs[64];
    size_t ll = (size_t)(sep - addr_part);
    if (ll == 0U || ll >= sizeof(lhs)) return false;
    memcpy(lhs, addr_part, ll);
    lhs[ll] = '\0';
    return ext_parse_u64_size(lhs, out_base) && ext_parse_u64_size(sep + 1, out_size);
}

bool aerovm_load_board_manifest(const char *manifest_text, const char **out_board_name) {
    if (out_board_name != NULL) *out_board_name = NULL;
    if (manifest_text == NULL) return false;

    char name_buf[64] = {0};
    char desc_buf[256] = {0};
    char cpu_buf[128] = {0};
    bool has_desc = false;
    bool has_cpu = false;
    char hart_cpus[AEROVM_BOARD_MAX_HART_PROFILES][128];
    memset(hart_cpus, 0, sizeof(hart_cpus));
    char aux_names[AEROVM_BOARD_MAX_MEM_REGIONS][64];
    memset(aux_names, 0, sizeof(aux_names));

    aerovm_board_desc_t bd;
    memset(&bd, 0, sizeof(bd));
    bd.default_harts = 1U;
    bd.ram_base = 0x80000000ULL;
    bd.default_ram_size = 64ULL * 1024ULL * 1024ULL;
    bd.reset_vector = UINT64_MAX;
    bd.uart_base = 0x10000000ULL;
    bd.features = AEROVM_BOARD_FEAT_PLIC | AEROVM_BOARD_FEAT_CLINT |
                  AEROVM_BOARD_FEAT_UART | AEROVM_BOARD_FEAT_SYSCON;

    char dev_specs[32][256];
    size_t dev_spec_cnt = 0U;

    const char *cur = manifest_text;
    while (*cur != '\0') {
        const char *eol = strchr(cur, '\n');
        size_t len = (eol != NULL) ? (size_t)(eol - cur) : strlen(cur);
        char line[512];
        if (len >= sizeof(line)) len = sizeof(line) - 1U;
        memcpy(line, cur, len);
        line[len] = '\0';
        cur = (eol != NULL) ? (eol + 1) : (cur + len);

        /* Strip inline comments unless inside quotes */
        bool in_q = false;
        for (size_t i = 0U; line[i] != '\0'; ++i) {
            if (line[i] == '"') in_q = !in_q;
            else if (!in_q && (line[i] == '#' || line[i] == ';')) {
                line[i] = '\0';
                break;
            }
        }
        char *trimmed = ext_trim(line);
        if (trimmed[0] == '\0' || trimmed[0] == '[') continue;

        char *eq = strchr(trimmed, '=');
        if (eq == NULL) return false;
        *eq = '\0';
        char *key = ext_trim(trimmed);
        char *val = ext_trim(eq + 1);
        size_t vl = strlen(val);
        if (vl >= 2U && val[0] == '"' && val[vl - 1U] == '"') {
            val[vl - 1U] = '\0';
            val++;
        }

        if (ext_streq_ci(key, "name")) {
            snprintf(name_buf, sizeof(name_buf), "%s", val);
        } else if (ext_streq_ci(key, "arch") || ext_streq_ci(key, "isa_arch")) {
            if (!aerovm_parse_arch(val, &bd.arch)) return false;
        } else if (ext_streq_ci(key, "description") || ext_streq_ci(key, "desc")) {
            snprintf(desc_buf, sizeof(desc_buf), "%s", val);
            has_desc = true;
        } else if (ext_streq_ci(key, "cpu") || ext_streq_ci(key, "default_cpu")) {
            snprintf(cpu_buf, sizeof(cpu_buf), "%s", val);
            has_cpu = true;
        } else if (ext_streq_ci(key, "harts") || ext_streq_ci(key, "num_harts")) {
            uint64_t hv = 0ULL;
            if (!ext_parse_u64_size(val, &hv) || hv < 1ULL || hv > 8ULL) return false;
            bd.default_harts = (uint32_t)hv;
        } else if (ext_streq_ci(key, "ram_base")) {
            if (!ext_parse_u64_size(val, &bd.ram_base)) return false;
        } else if (ext_streq_ci(key, "ram_size") || ext_streq_ci(key, "ram")) {
            if (!ext_parse_u64_size(val, &bd.default_ram_size) || bd.default_ram_size == 0ULL) return false;
        } else if (ext_streq_ci(key, "reset_vector") || ext_streq_ci(key, "entry")) {
            if (!ext_parse_u64_size(val, &bd.reset_vector)) return false;
        } else if (ext_streq_ci(key, "uart_base") || ext_streq_ci(key, "uart")) {
            if (!ext_parse_u64_size(val, &bd.uart_base)) return false;
        } else if (ext_streq_ci(key, "features")) {
            bd.features = parse_features_csv(val);
        } else if (ext_streq_ci(key, "sram") || ext_streq_ci(key, "rom")) {
            if (bd.aux_mem_count >= AEROVM_BOARD_MAX_MEM_REGIONS) return false;
            bool ro = ext_streq_ci(key, "rom");
            uint32_t idx = bd.aux_mem_count;
            uint64_t ab = 0ULL, as = 0ULL;
            if (!parse_aux_mem_line(val, ro, aux_names[idx], sizeof(aux_names[idx]), &ab, &as)) {
                return false;
            }
            bd.aux_mem[idx].name = aux_names[idx];
            bd.aux_mem[idx].base = ab;
            bd.aux_mem[idx].size = as;
            bd.aux_mem[idx].read_only = ro;
            bd.aux_mem_count++;
        } else if (ext_streq_ci(key, "device") || ext_streq_ci(key, "peripheral")) {
            if (dev_spec_cnt >= 32U) return false;
            snprintf(dev_specs[dev_spec_cnt++], sizeof(dev_specs[0]), "%s", val);
        } else if ((strncmp(key, "hart", 4) == 0 || strncmp(key, "HART", 4) == 0) &&
                   isdigit((unsigned char)key[4])) {
            unsigned hidx = (unsigned)(key[4] - '0');
            const char *dot = strchr(key + 5, '.');
            if (hidx < AEROVM_BOARD_MAX_HART_PROFILES && dot != NULL && ext_streq_ci(dot + 1, "cpu")) {
                snprintf(hart_cpus[hidx], sizeof(hart_cpus[hidx]), "%s", val);
            }
        }
    }

    if (name_buf[0] == '\0') return false;
    if (bd.reset_vector == UINT64_MAX) bd.reset_vector = bd.ram_base;
    const bool is_la64_manifest = (bd.arch == AEROVM_ARCH_LOONGARCH64);
    if (!has_desc) {
        snprintf(desc_buf, sizeof(desc_buf), "%s",
                 is_la64_manifest ? "External declarative LoongArch64 board"
                                  : "External declarative RISC-V board");
    }
    if (!has_cpu) {
        snprintf(cpu_buf, sizeof(cpu_buf), "%s", is_la64_manifest ? "la464" : "rv64gcv");
    }
    bd.name = name_buf;
    bd.description = desc_buf;
    bd.default_cpu_profile = cpu_buf;
    for (uint32_t h = 0U; h < AEROVM_BOARD_MAX_HART_PROFILES; ++h) {
        bd.hart_cpu_profiles[h] = (hart_cpus[h][0] != '\0') ? hart_cpus[h] : NULL;
    }

    if (!aerovm_register_board(&bd)) return false;
    aerovm_board_clear_device_specs_internal(name_buf);
    for (size_t i = 0U; i < dev_spec_cnt; ++i) {
        if (!aerovm_board_add_device_spec_internal(name_buf, dev_specs[i])) return false;
    }
    if (out_board_name != NULL) {
        const aerovm_board_desc_t *reg = aerovm_board_find(name_buf);
        if (reg != NULL) *out_board_name = reg->name;
    }
    return true;
}

bool aerovm_load_board_file(const char *path, const char **out_board_name) {
    if (out_board_name != NULL) *out_board_name = NULL;
    if (path == NULL || path[0] == '\0') return false;
    FILE *f = fopen(path, "rb");
    if (f == NULL) return false;
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return false; }
    long sz = ftell(f);
    if (sz < 0 || sz > (1L << 20) || fseek(f, 0, SEEK_SET) != 0) { fclose(f); return false; }
    char *buf = (char *)malloc((size_t)sz + 1U);
    if (buf == NULL) { fclose(f); return false; }
    if (sz > 0 && fread(buf, 1U, (size_t)sz, f) != (size_t)sz) {
        free(buf); fclose(f); return false;
    }
    fclose(f);
    buf[sz] = '\0';
    bool ok = aerovm_load_board_manifest(buf, out_board_name);
    free(buf);
    return ok;
}

size_t aerovm_load_board_dir(const char *dir_path) {
    if (dir_path == NULL || dir_path[0] == '\0') return 0U;
    size_t loaded = 0U;
#if defined(_WIN32)
    char pattern[MAX_PATH];
    snprintf(pattern, sizeof(pattern), "%s\\*.board", dir_path);
    WIN32_FIND_DATAA fd;
    HANDLE h = FindFirstFileA(pattern, &fd);
    if (h == INVALID_HANDLE_VALUE) return 0U;
    do {
        if ((fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) == 0) {
            char full[MAX_PATH];
            snprintf(full, sizeof(full), "%s\\%s", dir_path, fd.cFileName);
            if (aerovm_load_board_file(full, NULL)) loaded++;
        }
    } while (FindNextFileA(h, &fd));
    FindClose(h);
#else
    DIR *d = opendir(dir_path);
    if (d == NULL) return 0U;
    struct dirent *ent = NULL;
    while ((ent = readdir(d)) != NULL) {
        if (ent->d_name[0] == '.') continue;
        if (!ext_ends_with_ci(ent->d_name, ".board")) continue;
        char full[1024];
        snprintf(full, sizeof(full), "%s/%s", dir_path, ent->d_name);
        if (aerovm_load_board_file(full, NULL)) loaded++;
    }
    closedir(d);
#endif
    return loaded;
}

static bool g_default_boards_discovered = false;

void aerovm_discover_default_boards(void) {
    if (g_default_boards_discovered) return;
    g_default_boards_discovered = true;

    const char *env_path = getenv("AEROVM_BOARD_PATH");
    if (env_path != NULL && env_path[0] != '\0') {
        char *dup = ext_strdup(env_path);
        if (dup != NULL) {
#if defined(_WIN32)
            const char sep = ';';
#else
            const char sep = ':';
#endif
            char *p = dup;
            while (*p != '\0') {
                char *nxt = strchr(p, sep);
                if (nxt != NULL) *nxt = '\0';
                if (*p != '\0') (void)aerovm_load_board_dir(p);
                if (nxt == NULL) break;
                p = nxt + 1;
            }
            free(dup);
        }
    }

    (void)aerovm_load_board_dir("boards");
    (void)aerovm_load_board_dir("native/boards");
    (void)aerovm_load_board_dir("../boards");
#if defined(__linux__)
    char exe_buf[1024];
    ssize_t elen = readlink("/proc/self/exe", exe_buf, sizeof(exe_buf) - 1U);
    if (elen > 0) {
        exe_buf[elen] = '\0';
        char *slash = strrchr(exe_buf, '/');
        if (slash != NULL) {
            *slash = '\0';
            char cand[1152];
            snprintf(cand, sizeof(cand), "%s/boards", exe_buf);
            (void)aerovm_load_board_dir(cand);
            snprintf(cand, sizeof(cand), "%s/../boards", exe_buf);
            (void)aerovm_load_board_dir(cand);
        }
    }
#endif
}

/* ============================================================================
 * 3. Reverse FDT v17 (`.dtb`) Topology Inspector & Device Assembler
 * ========================================================================== */

#define FDT_TOK_BEGIN_NODE 1U
#define FDT_TOK_END_NODE   2U
#define FDT_TOK_PROP       3U
#define FDT_TOK_NOP        4U
#define FDT_TOK_END        9U
#define FDT_HDR_MAGIC      0xd00dfeedU

typedef struct {
    const uint8_t *struct_base;
    size_t struct_len;
    const char *str_base;
    size_t str_len;
} fdt_view_t;

static bool fdt_open_view(const void *dtb, size_t dtb_len, fdt_view_t *out) {
    if (dtb == NULL || dtb_len < 40U || out == NULL) return false;
    const uint8_t *b = (const uint8_t *)dtb;
    if (fdt_rd_be32(b + 0) != FDT_HDR_MAGIC) return false;
    uint32_t totalsize = fdt_rd_be32(b + 4);
    uint32_t off_struct = fdt_rd_be32(b + 8);
    uint32_t off_strings = fdt_rd_be32(b + 12);
    uint32_t version = fdt_rd_be32(b + 20);
    uint32_t size_strings = fdt_rd_be32(b + 32);
    uint32_t size_struct = fdt_rd_be32(b + 36);
    if (version < 16U || totalsize > dtb_len || totalsize < 40U) return false;
    if ((uint64_t)off_struct + (uint64_t)size_struct > totalsize || (off_struct & 3U) != 0U) return false;
    if ((uint64_t)off_strings + (uint64_t)size_strings > totalsize) return false;
    out->struct_base = b + off_struct;
    out->struct_len = size_struct;
    out->str_base = (const char *)(b + off_strings);
    out->str_len = size_strings;
    return true;
}

static const char *fdt_get_string(const fdt_view_t *v, uint32_t nameoff) {
    if (nameoff >= v->str_len) return NULL;
    const char *s = v->str_base + nameoff;
    if (memchr(s, '\0', v->str_len - nameoff) == NULL) return NULL;
    return s;
}

static bool fdt_stringlist_contains(const uint8_t *data, size_t len, const char *want) {
    if (data == NULL || len == 0U || want == NULL) return false;
    size_t pos = 0U;
    while (pos < len) {
        const void *nul = memchr(data + pos, '\0', len - pos);
        size_t sl = (nul != NULL) ? (size_t)((const uint8_t *)nul - (data + pos)) : (len - pos);
        if (sl == strlen(want) && memcmp(data + pos, want, sl) == 0) return true;
        pos += sl + 1U;
    }
    return false;
}

static uint64_t fdt_read_cells(const uint8_t *p, uint32_t cells) {
    uint64_t v = 0ULL;
    for (uint32_t i = 0U; i < cells; ++i) {
        v = (v << 32) | (uint64_t)fdt_rd_be32(p + i * 4U);
    }
    return v;
}

/* Convert a DTB `riscv,isa` (possibly containing unknown vendor/hint tags like
 * `_zihintpause_zicntr`) + `riscv,isa-extensions` + `mmu-type` into a clean
 * canonical `aerovm` ISA specification string. */
static void fdt_build_clean_hart_isa(const char *raw_isa,
                                     const uint8_t *ext_list, size_t ext_list_len,
                                     const char *mmu_type,
                                     char *out_buf, size_t out_cap) {
    aerovm_isa_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    const aerovm_cpu_profile_t *def = aerovm_find_cpu_profile("rv64imac");
    if (def != NULL) cfg = def->isa;

    if (raw_isa != NULL && strncmp(raw_isa, "rv64", 4) == 0) {
        /* Parse base single-letter extensions first */
        char base_part[32] = "rv64";
        size_t bp = 4U;
        const char *p = raw_isa + 4;
        while (*p != '\0' && *p != '_') {
            if (bp + 1U < sizeof(base_part)) base_part[bp++] = *p;
            p++;
        }
        base_part[bp] = '\0';
        (void)aerovm_parse_isa_string(base_part, &cfg);
        /* Apply each `_ext` token individually so unknown DTB hint extensions don't fail the whole string */
        while (*p == '_') {
            p++;
            const char *start = p;
            while (*p != '\0' && *p != '_') p++;
            size_t tl = (size_t)(p - start);
            if (tl > 0U && tl < 48U) {
                char mod[56];
                mod[0] = '+';
                memcpy(mod + 1, start, tl);
                mod[tl + 1U] = '\0';
                (void)aerovm_parse_isa_string(mod, &cfg);
            }
        }
    }

    if (ext_list != NULL && ext_list_len > 0U) {
        size_t pos = 0U;
        while (pos < ext_list_len) {
            const void *nul = memchr(ext_list + pos, '\0', ext_list_len - pos);
            size_t sl = (nul != NULL) ? (size_t)((const uint8_t *)nul - (ext_list + pos)) : (ext_list_len - pos);
            if (sl > 0U && sl < 48U) {
                char mod[56];
                mod[0] = '+';
                memcpy(mod + 1, ext_list + pos, sl);
                mod[sl + 1U] = '\0';
                (void)aerovm_parse_isa_string(mod, &cfg);
            }
            pos += sl + 1U;
        }
    }

    if (mmu_type != NULL) {
        if (strstr(mmu_type, "sv57") != NULL) (void)aerovm_parse_isa_string("+sv57", &cfg);
        else if (strstr(mmu_type, "sv48") != NULL) (void)aerovm_parse_isa_string("+sv48", &cfg);
        else if (strstr(mmu_type, "sv39") != NULL) (void)aerovm_parse_isa_string("+sv39", &cfg);
        else if (strstr(mmu_type, "none") != NULL) (void)aerovm_parse_isa_string("+nommu", &cfg);
    }

    aerovm_format_isa_string(&cfg, out_buf, out_cap);
    if ((cfg.mmu_modes & AEROVM_MMU_SV57) != 0U) {
        strncat(out_buf, ",+sv57", out_cap - strlen(out_buf) - 1U);
    } else if ((cfg.mmu_modes & AEROVM_MMU_SV48) != 0U) {
        strncat(out_buf, ",+sv48", out_cap - strlen(out_buf) - 1U);
    } else if ((cfg.mmu_modes & AEROVM_MMU_SV39) == 0U) {
        strncat(out_buf, ",+nommu", out_cap - strlen(out_buf) - 1U);
    }
}

#define FDT_MAX_DEPTH 16
#define FDT_MAX_NODE_PROPS 48

typedef struct {
    char name[128];
    uint32_t self_addr_cells;
    uint32_t self_size_cells;
    aerovm_fdt_prop_view_t props[FDT_MAX_NODE_PROPS];
    size_t prop_count;
} fdt_node_frame_t;

static void fdt_finalize_node(const fdt_node_frame_t *stack, int depth,
                              aerovm_dtb_board_info_t *info,
                              aerovm_machine_t *probe_machine,
                              aerovm_plic_t *probe_plic,
                              size_t *io_probed_count) {
    if (depth < 0) return;
    const fdt_node_frame_t *f = &stack[depth];
    uint32_t p_ac = (depth > 0) ? stack[depth - 1].self_addr_cells : 2U;
    uint32_t p_sc = (depth > 0) ? stack[depth - 1].self_size_cells : 2U;

    aerovm_driver_probe_ctx_t tmp_ctx;
    memset(&tmp_ctx, 0, sizeof(tmp_ctx));
    tmp_ctx.node_name = f->name;
    tmp_ctx.props = f->props;
    tmp_ctx.prop_count = f->prop_count;

    const char *status = aerovm_fdt_prop_read_string(&tmp_ctx, "status");
    if (status != NULL && strcmp(status, "okay") != 0 && strcmp(status, "ok") != 0) {
        return;
    }

    /* Extract reg = <addr size> using parent's #address-cells / #size-cells */
    const uint8_t *reg_data = NULL;
    size_t reg_len = 0U;
    bool has_reg = false;
    uint64_t reg_base = 0ULL, reg_size = 0ULL;
    if (aerovm_fdt_prop_find(&tmp_ctx, "reg", &reg_data, &reg_len) && reg_data != NULL) {
        size_t need_bytes = (size_t)(p_ac + p_sc) * 4U;
        if (p_ac >= 1U && p_ac <= 2U && p_sc <= 2U && reg_len >= need_bytes && need_bytes > 0U) {
            reg_base = fdt_read_cells(reg_data, p_ac);
            reg_size = (p_sc > 0U) ? fdt_read_cells(reg_data + p_ac * 4U, p_sc) : 0ULL;
            has_reg = true;
        }
    }

    /* Extract IRQ from `interrupts` or `interrupts-extended` */
    int irq = 0;
    const uint8_t *irq_data = NULL;
    size_t irq_len = 0U;
    if (aerovm_fdt_prop_find(&tmp_ctx, "interrupts", &irq_data, &irq_len) && irq_data != NULL && irq_len >= 4U) {
        irq = (int)fdt_rd_be32(irq_data);
    } else if (aerovm_fdt_prop_find(&tmp_ctx, "interrupts-extended", &irq_data, &irq_len) &&
               irq_data != NULL && irq_len >= 8U) {
        irq = (int)fdt_rd_be32(irq_data + 4U);
    }

    const char *dev_type = aerovm_fdt_prop_read_string(&tmp_ctx, "device_type");
    const uint8_t *compat_data = NULL;
    size_t compat_len = 0U;
    bool has_compat = aerovm_fdt_prop_find(&tmp_ctx, "compatible", &compat_data, &compat_len);

    /* Mode 1: Topology inspection (info != NULL) */
    if (info != NULL) {
        if (depth == 0) {
            const char *model = aerovm_fdt_prop_read_string(&tmp_ctx, "model");
            if (model != NULL) snprintf(info->model, sizeof(info->model), "%s", model);
            return;
        }
        if (depth == 1 && strcmp(f->name, "chosen") == 0) {
            const char *ba = aerovm_fdt_prop_read_string(&tmp_ctx, "bootargs");
            if (ba != NULL) snprintf(info->bootargs, sizeof(info->bootargs), "%s", ba);
            return;
        }
        /* CPU hart node under /cpus */
        bool in_cpus = (depth == 2 && strcmp(stack[1].name, "cpus") == 0);
        if (in_cpus && ((dev_type != NULL && strcmp(dev_type, "cpu") == 0) || strncmp(f->name, "cpu@", 4) == 0)) {
            const char *raw_isa = aerovm_fdt_prop_read_string(&tmp_ctx, "riscv,isa");
            const uint8_t *ext_list = NULL;
            size_t ext_len = 0U;
            (void)aerovm_fdt_prop_find(&tmp_ctx, "riscv,isa-extensions", &ext_list, &ext_len);
            const char *mmu = aerovm_fdt_prop_read_string(&tmp_ctx, "mmu-type");
            if (raw_isa != NULL || ext_list != NULL) {
                uint32_t hid = has_reg ? (uint32_t)reg_base : info->num_harts;
                if (hid < AEROVM_BOARD_MAX_HART_PROFILES) {
                    fdt_build_clean_hart_isa(raw_isa, ext_list, ext_len, mmu,
                                             info->hart_isa[hid], sizeof(info->hart_isa[hid]));
                    if (hid + 1U > info->num_harts) info->num_harts = hid + 1U;
                }
            }
            return;
        }
        /* Primary /memory node */
        if (((dev_type != NULL && strcmp(dev_type, "memory") == 0) || strncmp(f->name, "memory@", 7) == 0 ||
             strcmp(f->name, "memory") == 0) && has_reg && reg_size > 0ULL) {
            if (info->ram_size == 0ULL) {
                info->ram_base = reg_base;
                info->ram_size = reg_size;
            } else if (info->aux_mem_count < AEROVM_BOARD_MAX_MEM_REGIONS) {
                uint32_t idx = info->aux_mem_count++;
                snprintf(info->aux_mem_names[idx], sizeof(info->aux_mem_names[idx]), "%.63s", f->name);
                info->aux_mem[idx].name = info->aux_mem_names[idx];
                info->aux_mem[idx].base = reg_base;
                info->aux_mem[idx].size = reg_size;
                info->aux_mem[idx].read_only = false;
            }
            return;
        }
        /* Platform feature & SRAM/ROM detection */
        if (has_compat) {
            if (fdt_stringlist_contains(compat_data, compat_len, "mmio-sram") ||
                fdt_stringlist_contains(compat_data, compat_len, "mtd-rom")) {
                if (has_reg && reg_size > 0ULL && info->aux_mem_count < AEROVM_BOARD_MAX_MEM_REGIONS) {
                    bool ro = fdt_stringlist_contains(compat_data, compat_len, "mtd-rom") ||
                              aerovm_fdt_prop_find(&tmp_ctx, "read-only", NULL, NULL);
                    uint32_t idx = info->aux_mem_count++;
                    const char *lbl = aerovm_fdt_prop_read_string(&tmp_ctx, "label");
                    snprintf(info->aux_mem_names[idx], sizeof(info->aux_mem_names[idx]),
                             "%.63s", (lbl && lbl[0]) ? lbl : f->name);
                    info->aux_mem[idx].name = info->aux_mem_names[idx];
                    info->aux_mem[idx].base = reg_base;
                    info->aux_mem[idx].size = reg_size;
                    info->aux_mem[idx].read_only = ro;
                }
            } else if (fdt_stringlist_contains(compat_data, compat_len, "ns16550a") ||
                       fdt_stringlist_contains(compat_data, compat_len, "ns16550") ||
                       fdt_stringlist_contains(compat_data, compat_len, "snps,dw-apb-uart")) {
                info->features |= AEROVM_BOARD_FEAT_UART;
                if (has_reg && info->uart_base == 0ULL) info->uart_base = reg_base;
            } else if (fdt_stringlist_contains(compat_data, compat_len, "riscv,clint0") ||
                       fdt_stringlist_contains(compat_data, compat_len, "sifive,clint0")) {
                info->features |= AEROVM_BOARD_FEAT_CLINT;
            } else if (fdt_stringlist_contains(compat_data, compat_len, "riscv,plic0") ||
                       fdt_stringlist_contains(compat_data, compat_len, "sifive,plic-1.0.0") ||
                       fdt_stringlist_contains(compat_data, compat_len, "thead,c900-plic")) {
                info->features |= AEROVM_BOARD_FEAT_PLIC;
            } else if (fdt_stringlist_contains(compat_data, compat_len, "sifive,test1") ||
                       fdt_stringlist_contains(compat_data, compat_len, "sifive,test0") ||
                       fdt_stringlist_contains(compat_data, compat_len, "syscon")) {
                info->features |= AEROVM_BOARD_FEAT_SYSCON;
            } else if (fdt_stringlist_contains(compat_data, compat_len, "google,goldfish-rtc")) {
                info->features |= AEROVM_BOARD_FEAT_RTC;
            } else if (fdt_stringlist_contains(compat_data, compat_len, "qemu,fw-cfg-mmio")) {
                info->features |= AEROVM_BOARD_FEAT_FWCFG;
            } else if (fdt_stringlist_contains(compat_data, compat_len, "pci-host-ecam-generic")) {
                info->features |= AEROVM_BOARD_FEAT_PCI;
            } else if (fdt_stringlist_contains(compat_data, compat_len, "aerovm,soc-dma-v1") ||
                       fdt_stringlist_contains(compat_data, compat_len, "aerovm,soc-dma")) {
                info->features |= AEROVM_BOARD_FEAT_DMA;
            }
        }
    }

    /* Mode 2: Compatible driver probing on a live machine (probe_machine != NULL) */
    if (probe_machine != NULL && depth >= 1 && has_compat && has_reg && reg_size > 0ULL) {
        /* Skip core interrupt controllers & root buses already wired by platform core */
        if (fdt_stringlist_contains(compat_data, compat_len, "riscv,clint0") ||
            fdt_stringlist_contains(compat_data, compat_len, "sifive,clint0") ||
            fdt_stringlist_contains(compat_data, compat_len, "riscv,plic0") ||
            fdt_stringlist_contains(compat_data, compat_len, "sifive,plic-1.0.0") ||
            fdt_stringlist_contains(compat_data, compat_len, "sifive,test1") ||
            fdt_stringlist_contains(compat_data, compat_len, "pci-host-ecam-generic") ||
            fdt_stringlist_contains(compat_data, compat_len, "virtio,mmio") ||
            fdt_stringlist_contains(compat_data, compat_len, "simple-bus")) {
            return;
        }
        /* Try each NUL-terminated entry in the node's `compatible` stringlist in priority order */
        size_t pos = 0U;
        while (pos < compat_len) {
            const void *nul = memchr(compat_data + pos, '\0', compat_len - pos);
            if (nul == NULL) break;
            const char *cstr = (const char *)(compat_data + pos);
            size_t sl = strlen(cstr);
            if (sl > 0U) {
                aerovm_driver_probe_ctx_t pctx;
                memset(&pctx, 0, sizeof(pctx));
                pctx.machine = probe_machine;
                pctx.plic = probe_plic;
                pctx.node_name = f->name;
                pctx.compatible = cstr;
                pctx.reg_base = reg_base;
                pctx.reg_size = reg_size;
                pctx.irq = irq;
                pctx.props = f->props;
                pctx.prop_count = f->prop_count;
                if (aerovm_probe_compatible_device(&pctx)) {
                    if (io_probed_count != NULL) (*io_probed_count)++;
                    break;
                }
            }
            pos += sl + 1U;
        }
    }
}

static bool fdt_walk_dtb(const void *dtb, size_t dtb_len,
                         aerovm_dtb_board_info_t *info,
                         aerovm_machine_t *probe_machine,
                         aerovm_plic_t *probe_plic,
                         size_t *io_probed_count) {
    fdt_view_t v;
    if (!fdt_open_view(dtb, dtb_len, &v)) return false;

    fdt_node_frame_t *stack = (fdt_node_frame_t *)calloc(FDT_MAX_DEPTH, sizeof(*stack));
    if (stack == NULL) return false;

    int depth = -1;
    size_t off = 0U;
    bool ok = true;

    while (off + 4U <= v.struct_len) {
        uint32_t tok = fdt_rd_be32(v.struct_base + off);
        off += 4U;

        if (tok == FDT_TOK_NOP) {
            continue;
        } else if (tok == FDT_TOK_BEGIN_NODE) {
            const void *nul = memchr(v.struct_base + off, '\0', v.struct_len - off);
            if (nul == NULL) { ok = false; break; }
            const char *nm = (const char *)(v.struct_base + off);
            size_t nlen = strlen(nm) + 1U;
            off = (off + nlen + 3U) & ~3U;

            depth++;
            if (depth < FDT_MAX_DEPTH) {
                fdt_node_frame_t *f = &stack[depth];
                memset(f, 0, sizeof(*f));
                snprintf(f->name, sizeof(f->name), "%s", nm);
                f->self_addr_cells = 2U;
                f->self_size_cells = 1U;
            }
        } else if (tok == FDT_TOK_PROP) {
            if (off + 8U > v.struct_len || depth < 0) { ok = false; break; }
            uint32_t plen = fdt_rd_be32(v.struct_base + off);
            uint32_t nameoff = fdt_rd_be32(v.struct_base + off + 4U);
            off += 8U;
            if (plen > v.struct_len - off) { ok = false; break; }
            const uint8_t *pdata = v.struct_base + off;
            off = (off + (size_t)plen + 3U) & ~3U;

            const char *pname = fdt_get_string(&v, nameoff);
            if (pname != NULL && depth < FDT_MAX_DEPTH) {
                fdt_node_frame_t *f = &stack[depth];
                if (strcmp(pname, "#address-cells") == 0 && plen >= 4U) {
                    f->self_addr_cells = fdt_rd_be32(pdata);
                } else if (strcmp(pname, "#size-cells") == 0 && plen >= 4U) {
                    f->self_size_cells = fdt_rd_be32(pdata);
                }
                if (f->prop_count < FDT_MAX_NODE_PROPS) {
                    f->props[f->prop_count].name = pname;
                    f->props[f->prop_count].data = pdata;
                    f->props[f->prop_count].len = plen;
                    f->prop_count++;
                }
            }
        } else if (tok == FDT_TOK_END_NODE) {
            if (depth < 0) { ok = false; break; }
            if (depth < FDT_MAX_DEPTH) {
                fdt_finalize_node(stack, depth, info, probe_machine, probe_plic, io_probed_count);
            }
            depth--;
        } else if (tok == FDT_TOK_END) {
            break;
        } else {
            ok = false;
            break;
        }
    }

    free(stack);
    return ok && (depth == -1);
}

bool aerovm_fdt_inspect_dtb(const void *dtb, size_t dtb_len, aerovm_dtb_board_info_t *out_info) {
    if (out_info == NULL) return false;
    memset(out_info, 0, sizeof(*out_info));
    if (!fdt_walk_dtb(dtb, dtb_len, out_info, NULL, NULL, NULL)) return false;
    if (out_info->num_harts == 0U) out_info->num_harts = 1U;
    if (out_info->ram_size == 0ULL) {
        out_info->ram_base = 0x80000000ULL;
        out_info->ram_size = 64ULL * 1024ULL * 1024ULL;
    }
    if (out_info->uart_base == 0ULL && (out_info->features & AEROVM_BOARD_FEAT_UART) != 0U) {
        out_info->uart_base = 0x10000000ULL;
    }
    /* Default reset vector: if a BootROM region exists below DDR, allow caller to inspect it; default to ram_base */
    out_info->reset_vector = out_info->ram_base;
    for (uint32_t i = 0U; i < out_info->aux_mem_count; ++i) {
        if (out_info->aux_mem[i].read_only) {
            out_info->reset_vector = out_info->aux_mem[i].base;
            break;
        }
    }
    return true;
}

bool aerovm_machine_apply_dtb_topology(aerovm_machine_t *machine,
                                        const aerovm_dtb_board_info_t *info,
                                        const char *cpu_override) {
    if (machine == NULL || info == NULL) return false;
    uint32_t nh = aerovm_num_harts(machine);
    if (cpu_override != NULL && cpu_override[0] != '\0') {
        if (!aerovm_set_cpu_profile(machine, cpu_override)) return false;
    } else {
        for (uint32_t h = 0U; h < nh; ++h) {
            const char *isa = (h < AEROVM_BOARD_MAX_HART_PROFILES && info->hart_isa[h][0] != '\0')
                                  ? info->hart_isa[h]
                                  : ((info->hart_isa[0][0] != '\0') ? info->hart_isa[0] : NULL);
            if (isa != NULL && !aerovm_set_hart_profile(machine, h, isa)) {
                return false;
            }
        }
    }
    for (uint32_t i = 0U; i < info->aux_mem_count && i < AEROVM_BOARD_MAX_MEM_REGIONS; ++i) {
        const aerovm_mem_region_desc_t *r = &info->aux_mem[i];
        if (!machine_has_mem_at(machine, r->base)) {
            if (!aerovm_machine_add_memory_region(machine, r->base, r->size, r->read_only, r->name)) {
                return false;
            }
        }
    }
    return true;
}

bool aerovm_machine_apply_dtb_devices(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                       const void *dtb, size_t dtb_len, size_t *out_probed_count) {
    if (out_probed_count != NULL) *out_probed_count = 0U;
    if (machine == NULL || dtb == NULL) return false;
    ensure_builtin_drivers();
    size_t cnt = 0U;
    if (!fdt_walk_dtb(dtb, dtb_len, NULL, machine, plic, &cnt)) return false;
    if (out_probed_count != NULL) *out_probed_count = cnt;
    return true;
}

aerovm_machine_t *aerovm_create_from_dtb(const void *dtb, size_t dtb_len,
                                           aerovm_plic_t **out_plic,
                                           const char *cpu_override) {
    if (out_plic != NULL) *out_plic = NULL;
    aerovm_dtb_board_info_t info;
    if (!aerovm_fdt_inspect_dtb(dtb, dtb_len, &info)) return NULL;
    aerovm_machine_t *m = aerovm_create(info.ram_base, info.ram_size, info.num_harts);
    if (m == NULL) return NULL;
    if (!aerovm_machine_apply_dtb_topology(m, &info, cpu_override)) {
        aerovm_destroy(m);
        return NULL;
    }
    aerovm_plic_t *plic = NULL;
    if ((info.features & AEROVM_BOARD_FEAT_PLIC) != 0U) {
        plic = aerovm_plic_create((int)info.num_harts);
    }
    if (!aerovm_notify_machine_init(m, plic) ||
        !aerovm_machine_apply_dtb_devices(m, plic, dtb, dtb_len, NULL)) {
        if (plic != NULL) aerovm_plic_destroy(plic);
        aerovm_destroy(m);
        return NULL;
    }
    if (out_plic != NULL) {
        *out_plic = plic;
    } else if (plic != NULL) {
        /* Transfer PLIC ownership to machine cleanup when caller doesn't take it */
        aerovm_plic_destroy(plic);
    }
    return m;
}

/* ============================================================================
 * 4. Cross-Platform Dynamic Shared-Library Plugin Loader (.so / .dylib / .dll)
 * ========================================================================== */

typedef struct {
    aerovm_machine_init_fn fn;
    void *user;
} machine_init_hook_t;

#define MAX_MACHINE_INIT_HOOKS 64U
static machine_init_hook_t g_machine_hooks[MAX_MACHINE_INIT_HOOKS];
static size_t g_machine_hook_count = 0U;

bool aerovm_register_machine_init(aerovm_machine_init_fn fn, void *user) {
    if (fn == NULL || g_machine_hook_count >= MAX_MACHINE_INIT_HOOKS) return false;
    g_machine_hooks[g_machine_hook_count].fn = fn;
    g_machine_hooks[g_machine_hook_count].user = user;
    g_machine_hook_count++;
    return true;
}

bool aerovm_notify_machine_init(aerovm_machine_t *machine, aerovm_plic_t *plic) {
    if (machine == NULL) return false;
    for (size_t i = 0U; i < g_machine_hook_count; ++i) {
        if (!g_machine_hooks[i].fn(machine, plic, g_machine_hooks[i].user)) {
            return false;
        }
    }
    return true;
}

static const aerovm_host_api_t k_host_api = {
    .abi_version = AEROVM_PLUGIN_ABI_VERSION,
    .struct_size = (uint32_t)sizeof(aerovm_host_api_t),
    .register_driver = aerovm_register_driver,
    .register_board = aerovm_register_board,
    .register_cpu_profile = aerovm_register_cpu_profile,
    .register_machine_init = aerovm_register_machine_init,
    .load_board_manifest = aerovm_load_board_manifest,
    .add_device = aerovm_machine_add_device,
    .add_owned_device = aerovm_machine_add_owned_device,
    .add_memory_region = aerovm_machine_add_memory_region,
    .register_custom_insn = aerovm_register_custom_insn,
    .register_custom_csr = aerovm_register_custom_csr,
    .phys_read = aerovm_ram_read,
    .phys_write = aerovm_ram_write,
    .set_irq_level = aerovm_plic_set_irq_level,
    .get_reg = aerovm_get_reg,
    .set_reg = aerovm_set_reg,
    .fdt_prop_find = aerovm_fdt_prop_find,
    .fdt_prop_read_u32 = aerovm_fdt_prop_read_u32,
    .fdt_prop_read_u64 = aerovm_fdt_prop_read_u64,
    .fdt_prop_read_string = aerovm_fdt_prop_read_string,
    .fdt_begin_node = aerovm_fdt_begin_node,
    .fdt_end_node = aerovm_fdt_end_node,
    .fdt_prop_empty = aerovm_fdt_prop_empty,
    .fdt_prop_u32 = aerovm_fdt_prop_u32,
    .fdt_prop_u64 = aerovm_fdt_prop_u64,
    .fdt_prop_reg = aerovm_fdt_prop_reg,
    .fdt_prop_plic_irq = aerovm_fdt_prop_plic_irq,
    .fdt_prop_string = aerovm_fdt_prop_string,
    .register_jit_opt_pass = aerovm_register_jit_opt_pass,
    .register_jit_idiom = aerovm_register_jit_idiom,
    .register_jit_backend = aerovm_register_jit_backend,
    .jit_cpu_regs = aerovm_jit_cpu_regs,
    .jit_cpu_translate_ram = aerovm_jit_cpu_translate_ram,
    .register_sbi_extension = aerovm_register_sbi_extension,
};

#define MAX_LOADED_PLUGINS 64U
static char *g_loaded_plugin_paths[MAX_LOADED_PLUGINS];
static void *g_loaded_plugin_handles[MAX_LOADED_PLUGINS];
static size_t g_loaded_plugin_count = 0U;

size_t aerovm_plugin_count(void) {
    return g_loaded_plugin_count;
}

bool aerovm_plugin_load(const char *path, const char *plugin_args) {
    if (path == NULL || path[0] == '\0') return false;
    ensure_builtin_drivers();

    /* Avoid double-initializing the exact same path when no distinct args are passed */
    for (size_t i = 0U; i < g_loaded_plugin_count; ++i) {
        if (strcmp(g_loaded_plugin_paths[i], path) == 0 && (plugin_args == NULL || plugin_args[0] == '\0')) {
            return true;
        }
    }
    if (g_loaded_plugin_count >= MAX_LOADED_PLUGINS) return false;

#if defined(_WIN32)
    HMODULE h = LoadLibraryA(path);
    if (h == NULL) {
        fprintf(stderr, "aerovm: LoadLibraryA(%s) failed (err=%lu)\n", path, (unsigned long)GetLastError());
        return false;
    }
    FARPROC sym = GetProcAddress(h, AEROVM_PLUGIN_ENTRY_SYMBOL);
    if (sym == NULL) {
        fprintf(stderr, "aerovm: plugin %s missing %s\n", path, AEROVM_PLUGIN_ENTRY_SYMBOL);
        FreeLibrary(h);
        return false;
    }
    aerovm_plugin_init_fn init_fn = NULL;
    memcpy(&init_fn, &sym, sizeof(init_fn));
    if (!init_fn(&k_host_api, plugin_args != NULL ? plugin_args : "")) {
        FreeLibrary(h);
        return false;
    }
    g_loaded_plugin_handles[g_loaded_plugin_count] = (void *)h;
#else
    void *h = dlopen(path, RTLD_NOW | RTLD_LOCAL);
    if (h == NULL) {
        fprintf(stderr, "aerovm: dlopen(%s) failed: %s\n", path, dlerror());
        return false;
    }
    void *sym = dlsym(h, AEROVM_PLUGIN_ENTRY_SYMBOL);
    if (sym == NULL) {
        fprintf(stderr, "aerovm: plugin %s missing %s\n", path, AEROVM_PLUGIN_ENTRY_SYMBOL);
        dlclose(h);
        return false;
    }
    aerovm_plugin_init_fn init_fn = NULL;
    memcpy(&init_fn, &sym, sizeof(init_fn));
    if (!init_fn(&k_host_api, plugin_args != NULL ? plugin_args : "")) {
        dlclose(h);
        return false;
    }
    g_loaded_plugin_handles[g_loaded_plugin_count] = h;
#endif
    g_loaded_plugin_paths[g_loaded_plugin_count] = ext_strdup(path);
    g_loaded_plugin_count++;
    return true;
}

size_t aerovm_plugin_load_dir(const char *dir_path) {
    if (dir_path == NULL || dir_path[0] == '\0') return 0U;
    size_t loaded = 0U;
#if defined(_WIN32)
    char pattern[MAX_PATH];
    snprintf(pattern, sizeof(pattern), "%s\\*.dll", dir_path);
    WIN32_FIND_DATAA fd;
    HANDLE h = FindFirstFileA(pattern, &fd);
    if (h == INVALID_HANDLE_VALUE) return 0U;
    do {
        if ((fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) == 0) {
            char full[MAX_PATH];
            snprintf(full, sizeof(full), "%s\\%s", dir_path, fd.cFileName);
            if (aerovm_plugin_load(full, NULL)) loaded++;
        }
    } while (FindNextFileA(h, &fd));
    FindClose(h);
#else
    DIR *d = opendir(dir_path);
    if (d == NULL) return 0U;
    struct dirent *ent = NULL;
    while ((ent = readdir(d)) != NULL) {
        if (ent->d_name[0] == '.') continue;
        if (!ext_ends_with_ci(ent->d_name, ".so") && !ext_ends_with_ci(ent->d_name, ".dylib")) continue;
        char full[1024];
        snprintf(full, sizeof(full), "%s/%s", dir_path, ent->d_name);
        if (aerovm_plugin_load(full, NULL)) loaded++;
    }
    closedir(d);
#endif
    return loaded;
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((constructor))
static void aerovm_ext_register_jit_hook_ctor(void) {
    rv64_jit_set_plugin_load_hook(aerovm_plugin_load);
}
#endif
