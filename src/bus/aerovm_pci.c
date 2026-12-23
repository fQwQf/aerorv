/* Pure-C generic PCIe ECAM host bridge and PCI type-0 function model. */
#include "aerovm.h"
#include <stdlib.h>
#include <string.h>

#define PCI_VENDOR_REG 0x00
#define PCI_DEVICE_REG 0x02
#define PCI_COMMAND_REG 0x04
#define PCI_STATUS_REG 0x06
#define PCI_CLASS_REG 0x0B
#define PCI_BAR0_REG 0x10
#define PCI_SUBSYS_VEN_REG 0x2C
#define PCI_SUBSYS_ID_REG 0x2E
#define PCI_CAP_PTR_REG 0x34
#define PCI_INT_LINE_REG 0x3C
#define PCI_INT_PIN_REG 0x3D
#define PCI_CMD_WRITABLE_MASK 0x0547U
#define PCI_STATUS_INTERRUPT (1U << 3)
#define PCI_STATUS_CAP_LIST (1U << 4)

struct aerovm_pci_device {
    uint8_t config[AEROVM_PCI_CONFIGURE_SPACE_SIZE];
    uint8_t wmask[AEROVM_PCI_CONFIGURE_SPACE_SIZE];
    uint8_t reset_image[AEROVM_PCI_CONFIGURE_SPACE_SIZE];
    bool frozen;
    uint32_t bar_sizes[6];
    bool bar_is_io[6];
    int slot;
    aerovm_pci_bus_t *bus;
    bool intx_asserted;
    const aerovm_pci_device_ops_t *ops;
    void *ctx;
};
typedef struct pci_legacy_entry {
    aerovm_legacy_io_ops_t ops;
    struct pci_legacy_entry *next;
} pci_legacy_entry_t;
struct aerovm_pci_bus {
    aerovm_device_t ecam_dev;
    aerovm_device_t mmio_dev;
    aerovm_device_t io_dev;
    aerovm_machine_t *machine;
    aerovm_plic_t *plic;
    aerovm_pci_device_t *slots[AEROVM_PCI_MAX_SLOTS];
    pci_legacy_entry_t *legacy;
    bool intx_lines[4];
    uint64_t ecam_accesses;
    uint64_t undecoded_mmio;
};
static uint16_t pci_rd16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t pci_rd32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }
static void pci_wr16(uint8_t *p, uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static void pci_wr32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
static uint64_t pci_all_ones(uint32_t width) { return width >= 8U ? 0xFFFFFFFFFFFFFFFFULL : ((1ULL << (width * 8U)) - 1ULL); }
static void pci_freeze(aerovm_pci_device_t *d) {
    if (!d->frozen) {
        memcpy(d->reset_image, d->config, sizeof(d->config));
        d->frozen = true;
    }
}
aerovm_pci_device_t *aerovm_pci_device_create(uint16_t vendor_id, uint16_t device_id, uint8_t revision,
                                                  uint32_t class_code, uint16_t subsys_vendor, uint16_t subsys_id,
                                                  uint8_t interrupt_pin, const aerovm_pci_device_ops_t *ops, void *ctx) {
    aerovm_pci_device_t *d = (aerovm_pci_device_t *)calloc(1, sizeof(*d));
    if (!d) return NULL;
    d->slot = -1; d->ops = ops; d->ctx = ctx;
    pci_wr16(d->config + PCI_VENDOR_REG, vendor_id);
    pci_wr16(d->config + PCI_DEVICE_REG, device_id);
    d->config[0x08] = revision;
    d->config[0x09] = (uint8_t)(class_code & 0xFFU);
    d->config[0x0A] = (uint8_t)((class_code >> 8) & 0xFFU);
    d->config[PCI_CLASS_REG] = (uint8_t)((class_code >> 16) & 0xFFU);
    d->config[0x0E] = 0;
    pci_wr16(d->config + PCI_SUBSYS_VEN_REG, subsys_vendor);
    pci_wr16(d->config + PCI_SUBSYS_ID_REG, subsys_id);
    d->config[PCI_INT_PIN_REG] = interrupt_pin;
    pci_wr16(d->wmask + PCI_COMMAND_REG, PCI_CMD_WRITABLE_MASK);
    d->wmask[0x0C] = 0xFF; d->wmask[0x0D] = 0xFF; d->wmask[PCI_INT_LINE_REG] = 0xFF;
    return d;
}
void aerovm_pci_device_destroy(aerovm_pci_device_t *dev) { free(dev); }
void aerovm_pci_device_define_memory_bar(aerovm_pci_device_t *dev, int bar, uint32_t size) {
    if (!dev || dev->frozen || bar < 0 || bar >= 6 || size < 16U || (size & (size - 1U)) != 0U) return;
    dev->bar_sizes[bar] = size; dev->bar_is_io[bar] = false;
    int off = PCI_BAR0_REG + bar * 4;
    pci_wr32(dev->wmask + off, ~(size - 1U) & ~0xFU);
    pci_wr32(dev->config + off, 0U);
}
void aerovm_pci_device_define_io_bar(aerovm_pci_device_t *dev, int bar, uint32_t size) {
    if (!dev || dev->frozen || bar < 0 || bar >= 6 || size < 4U || size > 65536U || (size & (size - 1U)) != 0U) return;
    dev->bar_sizes[bar] = size; dev->bar_is_io[bar] = true;
    int off = PCI_BAR0_REG + bar * 4;
    pci_wr32(dev->wmask + off, ~(size - 1U) & ~0x3U);
    pci_wr32(dev->config + off, 1U);
}
void aerovm_pci_device_set_config_byte(aerovm_pci_device_t *dev, int off, uint8_t v) { if (dev && !dev->frozen && off >= 0 && off < 4096) dev->config[off] = v; }
void aerovm_pci_device_set_config_word(aerovm_pci_device_t *dev, int off, uint16_t v) { if (dev && !dev->frozen && off >= 0 && off + 2 <= 4096) pci_wr16(dev->config + off, v); }
void aerovm_pci_device_set_config_dword(aerovm_pci_device_t *dev, int off, uint32_t v) { if (dev && !dev->frozen && off >= 0 && off + 4 <= 4096) pci_wr32(dev->config + off, v); }
void aerovm_pci_device_set_capabilities_pointer(aerovm_pci_device_t *dev, uint8_t off) {
    if (!dev || dev->frozen) return;
    dev->config[PCI_CAP_PTR_REG] = off;
    pci_wr16(dev->config + PCI_STATUS_REG, (uint16_t)(pci_rd16(dev->config + PCI_STATUS_REG) | PCI_STATUS_CAP_LIST));
}
void aerovm_pci_device_set_intx(aerovm_pci_device_t *dev, bool asserted) {
    if (!dev) return;
    dev->intx_asserted = asserted;
    if (dev->bus) aerovm_pci_bus_update_intx(dev->bus);
}
bool aerovm_pci_device_intx_asserted(const aerovm_pci_device_t *dev) { return dev && dev->intx_asserted; }
uint16_t aerovm_pci_device_command(const aerovm_pci_device_t *dev) { return dev ? pci_rd16(dev->config + PCI_COMMAND_REG) : 0; }
uint64_t aerovm_pci_device_bar_address(const aerovm_pci_device_t *dev, int bar) {
    if (!dev || bar < 0 || bar >= 6 || dev->bar_sizes[bar] == 0U) return UINT64_MAX;
    uint32_t raw = pci_rd32(dev->config + PCI_BAR0_REG + bar * 4);
    return dev->bar_is_io[bar] ? (raw & 0xFFFFFFFCU) : (raw & 0xFFFFFFF0U);
}
uint32_t aerovm_pci_device_bar_size(const aerovm_pci_device_t *dev, int bar) { return (dev && bar >= 0 && bar < 6) ? dev->bar_sizes[bar] : 0U; }
bool aerovm_pci_device_bar_is_io(const aerovm_pci_device_t *dev, int bar) { return dev && bar >= 0 && bar < 6 && dev->bar_is_io[bar]; }
static int pci_read_config_byte(const aerovm_pci_device_t *d, int off) {
    int b = d->config[off];
    if (off == PCI_STATUS_REG && d->intx_asserted) b |= PCI_STATUS_INTERRUPT;
    return b & 0xFF;
}
static uint64_t pci_read_config(aerovm_pci_device_t *d, int off, uint32_t width) {
    uint64_t v = 0;
    for (uint32_t i = 0; i < width; ++i) {
        int o = off + (int)i;
        int b = (o >= 0 && o < 4096) ? pci_read_config_byte(d, o) : 0xFF;
        v |= (uint64_t)b << (i * 8U);
    }
    return v;
}
static void pci_write_config(aerovm_pci_device_t *d, int off, uint32_t width, uint64_t value) {
    uint16_t old_cmd = pci_rd16(d->config + PCI_COMMAND_REG);
    for (uint32_t i = 0; i < width; ++i) {
        int o = off + (int)i;
        if (o < 0 || o >= 4096) continue;
        uint8_t m = d->wmask[o];
        if (m == 0) continue;
        uint8_t nv = (uint8_t)((value >> (i * 8U)) & 0xFFU);
        d->config[o] = (uint8_t)((d->config[o] & ~m) | (nv & m));
    }
    uint16_t new_cmd = pci_rd16(d->config + PCI_COMMAND_REG);
    if (d->ops && d->ops->config_changed) d->ops->config_changed(d->ctx, off, width);
    if (((old_cmd ^ new_cmd) & AEROVM_PCI_CMD_INTX_DISABLE) != 0U && d->bus) aerovm_pci_bus_update_intx(d->bus);
}
static int pci_find_decoding_bar(aerovm_pci_device_t *d, uint64_t addr, uint32_t width) {
    if ((pci_rd16(d->config + PCI_COMMAND_REG) & AEROVM_PCI_CMD_MEM_SPACE) == 0U) return -1;
    for (int i = 0; i < 6; ++i) {
        if (d->bar_sizes[i] == 0U || d->bar_is_io[i]) continue;
        uint64_t base = pci_rd32(d->config + PCI_BAR0_REG + i * 4) & 0xFFFFFFF0U;
        if (base == 0ULL) continue;
        if (addr >= base && addr - base + width <= d->bar_sizes[i]) return i;
    }
    return -1;
}
static int pci_find_decoding_io_bar(aerovm_pci_device_t *d, uint64_t port, uint32_t width) {
    if ((pci_rd16(d->config + PCI_COMMAND_REG) & AEROVM_PCI_CMD_IO_SPACE) == 0U) return -1;
    for (int i = 0; i < 6; ++i) {
        if (d->bar_sizes[i] == 0U || !d->bar_is_io[i]) continue;
        uint64_t base = pci_rd32(d->config + PCI_BAR0_REG + i * 4) & 0xFFFFFFFCU;
        if (base == 0ULL) continue;
        if (port >= base && port - base + width <= d->bar_sizes[i]) return i;
    }
    return -1;
}
static bool pci_intx_output_active(const aerovm_pci_device_t *d) {
    return d->intx_asserted && (pci_rd16(d->config + PCI_COMMAND_REG) & AEROVM_PCI_CMD_INTX_DISABLE) == 0U;
}
int aerovm_pci_bus_intx_irq_for(int slot, int pin) {
    return AEROVM_PCI_INTX_IRQ_BASE + ((slot + pin - 1) & 3);
}
void aerovm_pci_bus_update_intx(aerovm_pci_bus_t *bus) {
    if (!bus) return;
    bool levels[4] = { false, false, false, false };
    for (int s = 0; s < AEROVM_PCI_MAX_SLOTS; ++s) {
        aerovm_pci_device_t *d = bus->slots[s];
        if (!d) continue;
        int pin = d->config[PCI_INT_PIN_REG];
        if (pin < 1 || pin > 4) continue;
        if (pci_intx_output_active(d)) levels[(s + pin - 1) & 3] = true;
    }
    for (int i = 0; i < 4; ++i) {
        bus->intx_lines[i] = levels[i];
        if (bus->plic) aerovm_plic_set_irq_level(bus->plic, AEROVM_PCI_INTX_IRQ_BASE + i, levels[i]);
    }
}
bool aerovm_pci_bus_is_intx_line_high(const aerovm_pci_bus_t *bus, int irq) {
    if (!bus || irq < AEROVM_PCI_INTX_IRQ_BASE || irq >= AEROVM_PCI_INTX_IRQ_BASE + 4) return false;
    return bus->intx_lines[irq - AEROVM_PCI_INTX_IRQ_BASE];
}
bool aerovm_pci_bus_attach(aerovm_pci_bus_t *bus, int slot, aerovm_pci_device_t *dev) {
    if (!bus || !dev || slot < 0 || slot >= AEROVM_PCI_MAX_SLOTS || bus->slots[slot] != NULL) return false;
    pci_freeze(dev);
    bus->slots[slot] = dev; dev->slot = slot; dev->bus = bus;
    aerovm_pci_bus_update_intx(bus);
    return true;
}
aerovm_pci_device_t *aerovm_pci_bus_detach(aerovm_pci_bus_t *bus, int slot) {
    if (!bus || slot <= 0 || slot >= AEROVM_PCI_MAX_SLOTS) return NULL;
    aerovm_pci_device_t *d = bus->slots[slot];
    if (d) {
        pci_wr16(d->config + PCI_COMMAND_REG, 0);
        if (d->ops && d->ops->config_changed) d->ops->config_changed(d->ctx, PCI_COMMAND_REG, 2U);
        d->bus = NULL; d->slot = -1; bus->slots[slot] = NULL; aerovm_pci_bus_update_intx(bus);
    }
    return d;
}
aerovm_pci_device_t *aerovm_pci_bus_get_device(aerovm_pci_bus_t *bus, int slot) {
    return (bus && slot >= 0 && slot < AEROVM_PCI_MAX_SLOTS) ? bus->slots[slot] : NULL;
}
bool aerovm_pci_bus_add_legacy_io(aerovm_pci_bus_t *bus, const aerovm_legacy_io_ops_t *ops) {
    if (!bus || !ops || ops->size <= 0 || ops->base_port < 0 || ops->base_port + ops->size > 0x10000) return false;
    pci_legacy_entry_t *e = (pci_legacy_entry_t *)calloc(1, sizeof(*e));
    if (!e) return false;
    e->ops = *ops; e->next = bus->legacy; bus->legacy = e; return true;
}
static aerovm_pci_device_t *pci_lookup_ecam(aerovm_pci_bus_t *bus, uint64_t off) {
    int pbus = (int)((off >> 20) & 0xFFU), dev = (int)((off >> 15) & 0x1FU), fn = (int)((off >> 12) & 7U);
    if (pbus != 0 || fn != 0 || dev < 0 || dev >= AEROVM_PCI_MAX_SLOTS) return NULL;
    return bus->slots[dev];
}
static uint64_t pci_ecam_read(void *ctx, uint64_t off, uint32_t width) {
    aerovm_pci_bus_t *bus = (aerovm_pci_bus_t *)ctx;
    bus->ecam_accesses++;
    aerovm_pci_device_t *d = pci_lookup_ecam(bus, off);
    if (!d) return pci_all_ones(width);
    int reg = (int)(off & 0xFFFULL);
    if (reg + (int)width > 4096) return pci_all_ones(width);
    return pci_read_config(d, reg, width);
}
static void pci_ecam_write(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    aerovm_pci_bus_t *bus = (aerovm_pci_bus_t *)ctx;
    bus->ecam_accesses++;
    aerovm_pci_device_t *d = pci_lookup_ecam(bus, off);
    if (!d) return;
    int reg = (int)(off & 0xFFFULL);
    if (reg + (int)width > 4096) return;
    pci_write_config(d, reg, width, value);
}
static uint64_t pci_mmio_read_addr(aerovm_pci_bus_t *bus, uint64_t addr, uint32_t width) {
    aerovm_pci_device_t *d = NULL; int bar = -1;
    for (int s = 0; s < AEROVM_PCI_MAX_SLOTS && bar < 0; ++s) {
        aerovm_pci_device_t *cand = bus->slots[s];
        if (cand) { bar = pci_find_decoding_bar(cand, addr, width); if (bar >= 0) d = cand; }
    }
    if (!d) { bus->undecoded_mmio++; return pci_all_ones(width); }
    uint64_t base = aerovm_pci_device_bar_address(d, bar);
    if (base == UINT64_MAX || addr < base || addr - base + width > d->bar_sizes[bar]) return pci_all_ones(width);
    uint64_t v = (d->ops && d->ops->read_bar) ? d->ops->read_bar(d->ctx, bar, addr - base, width) : pci_all_ones(width);
    return v & pci_all_ones(width);
}
static void pci_mmio_write_addr(aerovm_pci_bus_t *bus, uint64_t addr, uint32_t width, uint64_t value) {
    aerovm_pci_device_t *d = NULL; int bar = -1;
    for (int s = 0; s < AEROVM_PCI_MAX_SLOTS && bar < 0; ++s) {
        aerovm_pci_device_t *cand = bus->slots[s];
        if (cand) { bar = pci_find_decoding_bar(cand, addr, width); if (bar >= 0) d = cand; }
    }
    if (!d) { bus->undecoded_mmio++; return; }
    uint64_t base = aerovm_pci_device_bar_address(d, bar);
    if (base == UINT64_MAX || addr < base || addr - base + width > d->bar_sizes[bar]) return;
    if (d->ops && d->ops->write_bar) d->ops->write_bar(d->ctx, bar, addr - base, width, value & pci_all_ones(width));
}
static uint64_t pci_io_read_port(aerovm_pci_bus_t *bus, uint64_t port, uint32_t width) {
    aerovm_pci_device_t *d = NULL; int bar = -1;
    for (int s = 0; s < AEROVM_PCI_MAX_SLOTS && bar < 0; ++s) {
        aerovm_pci_device_t *cand = bus->slots[s];
        if (cand) { bar = pci_find_decoding_io_bar(cand, port, width); if (bar >= 0) d = cand; }
    }
    if (d) {
        uint64_t base = aerovm_pci_device_bar_address(d, bar);
        if (base == UINT64_MAX || port < base || port - base + width > d->bar_sizes[bar]) return pci_all_ones(width);
        uint64_t v = (d->ops && d->ops->read_bar) ? d->ops->read_bar(d->ctx, bar, port - base, width) : pci_all_ones(width);
        return v & pci_all_ones(width);
    }
    for (pci_legacy_entry_t *e = bus->legacy; e; e = e->next) {
        if ((int)port >= e->ops.base_port && (int)port - e->ops.base_port + (int)width <= e->ops.size) {
            if (e->ops.read) return e->ops.read(e->ops.user, (int)port - e->ops.base_port, width) & pci_all_ones(width);
            return pci_all_ones(width);
        }
    }
    return pci_all_ones(width);
}
static void pci_io_write_port(aerovm_pci_bus_t *bus, uint64_t port, uint32_t width, uint64_t value) {
    aerovm_pci_device_t *d = NULL; int bar = -1;
    for (int s = 0; s < AEROVM_PCI_MAX_SLOTS && bar < 0; ++s) {
        aerovm_pci_device_t *cand = bus->slots[s];
        if (cand) { bar = pci_find_decoding_io_bar(cand, port, width); if (bar >= 0) d = cand; }
    }
    if (d) {
        uint64_t base = aerovm_pci_device_bar_address(d, bar);
        if (base == UINT64_MAX || port < base || port - base + width > d->bar_sizes[bar]) return;
        if (d->ops && d->ops->write_bar) d->ops->write_bar(d->ctx, bar, port - base, width, value & pci_all_ones(width));
        return;
    }
    for (pci_legacy_entry_t *e = bus->legacy; e; e = e->next) {
        if ((int)port >= e->ops.base_port && (int)port - e->ops.base_port + (int)width <= e->ops.size) {
            if (e->ops.write) e->ops.write(e->ops.user, (int)port - e->ops.base_port, width, value & pci_all_ones(width));
            return;
        }
    }
}
static uint64_t pci_ecam_dev_read(void *base, uint64_t off, uint32_t width) {
    aerovm_pci_bus_t *bus = (aerovm_pci_bus_t *)((uint8_t *)base - offsetof(aerovm_pci_bus_t, ecam_dev));
    return pci_ecam_read(bus, off, width);
}
static void pci_ecam_dev_write(void *base, uint64_t off, uint32_t width, uint64_t value) {
    aerovm_pci_bus_t *bus = (aerovm_pci_bus_t *)((uint8_t *)base - offsetof(aerovm_pci_bus_t, ecam_dev));
    pci_ecam_write(bus, off, width, value);
}
static uint64_t pci_mmio_dev_read(void *base, uint64_t off, uint32_t width) {
    aerovm_pci_bus_t *bus = (aerovm_pci_bus_t *)((uint8_t *)base - offsetof(aerovm_pci_bus_t, mmio_dev));
    return pci_mmio_read_addr(bus, AEROVM_PCI_MMIO_BASE_ADDR + off, width);
}
static void pci_mmio_dev_write(void *base, uint64_t off, uint32_t width, uint64_t value) {
    aerovm_pci_bus_t *bus = (aerovm_pci_bus_t *)((uint8_t *)base - offsetof(aerovm_pci_bus_t, mmio_dev));
    pci_mmio_write_addr(bus, AEROVM_PCI_MMIO_BASE_ADDR + off, width, value);
}
static uint64_t pci_io_dev_read(void *base, uint64_t off, uint32_t width) {
    aerovm_pci_bus_t *bus = (aerovm_pci_bus_t *)((uint8_t *)base - offsetof(aerovm_pci_bus_t, io_dev));
    return pci_io_read_port(bus, off, width);
}
static void pci_io_dev_write(void *base, uint64_t off, uint32_t width, uint64_t value) {
    aerovm_pci_bus_t *bus = (aerovm_pci_bus_t *)((uint8_t *)base - offsetof(aerovm_pci_bus_t, io_dev));
    pci_io_write_port(bus, off, width, value);
}
static void pci_ecam_dev_reset(void *base) {
    aerovm_pci_bus_t *bus = (aerovm_pci_bus_t *)((uint8_t *)base - offsetof(aerovm_pci_bus_t, ecam_dev));
    for (int s = 0; s < AEROVM_PCI_MAX_SLOTS; ++s) {
        aerovm_pci_device_t *d = bus->slots[s];
        if (!d) continue;
        if (d->frozen) memcpy(d->config, d->reset_image, sizeof(d->config));
        else {
            pci_wr16(d->config + PCI_COMMAND_REG, 0);
            memset(d->config + PCI_BAR0_REG, 0, 6 * 4);
            for (int b = 0; b < 6; ++b) if (d->bar_is_io[b]) pci_wr32(d->config + PCI_BAR0_REG + b * 4, 1U);
            d->config[PCI_INT_LINE_REG] = 0;
        }
        d->intx_asserted = false;
        if (d->ops && d->ops->reset) d->ops->reset(d->ctx);
        if (d->ops && d->ops->config_changed) d->ops->config_changed(d->ctx, 0, 64U);
    }
    aerovm_pci_bus_update_intx(bus);
}
static void pci_noop_reset(void *p) { (void)p; }
static const aerovm_device_ops_t k_pci_ecam_ops = { .read = pci_ecam_dev_read, .write = pci_ecam_dev_write, .reset = pci_ecam_dev_reset, .tick = NULL };
static const aerovm_device_ops_t k_pci_mmio_ops = { .read = pci_mmio_dev_read, .write = pci_mmio_dev_write, .reset = pci_noop_reset, .tick = NULL };
static const aerovm_device_ops_t k_pci_io_ops = { .read = pci_io_dev_read, .write = pci_io_dev_write, .reset = pci_noop_reset, .tick = NULL };
aerovm_pci_bus_t *aerovm_pci_bus_create(aerovm_machine_t *machine, aerovm_plic_t *plic) {
    aerovm_pci_bus_t *bus = (aerovm_pci_bus_t *)calloc(1, sizeof(*bus));
    if (!bus) return NULL;
    bus->machine = machine; bus->plic = plic;
    bus->ecam_dev.ops = &k_pci_ecam_ops; bus->ecam_dev.ctx = &bus->ecam_dev;
    bus->ecam_dev.base = AEROVM_PCI_ECAM_BASE_ADDR; bus->ecam_dev.size = AEROVM_PCI_ECAM_SIZE;
    bus->ecam_dev.name = "pci-ecam";
    bus->mmio_dev.ops = &k_pci_mmio_ops; bus->mmio_dev.ctx = &bus->mmio_dev;
    bus->mmio_dev.base = AEROVM_PCI_MMIO_BASE_ADDR; bus->mmio_dev.size = AEROVM_PCI_MMIO_SIZE;
    bus->mmio_dev.name = "pci-mmio-window";
    bus->io_dev.ops = &k_pci_io_ops; bus->io_dev.ctx = &bus->io_dev;
    bus->io_dev.base = AEROVM_PCI_PIO_BASE_ADDR; bus->io_dev.size = AEROVM_PCI_PIO_SIZE;
    bus->io_dev.name = "pci-io-window";
    static const aerovm_pci_device_ops_t host_ops = { 0 };
    aerovm_pci_device_t *host = aerovm_pci_device_create(0x1B36, 0x0008, 0x00, 0x060000, 0x1AF4, 0x1100, 0, &host_ops, NULL);
    if (host) aerovm_pci_bus_attach(bus, 0, host);
    return bus;
}
void aerovm_pci_bus_destroy(aerovm_pci_bus_t *bus) {
    if (!bus) return;
    pci_legacy_entry_t *e = bus->legacy;
    while (e) { pci_legacy_entry_t *n = e->next; free(e); e = n; }
    aerovm_pci_device_t *host = bus->slots[0];
    free(host);
    free(bus);
}
aerovm_machine_t *aerovm_pci_bus_machine(const aerovm_pci_bus_t *bus) { return bus ? bus->machine : NULL; }
aerovm_device_t *aerovm_pci_bus_ecam_device(aerovm_pci_bus_t *bus) { return bus ? &bus->ecam_dev : NULL; }
aerovm_device_t *aerovm_pci_bus_mmio_device(aerovm_pci_bus_t *bus) { return bus ? &bus->mmio_dev : NULL; }
aerovm_device_t *aerovm_pci_bus_io_device(aerovm_pci_bus_t *bus) { return bus ? &bus->io_dev : NULL; }
uint64_t aerovm_pci_bus_ecam_accesses(const aerovm_pci_bus_t *bus) { return bus ? bus->ecam_accesses : 0; }
uint64_t aerovm_pci_bus_undecoded_mmio_accesses(const aerovm_pci_bus_t *bus) { return bus ? bus->undecoded_mmio : 0; }
