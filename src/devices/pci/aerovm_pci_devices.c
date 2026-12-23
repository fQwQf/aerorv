/* Pure-C modern VirtIO-PCI block and Bochs VBE/VGA PCI display devices. */
#include "aerovm_platform_internal.h"
#include <stdlib.h>
#include <string.h>

/* ---------------- VirtIO 1.0 modern PCI block (1af4:1042) ---------------- */
#define VPBLK_BAR 4U
#define VPBLK_BAR_SIZE 0x4000U
#define VPBLK_COMMON_OFF 0x0000U
#define VPBLK_NOTIFY_OFF 0x1000U
#define VPBLK_ISR_OFF 0x2000U
#define VPBLK_DEV_CFG_OFF 0x3000U
#define VPBLK_COMMON_DFSEL 0x00U
#define VPBLK_COMMON_DF 0x04U
#define VPBLK_COMMON_GFSEL 0x08U
#define VPBLK_COMMON_GF 0x0CU
#define VPBLK_COMMON_MSIX 0x10U
#define VPBLK_COMMON_NUMQ 0x12U
#define VPBLK_COMMON_STATUS 0x14U
#define VPBLK_COMMON_CFGGEN 0x15U
#define VPBLK_COMMON_QSEL 0x16U
#define VPBLK_COMMON_QSIZE 0x18U
#define VPBLK_COMMON_QMSIX 0x1AU
#define VPBLK_COMMON_QENABLE 0x1CU
#define VPBLK_COMMON_QNOFF 0x1EU
#define VPBLK_COMMON_QDESC 0x20U
#define VPBLK_COMMON_QDRIVER 0x28U
#define VPBLK_COMMON_QDEVICE 0x30U
#define VPBLK_COMMON_IMAGE_SIZE 0x38U
#define VPBLK_QUEUE_NUM_MAX 128U
#define VPBLK_VIRTIO_MSI_NO_VECTOR 0xFFFFU
struct aerovm_virtio_pci_block {
    aerovm_pci_device_t *pci;
    aerovm_virtio_block_t *core;
    aerovm_pci_bus_t *bus;
    int slot;
};
static void pci_block_irq_sink(void *user, bool high) {
    aerovm_virtio_pci_block_t *b = (aerovm_virtio_pci_block_t *)user;
    aerovm_pci_device_set_intx(b->pci, high);
}
static void vpblk_wr16(uint8_t *p, uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static void vpblk_wr32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
static void vpblk_wr64(uint8_t *p, uint64_t v) { vpblk_wr32(p, (uint32_t)v); vpblk_wr32(p + 4, (uint32_t)(v >> 32)); }
static uint16_t vpblk_rd16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t vpblk_rd32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }
static void vpblk_build_common(aerovm_virtio_pci_block_t *b, uint8_t img[VPBLK_COMMON_IMAGE_SIZE]) {
    aerovm_virtio_block_t *c = b->core;
    memset(img, 0, VPBLK_COMMON_IMAGE_SIZE);
    vpblk_wr32(img + VPBLK_COMMON_DFSEL, (uint32_t)aerovm_virtio_block_read_reg(c, 0x14, 4));
    vpblk_wr32(img + VPBLK_COMMON_DF, (uint32_t)aerovm_virtio_block_read_reg(c, 0x10, 4));
    uint32_t gfsel = (uint32_t)aerovm_virtio_block_read_reg(c, 0x24, 4);
    vpblk_wr32(img + VPBLK_COMMON_GFSEL, gfsel);
    vpblk_wr32(img + VPBLK_COMMON_GF, (uint32_t)aerovm_virtio_block_read_reg(c, 0x20, 4));
    vpblk_wr16(img + VPBLK_COMMON_MSIX, VPBLK_VIRTIO_MSI_NO_VECTOR);
    vpblk_wr16(img + VPBLK_COMMON_NUMQ, 1U);
    img[VPBLK_COMMON_STATUS] = (uint8_t)aerovm_virtio_block_read_reg(c, 0x70, 4);
    img[VPBLK_COMMON_CFGGEN] = (uint8_t)aerovm_virtio_block_read_reg(c, 0xFC, 4);
    uint32_t qsel = (uint32_t)aerovm_virtio_block_read_reg(c, 0x30, 4);
    vpblk_wr16(img + VPBLK_COMMON_QSEL, (uint16_t)qsel);
    bool q0 = qsel == 0U;
    vpblk_wr16(img + VPBLK_COMMON_QSIZE, q0 ? (uint16_t)aerovm_virtio_block_read_reg(c, 0x38, 4) : 0U);
    vpblk_wr16(img + VPBLK_COMMON_QMSIX, VPBLK_VIRTIO_MSI_NO_VECTOR);
    vpblk_wr16(img + VPBLK_COMMON_QENABLE, (q0 && aerovm_virtio_block_read_reg(c, 0x44, 4) != 0U) ? 1U : 0U);
    vpblk_wr16(img + VPBLK_COMMON_QNOFF, 0U);
    uint64_t desc = q0 ? ((uint32_t)aerovm_virtio_block_read_reg(c, 0x80, 4) | ((uint64_t)(uint32_t)aerovm_virtio_block_read_reg(c, 0x84, 4) << 32)) : 0U;
    uint64_t drv = q0 ? ((uint32_t)aerovm_virtio_block_read_reg(c, 0x90, 4) | ((uint64_t)(uint32_t)aerovm_virtio_block_read_reg(c, 0x94, 4) << 32)) : 0U;
    uint64_t dev = q0 ? ((uint32_t)aerovm_virtio_block_read_reg(c, 0xA0, 4) | ((uint64_t)(uint32_t)aerovm_virtio_block_read_reg(c, 0xA4, 4) << 32)) : 0U;
    vpblk_wr64(img + VPBLK_COMMON_QDESC, desc);
    vpblk_wr64(img + VPBLK_COMMON_QDRIVER, drv);
    vpblk_wr64(img + VPBLK_COMMON_QDEVICE, dev);
}
static uint64_t vpblk_read_bar(void *ctx, int bar, uint64_t off, uint32_t width) {
    aerovm_virtio_pci_block_t *b = (aerovm_virtio_pci_block_t *)ctx;
    if (bar != (int)VPBLK_BAR) return width >= 8U ? UINT64_MAX : ((1ULL << (width * 8U)) - 1ULL);
    aerovm_virtio_block_t *c = b->core;
    if (off + width <= VPBLK_COMMON_OFF + 0x100U) {
        uint8_t img[VPBLK_COMMON_IMAGE_SIZE];
        vpblk_build_common(b, img);
        uint64_t v = 0;
        uint32_t rel = (uint32_t)(off - VPBLK_COMMON_OFF);
        for (uint32_t i = 0; i < width; ++i) {
            uint8_t byte = (rel + i < VPBLK_COMMON_IMAGE_SIZE) ? img[rel + i] : 0U;
            v |= (uint64_t)byte << (i * 8U);
        }
        return v;
    }
    if (off >= VPBLK_NOTIFY_OFF && off + width <= VPBLK_NOTIFY_OFF + 0x1000U) return 0U;
    if (off >= VPBLK_ISR_OFF && off + width <= VPBLK_ISR_OFF + 0x100U) {
        if (off != VPBLK_ISR_OFF) return 0U;
        uint32_t isr = (uint32_t)aerovm_virtio_block_read_reg(c, 0x60, 4) & 0xFFU;
        if (isr != 0U) aerovm_virtio_block_write_reg(c, 0x64, 4, isr);
        return isr;
    }
    if (off >= VPBLK_DEV_CFG_OFF && off + width <= VPBLK_DEV_CFG_OFF + 0x100U) {
        uint64_t cfg_off = 0x100ULL + (off - VPBLK_DEV_CFG_OFF);
        uint64_t v = 0;
        for (uint32_t i = 0; i < width; ++i)
            v |= (aerovm_virtio_block_read_reg(c, cfg_off + i, 1) & 0xFFULL) << (i * 8U);
        return v;
    }
    return 0U;
}
static void vpblk_write_common(aerovm_virtio_pci_block_t *b, uint32_t rel, uint32_t width, uint64_t value) {
    aerovm_virtio_block_t *c = b->core;
    uint8_t img[VPBLK_COMMON_IMAGE_SIZE];
    /* apply only if write overlaps a known field; build current image and merge bytes */
    vpblk_build_common(b, img);
    for (uint32_t i = 0; i < width; ++i) {
        uint32_t pos = rel + i;
        if (pos < VPBLK_COMMON_IMAGE_SIZE) img[pos] = (uint8_t)((value >> (i * 8U)) & 0xFFU);
    }
    static const struct { uint32_t off; uint32_t len; } fields[] = {
        {0x00,4},{0x04,4},{0x08,4},{0x0C,4},{0x10,2},{0x12,2},{0x14,1},{0x15,1},
        {0x16,2},{0x18,2},{0x1A,2},{0x1C,2},{0x1E,2},{0x20,8},{0x28,8},{0x30,8}
    };
    for (size_t fi = 0; fi < sizeof(fields) / sizeof(fields[0]); ++fi) {
        uint32_t fo = fields[fi].off, fl = fields[fi].len;
        if (rel >= fo + fl || rel + width <= fo) continue;
        switch (fo) {
        case VPBLK_COMMON_DFSEL: aerovm_virtio_block_write_reg(c, 0x14, 4, vpblk_rd32(img + fo)); break;
        case VPBLK_COMMON_GFSEL: aerovm_virtio_block_write_reg(c, 0x24, 4, vpblk_rd32(img + fo)); break;
        case VPBLK_COMMON_GF: aerovm_virtio_block_write_reg(c, 0x20, 4, vpblk_rd32(img + fo)); break;
        case VPBLK_COMMON_STATUS: {
            uint32_t st = img[VPBLK_COMMON_STATUS];
            aerovm_virtio_block_write_reg(c, 0x70, 4, st);
            if (st == 0U) {
                aerovm_virtio_block_write_reg(c, 0x30, 4, 0);
                aerovm_virtio_block_write_reg(c, 0x38, 4, VPBLK_QUEUE_NUM_MAX);
            }
            break;
        }
        case VPBLK_COMMON_QSEL: aerovm_virtio_block_write_reg(c, 0x30, 4, vpblk_rd16(img + fo)); break;
        case VPBLK_COMMON_QSIZE: {
            uint32_t sz = vpblk_rd16(img + fo);
            if (sz > 0 && sz <= VPBLK_QUEUE_NUM_MAX) aerovm_virtio_block_write_reg(c, 0x38, 4, sz);
            break;
        }
        case VPBLK_COMMON_QENABLE: aerovm_virtio_block_write_reg(c, 0x44, 4, vpblk_rd16(img + fo) & 1U); break;
        case VPBLK_COMMON_QDESC:
            aerovm_virtio_block_write_reg(c, 0x80, 4, vpblk_rd32(img + fo));
            aerovm_virtio_block_write_reg(c, 0x84, 4, vpblk_rd32(img + fo + 4));
            break;
        case VPBLK_COMMON_QDRIVER:
            aerovm_virtio_block_write_reg(c, 0x90, 4, vpblk_rd32(img + fo));
            aerovm_virtio_block_write_reg(c, 0x94, 4, vpblk_rd32(img + fo + 4));
            break;
        case VPBLK_COMMON_QDEVICE:
            aerovm_virtio_block_write_reg(c, 0xA0, 4, vpblk_rd32(img + fo));
            aerovm_virtio_block_write_reg(c, 0xA4, 4, vpblk_rd32(img + fo + 4));
            break;
        default: break;
        }
    }
}
static void vpblk_write_bar(void *ctx, int bar, uint64_t off, uint32_t width, uint64_t value) {
    aerovm_virtio_pci_block_t *b = (aerovm_virtio_pci_block_t *)ctx;
    if (bar != (int)VPBLK_BAR) return;
    if (off + width <= VPBLK_COMMON_OFF + 0x100U) {
        vpblk_write_common(b, (uint32_t)(off - VPBLK_COMMON_OFF), width, value);
    } else if (off >= VPBLK_NOTIFY_OFF && off + width <= VPBLK_NOTIFY_OFF + 0x1000U) {
        if (off == VPBLK_NOTIFY_OFF && width >= 2U) {
            uint32_t queue_index = (uint32_t)(value & 0xFFFFULL);
            aerovm_virtio_block_write_reg(b->core, 0x50, 4, queue_index);
        }
    }
}
static void vpblk_reset(void *ctx) {
    aerovm_virtio_pci_block_t *b = (aerovm_virtio_pci_block_t *)ctx;
    aerovm_virtio_block_reset(b->core);
    aerovm_virtio_block_write_reg(b->core, 0x30, 4, 0);
    aerovm_virtio_block_write_reg(b->core, 0x38, 4, VPBLK_QUEUE_NUM_MAX);
}
static const aerovm_pci_device_ops_t k_vpblk_ops = { .read_bar = vpblk_read_bar, .write_bar = vpblk_write_bar, .reset = vpblk_reset };
aerovm_virtio_pci_block_t *aerovm_virtio_pci_block_create(aerovm_machine_t *machine, aerovm_pci_bus_t *bus,
                                                             int slot, aerovm_block_backend_t *backend) {
    if (!machine || !bus) return NULL;
    aerovm_virtio_pci_block_t *b = (aerovm_virtio_pci_block_t *)calloc(1, sizeof(*b));
    if (!b) return NULL;
    b->core = aerovm_virtio_block_create(machine, NULL, 0, 0ULL, 0, backend);
    if (!b->core) { free(b); return NULL; }
    aerovm_virtio_block_write_reg(b->core, 0x30, 4, 0);
    aerovm_virtio_block_write_reg(b->core, 0x38, 4, VPBLK_QUEUE_NUM_MAX);
    b->pci = aerovm_pci_device_create(0x1AF4, 0x1042, 0x01, 0x010000, 0x1AF4, 0x1100, 1, &k_vpblk_ops, b);
    if (!b->pci) { aerovm_virtio_block_destroy(b->core); free(b); return NULL; }
    aerovm_pci_device_define_memory_bar(b->pci, (int)VPBLK_BAR, VPBLK_BAR_SIZE);
    aerovm_pci_device_set_capabilities_pointer(b->pci, 0x40);
    /* cap 1: COMMON_CFG at 0x40 */
    aerovm_pci_device_set_config_byte(b->pci, 0x40, 0x09);
    aerovm_pci_device_set_config_byte(b->pci, 0x41, 0x50);
    aerovm_pci_device_set_config_byte(b->pci, 0x42, 16);
    aerovm_pci_device_set_config_byte(b->pci, 0x43, 1);
    aerovm_pci_device_set_config_byte(b->pci, 0x44, VPBLK_BAR);
    aerovm_pci_device_set_config_dword(b->pci, 0x48, VPBLK_COMMON_OFF);
    aerovm_pci_device_set_config_dword(b->pci, 0x4C, 0x100);
    /* cap 2: NOTIFY_CFG at 0x50 */
    aerovm_pci_device_set_config_byte(b->pci, 0x50, 0x09);
    aerovm_pci_device_set_config_byte(b->pci, 0x51, 0x64);
    aerovm_pci_device_set_config_byte(b->pci, 0x52, 20);
    aerovm_pci_device_set_config_byte(b->pci, 0x53, 2);
    aerovm_pci_device_set_config_byte(b->pci, 0x54, VPBLK_BAR);
    aerovm_pci_device_set_config_dword(b->pci, 0x58, VPBLK_NOTIFY_OFF);
    aerovm_pci_device_set_config_dword(b->pci, 0x5C, 0x1000);
    aerovm_pci_device_set_config_dword(b->pci, 0x60, 4);
    /* cap 3: ISR_CFG at 0x64 */
    aerovm_pci_device_set_config_byte(b->pci, 0x64, 0x09);
    aerovm_pci_device_set_config_byte(b->pci, 0x65, 0x74);
    aerovm_pci_device_set_config_byte(b->pci, 0x66, 16);
    aerovm_pci_device_set_config_byte(b->pci, 0x67, 3);
    aerovm_pci_device_set_config_byte(b->pci, 0x68, VPBLK_BAR);
    aerovm_pci_device_set_config_dword(b->pci, 0x6C, VPBLK_ISR_OFF);
    aerovm_pci_device_set_config_dword(b->pci, 0x70, 0x100);
    /* cap 4: DEVICE_CFG at 0x74 */
    aerovm_pci_device_set_config_byte(b->pci, 0x74, 0x09);
    aerovm_pci_device_set_config_byte(b->pci, 0x75, 0);
    aerovm_pci_device_set_config_byte(b->pci, 0x76, 16);
    aerovm_pci_device_set_config_byte(b->pci, 0x77, 4);
    aerovm_pci_device_set_config_byte(b->pci, 0x78, VPBLK_BAR);
    aerovm_pci_device_set_config_dword(b->pci, 0x7C, VPBLK_DEV_CFG_OFF);
    aerovm_pci_device_set_config_dword(b->pci, 0x80, 0x100);
    aerovm_virtio_block_set_interrupt_sink(b->core, pci_block_irq_sink, b);
    if (!aerovm_pci_bus_attach(bus, slot, b->pci)) {
        aerovm_pci_device_destroy(b->pci); aerovm_virtio_block_destroy(b->core); free(b); return NULL;
    }
    b->bus = bus; b->slot = slot;
    return b;
}
void aerovm_virtio_pci_block_destroy(aerovm_virtio_pci_block_t *dev) {
    if (!dev) return;
    if (dev->bus) aerovm_pci_bus_detach(dev->bus, dev->slot);
    aerovm_pci_device_destroy(dev->pci);
    aerovm_virtio_block_destroy(dev->core);
    free(dev);
}
aerovm_pci_device_t *aerovm_virtio_pci_block_pci_device(aerovm_virtio_pci_block_t *dev) { return dev ? dev->pci : NULL; }
aerovm_virtio_block_t *aerovm_virtio_pci_block_core(aerovm_virtio_pci_block_t *dev) { return dev ? dev->core : NULL; }

/* ---------------- Bochs VGA/VBE PCI display (1234:1111) ---------------- */
#define BOCHS_BAR_VRAM 0
#define BOCHS_BAR_MMIO 2
#define BOCHS_VRAM_SIZE 0x01000000U
#define BOCHS_MMIO_SIZE 0x1000U
#define BOCHS_VBE_ID5 0xB0C5
#define BOCHS_VBE_GETCAPS 0x0002
#define BOCHS_VBE_ENABLED 0x0001
#define BOCHS_VBE_NOCLEARMEM 0x0080
#define BOCHS_QEXT_ENDIAN_LITTLE 0x1E1E1E1EU
#define BOCHS_MAX_XRES 1920
#define BOCHS_MAX_YRES 1200
#define BOCHS_MIN_DIM 64
struct aerovm_bochs_display {
    aerovm_pci_device_t *pci;
    aerovm_pci_bus_t *bus;
    int slot;
    aerovm_framebuffer_t *fb;
    uint8_t edid[128];
    int preferred_w, preferred_h;
    int vbe_id, vbe_xres, vbe_yres, vbe_bpp, vbe_enable, vbe_bank;
    int virt_w, virt_h, x_off, y_off;
    bool unblanked;
    uint32_t qext_endian;
    int mode_set_count;
    bool os_mode_set;
    aerovm_bochs_mode_fn mode_fn;
    void *mode_user;
};
static int bochs_clamp(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }
static void bochs_build_edid(uint8_t out[128], int width, int height) {
    memset(out, 0, 128);
    out[0]=0x00; out[1]=0xFF; out[2]=0xFF; out[3]=0xFF; out[4]=0xFF; out[5]=0xFF; out[6]=0xFF; out[7]=0x00;
    out[8]=0x3C; out[9]=0x72; out[10]=0x01; out[11]=0; out[12]=1;
    out[16]=1; out[17]=34; out[18]=1; out[19]=4;
    out[20]=0xA5; out[21]=40; out[22]=30; out[23]=120; out[24]=0x06;
    out[25]=0xEE; out[26]=0x91; out[27]=0xA3; out[28]=0x54; out[29]=0x4C;
    out[30]=0x99; out[31]=0x26; out[32]=0x0F; out[33]=0x50; out[34]=0x54;
    out[35]=0x21; out[36]=0x08; out[37]=0x00;
    for (int i = 38; i < 54; ++i) out[i] = 0x01;
    int hblank = 160, vblank = 32;
    int pclk = (int)(((int64_t)(width + hblank) * (height + vblank) * 60) / 10000);
    if (pclk < 1) pclk = 1;
    out[54]=(uint8_t)pclk; out[55]=(uint8_t)(pclk>>8);
    out[56]=(uint8_t)width; out[57]=(uint8_t)hblank;
    out[58]=(uint8_t)(((width>>4)&0xF0) | ((hblank>>8)&0x0F));
    out[59]=(uint8_t)height; out[60]=(uint8_t)vblank;
    out[61]=(uint8_t)(((height>>4)&0xF0) | ((vblank>>8)&0x0F));
    out[62]=16; out[63]=32; out[64]=(3<<4)|6; out[65]=0;
    out[66]=(uint8_t)(400&0xFF); out[67]=(uint8_t)(300&0xFF);
    out[68]=(uint8_t)(((400>>4)&0xF0) | ((300>>8)&0x0F));
    out[69]=0; out[70]=0; out[71]=0x1E;
    out[75]=0xFC;
    const char *name = "AeroVM T4\n   ";
    memcpy(out + 77, name, 13);
    out[93]=0x10; out[111]=0x10; out[126]=0;
    unsigned sum = 0; for (int i = 0; i < 127; ++i) sum += out[i];
    out[127] = (uint8_t)((-sum) & 0xFF);
}
static void bochs_set_preferred(aerovm_bochs_display_t *b, int w, int h) {
    w = bochs_clamp(w, 640, BOCHS_MAX_XRES); h = bochs_clamp(h, 480, BOCHS_MAX_YRES);
    if ((int64_t)w * h * 4 > BOCHS_VRAM_SIZE) { w = 1024; h = 768; }
    b->preferred_w = w; b->preferred_h = h;
    bochs_build_edid(b->edid, w, h);
}
static int bochs_read_dispi(const aerovm_bochs_display_t *b, int idx) {
    bool getcaps = (b->vbe_enable & BOCHS_VBE_GETCAPS) != 0;
    switch (idx) {
    case 0: return b->vbe_id;
    case 1: return getcaps ? BOCHS_MAX_XRES : b->vbe_xres;
    case 2: return getcaps ? BOCHS_MAX_YRES : b->vbe_yres;
    case 3: return getcaps ? 32 : b->vbe_bpp;
    case 4: return b->vbe_enable;
    case 5: return b->vbe_bank;
    case 6: return b->virt_w;
    case 7: return b->virt_h;
    case 8: return b->x_off;
    case 9: return b->y_off;
    case 10: return (int)(BOCHS_VRAM_SIZE >> 16);
    default: return 0;
    }
}
static bool bochs_write_dispi(aerovm_bochs_display_t *b, int idx, int val) {
    switch (idx) {
    case 0: if (val >= 0xB0C0 && val <= BOCHS_VBE_ID5) b->vbe_id = val; return false;
    case 1: if (val >= BOCHS_MIN_DIM && val <= BOCHS_MAX_XRES) b->vbe_xres = val; return false;
    case 2: if (val >= BOCHS_MIN_DIM && val <= BOCHS_MAX_YRES) b->vbe_yres = val; return false;
    case 3: if (val==8||val==15||val==16||val==24||val==32) b->vbe_bpp = val; return false;
    case 4: {
        int prev = b->vbe_enable; b->vbe_enable = val & 0xFFFF;
        bool enabling = (val & BOCHS_VBE_ENABLED) != 0 && (val & BOCHS_VBE_GETCAPS) == 0;
        bool was_probe = (prev & BOCHS_VBE_GETCAPS) != 0 && (prev & BOCHS_VBE_ENABLED) != 0;
        if (enabling && !was_probe) {
            int bpp = b->vbe_bpp / 8; if (bpp < 1) bpp = 1;
            int64_t need = (int64_t)b->vbe_xres * b->vbe_yres * bpp;
            int64_t host_need = (int64_t)b->vbe_xres * b->vbe_yres * 4;
            if (b->vbe_xres >= BOCHS_MIN_DIM && b->vbe_xres <= BOCHS_MAX_XRES &&
                b->vbe_yres >= BOCHS_MIN_DIM && b->vbe_yres <= BOCHS_MAX_YRES &&
                need <= BOCHS_VRAM_SIZE && host_need <= BOCHS_VRAM_SIZE) {
                b->vbe_bank = 0; b->x_off = 0; b->y_off = 0;
                b->virt_w = b->vbe_xres; b->virt_h = b->vbe_yres;
                bool clear = (val & BOCHS_VBE_NOCLEARMEM) == 0;
                if (b->fb) aerovm_framebuffer_configure(b->fb, b->vbe_xres, b->vbe_yres, clear);
                b->mode_set_count++;
                return true;
            }
        }
        return false;
    }
    case 5: b->vbe_bank = bochs_clamp(val, 0, (int)(BOCHS_VRAM_SIZE >> 16) - 1); return false;
    case 6: {
        int bpp = b->vbe_bpp / 8;
        if (bpp < 1) bpp = 1;
        int limw = (int)(BOCHS_VRAM_SIZE / (uint32_t)(b->vbe_yres * bpp));
        int maxw = b->vbe_xres > limw ? b->vbe_xres : limw;
        b->virt_w = bochs_clamp(val, b->vbe_xres, maxw);
        b->x_off = bochs_clamp(b->x_off, 0, b->virt_w > b->vbe_xres ? b->virt_w - b->vbe_xres : 0);
        return false;
    }
    case 7: {
        int bpp = b->vbe_bpp / 8;
        if (bpp < 1) bpp = 1;
        int limh = (int)(BOCHS_VRAM_SIZE / (uint32_t)(b->virt_w * bpp));
        int maxh = b->vbe_yres > limh ? b->vbe_yres : limh;
        b->virt_h = bochs_clamp(val, b->vbe_yres, maxh);
        b->y_off = bochs_clamp(b->y_off, 0, b->virt_h > b->vbe_yres ? b->virt_h - b->vbe_yres : 0);
        return false;
    }
    case 8: b->x_off = bochs_clamp(val, 0, b->virt_w > b->vbe_xres ? b->virt_w - b->vbe_xres : 0); return false;
    case 9: b->y_off = bochs_clamp(val, 0, b->virt_h > b->vbe_yres ? b->virt_h - b->vbe_yres : 0); return false;
    default: return false;
    }
}
static uint64_t bochs_read_bar(void *ctx, int bar, uint64_t off, uint32_t width) {
    aerovm_bochs_display_t *b = (aerovm_bochs_display_t *)ctx;
    if (bar == BOCHS_BAR_VRAM) return b->fb ? aerovm_framebuffer_mmio_read(b->fb, off, width) : 0ULL;
    if (bar != BOCHS_BAR_MMIO || off + width > BOCHS_MMIO_SIZE) return width >= 8U ? UINT64_MAX : ((1ULL << (width * 8U)) - 1ULL);
    uint64_t v = 0;
    if (off < 128U) {
        for (uint32_t i = 0; i < width; ++i) {
            uint8_t byte = (off + i < 128U) ? b->edid[off + i] : 0U;
            v |= (uint64_t)byte << (i * 8U);
        }
        return v;
    }
    if (off >= 0x400U && off < 0x420U) return 0; /* VGA MMIO */
    if (off >= 0x500U && off < 0x520U) {
        for (uint32_t i = 0; i < width; ++i) {
            int rel = (int)(off + i) - 0x500;
            int rv = bochs_read_dispi(b, rel >> 1);
            v |= (uint64_t)((rv >> ((rel & 1) * 8)) & 0xFF) << (i * 8U);
        }
        return v;
    }
    if (off >= 0x600U && off < 0x608U) {
        for (uint32_t i = 0; i < width; ++i) {
            int p = (int)(off + i);
            int rv = p < 0x604 ? 8 : (int)b->qext_endian;
            v |= (uint64_t)((rv >> ((p & 3) * 8)) & 0xFF) << (i * 8U);
        }
        return v;
    }
    return 0;
}
static void bochs_sync_vram_alias(aerovm_bochs_display_t *b);
static void bochs_write_bar(void *ctx, int bar, uint64_t off, uint32_t width, uint64_t value) {
    aerovm_bochs_display_t *b = (aerovm_bochs_display_t *)ctx;
    if (bar == BOCHS_BAR_VRAM) { if (b->fb) aerovm_framebuffer_mmio_write(b->fb, off, width, value); return; }
    if (bar != BOCHS_BAR_MMIO || off + width > BOCHS_MMIO_SIZE) return;
    if (off == 0x400U) { b->unblanked = (value & 0x20) != 0; return; }
    if (off >= 0x500U && off < 0x520U) {
        int count = width >= 2U ? (int)(width / 2U) : 1;
        bool notify = false;
        for (int i = 0; i < count; ++i) {
            int rel = (int)(off + (uint64_t)i * 2U) - 0x500;
            int idx = rel >> 1;
            int val16 = (int)((value >> (i * 16)) & 0xFFFFU);
            if (bochs_write_dispi(b, idx, val16)) notify = true;
        }
        if (notify) bochs_sync_vram_alias(b);
        if (notify && b->mode_fn) b->mode_fn(b->mode_user, b->vbe_xres, b->vbe_yres, b->vbe_bpp);
        return;
    }
    if (off == 0x604U && width == 4U) b->qext_endian = (uint32_t)value;
}
static aerovm_machine_t *bochs_resolve_machine(const aerovm_bochs_display_t *b) {
    if (!b) return NULL;
    if (b->fb) {
        aerovm_machine_t *fm = aerovm_framebuffer_machine(b->fb);
        if (fm) return fm;
    }
    return b->bus ? aerovm_pci_bus_machine(b->bus) : NULL;
}

static void bochs_sync_vram_alias(aerovm_bochs_display_t *b) {
    aerovm_machine_t *m = bochs_resolve_machine(b);
    if (!m) return;
    uint64_t alias = 0ULL;
    if (b->fb != NULL && b->pci != NULL &&
        (aerovm_pci_device_command(b->pci) & AEROVM_PCI_CMD_MEM_SPACE) != 0U) {
        uint64_t bar0 = aerovm_pci_device_bar_address(b->pci, BOCHS_BAR_VRAM);
        if (bar0 != 0ULL && bar0 != UINT64_MAX && (bar0 & 0xFFFULL) == 0ULL) {
            bool in_window = (b->bus == NULL) ||
                             (bar0 >= AEROVM_PCI_MMIO_BASE_ADDR &&
                              bar0 + BOCHS_VRAM_SIZE <= AEROVM_PCI_MMIO_BASE_ADDR + AEROVM_PCI_MMIO_SIZE);
            if (in_window) alias = bar0;
        }
    }
    (void)aerovm_machine_set_vram_alias(m, alias);
}

static void bochs_config_changed(void *ctx, int offset, uint32_t width) {
    (void)offset;
    (void)width;
    bochs_sync_vram_alias((aerovm_bochs_display_t *)ctx);
}

static void bochs_reset(void *ctx) {
    aerovm_bochs_display_t *b = (aerovm_bochs_display_t *)ctx;
    b->vbe_id = BOCHS_VBE_ID5; b->vbe_xres = b->preferred_w; b->vbe_yres = b->preferred_h; b->vbe_bpp = 32;
    b->vbe_enable = 0; b->vbe_bank = 0; b->virt_w = b->preferred_w; b->virt_h = b->preferred_h;
    b->x_off = b->y_off = 0; b->unblanked = true; b->qext_endian = BOCHS_QEXT_ENDIAN_LITTLE;
    b->mode_set_count = 0; b->os_mode_set = false;
    bochs_sync_vram_alias(b);
}
static const aerovm_pci_device_ops_t k_bochs_ops = {
    .read_bar = bochs_read_bar,
    .write_bar = bochs_write_bar,
    .config_changed = bochs_config_changed,
    .reset = bochs_reset
};
aerovm_bochs_display_t *aerovm_bochs_display_create(aerovm_pci_bus_t *bus, int slot,
                                                       aerovm_framebuffer_t *framebuffer,
                                                       int preferred_width, int preferred_height) {
    aerovm_bochs_display_t *b = (aerovm_bochs_display_t *)calloc(1, sizeof(*b));
    if (!b) return NULL;
    b->fb = framebuffer;
    bochs_set_preferred(b, preferred_width > 0 ? preferred_width : 1280, preferred_height > 0 ? preferred_height : 960);
    bochs_reset(b);
    b->pci = aerovm_pci_device_create(0x1234, 0x1111, 0x02, 0x030000, 0x1AF4, 0x1100, 0, &k_bochs_ops, b);
    if (!b->pci) { free(b); return NULL; }
    aerovm_pci_device_define_memory_bar(b->pci, BOCHS_BAR_VRAM, BOCHS_VRAM_SIZE);
    aerovm_pci_device_define_memory_bar(b->pci, BOCHS_BAR_MMIO, BOCHS_MMIO_SIZE);
    if (bus && !aerovm_pci_bus_attach(bus, slot, b->pci)) {
        aerovm_pci_device_destroy(b->pci); free(b); return NULL;
    }
    b->bus = bus; b->slot = bus ? slot : -1;
    return b;
}
aerovm_bochs_display_t *aerovm_bochs_display_create_standalone(int preferred_width, int preferred_height) {
    return aerovm_bochs_display_create(NULL, -1, NULL, preferred_width, preferred_height);
}
void aerovm_bochs_display_destroy(aerovm_bochs_display_t *b) {
    if (!b) return;
    aerovm_machine_t *m = bochs_resolve_machine(b);
    if (m) (void)aerovm_machine_set_vram_alias(m, 0ULL);
    if (b->bus) aerovm_pci_bus_detach(b->bus, b->slot);
    aerovm_pci_device_destroy(b->pci);
    free(b);
}
aerovm_pci_device_t *aerovm_bochs_display_pci_device(aerovm_bochs_display_t *b) { return b ? b->pci : NULL; }
void aerovm_bochs_display_set_mode_callback(aerovm_bochs_display_t *b, aerovm_bochs_mode_fn fn, void *user) {
    if (b) { b->mode_fn = fn; b->mode_user = user; }
}
void aerovm_bochs_display_set_os_mode_set(aerovm_bochs_display_t *b, bool set) { if (b) b->os_mode_set = set; }
bool aerovm_bochs_display_is_os_mode_set(const aerovm_bochs_display_t *b) { return b && b->os_mode_set; }
bool aerovm_bochs_display_is_display_enabled(const aerovm_bochs_display_t *b) {
    return b && (b->vbe_enable & BOCHS_VBE_ENABLED) && b->vbe_xres >= BOCHS_MIN_DIM && b->vbe_yres >= BOCHS_MIN_DIM;
}
bool aerovm_bochs_display_is_unblanked(const aerovm_bochs_display_t *b) { return b && b->unblanked; }
int aerovm_bochs_display_active_width(const aerovm_bochs_display_t *b) { return b ? b->vbe_xres : 0; }
int aerovm_bochs_display_active_height(const aerovm_bochs_display_t *b) { return b ? b->vbe_yres : 0; }
int aerovm_bochs_display_active_bpp(const aerovm_bochs_display_t *b) { return b ? b->vbe_bpp : 0; }
int aerovm_bochs_display_mode_set_count(const aerovm_bochs_display_t *b) { return b ? b->mode_set_count : 0; }
void aerovm_bochs_display_copy_edid(const aerovm_bochs_display_t *b, uint8_t out[128]) { if (b && out) memcpy(out, b->edid, 128); }
void aerovm_bochs_display_set_preferred_resolution(aerovm_bochs_display_t *b, int width, int height) {
    if (b) bochs_set_preferred(b, width, height);
}
uint64_t aerovm_bochs_display_mmio_read(aerovm_bochs_display_t *b, uint64_t offset, uint32_t width) {
    if (!b || width == 0U || width > 8U || offset + width > BOCHS_MMIO_SIZE) return 0ULL;
    return bochs_read_bar(b, BOCHS_BAR_MMIO, offset, width);
}
void aerovm_bochs_display_mmio_write(aerovm_bochs_display_t *b, uint64_t offset, uint32_t width, uint64_t value) {
    if (!b || width == 0U || width > 8U || offset + width > BOCHS_MMIO_SIZE) return;
    bochs_write_bar(b, BOCHS_BAR_MMIO, offset, width, value);
}
void aerovm_bochs_display_reset_registers(aerovm_bochs_display_t *b) { bochs_reset(b); }
void aerovm_bochs_display_get_state(const aerovm_bochs_display_t *b, aerovm_bochs_state_t *out) {
    if (!b || !out) return;
    memset(out, 0, sizeof(*out));
    out->preferred_w = b->preferred_w; out->preferred_h = b->preferred_h;
    out->vbe_id = b->vbe_id; out->vbe_xres = b->vbe_xres; out->vbe_yres = b->vbe_yres; out->vbe_bpp = b->vbe_bpp;
    out->vbe_enable = b->vbe_enable; out->vbe_bank = b->vbe_bank;
    out->virt_w = b->virt_w; out->virt_h = b->virt_h; out->x_off = b->x_off; out->y_off = b->y_off;
    out->unblanked = b->unblanked ? 1 : 0; out->qext_endian = b->qext_endian;
    out->mode_set_count = b->mode_set_count; out->os_mode_set = b->os_mode_set;
}
void aerovm_bochs_display_set_state(aerovm_bochs_display_t *b, const aerovm_bochs_state_t *state) {
    if (!b || !state) return;
    bochs_set_preferred(b, state->preferred_w, state->preferred_h);
    b->vbe_id = bochs_clamp(state->vbe_id, 0xB0C0, BOCHS_VBE_ID5);
    b->vbe_xres = bochs_clamp(state->vbe_xres, BOCHS_MIN_DIM, BOCHS_MAX_XRES);
    b->vbe_yres = bochs_clamp(state->vbe_yres, BOCHS_MIN_DIM, BOCHS_MAX_YRES);
    int bpp = state->vbe_bpp;
    b->vbe_bpp = (bpp == 8 || bpp == 15 || bpp == 16 || bpp == 24 || bpp == 32) ? bpp : 32;
    b->vbe_enable = state->vbe_enable & 0xFFFF;
    b->vbe_bank = bochs_clamp(state->vbe_bank, 0, (int)(BOCHS_VRAM_SIZE >> 16) - 1);
    int bpp_bytes = b->vbe_bpp / 8; if (bpp_bytes < 1) bpp_bytes = 1;
    int max_virt_w = b->vbe_xres > (int)(BOCHS_VRAM_SIZE / ((uint64_t)(b->vbe_yres ? b->vbe_yres : 1) * (uint64_t)bpp_bytes))
                         ? b->vbe_xres
                         : (int)(BOCHS_VRAM_SIZE / ((uint64_t)(b->vbe_yres ? b->vbe_yres : 1) * (uint64_t)bpp_bytes));
    b->virt_w = bochs_clamp(state->virt_w, b->vbe_xres, max_virt_w);
    int max_virt_h = b->vbe_yres > (int)(BOCHS_VRAM_SIZE / ((uint64_t)(b->virt_w ? b->virt_w : 1) * (uint64_t)bpp_bytes))
                         ? b->vbe_yres
                         : (int)(BOCHS_VRAM_SIZE / ((uint64_t)(b->virt_w ? b->virt_w : 1) * (uint64_t)bpp_bytes));
    b->virt_h = bochs_clamp(state->virt_h, b->vbe_yres, max_virt_h);
    b->x_off = bochs_clamp(state->x_off, 0, b->virt_w > b->vbe_xres ? b->virt_w - b->vbe_xres : 0);
    b->y_off = bochs_clamp(state->y_off, 0, b->virt_h > b->vbe_yres ? b->virt_h - b->vbe_yres : 0);
    b->unblanked = state->unblanked != 0;
    b->qext_endian = state->qext_endian;
    b->mode_set_count = state->mode_set_count < 0 ? 0 : state->mode_set_count;
    b->os_mode_set = state->os_mode_set;
    bochs_sync_vram_alias(b);
}
