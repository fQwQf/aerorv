/* Pure-C Linux kernel/initrd/FDT boot loader and ISO9660 file helper. */
#include "aerovm_platform_internal.h"

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#define PAGE_SIZE 4096ULL
static uint64_t align_up(uint64_t v, uint64_t a) { return (v + a - 1ULL) & ~(a - 1ULL); }
static uint64_t align_down(uint64_t v, uint64_t a) { return v & ~(a - 1ULL); }

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t rd64(const uint8_t *p) { return (uint64_t)rd32(p) | ((uint64_t)rd32(p + 4) << 32); }
static void wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static void wr64(uint8_t *p, uint64_t v) { wr32(p, (uint32_t)v); wr32(p + 4, (uint32_t)(v >> 32)); }

#define ELF_EM_RISCV      243U
#define ELF_EM_LOONGARCH  258U
#define PE_MACHINE_LA64   0x6264U

/* Build minimal New-World LoongArch64 UEFI System Table + DEVICE_TREE_GUID + EFI Memory Map
 * in one 4 KiB page at `efi_page_pa` so both EFI-stubbed and direct FDT LA64 kernels boot! */
static bool la64_write_efi_boot_page(aerovm_machine_t *machine, uint64_t efi_page_pa,
                                     uint64_t dtb_pa, uint64_t initrd_start, uint64_t initrd_end,
                                     uint64_t high_ram_end, const char *bootargs,
                                     uint64_t *out_cmdline_pa, uint64_t *out_systab_pa) {
    uint8_t page[4096];
    memset(page, 0, sizeof(page));
    /* 0x000..0x3FF: NUL-terminated kernel command line */
    if (bootargs != NULL && bootargs[0] != '\0') {
        size_t bl = strlen(bootargs);
        if (bl > 1023U) bl = 1023U;
        memcpy(page, bootargs, bl);
    }
    /* 0x400: 64-bit EFI_SYSTEM_TABLE (120 bytes)
     *   +0x00 Signature = 0x5453595320494249 ('IBI SYST'), +0x08 Revision = 0x00020046,
     *   +0x0C HeaderSize = 120, +0x68 NumberOfTableEntries = 2, +0x70 ConfigurationTable */
    uint64_t systab_pa = efi_page_pa + 0x400ULL;
    uint64_t cfgtab_pa = efi_page_pa + 0x500ULL;
    uint64_t rtprop_pa = efi_page_pa + 0x580ULL;
    uint64_t initrd_tbl_pa = efi_page_pa + 0x590ULL;
    uint64_t memmap_pa = efi_page_pa + 0x600ULL;
    bool has_ird = (initrd_end > initrd_start);
    wr64(page + 0x400, 0x5453595320494249ULL);
    wr32(page + 0x408, 0x00020050U);
    wr32(page + 0x40C, 120U);
    wr64(page + 0x468, has_ird ? 4ULL : 3ULL);
    wr64(page + 0x470, cfgtab_pa);
    /* 0x500: EFI_CONFIGURATION_TABLE[0] = DEVICE_TREE_GUID (b1b621d5-f19c-41a5-830b-d9152c69aae0) */
    static const uint8_t k_dtb_guid[16] = {
        0xd5, 0x21, 0xb6, 0xb1, 0x9c, 0xf1, 0xa5, 0x41,
        0x83, 0x0b, 0xd9, 0x15, 0x2c, 0x69, 0xaa, 0xe0
    };
    memcpy(page + 0x500, k_dtb_guid, 16U);
    wr64(page + 0x510, dtb_pa);
    /* 0x518: EFI_CONFIGURATION_TABLE[1] = LINUX_EFI_MEMMAP_GUID (800f683f-d08b-423a-a293-965c3c6fe2b4) */
    static const uint8_t k_memmap_guid[16] = {
        0x3f, 0x68, 0x0f, 0x80, 0x8b, 0xd0, 0x3a, 0x42,
        0xa2, 0x93, 0x96, 0x5c, 0x3c, 0x6f, 0xe2, 0xb4
    };
    memcpy(page + 0x518, k_memmap_guid, 16U);
    wr64(page + 0x528, memmap_pa);
    /* 0x530: EFI_CONFIGURATION_TABLE[2] = EFI_RT_PROPERTIES_TABLE_GUID (eb66918a-7eef-402a-842e-931d21c38ae9) */
    static const uint8_t k_rtprop_guid[16] = {
        0x8a, 0x91, 0x66, 0xeb, 0xef, 0x7e, 0x2a, 0x40,
        0x84, 0x2e, 0x93, 0x1d, 0x21, 0xc3, 0x8a, 0xe9
    };
    memcpy(page + 0x530, k_rtprop_guid, 16U);
    wr64(page + 0x540, rtprop_pa);
    if (has_ird) {
        /* 0x548: EFI_CONFIGURATION_TABLE[3] = LINUX_EFI_INITRD_MEDIA_GUID (5568e427-68fc-4f3d-ac74-ca555231cc68) */
        static const uint8_t k_initrd_guid[16] = {
            0x27, 0xe4, 0x68, 0x55, 0xfc, 0x68, 0x3d, 0x4f,
            0xac, 0x74, 0xca, 0x55, 0x52, 0x31, 0xcc, 0x68
        };
        memcpy(page + 0x548, k_initrd_guid, 16U);
        wr64(page + 0x558, initrd_tbl_pa);
        wr64(page + 0x590, initrd_start);
        wr64(page + 0x598, initrd_end - initrd_start);
    }
    /* 0x580: efi_rt_properties_table_t { version=1, length=8, runtime_services_supported=0 } */
    wr32(page + 0x580, 0x00080001U);
    wr32(page + 0x584, 0x00000000U);
    /* 0x600: linux_efi_memmap header + primary Low RAM + Split High RAM (0x90000000+) + aux RAM */
    (void)high_ram_end;
    uint64_t ram_base = aerovm_ram_base(machine);
    uint64_t ram_size = aerovm_ram_size(machine);
    uint64_t ram_pages = (efi_page_pa > ram_base) ? ((efi_page_pa - ram_base) >> 12) : 0ULL;
    wr32(page + 0x628 + 0x00, 7U);          /* EFI_CONVENTIONAL_MEMORY (Low RAM < 256 MiB) */
    wr64(page + 0x628 + 0x08, ram_base);    /* phys_addr */
    wr64(page + 0x628 + 0x10, 0ULL);        /* virt_addr */
    wr64(page + 0x628 + 0x18, ram_pages);   /* num_pages */
    wr64(page + 0x628 + 0x20, 0x8ULL);      /* EFI_MEMORY_WB */
    uint64_t ndesc = 1ULL;
    if (ram_base < 0x10000000ULL && ram_size > (0x10000000ULL - ram_base)) {
        uint64_t low_sz = 0x10000000ULL - ram_base;
        uint64_t high_sz = (ram_size - low_sz) & ~0xFFFULL;
        if (high_sz >= 4096ULL) {
            size_t doff = 0x628U + (size_t)ndesc * 40U;
            wr32(page + doff + 0x00, 7U);             /* EFI_CONVENTIONAL_MEMORY (High RAM >= 0x90000000) */
            wr64(page + doff + 0x08, 0x90000000ULL);  /* phys_addr */
            wr64(page + doff + 0x10, 0ULL);           /* virt_addr */
            wr64(page + doff + 0x18, high_sz >> 12);  /* num_pages */
            wr64(page + doff + 0x20, 0x8ULL);         /* EFI_MEMORY_WB */
            ndesc++;
        }
    }
    size_t n_aux = aerovm_machine_memory_region_count(machine);
    for (size_t ai = 0U; ai < n_aux && ndesc < 8ULL; ++ai) {
        uint64_t ab = 0ULL, asz = 0ULL;
        bool aro = true;
        if (aerovm_machine_memory_region_at(machine, ai, &ab, &asz, &aro, NULL) && !aro && asz >= 4096ULL) {
            size_t doff = 0x628U + (size_t)ndesc * 40U;
            wr32(page + doff + 0x00, 7U);
            wr64(page + doff + 0x08, ab);
            wr64(page + doff + 0x10, 0ULL);
            wr64(page + doff + 0x18, asz >> 12);
            wr64(page + doff + 0x20, 0x8ULL);
            ndesc++;
        }
    }
    wr64(page + 0x600, ndesc * 40ULL);      /* map_size = ndesc * 40 */
    wr64(page + 0x608, 40ULL);              /* desc_size = 40 */
    wr32(page + 0x610, 1U);                 /* desc_ver = 1 */
    wr64(page + 0x618, 0ULL);               /* map_key = 0 */
    wr64(page + 0x620, ndesc * 40ULL);      /* alloc_size */
    if (!aerovm_ram_write(machine, efi_page_pa, page, sizeof(page))) return false;
    *out_cmdline_pa = efi_page_pa;
    *out_systab_pa = systab_pa;
    return true;
}

static bool aerovm_boot_linux_image_inner(aerovm_machine_t *machine, uint32_t hart,
                                           const aerovm_linux_boot_config_t *cfg,
                                           const uint8_t *kernel, size_t kernel_len,
                                           aerovm_linux_boot_result_t *out) {
    if (out) memset(out, 0, sizeof(*out));
    if (machine == NULL || cfg == NULL || kernel == NULL || kernel_len == 0) return false;
    uint64_t ram_base = aerovm_ram_base(machine);
    uint64_t ram_size = aerovm_ram_size(machine);
    uint64_t ram_end = ram_base + ram_size;
    if (ram_size == 0) return false;
    if (cfg->clear_ram) aerovm_ram_clear(machine);

    uint64_t entry_pc = 0, kernel_end = 0;
    bool is_elf = (kernel_len >= 64 &&
                   kernel[0] == 0x7f && kernel[1] == 'E' && kernel[2] == 'L' && kernel[3] == 'F');
    bool detected_la64 = (aerovm_get_arch(machine) == AEROVM_ARCH_LOONGARCH64);
    if (is_elf) {
        uint16_t em = rd16(kernel + 18);
        if (kernel[4] != 2 || kernel[5] != 1 || (em != ELF_EM_RISCV && em != ELF_EM_LOONGARCH)) return false;
        if (em == ELF_EM_LOONGARCH && !detected_la64) {
            (void)aerovm_set_arch(machine, AEROVM_ARCH_LOONGARCH64);
            detected_la64 = true;
        }
        uint64_t e_entry = rd64(kernel + 24);
        uint64_t phoff = rd64(kernel + 32);
        uint16_t phentsize = rd16(kernel + 54);
        uint16_t phnum = rd16(kernel + 56);
        if (phentsize < 56 || phnum == 0) return false;
        entry_pc = e_entry;
        kernel_end = ram_base;
        bool loaded_any = false;
        for (uint16_t i = 0; i < phnum; ++i) {
            uint64_t pos = phoff + (uint64_t)i * phentsize;
            if (pos > kernel_len || kernel_len - pos < 56) return false;
            const uint8_t *ph = kernel + pos;
            if (rd32(ph) != 1) continue; /* PT_LOAD */
            uint64_t off = rd64(ph + 8);
            uint64_t vaddr = rd64(ph + 16);
            uint64_t paddr = rd64(ph + 24);
            uint64_t filesz = rd64(ph + 32);
            uint64_t memsz = rd64(ph + 40);
            if (memsz < filesz || off > kernel_len || filesz > kernel_len - off) return false;
            uint64_t target = paddr != 0 ? paddr : vaddr;
            if (detected_la64 && ((target >> 60) == 0x9ULL || (target >> 60) == 0x8ULL)) {
                target &= 0x0000FFFFFFFFFFFFULL;
                if (target < ram_base && target + ram_base + memsz <= ram_end) target += ram_base;
            }
            bool in_split_hi = (detected_la64 && ram_base < 0x10000000ULL &&
                                ram_size > (0x10000000ULL - ram_base) &&
                                target >= 0x90000000ULL &&
                                memsz <= (ram_size - (0x10000000ULL - ram_base)) &&
                                (target - 0x90000000ULL) <= (ram_size - (0x10000000ULL - ram_base) - memsz));
            uint64_t low_lim = (detected_la64 && ram_base < 0x10000000ULL && ram_end > 0x10000000ULL)
                                   ? 0x10000000ULL
                                   : ram_end;
            if (!in_split_hi && (target < ram_base || target > low_lim || memsz > low_lim - target)) return false;
            if (filesz > 0 && !aerovm_ram_write(machine, target, kernel + off, (size_t)filesz)) return false;
            if (memsz > filesz && !aerovm_ram_zero(machine, target + filesz, (size_t)(memsz - filesz))) return false;
            if (!in_split_hi && target + memsz > kernel_end) kernel_end = target + memsz;
            if ((paddr != 0 || detected_la64) && e_entry >= vaddr && memsz > 0 && e_entry - vaddr < memsz) {
                entry_pc = target + (e_entry - vaddr);
            }
            loaded_any = true;
        }
        if (!loaded_any) return false;
        if (entry_pc < ram_base || entry_pc >= ram_end) {
            uint64_t masked = ram_base + (e_entry & 0x3FFFFFFFULL);
            entry_pc = (masked >= ram_base && masked < ram_end) ? masked : e_entry;
        }
    } else {
        bool magic1 = kernel_len >= 64 &&
            memcmp(kernel + 0x30, "RISCV\0\0\0", 8) == 0;
        bool magic2 = kernel_len >= 0x3C &&
            memcmp(kernel + 0x38, "RSC\x05", 4) == 0;
        bool la64_pe = false;
        if (!magic1 && !magic2 && kernel_len >= 0x40 && kernel[0] == 'M' && kernel[1] == 'Z') {
            uint32_t pe_off = rd32(kernel + 0x3C);
            if (pe_off <= kernel_len - 8U && memcmp(kernel + pe_off, "PE\0\0", 4) == 0 &&
                rd16(kernel + pe_off + 4U) == PE_MACHINE_LA64) {
                la64_pe = true;
            }
        }
        if (la64_pe) {
            if (!detected_la64) {
                (void)aerovm_set_arch(machine, AEROVM_ARCH_LOONGARCH64);
                detected_la64 = true;
            }
            uint64_t k_entry = rd64(kernel + 0x08);
            uint64_t image_size = rd64(kernel + 0x10);
            uint64_t load_off = rd64(kernel + 0x18);
            if ((load_off & 0x0000FFFFFFFFFFFFULL) >= ram_base &&
                (load_off & 0x0000FFFFFFFFFFFFULL) < ram_end) {
                load_off = (load_off & 0x0000FFFFFFFFFFFFULL) - ram_base;
            } else if (load_off == 0ULL || load_off >= ram_size) {
                load_off = 0x200000ULL;
            }
            uint64_t footprint = image_size > kernel_len ? image_size : kernel_len;
            uint64_t load_addr = ram_base + load_off;
            if (load_off >= ram_size || footprint > ram_end - load_addr) return false;
            if (!aerovm_ram_write(machine, load_addr, kernel, (size_t)kernel_len)) return false;
            if (footprint > kernel_len &&
                !aerovm_ram_zero(machine, load_addr + kernel_len, (size_t)(footprint - kernel_len))) return false;
            if (k_entry != 0ULL) {
                uint64_t ke_pa = k_entry & 0x0000FFFFFFFFFFFFULL;
                entry_pc = (ke_pa >= ram_base && ke_pa < ram_end) ? (0x9000000000000000ULL | ke_pa)
                         : (0x9000000000000000ULL | (load_addr + (ke_pa & 0xFFFFFFULL)));
            } else {
                entry_pc = 0x9000000000000000ULL | load_addr;
            }
            kernel_end = load_addr + footprint;
        } else {
        if (!magic1 && !magic2) return false;
        uint64_t text_offset = rd64(kernel + 0x08);
        if (text_offset == 0) text_offset = 0x200000ULL;
        if (text_offset >= ram_size) return false;
        uint64_t image_size = rd64(kernel + 0x10);
        uint64_t footprint = image_size > kernel_len ? image_size : kernel_len;
        uint64_t load_addr = ram_base + text_offset;
        if (footprint > ram_end - load_addr) return false;
        if (!aerovm_ram_write(machine, load_addr, kernel, (size_t)kernel_len)) return false;
        if (footprint > kernel_len &&
            !aerovm_ram_zero(machine, load_addr + kernel_len, (size_t)(footprint - kernel_len))) return false;
        entry_pc = load_addr;
        kernel_end = load_addr + footprint;
        }
    }
    uint32_t num_harts = cfg->num_harts ? cfg->num_harts : aerovm_num_harts(machine);
    if (num_harts < 1) num_harts = 1;
    if (num_harts > 64) num_harts = 64;
    bool has_initrd = (cfg->initrd != NULL && cfg->initrd_len > 0);
    aerovm_fdt_config_t fdt;
    memset(&fdt, 0, sizeof(fdt));
    fdt.ram_base = ram_base;
    fdt.ram_size = ram_size;
    fdt.initrd_start = has_initrd ? ram_base : 0ULL;
    fdt.initrd_end = has_initrd ? ram_base + 1ULL : 0ULL;
    fdt.bootargs = cfg->bootargs;
    fdt.virtio_blk_count = cfg->virtio_blk_count;
    fdt.flags = cfg->fdt_flags;
    fdt.framebuffer_base = cfg->framebuffer_base;
    fdt.framebuffer_width = cfg->framebuffer_width;
    fdt.framebuffer_height = cfg->framebuffer_height;
    fdt.num_harts = num_harts;
    fdt.rng_seed = cfg->rng_seed;
    size_t probe_len = 0;
    uint8_t *probe = aerovm_fdt_build_for_machine(machine, &fdt, &probe_len);
    if (probe == NULL) return false;
    uint64_t boot_align = detected_la64 ? 0x10000ULL : PAGE_SIZE;
    /* Keep LA64 boot artifacts (DTB, EFI page, initrd) inside the 0..256 MiB low-RAM window
     * so they never collide with the 0x10000000..0x1FFFFFFF SoC MMIO aperture when RAM > 256 MiB! */
    uint64_t low_ram_top = (detected_la64 && ram_base < 0x10000000ULL && ram_end > 0x10000000ULL)
                               ? 0x10000000ULL
                               : ram_end;
    uint64_t dtb_reserve = align_up(probe_len, boot_align);
    uint64_t dtb_addr = align_down(low_ram_top - dtb_reserve, boot_align);
    uint64_t top_reserved = detected_la64 ? (dtb_addr - boot_align) : dtb_addr;
    free(probe);
    uint64_t initrd_start = 0, initrd_end = 0;
    if (has_initrd) {
        uint64_t len = (uint64_t)cfg->initrd_len;
        uint64_t padded_len = align_up(len, boot_align);
        if (padded_len > top_reserved - ram_base) return false;
        initrd_start = align_down(top_reserved - padded_len, boot_align);
        initrd_end = initrd_start + len;
        if (initrd_start < kernel_end) return false;
        fdt.initrd_start = initrd_start;
        fdt.initrd_end = initrd_end;
    } else if (top_reserved < kernel_end) return false;
    size_t dtb_len = 0;
    uint8_t *dtb = aerovm_fdt_build_for_machine(machine, &fdt, &dtb_len);
    if (dtb == NULL) return false;
    if ((uint64_t)dtb_len > low_ram_top - dtb_addr) { free(dtb); return false; }
    if (has_initrd && !aerovm_ram_write(machine, initrd_start, cfg->initrd, cfg->initrd_len)) { free(dtb); return false; }
    if (!aerovm_ram_write(machine, dtb_addr, dtb, dtb_len)) { free(dtb); return false; }
    free(dtb);
    uint32_t total_harts = aerovm_num_harts(machine);
    for (uint32_t h = 0U; h < total_harts; ++h) {
        if (h != hart) {
            aerovm_reset(machine, h, ram_base);
            aerovm_set_hart_state(machine, h, 1); /* HSM STOPPED until guest OS starts it */
        }
    }
    aerovm_boot_supervisor(machine, hart, entry_pc, dtb_addr);
    aerovm_set_hart_state(machine, hart, 2); /* HSM STARTED */
    if (detected_la64) {
        uint64_t cmdline_pa = 0ULL, systab_pa = 0ULL;
        if (!la64_write_efi_boot_page(machine, top_reserved, dtb_addr, initrd_start, initrd_end, ram_end, cfg->bootargs, &cmdline_pa, &systab_pa)) {
            return false;
        }
        /* LoongArch64 New-World Linux entry ABI: a0=1 (efi_boot), a1=cmdline_pa, a2=efi_systab_pa */
        aerovm_set_reg(machine, hart, 4U, 1ULL);
        aerovm_set_reg(machine, hart, 5U, cmdline_pa);
        aerovm_set_reg(machine, hart, 6U, systab_pa);
        aerovm_set_reg(machine, hart, 7U, dtb_addr);
    }
    if (out) {
        out->entry_pc = entry_pc;
        out->dtb_addr = dtb_addr;
        out->initrd_start = initrd_start;
        out->initrd_end = initrd_end;
        out->kernel_end = kernel_end;
    }
    return true;
}

bool aerovm_boot_linux_image(aerovm_machine_t *machine, uint32_t hart,
                              const aerovm_linux_boot_config_t *cfg,
                              aerovm_linux_boot_result_t *out) {
    if (out) memset(out, 0, sizeof(*out));
    if (machine == NULL || cfg == NULL || cfg->kernel == NULL || cfg->kernel_len == 0) return false;
    const uint8_t *kernel = (const uint8_t *)cfg->kernel;
    size_t kernel_len = cfg->kernel_len;
    uint8_t *zboot_dec = NULL;
    if (kernel_len >= 0x28U && kernel[0] == 'M' && kernel[1] == 'Z' &&
        memcmp(kernel + 4, "zimg", 4) == 0 && memcmp(kernel + 0x18, "gzip", 4) == 0) {
        uint32_t pay_off = rd32(kernel + 0x08);
        uint32_t pay_len = rd32(kernel + 0x0C);
        if (pay_off < kernel_len && pay_len > 0U && pay_len <= kernel_len - pay_off) {
            size_t dec_len = 0U;
            zboot_dec = aerovm_gzip_decompress(kernel + pay_off, pay_len, &dec_len);
            if (zboot_dec != NULL && dec_len >= 64U) {
                kernel = zboot_dec;
                kernel_len = dec_len;
            } else {
                free(zboot_dec);
                zboot_dec = NULL;
            }
        }
    }
    bool ok = aerovm_boot_linux_image_inner(machine, hart, cfg, kernel, kernel_len, out);
    free(zboot_dec);
    return ok;
}

static const uint8_t *boot_maybe_gunzip_zimg(const void *raw_in, size_t raw_len,
                                              size_t *out_len, uint8_t **out_owned) {
    *out_owned = NULL;
    const uint8_t *buf = (const uint8_t *)raw_in;
    *out_len = raw_len;
    if (buf != NULL && raw_len >= 0x28U && buf[0] == 'M' && buf[1] == 'Z' &&
        memcmp(buf + 4, "zimg", 4) == 0 && memcmp(buf + 0x18, "gzip", 4) == 0) {
        uint32_t pay_off = rd32(buf + 0x08);
        uint32_t pay_len = rd32(buf + 0x0C);
        if (pay_off < raw_len && pay_len > 0U && pay_len <= raw_len - pay_off) {
            size_t dec_len = 0U;
            uint8_t *dec = aerovm_gzip_decompress(buf + pay_off, pay_len, &dec_len);
            if (dec != NULL && dec_len >= 64U) {
                *out_owned = dec;
                *out_len = dec_len;
                return dec;
            }
            free(dec);
        }
    }
    return buf;
}

static bool boot_load_elf64_segments(aerovm_machine_t *machine, const uint8_t *img, size_t img_len,
                                      uint64_t ram_base, uint64_t ram_end,
                                      uint64_t forbid_lo, uint64_t forbid_hi,
                                      uint64_t *out_entry, uint64_t *out_max_end) {
    if (img_len < 64U || img[0] != 0x7f || img[1] != 'E' || img[2] != 'L' || img[3] != 'F') return false;
    uint16_t em = rd16(img + 18);
    if (img[4] != 2U || img[5] != 1U || (em != ELF_EM_RISCV && em != ELF_EM_LOONGARCH)) return false;
    uint64_t e_entry = rd64(img + 24);
    uint64_t phoff = rd64(img + 32);
    uint16_t phentsize = rd16(img + 54);
    uint16_t phnum = rd16(img + 56);
    if (phentsize < 56U || phnum == 0U) return false;
    uint64_t entry_pc = e_entry;
    uint64_t max_end = ram_base;
    bool loaded_any = false;
    for (uint16_t i = 0U; i < phnum; ++i) {
        uint64_t pos = phoff + (uint64_t)i * phentsize;
        if (pos > img_len || img_len - pos < 56U) return false;
        const uint8_t *ph = img + pos;
        if (rd32(ph) != 1U) continue;
        uint64_t off = rd64(ph + 8);
        uint64_t vaddr = rd64(ph + 16);
        uint64_t paddr = rd64(ph + 24);
        uint64_t filesz = rd64(ph + 32);
        uint64_t memsz = rd64(ph + 40);
        if (memsz < filesz || off > img_len || filesz > img_len - off) return false;
        if (memsz == 0ULL) continue;
        uint64_t target = paddr != 0ULL ? paddr : vaddr;
        /* Normalize high-half kernel virtual addresses (e.g. 0xffffffc080200000) when paddr==vaddr */
        if ((target < ram_base || target >= ram_end) && (target >> 32) >= 0xFFFFFFFFULL) {
            uint64_t cand = (target & 0xFFFFFFFFULL);
            if (cand >= ram_base && cand < ram_end) target = cand;
        }
        if (forbid_hi > forbid_lo && target < forbid_hi && target + memsz > forbid_lo) return false;
        if (filesz > 0ULL && !aerovm_ram_write(machine, target, img + off, (size_t)filesz)) return false;
        if (memsz > filesz && !aerovm_ram_zero(machine, target + filesz, (size_t)(memsz - filesz))) return false;
        if (target >= ram_base && target < ram_end && target + memsz > max_end) {
            max_end = target + memsz;
        }
        if (e_entry >= vaddr && e_entry - vaddr < memsz) {
            entry_pc = target + (e_entry - vaddr);
        } else if (paddr != 0ULL && e_entry >= paddr && e_entry - paddr < memsz) {
            entry_pc = target + (e_entry - paddr);
        }
        loaded_any = true;
    }
    if (!loaded_any) return false;
    *out_entry = entry_pc;
    *out_max_end = max_end;
    return true;
}

bool aerovm_boot_firmware_chain(aerovm_machine_t *machine, uint32_t boot_hart,
                                 const aerovm_firmware_boot_config_t *cfg,
                                 aerovm_firmware_boot_result_t *out) {
    if (out != NULL) memset(out, 0, sizeof(*out));
    if (machine == NULL || cfg == NULL || cfg->bios == NULL || cfg->bios_len == 0U) return false;
    uint32_t total_harts = aerovm_num_harts(machine);
    if (total_harts == 0U || boot_hart >= total_harts) return false;

    uint64_t ram_base = aerovm_ram_base(machine);
    uint64_t ram_size = aerovm_ram_size(machine);
    uint64_t ram_end = ram_base + ram_size;
    if (ram_size < 4ULL * PAGE_SIZE) return false;
    if (cfg->clear_ram) aerovm_ram_clear(machine);

    uint8_t *bios_owned = NULL;
    size_t bios_len = 0U;
    const uint8_t *bios = boot_maybe_gunzip_zimg(cfg->bios, cfg->bios_len, &bios_len, &bios_owned);

    uint64_t bios_entry = ram_base;
    uint64_t bios_end = ram_base;
    bool bios_is_elf = (bios_len >= 64U && bios[0] == 0x7f && bios[1] == 'E' &&
                        bios[2] == 'L' && bios[3] == 'F');
    if (bios_is_elf) {
        if (!boot_load_elf64_segments(machine, bios, bios_len, ram_base, ram_end,
                                      0ULL, 0ULL, &bios_entry, &bios_end)) {
            free(bios_owned);
            return false;
        }
    } else {
        if ((uint64_t)bios_len > ram_size || !aerovm_ram_write(machine, ram_base, bios, bios_len)) {
            free(bios_owned);
            return false;
        }
        bios_entry = ram_base;
        bios_end = ram_base + (uint64_t)bios_len;
    }
    free(bios_owned);

    uint64_t def_k_off = cfg->kernel_load_offset != 0ULL ? cfg->kernel_load_offset : 0x200000ULL;
    uint64_t kernel_entry = ram_base + def_k_off;
    uint64_t payload_end = bios_end;

    if (cfg->kernel != NULL && cfg->kernel_len > 0U) {
        uint8_t *kern_owned = NULL;
        size_t klen = 0U;
        const uint8_t *kern = boot_maybe_gunzip_zimg(cfg->kernel, cfg->kernel_len, &klen, &kern_owned);
        bool k_is_elf = (klen >= 64U && kern[0] == 0x7f && kern[1] == 'E' &&
                         kern[2] == 'L' && kern[3] == 'F');
        uint64_t forbid_lo = (bios_end > ram_base) ? ram_base : 0ULL;
        uint64_t forbid_hi = (bios_end > ram_base) ? bios_end : 0ULL;
        if (k_is_elf) {
            uint64_t k_max = payload_end;
            if (!boot_load_elf64_segments(machine, kern, klen, ram_base, ram_end,
                                          forbid_lo, forbid_hi, &kernel_entry, &k_max)) {
                free(kern_owned);
                return false;
            }
            if (k_max > payload_end) payload_end = k_max;
        } else {
            bool rv_img = (klen >= 64U && memcmp(kern + 0x30, "RISCV\0\0\0", 8) == 0) ||
                          (klen >= 0x3CU && memcmp(kern + 0x38, "RSC\x05", 4) == 0);
            uint64_t load_off = def_k_off;
            uint64_t footprint = (uint64_t)klen;
            if (rv_img) {
                if (cfg->kernel_load_offset == 0ULL) {
                    uint64_t hdr_off = rd64(kern + 0x08);
                    load_off = (hdr_off != 0ULL) ? hdr_off : 0x200000ULL;
                }
                uint64_t img_sz = rd64(kern + 0x10);
                if (img_sz > footprint) footprint = img_sz;
            }
            if (load_off >= ram_size) { free(kern_owned); return false; }
            uint64_t load_addr = ram_base + load_off;
            if ((forbid_hi > forbid_lo && load_addr < forbid_hi) || footprint > ram_end - load_addr) {
                free(kern_owned);
                return false;
            }
            if (!aerovm_ram_write(machine, load_addr, kern, klen)) {
                free(kern_owned);
                return false;
            }
            if (footprint > (uint64_t)klen &&
                !aerovm_ram_zero(machine, load_addr + (uint64_t)klen, (size_t)(footprint - (uint64_t)klen))) {
                free(kern_owned);
                return false;
            }
            kernel_entry = load_addr;
            if (load_addr + footprint > payload_end) payload_end = load_addr + footprint;
        }
        free(kern_owned);
    }

    uint32_t num_harts = cfg->num_harts ? cfg->num_harts : total_harts;
    if (num_harts < 1U) num_harts = 1U;
    if (num_harts > 64U) num_harts = 64U;
    bool has_initrd = (cfg->initrd != NULL && cfg->initrd_len > 0U);

    aerovm_fdt_config_t fdt;
    memset(&fdt, 0, sizeof(fdt));
    fdt.ram_base = ram_base;
    fdt.ram_size = ram_size;
    fdt.initrd_start = has_initrd ? ram_base : 0ULL;
    fdt.initrd_end = has_initrd ? ram_base + 1ULL : 0ULL;
    fdt.bootargs = cfg->bootargs;
    fdt.virtio_blk_count = cfg->virtio_blk_count;
    fdt.flags = cfg->fdt_flags;
    fdt.framebuffer_base = cfg->framebuffer_base;
    fdt.framebuffer_width = cfg->framebuffer_width;
    fdt.framebuffer_height = cfg->framebuffer_height;
    fdt.num_harts = num_harts;
    fdt.rng_seed = cfg->rng_seed;

    size_t probe_len = 0U;
    uint8_t *probe = aerovm_fdt_build_for_machine(machine, &fdt, &probe_len);
    if (probe == NULL) return false;
    free(probe);

    uint64_t dtb_reserve = align_up((uint64_t)probe_len, PAGE_SIZE);
    if (dtb_reserve + PAGE_SIZE >= ram_size) return false;
    uint64_t dtb_addr = align_down(ram_end - dtb_reserve, PAGE_SIZE);
    uint64_t fw_dyn_addr = dtb_addr - PAGE_SIZE;

    uint64_t initrd_start = 0ULL, initrd_end = 0ULL;
    if (has_initrd) {
        uint64_t ilen = (uint64_t)cfg->initrd_len;
        uint64_t ipadded = align_up(ilen, PAGE_SIZE);
        if (ipadded > fw_dyn_addr - ram_base) return false;
        initrd_start = align_down(fw_dyn_addr - ipadded, PAGE_SIZE);
        initrd_end = initrd_start + ilen;
        if (initrd_start < payload_end) return false;
        fdt.initrd_start = initrd_start;
        fdt.initrd_end = initrd_end;
    } else if (fw_dyn_addr < payload_end) {
        return false;
    }

    size_t dtb_len = 0U;
    uint8_t *dtb = aerovm_fdt_build_for_machine(machine, &fdt, &dtb_len);
    if (dtb == NULL) return false;
    if ((uint64_t)dtb_len > ram_end - dtb_addr) { free(dtb); return false; }
    if (has_initrd && !aerovm_ram_write(machine, initrd_start, cfg->initrd, cfg->initrd_len)) {
        free(dtb);
        return false;
    }
    if (!aerovm_ram_write(machine, dtb_addr, dtb, dtb_len)) {
        free(dtb);
        return false;
    }
    free(dtb);

    /* Populate OpenSBI / RustSBI standard `struct fw_dynamic_info` (48 bytes) at `fw_dyn_addr` */
    uint8_t dyn[48];
    memset(dyn, 0, sizeof(dyn));
    wr64(dyn + 0x00, AEROVM_FW_DYNAMIC_INFO_MAGIC);
    wr64(dyn + 0x08, AEROVM_FW_DYNAMIC_INFO_VERSION);
    wr64(dyn + 0x10, kernel_entry);
    wr64(dyn + 0x18, AEROVM_FW_DYNAMIC_NEXT_MODE_S);
    wr64(dyn + 0x20, 0ULL);
    wr64(dyn + 0x28, (uint64_t)boot_hart);
    if (!aerovm_ram_write(machine, fw_dyn_addr, dyn, sizeof(dyn))) return false;

    /* Reset all harts into M-mode (`host_sbi_enabled = 0`) with a0=hartid, a1=dtb, a2=fw_dynamic */
    for (uint32_t h = 0U; h < total_harts; ++h) {
        aerovm_reset(machine, h, bios_entry);
        aerovm_set_privilege(machine, h, 3); /* M-mode */
        aerovm_set_reg(machine, h, 10U, (uint64_t)h);
        aerovm_set_reg(machine, h, 11U, dtb_addr);
        aerovm_set_reg(machine, h, 12U, fw_dyn_addr);
        aerovm_set_hart_state(machine, h, (h < num_harts) ? 2 : 1);
    }
    aerovm_set_host_sbi_enabled(machine, false);

    if (out != NULL) {
        out->bios_entry_pc = bios_entry;
        out->bios_end = bios_end;
        out->kernel_entry_pc = kernel_entry;
        out->kernel_end = payload_end;
        out->dtb_addr = dtb_addr;
        out->fw_dynamic_addr = fw_dyn_addr;
        out->initrd_start = initrd_start;
        out->initrd_end = initrd_end;
    }
    return true;
}


/* Minimal ISO9660 file reader (used by the standalone client to locate /boot/Image). */
typedef struct iso_ctx {
    FILE *f;
    uint64_t size;
} iso_ctx_t;

static bool iso_read_at(iso_ctx_t *c, uint64_t off, void *buf, size_t len) {
    if (c == NULL || off > c->size || (uint64_t)len > c->size - off) return false;
    if (fseek(c->f, (long)off, SEEK_SET) != 0) return false;
    return fread(buf, 1, len, c->f) == len;
}
static bool iso_name_eq(const uint8_t *name, uint8_t nlen, const char *target) {
    char tmp[128];
    size_t len = nlen;
    if (len >= sizeof(tmp)) return false;
    for (size_t i = 0; i < len; ++i) tmp[i] = (char)name[i];
    tmp[len] = '\0';
    char *semi = strchr(tmp, ';');
    if (semi) *semi = '\0';
    /* strip trailing dot/space */
    while (len > 0 && (tmp[len - 1] == '.' || tmp[len - 1] == ' ')) tmp[--len] = '\0';
    return strcasecmp(tmp, target) == 0;
}
static bool iso_read_dir_records(iso_ctx_t *c, uint32_t dir_lba, uint32_t dir_size,
                                 const char *want, uint32_t *out_lba, uint32_t *out_size, bool *is_dir) {
    uint8_t *buf = (uint8_t *)malloc(dir_size ? dir_size : 2048U);
    if (buf == NULL) return false;
    if (!iso_read_at(c, (uint64_t)dir_lba * 2048ULL, buf, dir_size)) { free(buf); return false; }
    size_t pos = 0;
    bool found = false;
    while (pos < dir_size) {
        uint8_t rl = buf[pos];
        if (rl == 0U) {
            pos = ((pos / 2048U) + 1U) * 2048U;
            continue;
        }
        if (pos + rl > dir_size) break;
        const uint8_t *rec = buf + pos;
        uint32_t lba = rd32(rec + 2);
        uint32_t size = rd32(rec + 10);
        uint8_t flags = rec[25];
        uint8_t nlen = rec[32];
        if (pos + 33U + nlen <= dir_size && nlen > 0) {
            const uint8_t *name = rec + 33;
            if (!(nlen == 1 && (name[0] == 0 || name[0] == 1))) {
                if (iso_name_eq(name, nlen, want)) {
                    *out_lba = lba;
                    *out_size = size;
                    *is_dir = (flags & 2U) != 0U;
                    found = true;
                    break;
                }
            }
        }
        pos += rl;
    }
    free(buf);
    return found;
}

uint8_t *aerovm_iso9660_read_file(const char *iso_path, const char *iso_file, size_t *out_len) {
    if (out_len) *out_len = 0;
    if (iso_path == NULL || iso_file == NULL) return NULL;
    iso_ctx_t c;
    memset(&c, 0, sizeof(c));
    c.f = fopen(iso_path, "rb");
    if (c.f == NULL) return NULL;
    fseek(c.f, 0, SEEK_END);
    long end = ftell(c.f);
    c.size = end > 0 ? (uint64_t)end : 0ULL;
    uint8_t pvd[2048];
    if (!iso_read_at(&c, 16ULL * 2048ULL, pvd, sizeof(pvd)) || memcmp(pvd + 1, "CD001", 5) != 0) {
        fclose(c.f);
        return NULL;
    }
    const uint8_t *root = pvd + 156;
    uint32_t dir_lba = rd32(root + 2);
    uint32_t dir_size = rd32(root + 10);
    /* Walk path components. */
    char path[512];
    strncpy(path, iso_file, sizeof(path) - 1);
    path[sizeof(path) - 1] = '\0';
    char *p = path;
    while (*p == '/') p++;
    uint32_t file_lba = 0, file_size = 0;
    bool found_dir = false;
    while (p != NULL && *p != '\0') {
        char *slash = strchr(p, '/');
        if (slash) *slash = '\0';
        uint32_t nl = 0, ns = 0;
        bool ndir = false;
        if (!iso_read_dir_records(&c, dir_lba, dir_size, p, &nl, &ns, &ndir)) {
            fclose(c.f);
            return NULL;
        }
        if (slash == NULL) {
            file_lba = nl;
            file_size = ns;
            found_dir = ndir;
            break;
        }
        if (!ndir) { fclose(c.f); return NULL; }
        dir_lba = nl;
        dir_size = ns;
        p = slash + 1;
    }
    if (file_lba == 0 || found_dir) { fclose(c.f); return NULL; }
    uint8_t *out = (uint8_t *)malloc(file_size ? file_size : 1U);
    if (out == NULL) { fclose(c.f); return NULL; }
    if (file_size > 0 && !iso_read_at(&c, (uint64_t)file_lba * 2048ULL, out, file_size)) {
        free(out);
        fclose(c.f);
        return NULL;
    }
    fclose(c.f);
    if (out_len) *out_len = file_size;
    return out;
}
