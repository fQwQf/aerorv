/*
 * Comprehensive Modular Feature & Zero-Intrusion Verification Suite:
 *   1. `--bios` M-mode firmware chain (`aerovm_boot_firmware_chain`):
 *      - Verifies M-mode entry (`a0=hartid, a1=dtb, a2=&fw_dynamic_info`), FDT header,
 *        `fw_dynamic_info` (`OSBI` v2, `next_addr = 0x80200000`, `next_mode = PRV_S`),
 *        and Guest M-mode SBI interception (`host_sbi_enabled == 0`) trapping S-mode
 *        `ecall` into guest `mtvec` rather than Host Tier-1 SBI.
 *   2. CLI QEMU Compatibility Shim & `--load FILE@ADDR` overlay loader:
 *      - Runs `qemu-system-riscv64` symlink with `-machine virt -nographic -m 64 -smp 2
 *        -bios ... -kernel ... -device loader,file=...,addr=0x80400000` plus `-no-reboot`.
 *   3. Trap-Time Lookaround RISC-V Semihosting (`aerovm_semihost.c`):
 *      - Verifies ordinary `ebreak` passes through untouched to guest `mtvec`;
 *      - Verifies `slli x0, x0, 0x1f; ebreak; srai x0, x0, 7` in both JIT and `--no-jit`
 *        modes across `SYS_WRITE0`, `SYS_GET_CMDLINE`, `SYS_HEAPINFO`, file I/O
 *        (`SYS_OPEN`/`SYS_WRITE`/`SYS_CLOSE`), and `SYS_EXIT_EXTENDED` propagating
 *        exact exit code `42` to CLI process exit.
 *   4. Dual-ISA GDB `<xi:include>` CSR Annexes (`riscv-csr.xml` & `loongarch-csr.xml`):
 *      - Verifies `qXfer:features:read:riscv-csr.xml` (`satp` reg 450) and
 *        `qXfer:features:read:loongarch-csr.xml` (`crmd` reg 68, `eentry` reg 80).
 *   5. Standalone Zero-Link Dynamic Plugin (`plugins/xthead_cv1800b_plugin.c` + `milkv-duo`):
 *      - Verifies XuanTie custom-0 (`0x0B`) `th.addsl`, `th.extu`, `th.rev`,
 *        `th.dcache.call`, `CSR_MCPUID (0xFC0)`, and `dw-wdt` MMIO.
 */
#if !defined(_WIN32)
#ifndef _XOPEN_SOURCE
#define _XOPEN_SOURCE 700
#endif
#endif

#include "aerovm.h"

#include <arpa/inet.h>
#include <assert.h>
#include <inttypes.h>
#include <netinet/in.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

static void wr32_le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static void wr64_le(uint8_t *p, uint64_t v) {
    wr32_le(p, (uint32_t)v); wr32_le(p + 4, (uint32_t)(v >> 32));
}

/* RISC-V instruction encoders */
static uint32_t rv_r(uint32_t op, uint32_t rd, uint32_t f3, uint32_t rs1, uint32_t rs2, uint32_t f7) {
    return op | (rd << 7) | (f3 << 12) | (rs1 << 15) | (rs2 << 20) | (f7 << 25);
}
static uint32_t rv_i(uint32_t op, uint32_t rd, uint32_t f3, uint32_t rs1, int32_t imm) {
    return op | (rd << 7) | (f3 << 12) | (rs1 << 15) | (((uint32_t)imm & 0xFFFU) << 20);
}
static uint32_t rv_s(uint32_t op, uint32_t f3, uint32_t rs1, uint32_t rs2, int32_t imm) {
    uint32_t u = (uint32_t)imm & 0xFFFU;
    return op | ((u & 0x1FU) << 7) | (f3 << 12) | (rs1 << 15) | (rs2 << 20) | ((u >> 5) << 25);
}
static uint32_t rv_u(uint32_t op, uint32_t rd, uint32_t imm20) {
    return op | (rd << 7) | (imm20 & 0xFFFFF000U);
}
static uint32_t rv_b(uint32_t f3, uint32_t rs1, uint32_t rs2, int32_t off) {
    uint32_t u = (uint32_t)off;
    return 0x63U | (((u >> 11) & 1U) << 7) | (((u >> 1) & 0xFU) << 8) |
           (f3 << 12) | (rs1 << 15) | (rs2 << 20) |
           (((u >> 5) & 0x3FU) << 25) | (((u >> 12) & 1U) << 31);
}

typedef struct {
    char buf[1024];
    size_t len;
} capture_buf_t;

static void uart_capture_cb(void *user, uint8_t ch) {
    capture_buf_t *c = (capture_buf_t *)user;
    if (c->len + 1U < sizeof(c->buf)) {
        c->buf[c->len++] = (char)ch;
        c->buf[c->len] = '\0';
    }
}

static void sh_capture_cb(void *user, const uint8_t *data, size_t len, bool is_stderr) {
    (void)is_stderr;
    capture_buf_t *c = (capture_buf_t *)user;
    for (size_t i = 0U; i < len && c->len + 1U < sizeof(c->buf); ++i) {
        c->buf[c->len++] = (char)data[i];
        c->buf[c->len] = '\0';
    }
}

/* Build M-mode mini-SBI firmware (`bios_dyn.bin`) + S-mode payload (`os.bin`) */
static void build_bios_and_smode_images(uint32_t *bios_out, size_t *bios_words,
                                         uint32_t *kern_out, size_t *kern_words) {
    memset(bios_out, 0, 64U * sizeof(uint32_t));
    size_t p = 0U;
    /* 0x00: bne a0, x0, +0x60 (park secondary hart at 0x60) */
    bios_out[p++] = rv_b(1U, 10U, 0U, 0x60);
    /* 0x04: lwu t0, 0(a1) -> FDT magic 0xedfe0dd0 (little-endian load of big-endian 0xd00dfeed) */
    bios_out[p++] = rv_i(0x03U, 5U, 6U, 11U, 0);
    /* 0x08: ld t1, 0(a2) -> fw_dynamic magic 0x4942534f ("OSBI") */
    bios_out[p++] = rv_i(0x03U, 6U, 3U, 12U, 0);
    /* 0x0C: ld t2, 16(a2) -> next_addr (0x80200000) */
    bios_out[p++] = rv_i(0x03U, 7U, 3U, 12U, 16);
    /* 0x10: Save (fdt_magic ^ fw_dyn_magic) into mscratch (0x340) */
    bios_out[p++] = rv_r(0x33U, 5U, 4U, 5U, 6U, 0U);      /* xor t0, t0, t1 */
    bios_out[p++] = rv_i(0x73U, 0U, 1U, 5U, 0x340);       /* csrw mscratch, t0 */
    /* 0x18: auipc t0, 0; addi t0, t0, (0x80 - 0x18) = 0x68; csrw mtvec(0x305), t0 */
    bios_out[p++] = rv_u(0x17U, 5U, 0U);
    bios_out[p++] = rv_i(0x13U, 5U, 0U, 5U, 0x68);
    bios_out[p++] = rv_i(0x73U, 0U, 1U, 5U, 0x305);
    /* 0x24: csrw mepc(0x341), t2 (next_addr from fw_dynamic_info!) */
    bios_out[p++] = rv_i(0x73U, 0U, 1U, 7U, 0x341);
    /* 0x28: li t0, 0x800 (MPP = S); csrw mstatus(0x300), t0 */
    bios_out[p++] = rv_u(0x37U, 5U, 0x1000U);
    bios_out[p++] = rv_i(0x13U, 5U, 0U, 5U, -2048); /* 0x1000 - 2048 = 0x800 */
    bios_out[p++] = rv_i(0x73U, 0U, 1U, 5U, 0x300);
    /* 0x34: li a0, 0; mret */
    bios_out[p++] = rv_i(0x13U, 10U, 0U, 0U, 0);
    bios_out[p++] = 0x30200073U; /* mret */

    /* 0x60 (word 24): secondary hart park loop: wfi; j -4 */
    bios_out[24] = 0x10500073U; /* wfi */
    bios_out[25] = 0xFFDFF06FU; /* jal x0, -4 */

    /* 0x80 (word 32): M-mode mtvec handler */
    size_t t = 32U;
    bios_out[t++] = rv_i(0x73U, 5U, 2U, 0U, 0x341); /* csrr t0, mepc */
    bios_out[t++] = rv_i(0x13U, 5U, 0U, 5U, 4);     /* addi t0, t0, 4 */
    bios_out[t++] = rv_i(0x73U, 0U, 1U, 5U, 0x341); /* csrw mepc, t0 */
    bios_out[t++] = rv_i(0x13U, 6U, 0U, 0U, 1);     /* li t1, 1 (putchar) */
    bios_out[t++] = rv_b(1U, 17U, 6U, 16);          /* bne a7, t1, +16 */
    bios_out[t++] = rv_u(0x37U, 7U, 0x10000000U);   /* lui t2, 0x10000 (UART) */
    bios_out[t++] = rv_s(0x23U, 0U, 7U, 10U, 0);    /* sb a0, 0(t2) */
    bios_out[t++] = 0x30200073U;                    /* mret */
    bios_out[t++] = rv_i(0x13U, 6U, 0U, 0U, 9);     /* li t1, 9 (read mscratch proof) */
    bios_out[t++] = rv_b(1U, 17U, 6U, 12);          /* bne a7, t1, +12 */
    bios_out[t++] = rv_i(0x73U, 10U, 2U, 0U, 0x340);/* csrr a0, mscratch */
    bios_out[t++] = 0x30200073U;                    /* mret */
    /* Shutdown via SiFive syscon 0x00100000 = 0x5555 */
    bios_out[t++] = rv_u(0x37U, 7U, 0x00100000U);   /* lui t2, 0x100 */
    bios_out[t++] = rv_u(0x37U, 6U, 0x00005000U);
    bios_out[t++] = rv_i(0x13U, 6U, 0U, 6U, 0x555); /* li t1, 0x5555 */
    bios_out[t++] = rv_s(0x23U, 2U, 7U, 6U, 0);     /* sw t1, 0(t2) */
    bios_out[t++] = 0x10500073U;                    /* wfi */
    *bios_words = t;

    /* S-mode kernel @ 0x80200000 */
    size_t k = 0U;
    kern_out[k++] = rv_i(0x13U, 17U, 0U, 0U, 9);    /* li a7, 9 */
    kern_out[k++] = 0x00000073U;                    /* ecall -> Guest M-mode mtvec! */
    kern_out[k++] = rv_i(0x13U, 28U, 0U, 10U, 0);   /* mv t3, a0 */
    /* Emit 'M' */
    kern_out[k++] = rv_i(0x13U, 10U, 0U, 0U, 'M');
    kern_out[k++] = rv_i(0x13U, 17U, 0U, 0U, 1);
    kern_out[k++] = 0x00000073U;
    /* Emit 'S' */
    kern_out[k++] = rv_i(0x13U, 10U, 0U, 0U, 'S');
    kern_out[k++] = rv_i(0x13U, 17U, 0U, 0U, 1);
    kern_out[k++] = 0x00000073U;
    /* Read byte from --load overlay at 0x80400000 (auipc + 0x200000) and emit it */
    kern_out[k++] = rv_u(0x17U, 5U, 0x00200000U);   /* auipc t0, 0x200 (0x80200024 + 0x200000) */
    kern_out[k++] = rv_i(0x03U, 10U, 4U, 5U, -36);  /* lbu a0, -36(t0) -> 0x80400000! */
    kern_out[k++] = rv_i(0x13U, 17U, 0U, 0U, 1);
    kern_out[k++] = 0x00000073U;
    /* Shutdown (a7 = 8) */
    kern_out[k++] = rv_i(0x13U, 17U, 0U, 0U, 8);
    kern_out[k++] = 0x00000073U;
    *kern_words = k;
}

static void test_bios_chain_and_qemu_shim(const char *cli_bin) {
    uint32_t bios_w[64], kern_w[32];
    size_t bw = 0U, kw = 0U;
    build_bios_and_smode_images(bios_w, &bw, kern_w, &kw);

    /* 1. Direct libaerovm API test */
    aerovm_machine_t *m = aerovm_create(0x80000000ULL, 64ULL * 1024ULL * 1024ULL, 2U);
    assert(m != NULL);
    aerovm_plic_t *plic = aerovm_plic_create(2);
    aerovm_plic_bind_machine(plic, m);
    aerovm_uart_t *uart = aerovm_uart_create(plic, AEROVM_UART_IRQ, 0x10000000ULL);
    aerovm_clint_dev_t *clint = aerovm_clint_dev_create(2U);
    aerovm_syscon_t *syscon = aerovm_syscon_create();
    capture_buf_t cap = { {0}, 0U };
    aerovm_uart_set_tx_callback(uart, uart_capture_cb, &cap);
    aerovm_machine_add_device(m, aerovm_uart_device(uart));
    aerovm_machine_add_device(m, aerovm_clint_dev_device(clint));
    aerovm_machine_add_device(m, aerovm_syscon_device(syscon));

    aerovm_firmware_boot_config_t fbc;
    memset(&fbc, 0, sizeof(fbc));
    fbc.bios = bios_w;
    fbc.bios_len = bw * sizeof(uint32_t);
    fbc.kernel = kern_w;
    fbc.kernel_len = kw * sizeof(uint32_t);
    fbc.bootargs = "console=ttyS0";
    fbc.num_harts = 2U;
    fbc.clear_ram = true;
    aerovm_firmware_boot_result_t fbr;
    assert(aerovm_boot_firmware_chain(m, 0U, &fbc, &fbr));
    assert(fbr.bios_entry_pc == 0x80000000ULL);
    assert(fbr.kernel_entry_pc == 0x80200000ULL);
    assert(aerovm_get_privilege(m, 0U) == 3); /* M-mode */

    uint8_t plus = (uint8_t)'+';
    assert(aerovm_ram_write(m, 0x80400000ULL, &plus, 1U));

    aerovm_control_options_t copts;
    memset(&copts, 0, sizeof(copts));
    copts.external_plic = plic;
    copts.external_clint = aerovm_clint_dev_hart_params(clint, 0U);
    copts.external_clint_dev = clint;
    copts.external_uart = uart;
    copts.external_syscon = syscon;
    copts.uart_tx = uart_capture_cb;
    copts.uart_user = &cap;
    copts.uart_base = 0x10000000ULL;
    copts.plic_base = AEROVM_PLIC_BASE_ADDR;
    copts.enable_uart = true;
    copts.enable_plic = true;
    copts.wfi_wait = true;
    copts.max_steps = 1000000LL;
    copts.chunk_steps = 4096;

    aerovm_control_t *ctl = aerovm_control_create(m, &copts);
    assert(ctl != NULL);
    aerovm_control_result_t res;
    assert(aerovm_control_run(ctl, &res) == 0);
    assert(strcmp(cap.buf, "MS+") == 0);
    /* Verify guest M-mode firmware computed (0xedfe0dd0 ^ 0x4942534f) = 0xa4bc5e9f in t3 (x28)! */
    assert((aerovm_get_reg(m, 0U, 28U) & 0xFFFFFFFFULL) == (0xedfe0dd0ULL ^ 0x4942534fULL));

    aerovm_control_destroy(ctl);
    aerovm_syscon_destroy(syscon);
    aerovm_clint_dev_destroy(clint);
    aerovm_uart_destroy(uart);
    aerovm_plic_destroy(plic);
    aerovm_destroy(m);

    /* 2. End-to-end CLI test via QEMU symlink (`qemu-system-riscv64 -machine virt -nographic ...`) */
    char tmpdir[] = "/tmp/aerovm_modtest_XXXXXX";
    assert(mkdtemp(tmpdir) != NULL);
    char bios_p[256], kern_p[256], ovl_p[256], qlink_p[256], out_p[256];
    snprintf(bios_p, sizeof(bios_p), "%s/bios.bin", tmpdir);
    snprintf(kern_p, sizeof(kern_p), "%s/os.bin", tmpdir);
    snprintf(ovl_p, sizeof(ovl_p), "%s/ovl.bin", tmpdir);
    snprintf(qlink_p, sizeof(qlink_p), "%s/qemu-system-riscv64", tmpdir);
    snprintf(out_p, sizeof(out_p), "%s/out.txt", tmpdir);

    FILE *f = fopen(bios_p, "wb"); assert(f); fwrite(bios_w, 4U, bw, f); fclose(f);
    f = fopen(kern_p, "wb"); assert(f); fwrite(kern_w, 4U, kw, f); fclose(f);
    f = fopen(ovl_p, "wb"); assert(f); fwrite("!", 1U, 1U, f); fclose(f);

    char *abs_cli = realpath(cli_bin, NULL);
    assert(abs_cli != NULL);
    assert(symlink(abs_cli, qlink_p) == 0);
    free(abs_cli);

    char cmd[2048];
    snprintf(cmd, sizeof(cmd),
             "\"%s\" -machine virt,aclint=on -nographic -m 64 -smp cpus=2,cores=2 "
             "-bios \"%s\" -kernel \"%s\" -device \"loader,file=%s,addr=0x80400000\" "
             "-no-reboot > \"%s\" 2>&1",
             qlink_p, bios_p, kern_p, ovl_p, out_p);
    int rc = system(cmd);
    assert(WIFEXITED(rc) && WEXITSTATUS(rc) == 0);

    char obuf[128] = {0};
    f = fopen(out_p, "rb"); assert(f);
    size_t n = fread(obuf, 1U, sizeof(obuf) - 1U, f);
    fclose(f);
    obuf[n] = '\0';
    assert(strcmp(obuf, "MS!") == 0);

    unlink(bios_p); unlink(kern_p); unlink(ovl_p); unlink(qlink_p); unlink(out_p);
    rmdir(tmpdir);
}

static void run_semihost_parity_mode(bool enable_jit, const char *cli_bin) {
    char tmpdir[] = "/tmp/aerovm_shtest_XXXXXX";
    assert(mkdtemp(tmpdir) != NULL);
    char io_file[256], bin_file[256];
    snprintf(io_file, sizeof(io_file), "%s/data.txt", tmpdir);
    snprintf(bin_file, sizeof(bin_file), "%s/sh.bin", tmpdir);

    uint8_t img[4096];
    memset(img, 0, sizeof(img));

    memcpy(img + 0x400, "SH_OK", 6U);
    size_t flen = strlen(io_file);
    memcpy(img + 0x420, io_file, flen + 1U);
    wr64_le(img + 0x480, 0x80000420ULL);
    wr64_le(img + 0x488, 4ULL); /* mode "w" */
    wr64_le(img + 0x490, (uint64_t)flen);

    wr64_le(img + 0x4A8, 0x80000400ULL);
    wr64_le(img + 0x4B0, 5ULL);

    wr64_le(img + 0x4E0, 0x80000500ULL);
    memset(img + 0x500, 0xAA, 32U);

    wr64_le(img + 0x540, 0x80000560ULL);
    wr64_le(img + 0x548, 64ULL);

    wr64_le(img + 0x5C0, 0x20026ULL);
    wr64_le(img + 0x5C8, 42ULL);

    uint32_t *code = (uint32_t *)img;
    size_t c = 0U;
    /* Base pointer s0 (x8) = PC at word 0 (0x0000000080000000) via AUIPC (avoids LUI sign-ext!) */
    code[c++] = rv_u(0x17U, 8U, 0U);             /* auipc s0, 0 -> 0x80000000 */
    /* Install mtvec at s0 + 0x200 (0x80000200, word 128) */
    code[c++] = rv_i(0x13U, 5U, 0U, 8U, 0x200);  /* addi t0, s0, 0x200 */
    code[c++] = rv_i(0x73U, 0U, 1U, 5U, 0x305);  /* csrw mtvec, t0 */
    /* Execute a plain EBREAK (NOT preceded by slli x0,x0,0x1f!) -> MUST hit mtvec! */
    code[c++] = rv_i(0x13U, 0U, 0U, 0U, 0);
    code[c++] = 0x00100073U; /* plain ebreak */
    code[c++] = rv_i(0x13U, 0U, 0U, 0U, 0);

    /* 1) SYS_HEAPINFO (0x16), a1 = 0x800004E0 */
    code[c++] = rv_i(0x13U, 10U, 0U, 0U, 0x16);
    code[c++] = rv_i(0x13U, 11U, 0U, 8U, 0x4E0);
    code[c++] = 0x01F01013U; code[c++] = 0x00100073U; code[c++] = 0x40705013U;

    /* 2) SYS_WRITE0 (0x04), a1 = 0x80000400 */
    code[c++] = rv_i(0x13U, 10U, 0U, 0U, 0x04);
    code[c++] = rv_i(0x13U, 11U, 0U, 8U, 0x400);
    code[c++] = 0x01F01013U; code[c++] = 0x00100073U; code[c++] = 0x40705013U;

    /* 3) SYS_GET_CMDLINE (0x15), a1 = 0x80000540 */
    code[c++] = rv_i(0x13U, 10U, 0U, 0U, 0x15);
    code[c++] = rv_i(0x13U, 11U, 0U, 8U, 0x540);
    code[c++] = 0x01F01013U; code[c++] = 0x00100073U; code[c++] = 0x40705013U;

    /* 4) SYS_OPEN (0x01), a1 = 0x80000480 -> store handle into 0x4A0 and 0x4C0 */
    code[c++] = rv_i(0x13U, 10U, 0U, 0U, 0x01);
    code[c++] = rv_i(0x13U, 11U, 0U, 8U, 0x480);
    code[c++] = 0x01F01013U; code[c++] = 0x00100073U; code[c++] = 0x40705013U;
    code[c++] = rv_s(0x23U, 3U, 8U, 10U, 0x4A0); /* sd a0, 0x4A0(s0) */
    code[c++] = rv_s(0x23U, 3U, 8U, 10U, 0x4C0); /* sd a0, 0x4C0(s0) */

    /* 5) SYS_WRITE (0x05), a1 = 0x800004A0 */
    code[c++] = rv_i(0x13U, 10U, 0U, 0U, 0x05);
    code[c++] = rv_i(0x13U, 11U, 0U, 8U, 0x4A0);
    code[c++] = 0x01F01013U; code[c++] = 0x00100073U; code[c++] = 0x40705013U;

    /* 6) SYS_CLOSE (0x02), a1 = 0x800004C0 */
    code[c++] = rv_i(0x13U, 10U, 0U, 0U, 0x02);
    code[c++] = rv_i(0x13U, 11U, 0U, 8U, 0x4C0);
    code[c++] = 0x01F01013U; code[c++] = 0x00100073U; code[c++] = 0x40705013U;

    /* 7) SYS_EXIT_EXTENDED (0x20), a1 = 0x800005C0 -> exit code 42! */
    code[c++] = rv_i(0x13U, 10U, 0U, 0U, 0x20);
    code[c++] = rv_i(0x13U, 11U, 0U, 8U, 0x5C0);
    code[c++] = 0x01F01013U; code[c++] = 0x00100073U; code[c++] = 0x40705013U;

    /* mtvec @ +0x200 (word 128): mark x29 = 0x777, mepc += 4, mret */
    code[128] = rv_i(0x13U, 29U, 0U, 0U, 0x777);
    code[129] = rv_i(0x73U, 5U, 2U, 0U, 0x341);
    code[130] = rv_i(0x13U, 5U, 0U, 5U, 4);
    code[131] = rv_i(0x73U, 0U, 1U, 5U, 0x341);
    code[132] = 0x30200073U;

    /* Run via libaerovm API */
    aerovm_machine_t *m = aerovm_create(0x80000000ULL, 16ULL * 1024ULL * 1024ULL, 1U);
    assert(m != NULL);
    aerovm_set_jit_enabled(m, enable_jit);
    assert(aerovm_ram_write(m, 0x80000000ULL, img, sizeof(img)));
    aerovm_reset(m, 0U, 0x80000000ULL);

    aerovm_semihost_t *sh = aerovm_semihost_create(m, NULL, "arg_alpha=123", true);
    assert(sh != NULL);
    capture_buf_t cap = { {0}, 0U };
    aerovm_semihost_set_write_cb(sh, sh_capture_cb, &cap);

    aerovm_slice_result_t sres;
    for (int iter = 0; iter < 32 && !aerovm_semihost_has_exited(sh); ++iter) {
        (void)aerovm_run_slice(m, 0U, 10000, NULL, &sres);
    }
    assert(aerovm_semihost_has_exited(sh));
    assert(aerovm_semihost_exit_code(sh) == 42);
    assert(aerovm_get_reg(m, 0U, 29U) == 0x777ULL); /* plain EBREAK still hit mtvec! */
    assert(strcmp(cap.buf, "SH_OK") == 0);

    uint64_t heap_w0 = 1ULL;
    assert(aerovm_ram_read(m, 0x80000500ULL, &heap_w0, 8U) && heap_w0 == 0ULL);
    char cmd_out[32] = {0};
    assert(aerovm_ram_read(m, 0x80000560ULL, cmd_out, 14U));
    assert(strcmp(cmd_out, "arg_alpha=123") == 0);

    char fdata[16] = {0};
    FILE *fp = fopen(io_file, "rb");
    assert(fp != NULL);
    assert(fread(fdata, 1U, 5U, fp) == 5U);
    fclose(fp);
    assert(strcmp(fdata, "SH_OK") == 0);
    unlink(io_file);

    aerovm_semihost_destroy(sh);
    aerovm_destroy(m);

    /* Also verify CLI `-semihosting-config enable=on,arg=cli_test` returns exit code 42! */
    if (enable_jit && cli_bin != NULL) {
        fp = fopen(bin_file, "wb");
        assert(fp != NULL);
        fwrite(img, 1U, sizeof(img), fp);
        fclose(fp);

        char cmd[1024];
        snprintf(cmd, sizeof(cmd),
                 "\"%s\" --raw \"%s\" -semihosting-config enable=on,arg=cli_test > /dev/null",
                 cli_bin, bin_file);
        int rc = system(cmd);
        assert(WIFEXITED(rc) && WEXITSTATUS(rc) == 42);
        unlink(io_file);
        unlink(bin_file);
    }
    rmdir(tmpdir);
}

/* Minimal RSP packet helpers for GDB CSR annex verification */
typedef struct {
    aerovm_control_t *ctl;
} gdb_worker_t;

static void *gdb_worker_fn(void *arg) {
    gdb_worker_t *w = (gdb_worker_t *)arg;
    aerovm_control_result_t r;
    (void)aerovm_control_run(w->ctl, &r);
    return NULL;
}

static void rsp_tx(int fd, const char *payload, bool no_ack) {
    uint8_t csum = 0U;
    for (const char *p = payload; *p; ++p) csum = (uint8_t)(csum + (uint8_t)*p);
    char pkt[512];
    int n = snprintf(pkt, sizeof(pkt), "$%s#%02x", payload, csum);
    assert(send(fd, pkt, (size_t)n, 0) == n);
    if (!no_ack) {
        char ack = 0;
        assert(recv(fd, &ack, 1, 0) == 1 && ack == '+');
    }
}

static void rsp_rx(int fd, char *out, size_t cap, bool no_ack) {
    char ch = 0;
    do { assert(recv(fd, &ch, 1, 0) == 1); } while (ch != '$');
    size_t pos = 0U;
    while (pos + 1U < cap) {
        assert(recv(fd, &ch, 1, 0) == 1);
        if (ch == '#') break;
        if (ch == '}') {
            assert(recv(fd, &ch, 1, 0) == 1);
            ch ^= 0x20;
        }
        out[pos++] = ch;
    }
    out[pos] = '\0';
    char cks[2];
    assert(recv(fd, &cks[0], 1, 0) == 1);
    assert(recv(fd, &cks[1], 1, 0) == 1);
    if (!no_ack) {
        char plus = '+';
        assert(send(fd, &plus, 1, 0) == 1);
    }
}

static void test_gdb_dual_isa_csr_xml(void) {
    for (int arch_i = 0; arch_i < 2; ++arch_i) {
        aerovm_arch_t arch = (arch_i == 0) ? AEROVM_ARCH_RISCV64 : AEROVM_ARCH_LOONGARCH64;
        aerovm_machine_t *m = aerovm_create_arch(arch, 0x80000000ULL, 16ULL * 1024ULL * 1024ULL, 1U);
        assert(m != NULL);
        uint32_t nop = (arch == AEROVM_ARCH_RISCV64) ? 0x00000013U : 0x03400000U;
        assert(aerovm_ram_write(m, 0x80000000ULL, &nop, 4U));

        aerovm_control_options_t co;
        memset(&co, 0, sizeof(co));
        co.max_steps = 1000LL;
        co.chunk_steps = 64;
        aerovm_control_t *ctl = aerovm_control_create(m, &co);
        assert(ctl != NULL);
        aerovm_control_reset(ctl, 0x80000000ULL);
        aerovm_set_hart_state(m, 0U, 2);

        aerovm_gdb_t *gdb = aerovm_gdb_create(m, ctl, "127.0.0.1", 0U, true);
        assert(gdb != NULL);
        aerovm_control_set_gdb(ctl, gdb);

        gdb_worker_t gw = { ctl };
        pthread_t th;
        assert(pthread_create(&th, NULL, gdb_worker_fn, &gw) == 0);

        int fd = socket(AF_INET, SOCK_STREAM, 0);
        struct sockaddr_in sa;
        memset(&sa, 0, sizeof(sa));
        sa.sin_family = AF_INET;
        sa.sin_port = htons(aerovm_gdb_port(gdb));
        sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        assert(connect(fd, (struct sockaddr *)&sa, sizeof(sa)) == 0);

        char reply[4096];
        rsp_tx(fd, "QStartNoAckMode", false);
        rsp_rx(fd, reply, sizeof(reply), false);
        assert(strcmp(reply, "OK") == 0);

        rsp_tx(fd, "qXfer:features:read:target.xml:0,fff", true);
        rsp_rx(fd, reply, sizeof(reply), true);
        assert(reply[0] == 'l');

        if (arch == AEROVM_ARCH_RISCV64) {
            assert(strstr(reply, "riscv-csr.xml") != NULL);
            rsp_tx(fd, "qXfer:features:read:riscv-csr.xml:0,fff", true);
            rsp_rx(fd, reply, sizeof(reply), true);
            assert(reply[0] == 'l' && strstr(reply, "org.gnu.gdb.riscv.csr") != NULL);
            assert(strstr(reply, "name=\"satp\"") != NULL);
        } else {
            assert(strstr(reply, "loongarch-csr.xml") != NULL);
            rsp_tx(fd, "qXfer:features:read:loongarch-csr.xml:0,fff", true);
            rsp_rx(fd, reply, sizeof(reply), true);
            assert(reply[0] == 'l' && strstr(reply, "org.gnu.gdb.loongarch.csr") != NULL);
            assert(strstr(reply, "name=\"eentry\"") != NULL);
            /* Write & read LA64 CSR EENTRY (CSR 0xC => regnum 68 + 12 = 80 = 0x50) */
            rsp_tx(fd, "P50=0010009000000090", true);
            rsp_rx(fd, reply, sizeof(reply), true);
            assert(strcmp(reply, "OK") == 0);
            rsp_tx(fd, "p50", true);
            rsp_rx(fd, reply, sizeof(reply), true);
            assert(strcmp(reply, "0010009000000090") == 0);
        }

        rsp_tx(fd, "k", true);
        close(fd);
        pthread_join(th, NULL);
        aerovm_gdb_destroy(gdb);
        aerovm_control_destroy(ctl);
        aerovm_destroy(m);
    }
}

static void test_xthead_cv1800b_plugin(const char *plugin_so) {
    assert(aerovm_plugin_load(plugin_so, ""));
    const aerovm_board_desc_t *bd = aerovm_board_find("milkv-duo");
    assert(bd != NULL);
    assert(bd->uart_base == 0x04140000ULL);

    aerovm_machine_t *m = aerovm_create(bd->ram_base, bd->default_ram_size, bd->default_harts);
    assert(m != NULL);
    assert(aerovm_board_apply_machine(bd, m, NULL));
    aerovm_plic_t *plic = aerovm_plic_create((int)bd->default_harts);
    aerovm_plic_bind_machine(plic, m);
    assert(aerovm_notify_machine_init(m, plic));
    (void)aerovm_board_apply_devices(bd, m, plic);

    uint32_t prog[16];
    size_t p = 0U;
    prog[p++] = rv_u(0x37U, 5U, 0x00001000U);                   /* li x5, 0x1000 */
    prog[p++] = rv_i(0x13U, 6U, 0U, 0U, 0x23);                  /* li x6, 0x23 */
    prog[p++] = 0x0BU | (7U << 7) | (1U << 12) | (5U << 15) | (6U << 20) | (2U << 25); /* th.addsl x7,x5,x6,2 */
    prog[p++] = 0x0BU | (8U << 7) | (3U << 12) | (7U << 15) | (4U << 20) | (11U << 26);/* th.extu x8,x7,11,4 */
    prog[p++] = 0x0BU | (9U << 7) | (1U << 12) | (7U << 15) | (0x820U << 20);          /* th.rev x9,x7 */
    prog[p++] = 0x0010000BU;                                    /* th.dcache.call */
    prog[p++] = rv_i(0x73U, 11U, 2U, 0U, 0xFC0);                /* csrr x11, mcpuid */
    prog[p++] = rv_u(0x37U, 13U, 0x03010000U);                  /* lui x13, 0x03010 */
    prog[p++] = rv_i(0x03U, 12U, 2U, 13U, 0xFC);                /* lw x12, 0xFC(x13) */
    prog[p++] = rv_i(0x13U, 10U, 0U, 0U, 0);                    /* li a0, 0 */
    prog[p++] = 0x00000073U;                                    /* ecall */

    assert(aerovm_ram_write(m, 0x80000000ULL, prog, p * sizeof(uint32_t)));
    aerovm_reset(m, 0U, 0x80000000ULL);
    aerovm_set_hart_state(m, 0U, 2);
    aerovm_set_hart_state(m, 1U, 1);

    aerovm_control_options_t co;
    memset(&co, 0, sizeof(co));
    co.external_plic = plic;
    co.plic_base = 0x70000000ULL;
    co.enable_plic = true;
    co.max_steps = 10000LL;
    co.chunk_steps = 256;
    aerovm_control_t *ctl = aerovm_control_create(m, &co);
    aerovm_control_result_t r;
    assert(aerovm_control_run(ctl, &r) == 0);

    assert(aerovm_get_reg(m, 0U, 7U) == 0x108CULL);
    assert(aerovm_get_reg(m, 0U, 8U) == 0x08ULL);
    assert(aerovm_get_reg(m, 0U, 9U) == 0x8C10000000000000ULL);
    assert(aerovm_get_reg(m, 0U, 11U) == 0x04000000ULL);
    assert((uint32_t)aerovm_get_reg(m, 0U, 12U) == 0x44570120U);

    aerovm_control_destroy(ctl);
    aerovm_plic_destroy(plic);
    aerovm_destroy(m);
}

int main(int argc, char **argv) {
    assert(argc >= 3);
    const char *cli_bin = argv[1];
    const char *plugin_so = argv[2];

    test_bios_chain_and_qemu_shim(cli_bin);
    run_semihost_parity_mode(false, NULL);
    run_semihost_parity_mode(true, cli_bin);
    test_gdb_dual_isa_csr_xml();
    test_xthead_cv1800b_plugin(plugin_so);

    printf("MODULAR_FEATURES_TEST_OK\n");
    return 0;
}
