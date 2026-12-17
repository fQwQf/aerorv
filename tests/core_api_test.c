#include "ocriscv.h"
#include <stdio.h>
#include <string.h>

static uint32_t addi(unsigned rd, unsigned rs1, int imm) {
    return (((uint32_t)imm & 0xfffu) << 20) | (rs1 << 15) | (0u << 12) | (rd << 7) | 0x13u;
}
static uint32_t lui(unsigned rd, uint32_t imm20) {
    return (imm20 << 12) | (rd << 7) | 0x37u;
}
static uint32_t sw(unsigned rs2, unsigned rs1, int imm) {
    uint32_t u = (uint32_t)imm;
    return (((u >> 5) & 0x7fu) << 25) | (rs2 << 20) | (rs1 << 15) |
           (2u << 12) | ((u & 0x1fu) << 7) | 0x23u;
}
static uint32_t bne(unsigned rs1, unsigned rs2, int off) {
    uint32_t u = (uint32_t)off;
    return (((u >> 12) & 1u) << 31) | (((u >> 5) & 0x3fu) << 25) |
           (rs2 << 20) | (rs1 << 15) | (1u << 12) |
           (((u >> 1) & 0xfu) << 8) | (((u >> 11) & 1u) << 7) | 0x63u;
}

int main(void) {
    const uint64_t base = 0x80000000ULL;
    ocriscv_machine_t *m = ocriscv_create(base, 1ULL << 20, 1U);
    if (m == NULL) {
        fprintf(stderr, "core_api_test: create failed\n");
        return 1;
    }
    uint32_t prog[] = {
        addi(5, 0, 100),     /* x5 = 100 */
        addi(6, 0, 0),       /* x6 = 0 */
        addi(6, 6, 1),       /* loop: x6++ */
        addi(5, 5, -1),      /* x5-- */
        bne(5, 0, -8),       /* bne x5,x0,loop (pc-8 = addi x6) */
        addi(10, 0, 7),      /* a0 = 7 */
        0x00000073u,         /* ecall */
        lui(7, 0x10000u),    /* x7 = 0x10000000 UART THR */
        addi(8, 0, 'A'),
        sw(8, 7, 0),         /* store -> MMIO exit */
    };
    if (!ocriscv_ram_write(m, base, prog, sizeof(prog))) {
        fprintf(stderr, "core_api_test: ram write failed\n");
        return 1;
    }
    uint32_t check = 0;
    if (!ocriscv_ram_read(m, base + 4U, &check, sizeof(check)) || check != prog[1]) {
        fprintf(stderr, "core_api_test: ram readback failed\n");
        return 1;
    }
    ocriscv_reset(m, 0U, base);
    ocriscv_slice_result_t res;
    int64_t steps = 0;
    int rc = 0;
    for (int i = 0; i < 1000; ++i) {
        rc = ocriscv_run_slice(m, 0U, 256, NULL, &res);
        steps += res.steps_executed;
        if (rc == OCRISCV_EXIT_ECALL) break;
        if (rc != OCRISCV_EXIT_BUDGET) {
            fprintf(stderr, "core_api_test: unexpected exit %d at steps=%lld\n", rc, (long long)steps);
            return 1;
        }
    }
    if (rc != OCRISCV_EXIT_ECALL || ocriscv_get_reg(m, 0U, 6U) != 100U ||
        ocriscv_get_reg(m, 0U, 10U) != 7U) {
        fprintf(stderr, "core_api_test: loop/ecall failed rc=%d x6=%llu a0=%llu\n",
                rc, (unsigned long long)ocriscv_get_reg(m, 0U, 6U),
                (unsigned long long)ocriscv_get_reg(m, 0U, 10U));
        return 1;
    }
    ocriscv_reset(m, 0U, base + 7U * 4U);
    bool saw_mmio = false;
    for (int i = 0; i < 100; ++i) {
        rc = ocriscv_run_slice(m, 0U, 32, NULL, &res);
        if (rc == OCRISCV_EXIT_MMIO_WRITE) {
            if (res.mmio_phys_addr != 0x10000000ULL || (res.mmio_write_val & 0xffU) != 'A') {
                fprintf(stderr, "core_api_test: bad MMIO write %llx %llu\n",
                        (unsigned long long)res.mmio_phys_addr,
                        (unsigned long long)res.mmio_write_val);
                return 1;
            }
            saw_mmio = true;
            if (ocriscv_complete_mmio(m, 0U, 0ULL, false, 0ULL, 0ULL)) {
                fprintf(stderr, "core_api_test: complete_mmio reported unhandled trap\n");
                return 1;
            }
            continue;
        }
        if (rc == OCRISCV_EXIT_BUDGET) continue;
        break;
    }
    if (!saw_mmio) {
        fprintf(stderr, "core_api_test: MMIO exit not observed\n");
        return 1;
    }
    ocriscv_destroy(m);
    printf("CORE_API_TEST_OK\n");
    return 0;
}
