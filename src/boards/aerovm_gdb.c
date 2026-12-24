/*
 * Pure-C11 GDB Remote Serial Protocol (RSP) Stub for AeroVM.
 *
 * Compatible with riscv64-unknown-elf-gdb, riscv64-linux-gnu-gdb, gdb-multiarch,
 * and LLDB (`target remote :1234`):
 *   - qXfer:features:read:target.xml (`riscv:rv64`: GPRs x0..x31 + pc, FP64 f0..f31, CSRs)
 *   - g/G, p/P, m/M (side-effect-free virtual & physical memory + SMC JIT invalidation)
 *   - Z0/z0 & Z1/z1 breakpoints (works on RAM, SRAM, BootROM & read-only UEFI PFlash)
 *   - s / vCont;s single-stepping, c / vCont;c full-speed JIT continuation, Ctrl-C (0x03)
 *   - Multi-hart thread enumeration & selection (qfThreadInfo, Hg/Hc, T)
 */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

#include "aerovm.h"

#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if !defined(_WIN32)
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#define GDB_MAX_BPS        64U
#define GDB_PKT_CAP        16384U
#define GDB_CSR_BASE       66U
#define GDB_LA64_CSR_BASE  68U
#define GDB_LA64_CSR_LIMIT 0x200U

static const char k_riscv64_target_xml[] =
    "<?xml version=\"1.0\"?>\n"
    "<!DOCTYPE target SYSTEM \"gdb-target.dtd\">\n"
    "<target version=\"1.0\">\n"
    "  <architecture>riscv:rv64</architecture>\n"
    "  <feature name=\"org.gnu.gdb.riscv.cpu\">\n"
    "    <reg name=\"zero\" bitsize=\"64\" type=\"int\" regnum=\"0\"/>\n"
    "    <reg name=\"ra\" bitsize=\"64\" type=\"code_ptr\"/>\n"
    "    <reg name=\"sp\" bitsize=\"64\" type=\"data_ptr\"/>\n"
    "    <reg name=\"gp\" bitsize=\"64\" type=\"data_ptr\"/>\n"
    "    <reg name=\"tp\" bitsize=\"64\" type=\"data_ptr\"/>\n"
    "    <reg name=\"t0\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"t1\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"t2\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"fp\" bitsize=\"64\" type=\"data_ptr\"/>\n"
    "    <reg name=\"s1\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"a0\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"a1\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"a2\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"a3\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"a4\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"a5\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"a6\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"a7\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"s2\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"s3\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"s4\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"s5\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"s6\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"s7\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"s8\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"s9\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"s10\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"s11\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"t3\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"t4\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"t5\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"t6\" bitsize=\"64\" type=\"int\"/>\n"
    "    <reg name=\"pc\" bitsize=\"64\" type=\"code_ptr\" regnum=\"32\"/>\n"
    "  </feature>\n"
    "  <feature name=\"org.gnu.gdb.riscv.fpu\">\n"
    "    <reg name=\"ft0\" bitsize=\"64\" type=\"ieee_double\" regnum=\"33\"/>\n"
    "    <reg name=\"ft1\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"ft2\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"ft3\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"ft4\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"ft5\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"ft6\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"ft7\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fs0\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fs1\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fa0\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fa1\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fa2\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fa3\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fa4\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fa5\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fa6\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fa7\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fs2\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fs3\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fs4\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fs5\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fs6\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fs7\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fs8\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fs9\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fs10\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"fs11\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"ft8\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"ft9\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"ft10\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"ft11\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "  </feature>\n"
    "  <feature name=\"org.gnu.gdb.riscv.virtual\">\n"
    "    <reg name=\"priv\" bitsize=\"64\" type=\"int\" regnum=\"65\"/>\n"
    "  </feature>\n"
    "  <xi:include href=\"riscv-csr.xml\"/>\n"
    "</target>\n";

static const char k_riscv64_csr_xml[] =
    "<?xml version=\"1.0\"?>\n"
    "<!DOCTYPE feature SYSTEM \"gdb-target.dtd\">\n"
    "<feature name=\"org.gnu.gdb.riscv.csr\">\n"
    "  <reg name=\"fflags\" bitsize=\"64\" type=\"int\" regnum=\"67\"/>\n"
    "  <reg name=\"frm\" bitsize=\"64\" type=\"int\" regnum=\"68\"/>\n"
    "  <reg name=\"fcsr\" bitsize=\"64\" type=\"int\" regnum=\"69\"/>\n"
    "  <reg name=\"sstatus\" bitsize=\"64\" type=\"int\" regnum=\"322\"/>\n"
    "  <reg name=\"sie\" bitsize=\"64\" type=\"int\" regnum=\"326\"/>\n"
    "  <reg name=\"stvec\" bitsize=\"64\" type=\"code_ptr\" regnum=\"327\"/>\n"
    "  <reg name=\"scounteren\" bitsize=\"64\" type=\"int\" regnum=\"328\"/>\n"
    "  <reg name=\"sscratch\" bitsize=\"64\" type=\"int\" regnum=\"386\"/>\n"
    "  <reg name=\"sepc\" bitsize=\"64\" type=\"code_ptr\" regnum=\"387\"/>\n"
    "  <reg name=\"scause\" bitsize=\"64\" type=\"int\" regnum=\"388\"/>\n"
    "  <reg name=\"stval\" bitsize=\"64\" type=\"int\" regnum=\"389\"/>\n"
    "  <reg name=\"sip\" bitsize=\"64\" type=\"int\" regnum=\"390\"/>\n"
    "  <reg name=\"stimecmp\" bitsize=\"64\" type=\"int\" regnum=\"399\"/>\n"
    "  <reg name=\"satp\" bitsize=\"64\" type=\"int\" regnum=\"450\"/>\n"
    "  <reg name=\"mstatus\" bitsize=\"64\" type=\"int\" regnum=\"834\"/>\n"
    "  <reg name=\"misa\" bitsize=\"64\" type=\"int\" regnum=\"835\"/>\n"
    "  <reg name=\"medeleg\" bitsize=\"64\" type=\"int\" regnum=\"836\"/>\n"
    "  <reg name=\"mideleg\" bitsize=\"64\" type=\"int\" regnum=\"837\"/>\n"
    "  <reg name=\"mie\" bitsize=\"64\" type=\"int\" regnum=\"838\"/>\n"
    "  <reg name=\"mtvec\" bitsize=\"64\" type=\"code_ptr\" regnum=\"839\"/>\n"
    "  <reg name=\"mcounteren\" bitsize=\"64\" type=\"int\" regnum=\"840\"/>\n"
    "  <reg name=\"mscratch\" bitsize=\"64\" type=\"int\" regnum=\"898\"/>\n"
    "  <reg name=\"mepc\" bitsize=\"64\" type=\"code_ptr\" regnum=\"899\"/>\n"
    "  <reg name=\"mcause\" bitsize=\"64\" type=\"int\" regnum=\"900\"/>\n"
    "  <reg name=\"mtval\" bitsize=\"64\" type=\"int\" regnum=\"901\"/>\n"
    "  <reg name=\"mip\" bitsize=\"64\" type=\"int\" regnum=\"902\"/>\n"
    "  <reg name=\"mcycle\" bitsize=\"64\" type=\"int\" regnum=\"2882\"/>\n"
    "  <reg name=\"minstret\" bitsize=\"64\" type=\"int\" regnum=\"2884\"/>\n"
    "  <reg name=\"cycle\" bitsize=\"64\" type=\"int\" regnum=\"3138\"/>\n"
    "  <reg name=\"time\" bitsize=\"64\" type=\"int\" regnum=\"3139\"/>\n"
    "  <reg name=\"instret\" bitsize=\"64\" type=\"int\" regnum=\"3140\"/>\n"
    "  <reg name=\"mvendorid\" bitsize=\"64\" type=\"int\" regnum=\"3923\"/>\n"
    "  <reg name=\"marchid\" bitsize=\"64\" type=\"int\" regnum=\"3924\"/>\n"
    "  <reg name=\"mimpid\" bitsize=\"64\" type=\"int\" regnum=\"3925\"/>\n"
    "  <reg name=\"mhartid\" bitsize=\"64\" type=\"int\" regnum=\"3926\"/>\n"
    "</feature>\n";

static const char k_loongarch64_target_xml[] =
    "<?xml version=\"1.0\"?>\n"
    "<!DOCTYPE target SYSTEM \"gdb-target.dtd\">\n"
    "<target version=\"1.0\">\n"
    "  <architecture>loongarch64</architecture>\n"
    "  <feature name=\"org.gnu.gdb.loongarch.base\">\n"
    "    <reg name=\"r0\" bitsize=\"64\" type=\"uint64\" regnum=\"0\"/>\n"
    "    <reg name=\"r1\" bitsize=\"64\" type=\"code_ptr\"/>\n"
    "    <reg name=\"r2\" bitsize=\"64\" type=\"data_ptr\"/>\n"
    "    <reg name=\"r3\" bitsize=\"64\" type=\"data_ptr\"/>\n"
    "    <reg name=\"r4\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r5\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r6\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r7\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r8\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r9\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r10\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r11\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r12\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r13\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r14\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r15\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r16\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r17\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r18\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r19\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r20\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r21\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r22\" bitsize=\"64\" type=\"data_ptr\"/>\n"
    "    <reg name=\"r23\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r24\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r25\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r26\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r27\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r28\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r29\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r30\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"r31\" bitsize=\"64\" type=\"uint64\"/>\n"
    "    <reg name=\"orig_a0\" bitsize=\"64\" type=\"uint64\" regnum=\"32\"/>\n"
    "    <reg name=\"pc\" bitsize=\"64\" type=\"code_ptr\" regnum=\"33\"/>\n"
    "    <reg name=\"badv\" bitsize=\"64\" type=\"code_ptr\" regnum=\"34\"/>\n"
    "  </feature>\n"
    "  <feature name=\"org.gnu.gdb.loongarch.fpu\">\n"
    "    <reg name=\"f0\" bitsize=\"64\" type=\"ieee_double\" regnum=\"35\"/>\n"
    "    <reg name=\"f1\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f2\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f3\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f4\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f5\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f6\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f7\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f8\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f9\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f10\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f11\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f12\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f13\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f14\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f15\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f16\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f17\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f18\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f19\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f20\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f21\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f22\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f23\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f24\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f25\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f26\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f27\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f28\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f29\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f30\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "    <reg name=\"f31\" bitsize=\"64\" type=\"ieee_double\"/>\n"
    "  </feature>\n"
    "  <xi:include href=\"loongarch-csr.xml\"/>\n"
    "</target>\n";

static const char k_loongarch64_csr_xml[] =
    "<?xml version=\"1.0\"?>\n"
    "<!DOCTYPE feature SYSTEM \"gdb-target.dtd\">\n"
    "<feature name=\"org.gnu.gdb.loongarch.csr\">\n"
    "  <reg name=\"crmd\" bitsize=\"64\" type=\"uint64\" regnum=\"68\"/>\n"
    "  <reg name=\"prmd\" bitsize=\"64\" type=\"uint64\" regnum=\"69\"/>\n"
    "  <reg name=\"euen\" bitsize=\"64\" type=\"uint64\" regnum=\"70\"/>\n"
    "  <reg name=\"ecfg\" bitsize=\"64\" type=\"uint64\" regnum=\"72\"/>\n"
    "  <reg name=\"estat\" bitsize=\"64\" type=\"uint64\" regnum=\"73\"/>\n"
    "  <reg name=\"era\" bitsize=\"64\" type=\"code_ptr\" regnum=\"74\"/>\n"
    "  <reg name=\"csr_badv\" bitsize=\"64\" type=\"code_ptr\" regnum=\"75\"/>\n"
    "  <reg name=\"badi\" bitsize=\"64\" type=\"uint64\" regnum=\"76\"/>\n"
    "  <reg name=\"eentry\" bitsize=\"64\" type=\"code_ptr\" regnum=\"80\"/>\n"
    "  <reg name=\"tlbidx\" bitsize=\"64\" type=\"uint64\" regnum=\"84\"/>\n"
    "  <reg name=\"tlbehi\" bitsize=\"64\" type=\"uint64\" regnum=\"85\"/>\n"
    "  <reg name=\"tlbelo0\" bitsize=\"64\" type=\"uint64\" regnum=\"86\"/>\n"
    "  <reg name=\"tlbelo1\" bitsize=\"64\" type=\"uint64\" regnum=\"87\"/>\n"
    "  <reg name=\"asid\" bitsize=\"64\" type=\"uint64\" regnum=\"92\"/>\n"
    "  <reg name=\"pgdl\" bitsize=\"64\" type=\"uint64\" regnum=\"93\"/>\n"
    "  <reg name=\"pgdh\" bitsize=\"64\" type=\"uint64\" regnum=\"94\"/>\n"
    "  <reg name=\"pgd\" bitsize=\"64\" type=\"uint64\" regnum=\"95\"/>\n"
    "  <reg name=\"pwcl\" bitsize=\"64\" type=\"uint64\" regnum=\"96\"/>\n"
    "  <reg name=\"pwch\" bitsize=\"64\" type=\"uint64\" regnum=\"97\"/>\n"
    "  <reg name=\"stlbps\" bitsize=\"64\" type=\"uint64\" regnum=\"98\"/>\n"
    "  <reg name=\"cpuid\" bitsize=\"64\" type=\"uint64\" regnum=\"100\"/>\n"
    "  <reg name=\"save0\" bitsize=\"64\" type=\"uint64\" regnum=\"116\"/>\n"
    "  <reg name=\"save1\" bitsize=\"64\" type=\"uint64\" regnum=\"117\"/>\n"
    "  <reg name=\"tid\" bitsize=\"64\" type=\"uint64\" regnum=\"132\"/>\n"
    "  <reg name=\"tcfg\" bitsize=\"64\" type=\"uint64\" regnum=\"133\"/>\n"
    "  <reg name=\"tval\" bitsize=\"64\" type=\"uint64\" regnum=\"134\"/>\n"
    "  <reg name=\"tlbrentry\" bitsize=\"64\" type=\"code_ptr\" regnum=\"204\"/>\n"
    "  <reg name=\"dmw0\" bitsize=\"64\" type=\"uint64\" regnum=\"452\"/>\n"
    "  <reg name=\"dmw1\" bitsize=\"64\" type=\"uint64\" regnum=\"453\"/>\n"
    "</feature>\n";

_Static_assert(sizeof(k_riscv64_target_xml) <= 4000U && sizeof(k_riscv64_csr_xml) <= 4000U,
               "RV64 GDB XML blobs must each fit in a single 0xfff RSP qXfer packet");
_Static_assert(sizeof(k_loongarch64_target_xml) <= 4000U && sizeof(k_loongarch64_csr_xml) <= 4000U,
               "LA64 GDB XML blobs must each fit in a single 0xfff RSP qXfer packet");

struct aerovm_gdb {
    aerovm_machine_t *machine;
    aerovm_control_t *control;
    int listen_fd;
    int client_fd;
    uint16_t bound_port;
    bool halted;
    bool single_step;
    bool skip_bp_once;
    uint64_t skip_bp_addr;
    bool no_ack;
    bool killed;
    int last_signal;
    uint32_t cur_hart;
    uint64_t bps[GDB_MAX_BPS];
    size_t bp_count;
};

#if !defined(_WIN32)
static int gdb_set_nonblock(int fd, bool nb) {
    int fl = fcntl(fd, F_GETFL, 0);
    if (fl < 0) return -1;
    return fcntl(fd, F_SETFL, nb ? (fl | O_NONBLOCK) : (fl & ~O_NONBLOCK));
}

static int hex_nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static void u64_to_le_hex(uint64_t v, char out[17]) {
    static const char hx[] = "0123456789abcdef";
    for (int i = 0; i < 8; ++i) {
        uint8_t b = (uint8_t)((v >> (i * 8)) & 0xFFU);
        out[i * 2]     = hx[b >> 4];
        out[i * 2 + 1] = hx[b & 0xFU];
    }
    out[16] = '\0';
}

static bool le_hex_to_u64(const char *s, size_t nchars, uint64_t *out) {
    if (nchars == 0U || (nchars & 1U) != 0U || nchars > 16U) return false;
    uint64_t v = 0ULL;
    for (size_t i = 0U; i < nchars / 2U; ++i) {
        int hi = hex_nibble(s[i * 2]);
        int lo = hex_nibble(s[i * 2 + 1]);
        if (hi < 0 || lo < 0) return false;
        v |= ((uint64_t)((hi << 4) | lo)) << (i * 8U);
    }
    *out = v;
    return true;
}

static bool gdb_send_all(int fd, const void *buf, size_t len) {
    const uint8_t *p = (const uint8_t *)buf;
    while (len > 0U) {
        ssize_t n = send(fd, p, len, MSG_NOSIGNAL);
        if (n > 0) { p += (size_t)n; len -= (size_t)n; }
        else if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
            struct pollfd pfd = { fd, POLLOUT, 0 };
            (void)poll(&pfd, 1, 10);
        } else return false;
    }
    return true;
}

static bool gdb_send_packet_raw(aerovm_gdb_t *g, const uint8_t *payload, size_t len) {
    if (g->client_fd < 0) return false;
    /* RSP binary escaping for $, #, }, * */
    uint8_t *frame = (uint8_t *)malloc(len * 2U + 8U);
    if (!frame) return false;
    size_t pos = 0U;
    frame[pos++] = '$';
    uint8_t csum = 0U;
    for (size_t i = 0U; i < len; ++i) {
        uint8_t c = payload[i];
        if (c == '$' || c == '#' || c == '}' || c == '*') {
            frame[pos++] = '}';
            csum = (uint8_t)(csum + '}');
            c ^= 0x20U;
        }
        frame[pos++] = c;
        csum = (uint8_t)(csum + c);
    }
    static const char hx[] = "0123456789abcdef";
    frame[pos++] = '#';
    frame[pos++] = (uint8_t)hx[csum >> 4];
    frame[pos++] = (uint8_t)hx[csum & 0xFU];
    bool ok = gdb_send_all(g->client_fd, frame, pos);
    free(frame);
    return ok;
}

static bool gdb_send_str(aerovm_gdb_t *g, const char *s) {
    return gdb_send_packet_raw(g, (const uint8_t *)s, strlen(s));
}

static void gdb_send_stop_reply(aerovm_gdb_t *g, int sig, bool is_swbreak) {
    char buf[96];
    if (is_swbreak) {
        snprintf(buf, sizeof(buf), "T%02xthread:%02x;swbreak:;", sig & 0xFF, g->cur_hart + 1U);
    } else {
        snprintf(buf, sizeof(buf), "T%02xthread:%02x;", sig & 0xFF, g->cur_hart + 1U);
    }
    (void)gdb_send_str(g, buf);
}

static bool gdb_read_one_reg(const aerovm_gdb_t *g, uint32_t h, uint32_t regno, uint64_t *out) {
    if (aerovm_get_arch(g->machine) == AEROVM_ARCH_LOONGARCH64) {
        if (regno < 32U) { *out = aerovm_get_reg(g->machine, h, regno); return true; }
        if (regno == 32U) { *out = aerovm_get_reg(g->machine, h, 4U); return true; }
        if (regno == 33U) { *out = aerovm_get_pc(g->machine, h); return true; }
        if (regno == 34U) { *out = aerovm_la64_get_csr(g->machine, h, 0x07U); return true; }
        if (regno >= 35U && regno < 67U) { *out = aerovm_get_freg(g->machine, h, regno - 35U); return true; }
        if (regno >= GDB_LA64_CSR_BASE && regno < GDB_LA64_CSR_BASE + GDB_LA64_CSR_LIMIT) {
            *out = aerovm_la64_get_csr(g->machine, h, regno - GDB_LA64_CSR_BASE);
            return true;
        }
        return false;
    }
    if (regno < 32U) { *out = aerovm_get_reg(g->machine, h, regno); return true; }
    if (regno == 32U) { *out = aerovm_get_pc(g->machine, h); return true; }
    if (regno >= 33U && regno < 65U) { *out = aerovm_get_freg(g->machine, h, regno - 33U); return true; }
    if (regno == 65U) { *out = (uint64_t)aerovm_get_privilege(g->machine, h); return true; }
    if (regno >= GDB_CSR_BASE && regno < GDB_CSR_BASE + 4096U) {
        *out = aerovm_read_csr_debug(g->machine, h, regno - GDB_CSR_BASE);
        return true;
    }
    return false;
}

static bool gdb_write_one_reg(aerovm_gdb_t *g, uint32_t h, uint32_t regno, uint64_t val) {
    if (aerovm_get_arch(g->machine) == AEROVM_ARCH_LOONGARCH64) {
        if (regno < 32U) { aerovm_set_reg(g->machine, h, regno, val); return true; }
        if (regno == 32U) return true;
        if (regno == 33U) { aerovm_set_pc(g->machine, h, val); return true; }
        if (regno == 34U) { aerovm_la64_set_csr(g->machine, h, 0x07U, val); return true; }
        if (regno >= 35U && regno < 67U) { aerovm_set_freg(g->machine, h, regno - 35U, val); return true; }
        if (regno >= GDB_LA64_CSR_BASE && regno < GDB_LA64_CSR_BASE + GDB_LA64_CSR_LIMIT) {
            aerovm_la64_set_csr(g->machine, h, regno - GDB_LA64_CSR_BASE, val);
            return true;
        }
        return false;
    }
    if (regno < 32U) { aerovm_set_reg(g->machine, h, regno, val); return true; }
    if (regno == 32U) { aerovm_set_pc(g->machine, h, val); return true; }
    if (regno >= 33U && regno < 65U) { aerovm_set_freg(g->machine, h, regno - 33U, val); return true; }
    if (regno == 65U) { aerovm_set_privilege(g->machine, h, (int)(val & 3ULL)); return true; }
    if (regno >= GDB_CSR_BASE && regno < GDB_CSR_BASE + 4096U) {
        return aerovm_write_csr_debug(g->machine, h, regno - GDB_CSR_BASE, val);
    }
    return false;
}

static bool gdb_bp_add(aerovm_gdb_t *g, uint64_t addr) {
    for (size_t i = 0U; i < g->bp_count; ++i) {
        if (g->bps[i] == addr) return true;
    }
    if (g->bp_count >= GDB_MAX_BPS) return false;
    g->bps[g->bp_count++] = addr;
    return true;
}

static void gdb_bp_remove(aerovm_gdb_t *g, uint64_t addr) {
    for (size_t i = 0U; i < g->bp_count; ++i) {
        if (g->bps[i] == addr) {
            g->bps[i] = g->bps[g->bp_count - 1U];
            g->bp_count--;
            return;
        }
    }
}

static bool gdb_has_bp_at(const aerovm_gdb_t *g, uint64_t pc) {
    for (size_t i = 0U; i < g->bp_count; ++i) {
        if (g->bps[i] == pc) return true;
    }
    return false;
}

/* Returns true if VM execution should resume (continue / step / detach / kill). */
static bool gdb_handle_command(aerovm_gdb_t *g, const char *pkt, size_t plen) {
    uint32_t nh = aerovm_num_harts(g->machine);
    if (nh == 0U) nh = 1U;
    if (g->cur_hart >= nh) g->cur_hart = 0U;

    if (plen == 0U) { (void)gdb_send_str(g, ""); return false; }

    switch (pkt[0]) {
    case '?':
        gdb_send_stop_reply(g, g->last_signal ? g->last_signal : 5, false);
        return false;

    case 'Q':
        if (strcmp(pkt, "QStartNoAckMode") == 0) {
            (void)gdb_send_str(g, "OK");
            g->no_ack = true;
            return false;
        }
        (void)gdb_send_str(g, "");
        return false;

    case 'q':
        if (strncmp(pkt, "qSupported", 10) == 0) {
            (void)gdb_send_str(g, "PacketSize=3fff;QStartNoAckMode+;qXfer:features:read+;swbreak+;hwbreak+;vContSupported+");
            return false;
        }
        if (strncmp(pkt, "qXfer:features:read:", 20) == 0) {
            const char *annex = pkt + 20;
            const char *colon = strchr(annex, ':');
            if (colon == NULL) { (void)gdb_send_str(g, "E22"); return false; }
            size_t alen = (size_t)(colon - annex);
            unsigned long off = 0UL, rlen = 0UL;
            if (sscanf(colon + 1, "%lx,%lx", &off, &rlen) != 2) {
                (void)gdb_send_str(g, "E22");
                return false;
            }
            bool is_la64 = (aerovm_get_arch(g->machine) == AEROVM_ARCH_LOONGARCH64);
            const char *xml = NULL;
            size_t xml_len = 0U;
            if (alen == 10U && strncmp(annex, "target.xml", 10) == 0) {
                xml = is_la64 ? k_loongarch64_target_xml : k_riscv64_target_xml;
                xml_len = is_la64 ? (sizeof(k_loongarch64_target_xml) - 1U) : (sizeof(k_riscv64_target_xml) - 1U);
            } else if (!is_la64 && alen == 13U && strncmp(annex, "riscv-csr.xml", 13) == 0) {
                xml = k_riscv64_csr_xml;
                xml_len = sizeof(k_riscv64_csr_xml) - 1U;
            } else if (is_la64 && alen == 17U && strncmp(annex, "loongarch-csr.xml", 17) == 0) {
                xml = k_loongarch64_csr_xml;
                xml_len = sizeof(k_loongarch64_csr_xml) - 1U;
            } else {
                (void)gdb_send_str(g, "E00");
                return false;
            }
            if (off >= xml_len) {
                (void)gdb_send_str(g, "l");
                return false;
            }
            size_t rem = xml_len - (size_t)off;
            bool more = rem > (size_t)rlen;
            size_t take = more ? (size_t)rlen : rem;
            uint8_t *out = (uint8_t *)malloc(take + 2U);
            if (!out) { (void)gdb_send_str(g, "E12"); return false; }
            out[0] = more ? 'm' : 'l';
            memcpy(out + 1U, xml + off, take);
            (void)gdb_send_packet_raw(g, out, take + 1U);
            free(out);
            return false;
        }
        if (strcmp(pkt, "qfThreadInfo") == 0) {
            char tbuf[128];
            size_t pos = 0U;
            tbuf[pos++] = 'm';
            for (uint32_t h = 0U; h < nh; ++h) {
                if (h > 0U) tbuf[pos++] = ',';
                pos += (size_t)snprintf(tbuf + pos, sizeof(tbuf) - pos, "%x", h + 1U);
            }
            tbuf[pos] = '\0';
            (void)gdb_send_str(g, tbuf);
            return false;
        }
        if (strcmp(pkt, "qsThreadInfo") == 0) {
            (void)gdb_send_str(g, "l");
            return false;
        }
        if (strcmp(pkt, "qC") == 0) {
            char cbuf[32];
            snprintf(cbuf, sizeof(cbuf), "QC%x", g->cur_hart + 1U);
            (void)gdb_send_str(g, cbuf);
            return false;
        }
        if (strncmp(pkt, "qAttached", 9) == 0) {
            (void)gdb_send_str(g, "1");
            return false;
        }
        (void)gdb_send_str(g, "");
        return false;

    case 'H': {
        if (plen >= 3U) {
            long tid = strtol(pkt + 2, NULL, 16);
            if (tid > 0 && (uint32_t)(tid - 1L) < nh) g->cur_hart = (uint32_t)(tid - 1L);
        }
        (void)gdb_send_str(g, "OK");
        return false;
    }

    case 'T': {
        long tid = strtol(pkt + 1, NULL, 16);
        (void)gdb_send_str(g, (tid >= 1 && (uint32_t)tid <= nh) ? "OK" : "E22");
        return false;
    }

    case 'g': {
        uint32_t nregs = (aerovm_get_arch(g->machine) == AEROVM_ARCH_LOONGARCH64) ? 67U : 66U;
        char out[67 * 16 + 1];
        for (uint32_t r = 0U; r < nregs; ++r) {
            uint64_t val = 0ULL;
            (void)gdb_read_one_reg(g, g->cur_hart, r, &val);
            u64_to_le_hex(val, out + r * 16U);
        }
        out[nregs * 16U] = '\0';
        (void)gdb_send_str(g, out);
        return false;
    }

    case 'G': {
        const char *hex = pkt + 1;
        size_t hlen = plen - 1U;
        uint32_t nregs = (aerovm_get_arch(g->machine) == AEROVM_ARCH_LOONGARCH64) ? 67U : 66U;
        for (uint32_t r = 0U; r < nregs && (r + 1U) * 16U <= hlen; ++r) {
            uint64_t val = 0ULL;
            if (le_hex_to_u64(hex + r * 16U, 16U, &val))
                (void)gdb_write_one_reg(g, g->cur_hart, r, val);
        }
        (void)gdb_send_str(g, "OK");
        return false;
    }

    case 'p': {
        unsigned long regno = strtoul(pkt + 1, NULL, 16);
        uint64_t val = 0ULL;
        if (!gdb_read_one_reg(g, g->cur_hart, (uint32_t)regno, &val)) {
            (void)gdb_send_str(g, "E22");
            return false;
        }
        char hex[17];
        u64_to_le_hex(val, hex);
        (void)gdb_send_str(g, hex);
        return false;
    }

    case 'P': {
        char *eq = strchr(pkt + 1, '=');
        if (!eq) { (void)gdb_send_str(g, "E22"); return false; }
        unsigned long regno = strtoul(pkt + 1, NULL, 16);
        const char *vstr = eq + 1;
        uint64_t val = 0ULL;
        if (!le_hex_to_u64(vstr, strlen(vstr), &val) ||
            !gdb_write_one_reg(g, g->cur_hart, (uint32_t)regno, val)) {
            (void)gdb_send_str(g, "E22");
            return false;
        }
        (void)gdb_send_str(g, "OK");
        return false;
    }

    case 'm': {
        unsigned long long addr = 0ULL;
        unsigned long len = 0UL;
        if (sscanf(pkt + 1, "%llx,%lx", &addr, &len) != 2 || len > 4096UL) {
            (void)gdb_send_str(g, "E22");
            return false;
        }
        if (len == 0UL) { (void)gdb_send_str(g, ""); return false; }
        uint8_t *buf = (uint8_t *)malloc(len);
        char *hex = (char *)malloc(len * 2UL + 1UL);
        if (!buf || !hex) { free(buf); free(hex); (void)gdb_send_str(g, "E12"); return false; }
        if (!aerovm_debug_mem_read(g->machine, g->cur_hart, (uint64_t)addr, buf, (size_t)len)) {
            free(buf); free(hex);
            (void)gdb_send_str(g, "E14");
            return false;
        }
        static const char hx[] = "0123456789abcdef";
        for (size_t i = 0U; i < (size_t)len; ++i) {
            hex[i * 2U]     = hx[buf[i] >> 4];
            hex[i * 2U + 1U] = hx[buf[i] & 0xFU];
        }
        hex[len * 2UL] = '\0';
        (void)gdb_send_str(g, hex);
        free(buf); free(hex);
        return false;
    }

    case 'M': {
        unsigned long long addr = 0ULL;
        unsigned long len = 0UL;
        const char *colon = strchr(pkt + 1, ':');
        if (!colon || sscanf(pkt + 1, "%llx,%lx", &addr, &len) != 2 || len > 4096UL) {
            (void)gdb_send_str(g, "E22");
            return false;
        }
        const char *hex = colon + 1;
        if (strlen(hex) < len * 2UL) { (void)gdb_send_str(g, "E22"); return false; }
        uint8_t *buf = (uint8_t *)malloc(len ? len : 1UL);
        if (!buf) { (void)gdb_send_str(g, "E12"); return false; }
        for (size_t i = 0U; i < (size_t)len; ++i) {
            int hi = hex_nibble(hex[i * 2U]);
            int lo = hex_nibble(hex[i * 2U + 1U]);
            if (hi < 0 || lo < 0) { free(buf); (void)gdb_send_str(g, "E22"); return false; }
            buf[i] = (uint8_t)((hi << 4) | lo);
        }
        bool ok = (len == 0UL) || aerovm_debug_mem_write(g->machine, g->cur_hart, (uint64_t)addr, buf, (size_t)len);
        free(buf);
        (void)gdb_send_str(g, ok ? "OK" : "E14");
        return false;
    }

    case 'Z':
    case 'z': {
        if (pkt[1] != '0' && pkt[1] != '1') {
            (void)gdb_send_str(g, "");
            return false;
        }
        unsigned long long addr = 0ULL;
        if (sscanf(pkt + 2, ",%llx", &addr) != 1) {
            (void)gdb_send_str(g, "E22");
            return false;
        }
        if (pkt[0] == 'Z') {
            (void)gdb_send_str(g, gdb_bp_add(g, (uint64_t)addr) ? "OK" : "E28");
        } else {
            gdb_bp_remove(g, (uint64_t)addr);
            (void)gdb_send_str(g, "OK");
        }
        return false;
    }

    case 'v': {
        if (strcmp(pkt, "vCont?") == 0) {
            (void)gdb_send_str(g, "vCont;c;C;s;S");
            return false;
        }
        if (strncmp(pkt, "vCont;", 6) == 0) {
            char act = pkt[6];
            if (act == 's' || act == 'S') {
                g->single_step = true;
                g->halted = false;
                uint64_t cur_pc = aerovm_get_pc(g->machine, g->cur_hart);
                if (gdb_has_bp_at(g, cur_pc)) { g->skip_bp_once = true; g->skip_bp_addr = cur_pc; }
                return true;
            }
            if (act == 'c' || act == 'C') {
                g->single_step = false;
                g->halted = false;
                uint64_t cur_pc = aerovm_get_pc(g->machine, g->cur_hart);
                if (gdb_has_bp_at(g, cur_pc)) { g->skip_bp_once = true; g->skip_bp_addr = cur_pc; }
                return true;
            }
        }
        (void)gdb_send_str(g, "");
        return false;
    }

    case 's': {
        if (plen > 1U) {
            unsigned long long new_pc = strtoull(pkt + 1, NULL, 16);
            aerovm_set_pc(g->machine, g->cur_hart, (uint64_t)new_pc);
        }
        g->single_step = true;
        g->halted = false;
        uint64_t cur_pc = aerovm_get_pc(g->machine, g->cur_hart);
        if (gdb_has_bp_at(g, cur_pc)) { g->skip_bp_once = true; g->skip_bp_addr = cur_pc; }
        return true;
    }

    case 'c': {
        if (plen > 1U) {
            unsigned long long new_pc = strtoull(pkt + 1, NULL, 16);
            aerovm_set_pc(g->machine, g->cur_hart, (uint64_t)new_pc);
        }
        g->single_step = false;
        g->halted = false;
        uint64_t cur_pc = aerovm_get_pc(g->machine, g->cur_hart);
        if (gdb_has_bp_at(g, cur_pc)) { g->skip_bp_once = true; g->skip_bp_addr = cur_pc; }
        return true;
    }

    case 'D':
        (void)gdb_send_str(g, "OK");
        close(g->client_fd);
        g->client_fd = -1;
        g->halted = false;
        g->single_step = false;
        g->bp_count = 0U;
        return true;

    case 'k':
        close(g->client_fd);
        g->client_fd = -1;
        g->halted = false;
        g->killed = true;
        if (g->control) aerovm_control_request_stop(g->control);
        return true;

    default:
        (void)gdb_send_str(g, "");
        return false;
    }
}

static void gdb_accept_client(aerovm_gdb_t *g, bool blocking) {
    if (g->listen_fd < 0 || g->client_fd >= 0) return;
    (void)gdb_set_nonblock(g->listen_fd, !blocking);
    for (;;) {
        struct sockaddr_in ca;
        socklen_t cl = sizeof(ca);
        int fd = accept(g->listen_fd, (struct sockaddr *)&ca, &cl);
        if (fd >= 0) {
            int one = 1;
            (void)setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
            (void)gdb_set_nonblock(fd, false);
            g->client_fd = fd;
            g->no_ack = false;
            (void)gdb_set_nonblock(g->listen_fd, true);
            return;
        }
        if (!blocking || errno != EINTR) break;
    }
    (void)gdb_set_nonblock(g->listen_fd, true);
}

static void gdb_service_halted_loop(aerovm_gdb_t *g) {
    char *pkt = (char *)malloc(GDB_PKT_CAP);
    if (!pkt) return;
    while (g->halted && !g->killed) {
        if (g->client_fd < 0) {
            gdb_accept_client(g, true);
            if (g->client_fd < 0) break;
        }
        uint8_t ch = 0U;
        ssize_t n = recv(g->client_fd, &ch, 1U, 0);
        if (n <= 0) {
            if (n < 0 && errno == EINTR) continue;
            close(g->client_fd);
            g->client_fd = -1;
            if (g->listen_fd < 0) { g->halted = false; break; }
            continue;
        }
        if (ch == '+' || ch == '-') continue;
        if (ch == 0x03U) {
            gdb_send_stop_reply(g, 2, false);
            continue;
        }
        if (ch != '$') continue;

        /* Read packet body up to '#' */
        size_t plen = 0U;
        uint8_t csum = 0U;
        bool escaped = false;
        bool eof = false;
        for (;;) {
            uint8_t b = 0U;
            ssize_t rn = recv(g->client_fd, &b, 1U, 0);
            if (rn <= 0) {
                if (rn < 0 && errno == EINTR) continue;
                eof = true; break;
            }
            if (!escaped && b == '#') break;
            csum = (uint8_t)(csum + b);
            if (!escaped && b == '}') {
                escaped = true;
                continue;
            }
            if (escaped) {
                b ^= 0x20U;
                escaped = false;
            }
            if (plen + 1U < GDB_PKT_CAP) pkt[plen++] = (char)b;
        }
        if (eof) {
            close(g->client_fd);
            g->client_fd = -1;
            continue;
        }
        uint8_t cks[2] = {0, 0};
        for (int i = 0; i < 2; ) {
            ssize_t rn = recv(g->client_fd, &cks[i], 1U, 0);
            if (rn > 0) i++;
            else if (rn < 0 && errno == EINTR) continue;
            else { eof = true; break; }
        }
        if (eof) { close(g->client_fd); g->client_fd = -1; continue; }
        if (!g->no_ack) {
            int hi = hex_nibble((char)cks[0]);
            int lo = hex_nibble((char)cks[1]);
            bool ok_sum = (hi >= 0 && lo >= 0 && ((uint8_t)((hi << 4) | lo) == csum));
            const char ack = ok_sum ? '+' : '-';
            (void)gdb_send_all(g->client_fd, &ack, 1U);
            if (!ok_sum) continue;
        }
        pkt[plen] = '\0';
        if (gdb_handle_command(g, pkt, plen)) break;
    }
    free(pkt);
}
#endif /* !_WIN32 */

aerovm_gdb_t *aerovm_gdb_create(aerovm_machine_t *machine, aerovm_control_t *control,
                                  const char *bind_host, uint16_t port, bool freeze_on_start) {
    if (!machine) return NULL;
#if defined(_WIN32)
    (void)control; (void)bind_host; (void)port; (void)freeze_on_start;
    return NULL;
#else
    int lfd = socket(AF_INET, SOCK_STREAM, 0);
    if (lfd < 0) return NULL;
    int one = 1;
    (void)setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = htons(port);
    if (bind_host && *bind_host && strcmp(bind_host, "0.0.0.0") != 0 && strcmp(bind_host, "*") != 0) {
        if (inet_pton(AF_INET, bind_host, &sa.sin_addr) != 1)
            sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    } else if (bind_host && (strcmp(bind_host, "0.0.0.0") == 0 || strcmp(bind_host, "*") == 0)) {
        sa.sin_addr.s_addr = htonl(INADDR_ANY);
    } else {
        sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    }
    if (bind(lfd, (struct sockaddr *)&sa, sizeof(sa)) != 0 || listen(lfd, 1) != 0) {
        close(lfd);
        return NULL;
    }
    socklen_t sl = sizeof(sa);
    if (getsockname(lfd, (struct sockaddr *)&sa, &sl) == 0) port = ntohs(sa.sin_port);
    (void)gdb_set_nonblock(lfd, true);

    aerovm_gdb_t *g = (aerovm_gdb_t *)calloc(1U, sizeof(*g));
    if (!g) { close(lfd); return NULL; }
    g->machine = machine;
    g->control = control;
    g->listen_fd = lfd;
    g->client_fd = -1;
    g->bound_port = port;
    g->halted = freeze_on_start;
    g->last_signal = 5;
    return g;
#endif
}

void aerovm_gdb_destroy(aerovm_gdb_t *g) {
    if (!g) return;
#if !defined(_WIN32)
    if (g->client_fd >= 0) close(g->client_fd);
    if (g->listen_fd >= 0) close(g->listen_fd);
#endif
    free(g);
}

uint16_t aerovm_gdb_port(const aerovm_gdb_t *g) {
    return g ? g->bound_port : 0U;
}

bool aerovm_gdb_needs_step_hook(const aerovm_gdb_t *g) {
    return g != NULL && (g->halted || g->single_step || g->bp_count > 0U || g->client_fd >= 0 || g->listen_fd >= 0);
}

int32_t aerovm_gdb_adjust_slice_budget(aerovm_gdb_t *g, uint32_t hart, int32_t chunk) {
    if (!g) return chunk;
#if !defined(_WIN32)
    /* Poll for newly connected GDB client or async Ctrl-C (0x03). */
    if (g->client_fd < 0) {
        gdb_accept_client(g, false);
        if (g->client_fd >= 0) {
            g->halted = true;
            g->cur_hart = hart;
            g->last_signal = 5;
        }
    } else if (!g->halted) {
        struct pollfd pfd = { g->client_fd, POLLIN, 0 };
        if (poll(&pfd, 1, 0) > 0 && (pfd.revents & POLLIN) != 0) {
            uint8_t b = 0U;
            ssize_t n = recv(g->client_fd, &b, 1U, MSG_DONTWAIT);
            if (n == 1 && b == 0x03U) {
                g->halted = true;
                g->cur_hart = hart;
                g->last_signal = 2; /* SIGINT */
                gdb_send_stop_reply(g, 2, false);
            } else if (n == 0) {
                close(g->client_fd);
                g->client_fd = -1;
            }
        }
    }

    if (!g->halted && g->bp_count > 0U) {
        uint64_t pc = aerovm_get_pc(g->machine, hart);
        if (g->skip_bp_once && pc == g->skip_bp_addr) {
            g->skip_bp_once = false;
            return 1;
        }
        g->skip_bp_once = false;
        if (gdb_has_bp_at(g, pc)) {
            g->halted = true;
            g->cur_hart = hart;
            g->last_signal = 5;
            gdb_send_stop_reply(g, 5, true);
        }
    }

    if (g->halted) {
        gdb_service_halted_loop(g);
        if (g->killed) return 0;
    }

    if (g->single_step || g->bp_count > 0U) return 1;
    if (g->client_fd >= 0 && chunk > 16384) return 16384;
#else
    (void)hart;
#endif
    return chunk;
}

void aerovm_gdb_after_slice(aerovm_gdb_t *g, uint32_t hart, int64_t steps_executed) {
    if (!g || steps_executed <= 0) return;
#if !defined(_WIN32)
    if (g->single_step) {
        g->single_step = false;
        g->halted = true;
        g->cur_hart = hart;
        g->last_signal = 5;
        gdb_send_stop_reply(g, 5, false);
        gdb_service_halted_loop(g);
    }
#else
    (void)hart;
#endif
}
