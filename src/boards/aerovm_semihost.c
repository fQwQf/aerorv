/*
 * Modular Zero-Overhead Trap-Time RISC-V Semihosting (`src/boards/aerovm_semihost.c`).
 *
 * Architectural design:
 *   - Zero JIT frontend / codegen / hot-loop checks: normal execution treats
 *     `slli x0, x0, 0x1f` and `srai x0, x0, 0x07` as ordinary NOPs.
 *   - Evaluated strictly on cold `EBREAK` exits via `aerovm_set_ebreak_hook()`,
 *     using Trap-Time Lookaround (`[pc-4] == 0x01f01013`, `[pc] == 0x00100073`,
 *     `[pc+4] == 0x40705013`). Non-matching `EBREAK` / `C.EBREAK` instructions
 *     pass through unchanged to the guest architectural breakpoint vector.
 *   - Zero symbol coupling from `aerovm_core` / `aerovm_jit`: `--gc-sections`
 *     strips 100% of this translation unit from binaries that do not instantiate
 *     `aerovm_semihost_create()`.
 */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

#include "aerovm.h"

#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define SH_INSN_PRE   0x01F01013U /* slli x0, x0, 0x1f */
#define SH_INSN_EBRK  0x00100073U /* ebreak (32-bit uncompressed) */
#define SH_INSN_POST  0x40705013U /* srai x0, x0, 0x07 */

#define SH_SYS_OPEN          0x01ULL
#define SH_SYS_CLOSE         0x02ULL
#define SH_SYS_WRITEC        0x03ULL
#define SH_SYS_WRITE0        0x04ULL
#define SH_SYS_WRITE         0x05ULL
#define SH_SYS_READ          0x06ULL
#define SH_SYS_READC         0x07ULL
#define SH_SYS_ISERROR       0x08ULL
#define SH_SYS_ISTTY         0x09ULL
#define SH_SYS_SEEK          0x0AULL
#define SH_SYS_FLEN          0x0CULL
#define SH_SYS_CLOCK         0x10ULL
#define SH_SYS_TIME          0x11ULL
#define SH_SYS_ERRNO         0x13ULL
#define SH_SYS_GET_CMDLINE   0x15ULL
#define SH_SYS_HEAPINFO      0x16ULL
#define SH_SYS_EXIT          0x18ULL
#define SH_SYS_EXIT_EXTENDED 0x20ULL

#define SH_ADP_STOPPED_APP_EXIT 0x20026ULL

#define SH_HANDLE_STDIN      1
#define SH_HANDLE_STDOUT     2
#define SH_HANDLE_STDERR     3
#define SH_HANDLE_FILE_BASE  4
#define SH_MAX_OPEN_FILES    16

struct aerovm_semihost {
    aerovm_machine_t *machine;
    aerovm_control_t *control;
    char *cmdline;
    bool allow_host_fs;
    bool exited;
    int exit_code;
    int last_errno;
    clock_t start_clock;
    aerovm_semihost_write_fn write_cb;
    void *write_user;
    FILE *files[SH_MAX_OPEN_FILES];
};

static uint32_t sh_rd32_le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint64_t sh_rd64_le(const uint8_t *p) {
    return (uint64_t)sh_rd32_le(p) | ((uint64_t)sh_rd32_le(p + 4) << 32);
}

static void sh_wr64_le(uint8_t *p, uint64_t v) {
    for (unsigned i = 0U; i < 8U; ++i) {
        p[i] = (uint8_t)((v >> (i * 8U)) & 0xFFULL);
    }
}

static bool sh_read_u64(const aerovm_semihost_t *sh, uint32_t hart, uint64_t va, uint64_t *out) {
    uint8_t b[8];
    if (!aerovm_debug_mem_read(sh->machine, hart, va, b, sizeof(b))) return false;
    *out = sh_rd64_le(b);
    return true;
}

static bool sh_write_u64(aerovm_semihost_t *sh, uint32_t hart, uint64_t va, uint64_t val) {
    uint8_t b[8];
    sh_wr64_le(b, val);
    return aerovm_debug_mem_write(sh->machine, hart, va, b, sizeof(b));
}

static void sh_emit_bytes(aerovm_semihost_t *sh, bool is_err, const uint8_t *data, size_t len) {
    if (len == 0U) return;
    if (sh->write_cb != NULL) {
        sh->write_cb(sh->write_user, data, len, is_err);
        return;
    }
    FILE *out = is_err ? stderr : stdout;
    (void)fwrite(data, 1U, len, out);
    (void)fflush(out);
}

static const char *sh_fopen_mode(uint64_t mode) {
    static const char *const k_modes[12] = {
        "r", "rb", "r+", "r+b",
        "w", "wb", "w+", "w+b",
        "a", "ab", "a+", "a+b"
    };
    return (mode < 12ULL) ? k_modes[mode] : NULL;
}

static FILE *sh_lookup_file(aerovm_semihost_t *sh, uint64_t handle) {
    if (handle < (uint64_t)SH_HANDLE_FILE_BASE) return NULL;
    uint64_t idx = handle - (uint64_t)SH_HANDLE_FILE_BASE;
    if (idx >= (uint64_t)SH_MAX_OPEN_FILES) return NULL;
    return sh->files[idx];
}

static int sh_ebreak_hook(aerovm_machine_t *machine, uint32_t hart, uint64_t pc, void *user) {
    aerovm_semihost_t *sh = (aerovm_semihost_t *)user;
    if (sh == NULL || machine == NULL || pc < 4ULL || (pc & 1ULL) != 0ULL) {
        return AEROVM_EBREAK_PASSTHROUGH;
    }

    /* Trap-Time Lookaround: read [pc - 4 .. pc + 8) only when EBREAK actually traps */
    uint8_t seq[12];
    if (!aerovm_debug_mem_read(machine, hart, pc - 4ULL, seq, sizeof(seq))) {
        return AEROVM_EBREAK_PASSTHROUGH;
    }
    if (sh_rd32_le(seq + 0U) != SH_INSN_PRE ||
        sh_rd32_le(seq + 4U) != SH_INSN_EBRK ||
        sh_rd32_le(seq + 8U) != SH_INSN_POST) {
        return AEROVM_EBREAK_PASSTHROUGH;
    }

    uint64_t op  = aerovm_get_reg(machine, hart, 10U); /* a0 */
    uint64_t arg = aerovm_get_reg(machine, hart, 11U); /* a1 */
    uint64_t ret = UINT64_MAX;
    bool halt_vm = false;

    switch (op) {
    case SH_SYS_OPEN: {
        uint64_t path_va = 0ULL, mode = 0ULL, plen = 0ULL;
        if (!sh_read_u64(sh, hart, arg + 0ULL, &path_va) ||
            !sh_read_u64(sh, hart, arg + 8ULL, &mode) ||
            !sh_read_u64(sh, hart, arg + 16ULL, &plen) ||
            plen == 0ULL || plen >= 1024ULL) {
            sh->last_errno = EINVAL;
            break;
        }
        char pbuf[1024];
        if (!aerovm_debug_mem_read(machine, hart, path_va, pbuf, (size_t)plen)) {
            sh->last_errno = EFAULT;
            break;
        }
        pbuf[plen] = '\0';
        if (strcmp(pbuf, ":tt") == 0) {
            if (mode <= 3ULL) ret = (uint64_t)SH_HANDLE_STDIN;
            else if (mode <= 7ULL) ret = (uint64_t)SH_HANDLE_STDOUT;
            else if (mode <= 11ULL) ret = (uint64_t)SH_HANDLE_STDERR;
            else sh->last_errno = EINVAL;
            break;
        }
        if (!sh->allow_host_fs) {
            sh->last_errno = EACCES;
            break;
        }
        const char *fmode = sh_fopen_mode(mode);
        if (fmode == NULL) { sh->last_errno = EINVAL; break; }
        int slot = -1;
        for (int i = 0; i < SH_MAX_OPEN_FILES; ++i) {
            if (sh->files[i] == NULL) { slot = i; break; }
        }
        if (slot < 0) { sh->last_errno = EMFILE; break; }
        errno = 0;
        FILE *fp = fopen(pbuf, fmode);
        if (fp == NULL) {
            sh->last_errno = errno ? errno : ENOENT;
            break;
        }
        sh->files[slot] = fp;
        ret = (uint64_t)(SH_HANDLE_FILE_BASE + slot);
        break;
    }

    case SH_SYS_CLOSE: {
        uint64_t h = 0ULL;
        if (!sh_read_u64(sh, hart, arg, &h)) { sh->last_errno = EFAULT; break; }
        if (h >= 1ULL && h <= 3ULL) { ret = 0ULL; break; }
        if (h >= (uint64_t)SH_HANDLE_FILE_BASE &&
            (h - (uint64_t)SH_HANDLE_FILE_BASE) < (uint64_t)SH_MAX_OPEN_FILES) {
            uint64_t idx = h - (uint64_t)SH_HANDLE_FILE_BASE;
            if (sh->files[idx] != NULL) {
                fclose(sh->files[idx]);
                sh->files[idx] = NULL;
                ret = 0ULL;
                break;
            }
        }
        sh->last_errno = EBADF;
        break;
    }

    case SH_SYS_WRITEC: {
        uint8_t ch = 0U;
        if (aerovm_debug_mem_read(machine, hart, arg, &ch, 1U)) {
            sh_emit_bytes(sh, false, &ch, 1U);
            ret = 0ULL;
        } else {
            sh->last_errno = EFAULT;
        }
        break;
    }

    case SH_SYS_WRITE0: {
        uint8_t chunk[128];
        uint64_t cur = arg;
        bool ok = true;
        for (size_t total = 0U; total < (1U << 20); ) {
            uint8_t ch = 0U;
            size_t n = 0U;
            while (n < sizeof(chunk)) {
                if (!aerovm_debug_mem_read(machine, hart, cur, &ch, 1U)) { ok = false; break; }
                cur++;
                if (ch == 0U) break;
                chunk[n++] = ch;
            }
            if (n > 0U) {
                sh_emit_bytes(sh, false, chunk, n);
                total += n;
            }
            if (!ok || ch == 0U) break;
        }
        ret = ok ? 0ULL : UINT64_MAX;
        break;
    }

    case SH_SYS_WRITE: {
        uint64_t h = 0ULL, bva = 0ULL, blen = 0ULL;
        if (!sh_read_u64(sh, hart, arg + 0ULL, &h) ||
            !sh_read_u64(sh, hart, arg + 8ULL, &bva) ||
            !sh_read_u64(sh, hart, arg + 16ULL, &blen)) {
            sh->last_errno = EFAULT;
            break;
        }
        if (blen == 0ULL) { ret = 0ULL; break; }
        bool is_tty = (h == (uint64_t)SH_HANDLE_STDOUT || h == (uint64_t)SH_HANDLE_STDERR);
        FILE *fp = is_tty ? NULL : sh_lookup_file(sh, h);
        if (!is_tty && fp == NULL) { sh->last_errno = EBADF; ret = blen; break; }
        uint8_t tmp[512];
        uint64_t done = 0ULL;
        while (done < blen) {
            size_t step = (blen - done) > sizeof(tmp) ? sizeof(tmp) : (size_t)(blen - done);
            if (!aerovm_debug_mem_read(machine, hart, bva + done, tmp, step)) {
                sh->last_errno = EFAULT;
                break;
            }
            if (is_tty) {
                sh_emit_bytes(sh, h == (uint64_t)SH_HANDLE_STDERR, tmp, step);
                done += (uint64_t)step;
            } else {
                size_t wr = fwrite(tmp, 1U, step, fp);
                done += (uint64_t)wr;
                if (wr < step) { sh->last_errno = errno ? errno : EIO; break; }
            }
        }
        if (fp != NULL) fflush(fp);
        ret = blen - done; /* Semihosting returns number of unwritten bytes */
        break;
    }

    case SH_SYS_READ: {
        uint64_t h = 0ULL, bva = 0ULL, blen = 0ULL;
        if (!sh_read_u64(sh, hart, arg + 0ULL, &h) ||
            !sh_read_u64(sh, hart, arg + 8ULL, &bva) ||
            !sh_read_u64(sh, hart, arg + 16ULL, &blen)) {
            sh->last_errno = EFAULT;
            break;
        }
        if (blen == 0ULL) { ret = 0ULL; break; }
        FILE *fp = (h == (uint64_t)SH_HANDLE_STDIN) ? stdin : sh_lookup_file(sh, h);
        if (fp == NULL) { sh->last_errno = EBADF; ret = blen; break; }
        uint8_t tmp[512];
        uint64_t done = 0ULL;
        while (done < blen) {
            size_t step = (blen - done) > sizeof(tmp) ? sizeof(tmp) : (size_t)(blen - done);
            size_t rd = fread(tmp, 1U, step, fp);
            if (rd > 0U) {
                if (!aerovm_debug_mem_write(machine, hart, bva + done, tmp, rd)) {
                    sh->last_errno = EFAULT;
                    break;
                }
                done += (uint64_t)rd;
            }
            if (rd < step) break;
        }
        ret = blen - done; /* Semihosting returns number of unread bytes */
        break;
    }

    case SH_SYS_READC: {
        int ch = fgetc(stdin);
        ret = (ch == EOF) ? UINT64_MAX : (uint64_t)(uint8_t)ch;
        break;
    }

    case SH_SYS_ISERROR: {
        uint64_t st = 0ULL;
        if (sh_read_u64(sh, hart, arg, &st)) {
            ret = ((int64_t)st < 0) ? 1ULL : 0ULL;
        }
        break;
    }

    case SH_SYS_ISTTY: {
        uint64_t h = 0ULL;
        if (sh_read_u64(sh, hart, arg, &h)) {
            if (h >= 1ULL && h <= 3ULL) ret = 1ULL;
            else if (sh_lookup_file(sh, h) != NULL) ret = 0ULL;
        }
        break;
    }

    case SH_SYS_SEEK: {
        uint64_t h = 0ULL, pos = 0ULL;
        if (sh_read_u64(sh, hart, arg + 0ULL, &h) &&
            sh_read_u64(sh, hart, arg + 8ULL, &pos)) {
            FILE *fp = sh_lookup_file(sh, h);
            if (fp != NULL && fseek(fp, (long)pos, SEEK_SET) == 0) {
                ret = 0ULL;
            } else {
                sh->last_errno = fp == NULL ? EBADF : (errno ? errno : EINVAL);
            }
        }
        break;
    }

    case SH_SYS_FLEN: {
        uint64_t h = 0ULL;
        if (sh_read_u64(sh, hart, arg, &h)) {
            FILE *fp = sh_lookup_file(sh, h);
            if (fp != NULL) {
                long cur = ftell(fp);
                if (cur >= 0L && fseek(fp, 0L, SEEK_END) == 0) {
                    long end = ftell(fp);
                    (void)fseek(fp, cur, SEEK_SET);
                    if (end >= 0L) ret = (uint64_t)end;
                }
            }
        }
        break;
    }

    case SH_SYS_CLOCK: {
        clock_t now = clock();
        if (now != (clock_t)-1 && sh->start_clock != (clock_t)-1 && now >= sh->start_clock) {
            ret = (uint64_t)(((double)(now - sh->start_clock) * 100.0) / (double)CLOCKS_PER_SEC);
        } else {
            ret = 0ULL;
        }
        break;
    }

    case SH_SYS_TIME:
        ret = (uint64_t)time(NULL);
        break;

    case SH_SYS_ERRNO:
        ret = (uint64_t)(uint32_t)sh->last_errno;
        break;

    case SH_SYS_GET_CMDLINE: {
        uint64_t bva = 0ULL, bsz = 0ULL;
        if (!sh_read_u64(sh, hart, arg + 0ULL, &bva) ||
            !sh_read_u64(sh, hart, arg + 8ULL, &bsz)) {
            break;
        }
        const char *cmd = sh->cmdline != NULL ? sh->cmdline : "";
        size_t clen = strlen(cmd);
        if ((uint64_t)(clen + 1U) > bsz) break;
        if (aerovm_debug_mem_write(machine, hart, bva, cmd, clen + 1U) &&
            sh_write_u64(sh, hart, arg + 8ULL, (uint64_t)clen)) {
            ret = 0ULL;
        }
        break;
    }

    case SH_SYS_HEAPINFO: {
        /* Zero the 4-word block `{heap_base, heap_limit, stack_base, stack_limit}`
         * so newlib/libgloss crt0 uses its own linker-script symbols cleanly. */
        uint64_t block_va = 0ULL;
        if (sh_read_u64(sh, hart, arg, &block_va) && block_va != 0ULL) {
            uint8_t zeros[32];
            memset(zeros, 0, sizeof(zeros));
            if (aerovm_debug_mem_write(machine, hart, block_va, zeros, sizeof(zeros))) {
                ret = 0ULL;
            }
        }
        break;
    }

    case SH_SYS_EXIT:
    case SH_SYS_EXIT_EXTENDED: {
        int code = 1;
        uint64_t reason = 0ULL, subcode = 0ULL;
        if (op == SH_SYS_EXIT && arg == SH_ADP_STOPPED_APP_EXIT) {
            code = 0;
        } else if (sh_read_u64(sh, hart, arg + 0ULL, &reason) &&
                   sh_read_u64(sh, hart, arg + 8ULL, &subcode)) {
            code = (reason == SH_ADP_STOPPED_APP_EXIT) ? (int)(subcode & 0xFFULL) : 1;
        } else if (op == SH_SYS_EXIT && arg == 0ULL) {
            code = 0;
        }
        sh->exited = true;
        sh->exit_code = code;
        ret = 0ULL;
        halt_vm = true;
        if (sh->control != NULL) {
            aerovm_control_request_stop(sh->control);
        } else {
            aerovm_request_stop_all(machine);
        }
        break;
    }

    default:
        sh->last_errno = ENOSYS;
        ret = UINT64_MAX;
        break;
    }

    aerovm_set_reg(machine, hart, 10U, ret);
    aerovm_set_pc(machine, hart, pc + 4ULL);
    return halt_vm ? AEROVM_EBREAK_HALT : AEROVM_EBREAK_HANDLED;
}

aerovm_semihost_t *aerovm_semihost_create(aerovm_machine_t *machine,
                                           aerovm_control_t *control,
                                           const char *cmdline,
                                           bool allow_host_fs) {
    if (machine == NULL) return NULL;
    aerovm_semihost_t *sh = (aerovm_semihost_t *)calloc(1U, sizeof(*sh));
    if (sh == NULL) return NULL;
    sh->machine = machine;
    sh->control = control;
    sh->allow_host_fs = allow_host_fs;
    sh->start_clock = clock();
    if (cmdline != NULL) {
        sh->cmdline = strdup(cmdline);
        if (sh->cmdline == NULL) {
            free(sh);
            return NULL;
        }
    }
    aerovm_set_ebreak_hook(machine, sh_ebreak_hook, sh);
    return sh;
}

void aerovm_semihost_destroy(aerovm_semihost_t *sh) {
    if (sh == NULL) return;
    if (sh->machine != NULL) {
        aerovm_set_ebreak_hook(sh->machine, NULL, NULL);
    }
    for (int i = 0; i < SH_MAX_OPEN_FILES; ++i) {
        if (sh->files[i] != NULL) {
            fclose(sh->files[i]);
            sh->files[i] = NULL;
        }
    }
    free(sh->cmdline);
    free(sh);
}

void aerovm_semihost_set_write_cb(aerovm_semihost_t *sh,
                                   aerovm_semihost_write_fn fn,
                                   void *user) {
    if (sh == NULL) return;
    sh->write_cb = fn;
    sh->write_user = user;
}

void aerovm_semihost_reset_exit(aerovm_semihost_t *sh) {
    if (sh == NULL) return;
    sh->exited = false;
    sh->exit_code = 0;
}

bool aerovm_semihost_has_exited(const aerovm_semihost_t *sh) {
    return sh != NULL && sh->exited;
}

int aerovm_semihost_exit_code(const aerovm_semihost_t *sh) {
    return sh != NULL ? sh->exit_code : 0;
}
