/*
 * Modular QEMU Command-Line Compatibility Frontend (`cli/cli_qemu_shim.c`).
 *
 * Lives strictly in the CLI frontend (zero bytes in `libaerovm.{a,so}` and zero
 * runtime execution cost). Translates common `qemu-system-riscv64` and
 * `qemu-system-loongarch64` invocations (`-bios`, `-kernel`, `-initrd`,
 * `-append`, `-m`, `-smp`, `-nographic`, `-machine`, `-cpu`, `-dtb`, `-drive`,
 * `-device loader,...`, `-netdev`, `-gdb`, `-no-reboot`, `-semihosting`) into
 * canonical AeroVM CLI options so existing `Makefile` / `cargo run` / OS-contest
 * test harnesses run unmodified via `QEMU=aerovm` or a `qemu-system-*` symlink.
 */
#include "cli_internal.h"

static char **g_shim_argv = NULL;
static int    g_shim_argc = 0;

void cli_qemu_free_argv(void) {
    if (g_shim_argv != NULL) {
        for (int i = 0; i < g_shim_argc; ++i) {
            free(g_shim_argv[i]);
        }
        free(g_shim_argv);
        g_shim_argv = NULL;
        g_shim_argc = 0;
    }
}

typedef struct {
    char **items;
    int    count;
    int    cap;
    bool   oom;
} argv_vec_t;

static void vec_push(argv_vec_t *v, const char *s) {
    if (v->oom || s == NULL) return;
    if (v->count + 1 >= v->cap) {
        int ncap = v->cap > 0 ? v->cap * 2 : 32;
        char **nitems = (char **)realloc(v->items, (size_t)ncap * sizeof(char *));
        if (nitems == NULL) { v->oom = true; return; }
        v->items = nitems;
        v->cap = ncap;
    }
    char *dup = strdup(s);
    if (dup == NULL) { v->oom = true; return; }
    v->items[v->count++] = dup;
    v->items[v->count] = NULL;
}

static void vec_push_pair(argv_vec_t *v, const char *flag, const char *val) {
    vec_push(v, flag);
    vec_push(v, val);
}

/* Extract `key=VALUE` (up to next `,` or NUL) from a QEMU comma-separated property string. */
static bool kv_extract(const char *spec, const char *key, char *out, size_t out_cap) {
    if (spec == NULL || key == NULL || out == NULL || out_cap == 0U) return false;
    size_t klen = strlen(key);
    const char *p = spec;
    while (*p != '\0') {
        const char *comma = strchr(p, ',');
        size_t slen = comma != NULL ? (size_t)(comma - p) : strlen(p);
        if (slen > klen + 1U && strncmp(p, key, klen) == 0 && p[klen] == '=') {
            const char *val = p + klen + 1U;
            size_t vlen = slen - (klen + 1U);
            if (vlen >= out_cap) vlen = out_cap - 1U;
            memcpy(out, val, vlen);
            out[vlen] = '\0';
            return true;
        }
        if (comma == NULL) break;
        p = comma + 1;
    }
    return false;
}

static bool kv_has_flag_on(const char *spec, const char *key) {
    char buf[32];
    if (!kv_extract(spec, key, buf, sizeof(buf))) return false;
    return strcasecmp(buf, "on") == 0 || strcasecmp(buf, "true") == 0 || strcmp(buf, "1") == 0;
}

/* Parse QEMU `-m` syntax (`256` => 256 MiB, `256M`, `1G`, `65536K`, or `size=256M`). */
static bool parse_qemu_mem_bytes(const char *spec, char *out_dec, size_t out_cap) {
    if (spec == NULL || *spec == '\0') return false;
    char sbuf[64];
    const char *s = spec;
    if (kv_extract(spec, "size", sbuf, sizeof(sbuf))) s = sbuf;
    errno = 0;
    char *end = NULL;
    unsigned long long val = strtoull(s, &end, 0);
    if (errno != 0 || end == s || val == 0ULL) return false;
    uint64_t mult = 1024ULL * 1024ULL; /* QEMU default unit for bare `-m 256` is MiB */
    if (*end != '\0') {
        if (*end == 'k' || *end == 'K') { mult = 1024ULL; ++end; }
        else if (*end == 'm' || *end == 'M') { mult = 1024ULL * 1024ULL; ++end; }
        else if (*end == 'g' || *end == 'G') { mult = 1024ULL * 1024ULL * 1024ULL; ++end; }
        else if (*end == 'b' || *end == 'B') { mult = 1ULL; ++end; }
        if (*end == 'i' || *end == 'I') ++end;
        if (*end == 'b' || *end == 'B') ++end;
        if (*end != '\0' && *end != ',') return false;
    }
    if ((uint64_t)val > UINT64_MAX / mult) return false;
    snprintf(out_dec, out_cap, "%" PRIu64, (uint64_t)val * mult);
    return true;
}

/* Parse QEMU `-smp` syntax (`4` or `cpus=4,cores=4,threads=1`). */
static bool parse_qemu_smp(const char *spec, char *out_dec, size_t out_cap) {
    if (spec == NULL || *spec == '\0') return false;
    char cbuf[32];
    const char *s = spec;
    if (kv_extract(spec, "cpus", cbuf, sizeof(cbuf))) s = cbuf;
    errno = 0;
    char *end = NULL;
    unsigned long v = strtoul(s, &end, 10);
    if (errno != 0 || end == s || (*end != '\0' && *end != ',') || v < 1UL || v > 64UL) return false;
    snprintf(out_dec, out_cap, "%lu", v);
    return true;
}

static const char *path_basename(const char *p) {
    if (p == NULL) return "";
    const char *s1 = strrchr(p, '/');
    const char *s2 = strrchr(p, '\\');
    const char *b = (s1 != NULL && s2 != NULL) ? (s1 > s2 ? s1 + 1 : s2 + 1)
                  : (s1 != NULL ? s1 + 1 : (s2 != NULL ? s2 + 1 : p));
    return b;
}

bool cli_qemu_translate_argv(int argc, char **argv, int *out_argc, char ***out_argv) {
    static bool atexit_registered = false;
    if (!atexit_registered) {
        atexit(cli_qemu_free_argv);
        atexit_registered = true;
    }
    cli_qemu_free_argv();

    argv_vec_t v = { NULL, 0, 0, false };
    vec_push(&v, (argc > 0 && argv[0] != NULL) ? argv[0] : "aerovm");

    const char *prog = (argc > 0 && argv[0] != NULL) ? path_basename(argv[0]) : "";
    bool is_qemu_bin = (strncmp(prog, "qemu-system-", 12) == 0);
    if (is_qemu_bin) {
        if (strstr(prog, "loongarch64") != NULL) {
            vec_push_pair(&v, "--arch", "loongarch64");
        } else if (strstr(prog, "riscv64") != NULL) {
            vec_push_pair(&v, "--arch", "riscv64");
        }
    }

    for (int i = 1; i < argc; ++i) {
        const char *a = argv[i];
        if (a == NULL) continue;

        if (strcmp(a, "--qemu-compat") == 0) {
            continue;
        }
        /* Zero-argument QEMU headless/monitor boilerplate flags */
        if (strcmp(a, "-nographic") == 0) {
            vec_push_pair(&v, "--display", "none");
            continue;
        }
        if (strcmp(a, "-nodefaults") == 0 || strcmp(a, "-no-user-config") == 0 ||
            strcmp(a, "-snapshot") == 0) {
            continue;
        }
        if (strcmp(a, "-no-reboot") == 0 || strcmp(a, "--no-reboot") == 0) {
            vec_push(&v, "--no-reboot");
            continue;
        }
        if (strcmp(a, "-semihosting") == 0) {
            vec_push(&v, "--semihosting");
            continue;
        }

        /* Single-dash value-taking QEMU flags */
        if (strcmp(a, "-bios") == 0 || strcmp(a, "-kernel") == 0 ||
            strcmp(a, "-initrd") == 0 || strcmp(a, "-append") == 0 ||
            strcmp(a, "-m") == 0 || strcmp(a, "-smp") == 0 ||
            strcmp(a, "-machine") == 0 || strcmp(a, "-cpu") == 0 ||
            strcmp(a, "-dtb") == 0 || strcmp(a, "-drive") == 0 ||
            strcmp(a, "-hda") == 0 || strcmp(a, "-cdrom") == 0 ||
            strcmp(a, "-device") == 0 || strcmp(a, "-netdev") == 0 ||
            strcmp(a, "-gdb") == 0 || strcmp(a, "-serial") == 0 ||
            strcmp(a, "-monitor") == 0 || strcmp(a, "-display") == 0 ||
            strcmp(a, "-vnc") == 0 || strcmp(a, "-semihosting-config") == 0) {
            if (i + 1 >= argc) {
                fprintf(stderr, "aerovm: missing argument for %s\n", a);
                for (int k = 0; k < v.count; ++k) free(v.items[k]);
                free(v.items);
                return false;
            }
            const char *val = argv[++i];
            if (strcmp(a, "-bios") == 0) {
                vec_push_pair(&v, "--bios", val);
            } else if (strcmp(a, "-kernel") == 0) {
                vec_push_pair(&v, "--kernel", val);
            } else if (strcmp(a, "-initrd") == 0) {
                vec_push_pair(&v, "--initrd", val);
            } else if (strcmp(a, "-append") == 0) {
                vec_push_pair(&v, "--bootargs", val);
            } else if (strcmp(a, "-m") == 0) {
                char mbuf[32];
                if (!parse_qemu_mem_bytes(val, mbuf, sizeof(mbuf))) {
                    fprintf(stderr, "aerovm: invalid -m size '%s'\n", val);
                    for (int k = 0; k < v.count; ++k) free(v.items[k]);
                    free(v.items);
                    return false;
                }
                vec_push_pair(&v, "--ram", mbuf);
            } else if (strcmp(a, "-smp") == 0) {
                char sbuf[16];
                if (!parse_qemu_smp(val, sbuf, sizeof(sbuf))) {
                    fprintf(stderr, "aerovm: invalid -smp '%s'\n", val);
                    for (int k = 0; k < v.count; ++k) free(v.items[k]);
                    free(v.items);
                    return false;
                }
                vec_push_pair(&v, "--harts", sbuf);
            } else if (strcmp(a, "-machine") == 0) {
                char mname[128];
                const char *comma = strchr(val, ',');
                size_t mlen = comma != NULL ? (size_t)(comma - val) : strlen(val);
                if (mlen > 0U && mlen < sizeof(mname)) {
                    memcpy(mname, val, mlen);
                    mname[mlen] = '\0';
                    if (strncmp(mname, "type=", 5) == 0) {
                        memmove(mname, mname + 5, strlen(mname + 5) + 1U);
                    }
                    if (mname[0] != '\0') vec_push_pair(&v, "-M", mname);
                }
                char dumpdtb[256];
                if (comma != NULL && kv_extract(comma + 1, "dumpdtb", dumpdtb, sizeof(dumpdtb))) {
                    vec_push_pair(&v, "--dtb", dumpdtb);
                }
            } else if (strcmp(a, "-cpu") == 0) {
                char cname[64];
                const char *comma = strchr(val, ',');
                size_t clen = comma != NULL ? (size_t)(comma - val) : strlen(val);
                if (clen >= sizeof(cname)) clen = sizeof(cname) - 1U;
                memcpy(cname, val, clen);
                cname[clen] = '\0';
                if (strcmp(cname, "rv64") == 0) {
                    vec_push_pair(&v, "--cpu", "max");
                } else if (cname[0] != '\0') {
                    vec_push_pair(&v, "--cpu", cname);
                }
            } else if (strcmp(a, "-dtb") == 0) {
                vec_push_pair(&v, "--board-dtb", val);
            } else if (strcmp(a, "-hda") == 0) {
                vec_push_pair(&v, "--drive", val);
            } else if (strcmp(a, "-cdrom") == 0) {
                size_t vl = strlen(val);
                char *ro = (char *)malloc(vl + 4U);
                if (ro != NULL) {
                    snprintf(ro, vl + 4U, "%s,ro", val);
                    vec_push_pair(&v, "--drive", ro);
                    free(ro);
                }
            } else if (strcmp(a, "-drive") == 0) {
                char fpath[512];
                if (kv_extract(val, "file", fpath, sizeof(fpath))) {
                    bool ro = kv_has_flag_on(val, "readonly") || kv_has_flag_on(val, "ro");
                    if (ro) {
                        char fspec[520];
                        snprintf(fspec, sizeof(fspec), "%s,ro", fpath);
                        vec_push_pair(&v, "--drive", fspec);
                    } else {
                        vec_push_pair(&v, "--drive", fpath);
                    }
                } else if (strchr(val, '=') == NULL) {
                    vec_push_pair(&v, "--drive", val);
                }
            } else if (strcmp(a, "-device") == 0) {
                if (strncmp(val, "loader,", 7) == 0) {
                    char lfile[512], laddr[64];
                    if (kv_extract(val + 7, "file", lfile, sizeof(lfile))) {
                        if (kv_extract(val + 7, "addr", laddr, sizeof(laddr))) {
                            char lspec[584];
                            snprintf(lspec, sizeof(lspec), "%s@%s", lfile, laddr);
                            vec_push_pair(&v, "--load", lspec);
                        } else {
                            vec_push_pair(&v, "--load", lfile);
                        }
                    }
                } else if (strncmp(val, "virtio-net", 10) == 0) {
                    vec_push(&v, "--virtio-net");
                } else if (strncmp(val, "virtio-gpu", 10) == 0) {
                    vec_push(&v, "--virtio-gpu");
                } else if (strncmp(val, "virtio-keyboard", 15) == 0 ||
                           strncmp(val, "virtio-tablet", 13) == 0 ||
                           strncmp(val, "virtio-mouse", 12) == 0) {
                    vec_push(&v, "--virtio-input");
                }
                /* Other -device entries (e.g. virtio-blk-device paired with -drive) are no-ops */
            } else if (strcmp(a, "-netdev") == 0) {
                vec_push(&v, "--virtio-net");
                char hfwd[256];
                if (kv_extract(val, "hostfwd", hfwd, sizeof(hfwd))) {
                    vec_push_pair(&v, "--hostfwd", hfwd);
                }
            } else if (strcmp(a, "-gdb") == 0) {
                const char *gs = strncmp(val, "tcp:", 4) == 0 ? (val + 4) : val;
                vec_push_pair(&v, "--gdb", gs);
            } else if (strcmp(a, "-display") == 0) {
                vec_push_pair(&v, "--display", strncmp(val, "sdl", 3) == 0 ? "sdl" : "none");
            } else if (strcmp(a, "-vnc") == 0) {
                vec_push_pair(&v, "--vnc", val);
            } else if (strcmp(a, "-semihosting-config") == 0) {
                vec_push(&v, "--semihosting");
                char sh_arg[512];
                if (kv_extract(val, "arg", sh_arg, sizeof(sh_arg))) {
                    vec_push_pair(&v, "--semihosting-cmdline", sh_arg);
                }
            }
            /* -serial and -monitor (stdio / mon:stdio / none) map natively to AeroVM stdio */
            continue;
        }

        /* Handle -M virt,prop=... inline comma properties from QEMU invocations */
        if (strcmp(a, "-M") == 0 && i + 1 < argc && strchr(argv[i + 1], ',') != NULL) {
            const char *val = argv[++i];
            char mname[128];
            const char *comma = strchr(val, ',');
            size_t mlen = (size_t)(comma - val);
            if (mlen > 0U && mlen < sizeof(mname)) {
                memcpy(mname, val, mlen);
                mname[mlen] = '\0';
                vec_push_pair(&v, "-M", mname);
            }
            char dumpdtb[256];
            if (kv_extract(comma + 1, "dumpdtb", dumpdtb, sizeof(dumpdtb))) {
                vec_push_pair(&v, "--dtb", dumpdtb);
            }
            continue;
        }

        vec_push(&v, a);
    }

    if (v.oom) {
        for (int k = 0; k < v.count; ++k) free(v.items[k]);
        free(v.items);
        return false;
    }

    g_shim_argv = v.items;
    g_shim_argc = v.count;
    *out_argc = v.count;
    *out_argv = v.items;
    return true;
}
