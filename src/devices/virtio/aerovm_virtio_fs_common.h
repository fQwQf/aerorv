/*
 * Shared sandboxing, errno/open-flag mapping, root-path resolution, and VirtIO
 * descriptor helpers for VirtIO-FS (FUSE 7.31) and VirtIO-9P (9P2000.L).
 */
#ifndef AEROVM_VIRTIO_FS_COMMON_H
#define AEROVM_VIRTIO_FS_COMMON_H

#include "aerovm_virtio_common.h"

#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if !defined(_WIN32)
#include <dirent.h>
#include <fcntl.h>
#include <limits.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>
#endif

#define VFS_ROOT_DIR_CAP  4096U


#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if !defined(_WIN32)
#include <dirent.h>
#include <fcntl.h>
#include <limits.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>
#endif

#define VFS_MAGIC         0x74726976U
#define VFS_VENDOR        0x554D4551U
#define VIRTIO_ID_9P      9U
#define VIRTIO_ID_FS      26U
#define VFS_QUEUE_MAX     256U
#define VFS_MAX_BUF       (256U * 1024U)
#define VFS_MAX_NODES     2048U
#define VFS_MAX_HANDLES   256U
#define VFS_TAG_CAP       36U

/* Canonical Linux errno numbers for FUSE / 9P2000.L wire responses */
#define L_EPERM       1
#define L_ENOENT      2
#define L_EIO         5
#define L_EBADF       9
#define L_EACCES     13
#define L_EEXIST     17
#define L_ENOTDIR    20
#define L_EISDIR     21
#define L_EINVAL     22
#define L_ENOSPC     28
#define L_EROFS      30
#define L_ENAMETOOLONG 36
#define L_ENOSYS     38
#define L_ENOTEMPTY  39
#define L_ENODATA    61
#define L_EOPNOTSUPP 95

#if !defined(_WIN32)
static inline inline inline inline inline inline inline inline inline inline inline int host_errno_to_linux(int e) {
    switch (e) {
    case 0:           return 0;
    case EPERM:       return L_EPERM;
    case ENOENT:      return L_ENOENT;
    case EBADF:       return L_EBADF;
    case EACCES:      return L_EACCES;
    case EEXIST:      return L_EEXIST;
    case ENOTDIR:     return L_ENOTDIR;
    case EISDIR:      return L_EISDIR;
    case EINVAL:      return L_EINVAL;
    case ENOSPC:      return L_ENOSPC;
    case EROFS:       return L_EROFS;
    case ENAMETOOLONG:return L_ENAMETOOLONG;
    case ENOTEMPTY:   return L_ENOTEMPTY;
#ifdef ENODATA
    case ENODATA:     return L_ENODATA;
#endif
    case EOPNOTSUPP:  return L_EOPNOTSUPP;
    default:          return L_EIO;
    }
}

static inline inline inline inline inline inline inline inline inline inline inline int translate_guest_open_flags(uint32_t gflags, bool read_only) {
    int acc = (int)(gflags & 3U);
    if (read_only && (acc != 0 || (gflags & 01100U) != 0U)) return -1;
    int h = (acc == 1) ? O_WRONLY : ((acc == 2) ? O_RDWR : O_RDONLY);
    /* RISC-V Linux generic O_* octal constants match asm-generic/fcntl.h */
    if (gflags & 00000100U) h |= O_CREAT;
    if (gflags & 00000200U) h |= O_EXCL;
    if (gflags & 00001000U) h |= O_TRUNC;
    if (gflags & 00002000U) h |= O_APPEND;
#ifdef O_NOFOLLOW
    if (gflags & 00400000U) h |= O_NOFOLLOW;
#endif
    return h;
}
#endif

/* Validate and join a relative path beneath root without allowing '..' escape. */
static inline inline inline inline inline inline inline inline inline inline inline bool vfs_join_sandboxed(const char *root, const char *base_rel,
                               const char *child, char *out_rel, size_t rel_cap,
                               char *out_full, size_t full_cap) {
    if (!root || !out_rel || !out_full) return false;
    char combined[4096];
    if (child == NULL || child[0] == '\0' || strcmp(child, ".") == 0) {
        snprintf(combined, sizeof(combined), "%s", base_rel ? base_rel : "");
    } else {
        if (strchr(child, '/') != NULL) return false;
        if (strcmp(child, "..") == 0) {
            snprintf(combined, sizeof(combined), "%s", base_rel ? base_rel : "");
            char *slash = strrchr(combined, '/');
            if (slash != NULL) *slash = '\0';
            else combined[0] = '\0';
        } else if (base_rel != NULL && base_rel[0] != '\0') {
            int n = snprintf(combined, sizeof(combined), "%s/%s", base_rel, child);
            if (n < 0 || (size_t)n >= sizeof(combined)) return false;
        } else {
            int n = snprintf(combined, sizeof(combined), "%s", child);
            if (n < 0 || (size_t)n >= sizeof(combined)) return false;
        }
    }
    size_t clen = strlen(combined);
    if (clen >= rel_cap) return false;
    memcpy(out_rel, combined, clen + 1U);
    int fn = (combined[0] != '\0')
                 ? snprintf(out_full, full_cap, "%s/%s", root, combined)
                 : snprintf(out_full, full_cap, "%s", root);
    return fn > 0 && (size_t)fn < full_cap;
}

static inline inline inline inline inline inline inline inline inline inline inline uint16_t vfs_rd16_le(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
static inline inline inline inline inline inline inline inline inline inline inline uint32_t vfs_rd32_le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline inline inline inline inline inline inline inline inline inline inline uint64_t vfs_rd64_le(const uint8_t *p) {
    return (uint64_t)vfs_rd32_le(p) | ((uint64_t)vfs_rd32_le(p + 4) << 32);
}
static inline inline inline inline inline inline inline inline inline inline inline void vfs_wr16_le(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline inline inline inline inline inline inline inline inline inline inline void vfs_wr32_le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static inline inline inline inline inline inline inline inline inline inline inline void vfs_wr64_le(uint8_t *p, uint64_t v) {
    vfs_wr32_le(p, (uint32_t)v); vfs_wr32_le(p + 4, (uint32_t)(v >> 32));
}

/* Read all guest-readable descriptors and write response to guest-writable descriptors. */
static inline inline inline inline inline inline inline inline inline inline inline size_t vfs_collect_req(aerovm_machine_t *m, const aerovm_vdesc_t *descs, size_t cnt,
                              uint8_t *buf, size_t cap) {
    size_t pos = 0U;
    for (size_t i = 0U; i < cnt; ++i) {
        if ((descs[i].flags & 2U) != 0U || descs[i].len == 0U) continue;
        if (pos >= cap) break;
        size_t take = descs[i].len;
        if (take > cap - pos) take = cap - pos;
        if (!aerovm_ram_read(m, descs[i].addr, buf + pos, take)) break;
        pos += take;
    }
    return pos;
}

static inline inline inline inline inline inline inline inline inline inline inline uint32_t vfs_scatter_resp(aerovm_machine_t *m, const aerovm_vdesc_t *descs, size_t cnt,
                                 const uint8_t *resp, size_t rlen) {
    size_t written = 0U;
    for (size_t i = 0U; i < cnt && written < rlen; ++i) {
        if ((descs[i].flags & 2U) == 0U || descs[i].len == 0U) continue;
        size_t take = descs[i].len;
        if (take > rlen - written) take = rlen - written;
        (void)aerovm_ram_write(m, descs[i].addr, resp + written, take);
        written += take;
    }
    return (uint32_t)written;
}

static inline inline inline inline inline inline inline inline inline inline inline size_t vfs_writable_cap(const aerovm_vdesc_t *descs, size_t cnt) {
    size_t cap = 0U;
    for (size_t i = 0U; i < cnt; ++i) {
        if ((descs[i].flags & 2U) != 0U) cap += descs[i].len;
    }
    return cap;
}


static inline void vfs_resolve_root_dir(const char *host_dir, char *out_buf, size_t out_cap) {
    if (!out_buf || out_cap == 0U) return;
#if !defined(_WIN32)
    /* Dynamic realpath(host_dir, NULL) avoids fixed-buffer __realpath_chk traps
     * under -D_FORTIFY_SOURCE=2/3 regardless of host PATH_MAX configuration. */
    char *rp = realpath(host_dir, NULL);
    if (rp != NULL) {
        snprintf(out_buf, out_cap, "%s", rp);
        free(rp);
        return;
    }
#endif
    snprintf(out_buf, out_cap, "%s", host_dir ? host_dir : "");
}

#endif /* AEROVM_VIRTIO_FS_COMMON_H */
