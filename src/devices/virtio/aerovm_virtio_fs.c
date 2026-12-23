/*
 * Pure-C11 In-Process VirtIO-FS (Device ID 26, FUSE kernel ABI v7.31)
 * Mounts natively in Linux (`mount -t virtiofs <tag> /mnt`) with zero external daemon.
 */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#if !defined(_WIN32) && !defined(_DEFAULT_SOURCE)
#define _DEFAULT_SOURCE
#endif

#include "aerovm_virtio_fs_common.h"

/* ============================================================================
 * Part 1: In-Process VirtIO-FS (Device ID 26, FUSE ABI 7.31)
 * ========================================================================== */

typedef struct vfs_node {
    bool used;
    uint64_t nodeid;
    uint64_t nlookup;
    char *rel_path;
} vfs_node_t;

typedef struct vfs_handle {
    bool used;
    bool is_dir;
    int fd;
    uint64_t nodeid;
} vfs_handle_t;

struct aerovm_virtio_fs {
    aerovm_device_t dev;
    aerovm_machine_t *machine;
    aerovm_plic_t *plic;
    int irq;
    bool read_only;
    char root_dir[VFS_ROOT_DIR_CAP];
    char tag[VFS_TAG_CAP];
    aerovm_vqueue_t queues[2]; /* 0 = hiprio, 1 = requests */
    uint32_t status, dev_feat_sel, drv_feat_sel, queue_sel, irq_status, cfg_gen;
    uint64_t drv_feat;
    uint64_t next_nodeid;
    vfs_node_t nodes[VFS_MAX_NODES];
    vfs_handle_t handles[VFS_MAX_HANDLES];
    uint8_t *req_buf;
    uint8_t *resp_buf;
};

static void virtio_fs_reset_nodes(aerovm_virtio_fs_t *fs) {
    for (size_t i = 0U; i < VFS_MAX_HANDLES; ++i) {
#if !defined(_WIN32)
        if (fs->handles[i].used && fs->handles[i].fd >= 0) close(fs->handles[i].fd);
#endif
        fs->handles[i].used = false;
        fs->handles[i].fd = -1;
    }
    for (size_t i = 0U; i < VFS_MAX_NODES; ++i) {
        free(fs->nodes[i].rel_path);
        memset(&fs->nodes[i], 0, sizeof(fs->nodes[i]));
    }
    fs->nodes[0].used = true;
    fs->nodes[0].nodeid = 1ULL; /* FUSE_ROOT_ID */
    fs->nodes[0].nlookup = 1ULL;
    fs->nodes[0].rel_path = strdup("");
    fs->next_nodeid = 2ULL;
}

static vfs_node_t *virtio_fs_find_node(aerovm_virtio_fs_t *fs, uint64_t nodeid) {
    for (size_t i = 0U; i < VFS_MAX_NODES; ++i) {
        if (fs->nodes[i].used && fs->nodes[i].nodeid == nodeid) return &fs->nodes[i];
    }
    return NULL;
}

static vfs_node_t *virtio_fs_intern_node(aerovm_virtio_fs_t *fs, const char *rel) {
    for (size_t i = 0U; i < VFS_MAX_NODES; ++i) {
        if (fs->nodes[i].used && fs->nodes[i].rel_path && strcmp(fs->nodes[i].rel_path, rel) == 0) {
            fs->nodes[i].nlookup++;
            return &fs->nodes[i];
        }
    }
    size_t free_idx = VFS_MAX_NODES;
    for (size_t i = 1U; i < VFS_MAX_NODES; ++i) {
        if (!fs->nodes[i].used) { free_idx = i; break; }
        if (fs->nodes[i].nlookup == 0ULL && free_idx == VFS_MAX_NODES) free_idx = i;
    }
    if (free_idx >= VFS_MAX_NODES) return NULL;
    free(fs->nodes[free_idx].rel_path);
    fs->nodes[free_idx].rel_path = strdup(rel);
    if (!fs->nodes[free_idx].rel_path) return NULL;
    fs->nodes[free_idx].used = true;
    fs->nodes[free_idx].nodeid = fs->next_nodeid++;
    fs->nodes[free_idx].nlookup = 1ULL;
    return &fs->nodes[free_idx];
}

static int virtio_fs_alloc_handle(aerovm_virtio_fs_t *fs, int fd, bool is_dir, uint64_t nodeid) {
    for (int i = 1; i < (int)VFS_MAX_HANDLES; ++i) {
        if (!fs->handles[i].used) {
            fs->handles[i].used = true;
            fs->handles[i].is_dir = is_dir;
            fs->handles[i].fd = fd;
            fs->handles[i].nodeid = nodeid;
            return i;
        }
    }
    return -1;
}

#if !defined(_WIN32)
static void fuse_pack_attr(uint8_t *out, uint64_t ino_override, const struct stat *st) {
    memset(out, 0, 88U);
    vfs_wr64_le(out + 0,  ino_override ? ino_override : (uint64_t)st->st_ino);
    vfs_wr64_le(out + 8,  (uint64_t)st->st_size);
    vfs_wr64_le(out + 16, (uint64_t)st->st_blocks);
    vfs_wr64_le(out + 24, (uint64_t)st->st_atime);
    vfs_wr64_le(out + 32, (uint64_t)st->st_mtime);
    vfs_wr64_le(out + 40, (uint64_t)st->st_ctime);
#ifdef st_atim
    vfs_wr32_le(out + 48, (uint32_t)st->st_atim.tv_nsec);
    vfs_wr32_le(out + 52, (uint32_t)st->st_mtim.tv_nsec);
    vfs_wr32_le(out + 56, (uint32_t)st->st_ctim.tv_nsec);
#endif
    vfs_wr32_le(out + 60, (uint32_t)st->st_mode);
    vfs_wr32_le(out + 64, (uint32_t)(st->st_nlink ? st->st_nlink : 1U));
    vfs_wr32_le(out + 68, 0U); /* present as root inside guest */
    vfs_wr32_le(out + 72, 0U);
    vfs_wr32_le(out + 76, (uint32_t)st->st_rdev);
    vfs_wr32_le(out + 80, 4096U);
    vfs_wr32_le(out + 84, 0U);
}

static size_t fuse_reply_err(uint8_t *resp, uint64_t unique, int linux_err) {
    vfs_wr32_le(resp + 0, 16U);
    vfs_wr32_le(resp + 4, (uint32_t)(-linux_err));
    vfs_wr64_le(resp + 8, unique);
    return 16U;
}

static size_t fuse_reply_ok(uint8_t *resp, uint64_t unique, size_t payload_len) {
    uint32_t total = (uint32_t)(16U + payload_len);
    vfs_wr32_le(resp + 0, total);
    vfs_wr32_le(resp + 4, 0U);
    vfs_wr64_le(resp + 8, unique);
    return (size_t)total;
}

static size_t fuse_pack_entry(uint8_t *dst, uint64_t nodeid, const struct stat *st) {
    memset(dst, 0, 128U);
    vfs_wr64_le(dst + 0,  nodeid);
    vfs_wr64_le(dst + 8,  1ULL); /* generation */
    vfs_wr64_le(dst + 16, 1ULL); /* entry_valid (1s) */
    vfs_wr64_le(dst + 24, 1ULL); /* attr_valid (1s) */
    fuse_pack_attr(dst + 40, nodeid, st);
    return 128U;
}

static size_t virtio_fs_handle_fuse(aerovm_virtio_fs_t *fs, const uint8_t *req, size_t rlen,
                                    uint8_t *resp, size_t resp_cap, bool *out_no_reply) {
    *out_no_reply = false;
    if (rlen < 40U || resp_cap < 16U) return 0U;
    uint32_t opcode = vfs_rd32_le(req + 4);
    uint64_t unique = vfs_rd64_le(req + 8);
    uint64_t nodeid = vfs_rd64_le(req + 16);
    const uint8_t *body = req + 40;
    size_t blen = rlen - 40U;

    /* FUSE_FORGET (2) & FUSE_BATCH_FORGET (42) expect NO response bytes! */
    if (opcode == 2U) {
        if (blen >= 8U && nodeid != 1ULL) {
            uint64_t nlookup = vfs_rd64_le(body);
            vfs_node_t *nd = virtio_fs_find_node(fs, nodeid);
            if (nd) nd->nlookup = (nd->nlookup > nlookup) ? (nd->nlookup - nlookup) : 0ULL;
        }
        *out_no_reply = true;
        return 0U;
    }
    if (opcode == 42U) {
        if (blen >= 8U) {
            uint32_t count = vfs_rd32_le(body);
            size_t pos = 8U;
            for (uint32_t i = 0U; i < count && pos + 16U <= blen; ++i, pos += 16U) {
                uint64_t nid = vfs_rd64_le(body + pos);
                uint64_t nl = vfs_rd64_le(body + pos + 8U);
                if (nid != 1ULL) {
                    vfs_node_t *nd = virtio_fs_find_node(fs, nid);
                    if (nd) nd->nlookup = (nd->nlookup > nl) ? (nd->nlookup - nl) : 0ULL;
                }
            }
        }
        *out_no_reply = true;
        return 0U;
    }
    if (opcode == 26U) { /* FUSE_INIT */
        if (blen < 8U) return fuse_reply_err(resp, unique, L_EINVAL);
        uint8_t *out = resp + 16;
        memset(out, 0, 64U);
        vfs_wr32_le(out + 0,  7U);      /* major */
        vfs_wr32_le(out + 4,  31U);     /* minor */
        vfs_wr32_le(out + 8,  131072U); /* max_readahead */
        vfs_wr32_le(out + 12, (1U << 0) | (1U << 5)); /* FUSE_ASYNC_READ | FUSE_BIG_WRITES */
        vfs_wr16_le(out + 16, 16U);     /* max_background */
        vfs_wr16_le(out + 18, 12U);     /* congestion_threshold */
        vfs_wr32_le(out + 20, 131072U); /* max_write */
        vfs_wr32_le(out + 24, 1U);      /* time_gran */
        vfs_wr16_le(out + 28, 32U);     /* max_pages */
        return fuse_reply_ok(resp, unique, 64U);
    }
    if (opcode == 38U) { /* FUSE_DESTROY */
        virtio_fs_reset_nodes(fs);
        return fuse_reply_ok(resp, unique, 0U);
    }
    if (opcode == 21U || opcode == 22U || opcode == 23U || opcode == 24U) { /* XATTRs */
        return fuse_reply_err(resp, unique, L_EOPNOTSUPP);
    }
    if (opcode == 25U) { /* FUSE_FLUSH */
        return fuse_reply_ok(resp, unique, 0U);
    }

    vfs_node_t *parent = virtio_fs_find_node(fs, nodeid);
    if (!parent) return fuse_reply_err(resp, unique, L_ENOENT);
    char full[2048], rel[1024];

    switch (opcode) {
    case 1U: { /* FUSE_LOOKUP */
        const char *name = (const char *)body;
        if (blen == 0U || memchr(body, '\0', blen) == NULL) return fuse_reply_err(resp, unique, L_EINVAL);
        if (!vfs_join_sandboxed(fs->root_dir, parent->rel_path, name, rel, sizeof(rel), full, sizeof(full)))
            return fuse_reply_err(resp, unique, L_EACCES);
        struct stat st;
        if (lstat(full, &st) != 0) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        vfs_node_t *child = (rel[0] == '\0') ? &fs->nodes[0] : virtio_fs_intern_node(fs, rel);
        if (!child) return fuse_reply_err(resp, unique, L_ENOSPC);
        fuse_pack_entry(resp + 16, child->nodeid, &st);
        return fuse_reply_ok(resp, unique, 128U);
    }
    case 3U: { /* FUSE_GETATTR */
        if (!vfs_join_sandboxed(fs->root_dir, parent->rel_path, NULL, rel, sizeof(rel), full, sizeof(full)))
            return fuse_reply_err(resp, unique, L_EACCES);
        struct stat st;
        if (lstat(full, &st) != 0) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        uint8_t *out = resp + 16;
        memset(out, 0, 104U);
        vfs_wr64_le(out + 0, 1ULL); /* attr_valid */
        fuse_pack_attr(out + 16, parent->nodeid, &st);
        return fuse_reply_ok(resp, unique, 104U);
    }
    case 4U: { /* FUSE_SETATTR */
        if (fs->read_only) return fuse_reply_err(resp, unique, L_EROFS);
        if (blen < 88U) return fuse_reply_err(resp, unique, L_EINVAL);
        if (!vfs_join_sandboxed(fs->root_dir, parent->rel_path, NULL, rel, sizeof(rel), full, sizeof(full)))
            return fuse_reply_err(resp, unique, L_EACCES);
        uint32_t valid = vfs_rd32_le(body + 0);
        if (valid & (1U << 0)) { /* FATTR_MODE */
            uint32_t mode = vfs_rd32_le(body + 60);
            if (chmod(full, (mode_t)(mode & 07777U)) != 0)
                return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        }
        if (valid & (1U << 3)) { /* FATTR_SIZE */
            uint64_t sz = vfs_rd64_le(body + 16);
            if (truncate(full, (off_t)sz) != 0)
                return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        }
        if (valid & ((1U << 4) | (1U << 5))) { /* FATTR_ATIME | FATTR_MTIME */
            struct timespec tv[2];
            tv[0].tv_sec = (valid & (1U << 7)) ? 0 : (time_t)vfs_rd64_le(body + 24);
            tv[0].tv_nsec = (valid & (1U << 7)) ? UTIME_NOW : ((valid & (1U << 4)) ? (long)vfs_rd32_le(body + 40) : UTIME_OMIT);
            tv[1].tv_sec = (valid & (1U << 8)) ? 0 : (time_t)vfs_rd64_le(body + 32);
            tv[1].tv_nsec = (valid & (1U << 8)) ? UTIME_NOW : ((valid & (1U << 5)) ? (long)vfs_rd32_le(body + 44) : UTIME_OMIT);
            (void)utimensat(AT_FDCWD, full, tv, AT_SYMLINK_NOFOLLOW);
        }
        struct stat st;
        if (lstat(full, &st) != 0) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        uint8_t *out = resp + 16;
        memset(out, 0, 104U);
        vfs_wr64_le(out + 0, 1ULL);
        fuse_pack_attr(out + 16, parent->nodeid, &st);
        return fuse_reply_ok(resp, unique, 104U);
    }
    case 5U: { /* FUSE_READLINK */
        if (!vfs_join_sandboxed(fs->root_dir, parent->rel_path, NULL, rel, sizeof(rel), full, sizeof(full)))
            return fuse_reply_err(resp, unique, L_EACCES);
        ssize_t n = readlink(full, (char *)(resp + 16), resp_cap - 17U);
        if (n < 0) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        return fuse_reply_ok(resp, unique, (size_t)n);
    }
    case 6U: { /* FUSE_SYMLINK: name\0target\0 */
        if (fs->read_only) return fuse_reply_err(resp, unique, L_EROFS);
        const uint8_t *nul1 = (const uint8_t *)memchr(body, '\0', blen);
        if (!nul1 || (size_t)(nul1 - body + 1) >= blen) return fuse_reply_err(resp, unique, L_EINVAL);
        const char *name = (const char *)body;
        const char *target = (const char *)(nul1 + 1);
        if (memchr(target, '\0', blen - (size_t)(nul1 - body + 1)) == NULL) return fuse_reply_err(resp, unique, L_EINVAL);
        if (!vfs_join_sandboxed(fs->root_dir, parent->rel_path, name, rel, sizeof(rel), full, sizeof(full)))
            return fuse_reply_err(resp, unique, L_EACCES);
        if (symlink(target, full) != 0) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        struct stat st;
        if (lstat(full, &st) != 0) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        vfs_node_t *nd = virtio_fs_intern_node(fs, rel);
        if (!nd) return fuse_reply_err(resp, unique, L_ENOSPC);
        fuse_pack_entry(resp + 16, nd->nodeid, &st);
        return fuse_reply_ok(resp, unique, 128U);
    }
    case 8U: { /* FUSE_MKNOD */
        if (fs->read_only) return fuse_reply_err(resp, unique, L_EROFS);
        if (blen < 17U || memchr(body + 16, '\0', blen - 16U) == NULL) return fuse_reply_err(resp, unique, L_EINVAL);
        uint32_t mode = vfs_rd32_le(body);
        const char *name = (const char *)(body + 16);
        if (!vfs_join_sandboxed(fs->root_dir, parent->rel_path, name, rel, sizeof(rel), full, sizeof(full)))
            return fuse_reply_err(resp, unique, L_EACCES);
        int fd = open(full, O_CREAT | O_EXCL | O_WRONLY, (mode_t)(mode & 0777U) | 0600U);
        if (fd < 0) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        close(fd);
        struct stat st;
        if (lstat(full, &st) != 0) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        vfs_node_t *nd = virtio_fs_intern_node(fs, rel);
        if (!nd) return fuse_reply_err(resp, unique, L_ENOSPC);
        fuse_pack_entry(resp + 16, nd->nodeid, &st);
        return fuse_reply_ok(resp, unique, 128U);
    }
    case 9U: { /* FUSE_MKDIR */
        if (fs->read_only) return fuse_reply_err(resp, unique, L_EROFS);
        if (blen < 9U || memchr(body + 8, '\0', blen - 8U) == NULL) return fuse_reply_err(resp, unique, L_EINVAL);
        uint32_t mode = vfs_rd32_le(body);
        const char *name = (const char *)(body + 8);
        if (!vfs_join_sandboxed(fs->root_dir, parent->rel_path, name, rel, sizeof(rel), full, sizeof(full)))
            return fuse_reply_err(resp, unique, L_EACCES);
        if (mkdir(full, (mode_t)(mode & 0777U) | 0700U) != 0)
            return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        struct stat st;
        if (lstat(full, &st) != 0) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        vfs_node_t *nd = virtio_fs_intern_node(fs, rel);
        if (!nd) return fuse_reply_err(resp, unique, L_ENOSPC);
        fuse_pack_entry(resp + 16, nd->nodeid, &st);
        return fuse_reply_ok(resp, unique, 128U);
    }
    case 10U:   /* FUSE_UNLINK */
    case 11U: { /* FUSE_RMDIR */
        if (fs->read_only) return fuse_reply_err(resp, unique, L_EROFS);
        if (blen == 0U || memchr(body, '\0', blen) == NULL) return fuse_reply_err(resp, unique, L_EINVAL);
        if (!vfs_join_sandboxed(fs->root_dir, parent->rel_path, (const char *)body, rel, sizeof(rel), full, sizeof(full)))
            return fuse_reply_err(resp, unique, L_EACCES);
        int rc = (opcode == 11U) ? rmdir(full) : unlink(full);
        if (rc != 0) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        return fuse_reply_ok(resp, unique, 0U);
    }
    case 12U:   /* FUSE_RENAME */
    case 45U: { /* FUSE_RENAME2 */
        if (fs->read_only) return fuse_reply_err(resp, unique, L_EROFS);
        size_t hdr_sz = (opcode == 45U) ? 16U : 8U;
        if (blen <= hdr_sz + 2U) return fuse_reply_err(resp, unique, L_EINVAL);
        uint64_t newdir_id = vfs_rd64_le(body);
        vfs_node_t *newdir = virtio_fs_find_node(fs, newdir_id);
        if (!newdir) return fuse_reply_err(resp, unique, L_ENOENT);
        const uint8_t *names = body + hdr_sz;
        size_t nrem = blen - hdr_sz;
        const uint8_t *nul1 = (const uint8_t *)memchr(names, '\0', nrem);
        if (!nul1 || (size_t)(nul1 - names + 1) >= nrem) return fuse_reply_err(resp, unique, L_EINVAL);
        const char *old_name = (const char *)names;
        const char *new_name = (const char *)(nul1 + 1);
        if (memchr(new_name, '\0', nrem - (size_t)(nul1 - names + 1)) == NULL) return fuse_reply_err(resp, unique, L_EINVAL);
        char old_rel[1024], new_rel[1024], old_full[2048], new_full[2048];
        if (!vfs_join_sandboxed(fs->root_dir, parent->rel_path, old_name, old_rel, sizeof(old_rel), old_full, sizeof(old_full)) ||
            !vfs_join_sandboxed(fs->root_dir, newdir->rel_path, new_name, new_rel, sizeof(new_rel), new_full, sizeof(new_full)))
            return fuse_reply_err(resp, unique, L_EACCES);
        if (rename(old_full, new_full) != 0) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        for (size_t i = 1U; i < VFS_MAX_NODES; ++i) {
            if (fs->nodes[i].used && fs->nodes[i].rel_path && strcmp(fs->nodes[i].rel_path, old_rel) == 0) {
                char *nr = strdup(new_rel);
                if (nr) { free(fs->nodes[i].rel_path); fs->nodes[i].rel_path = nr; }
            }
        }
        return fuse_reply_ok(resp, unique, 0U);
    }
    case 14U: { /* FUSE_OPEN */
        if (blen < 8U) return fuse_reply_err(resp, unique, L_EINVAL);
        uint32_t gflags = vfs_rd32_le(body);
        int hflags = translate_guest_open_flags(gflags, fs->read_only);
        if (hflags < 0) return fuse_reply_err(resp, unique, L_EROFS);
        if (!vfs_join_sandboxed(fs->root_dir, parent->rel_path, NULL, rel, sizeof(rel), full, sizeof(full)))
            return fuse_reply_err(resp, unique, L_EACCES);
        int fd = open(full, hflags);
        if (fd < 0) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        int fh = virtio_fs_alloc_handle(fs, fd, false, parent->nodeid);
        if (fh < 0) { close(fd); return fuse_reply_err(resp, unique, L_ENOSPC); }
        uint8_t *out = resp + 16;
        memset(out, 0, 16U);
        vfs_wr64_le(out + 0, (uint64_t)fh);
        return fuse_reply_ok(resp, unique, 16U);
    }
    case 35U: { /* FUSE_CREATE */
        if (fs->read_only) return fuse_reply_err(resp, unique, L_EROFS);
        if (blen < 17U || memchr(body + 16, '\0', blen - 16U) == NULL) return fuse_reply_err(resp, unique, L_EINVAL);
        uint32_t gflags = vfs_rd32_le(body + 0);
        uint32_t mode   = vfs_rd32_le(body + 4);
        const char *name = (const char *)(body + 16);
        int hflags = translate_guest_open_flags(gflags, false) | O_CREAT;
        if (!vfs_join_sandboxed(fs->root_dir, parent->rel_path, name, rel, sizeof(rel), full, sizeof(full)))
            return fuse_reply_err(resp, unique, L_EACCES);
        int fd = open(full, hflags, (mode_t)(mode & 0777U) | 0600U);
        if (fd < 0) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        struct stat st;
        if (fstat(fd, &st) != 0) { int e = errno; close(fd); return fuse_reply_err(resp, unique, host_errno_to_linux(e)); }
        vfs_node_t *nd = virtio_fs_intern_node(fs, rel);
        if (!nd) { close(fd); return fuse_reply_err(resp, unique, L_ENOSPC); }
        int fh = virtio_fs_alloc_handle(fs, fd, false, nd->nodeid);
        if (fh < 0) { close(fd); return fuse_reply_err(resp, unique, L_ENOSPC); }
        fuse_pack_entry(resp + 16, nd->nodeid, &st);
        memset(resp + 16 + 128, 0, 16U);
        vfs_wr64_le(resp + 16 + 128, (uint64_t)fh);
        return fuse_reply_ok(resp, unique, 144U);
    }
    case 15U: { /* FUSE_READ */
        if (blen < 24U) return fuse_reply_err(resp, unique, L_EINVAL);
        uint64_t fh = vfs_rd64_le(body + 0);
        uint64_t off = vfs_rd64_le(body + 8);
        uint32_t sz = vfs_rd32_le(body + 16);
        if (fh >= VFS_MAX_HANDLES || !fs->handles[fh].used || fs->handles[fh].fd < 0)
            return fuse_reply_err(resp, unique, L_EBADF);
        if ((size_t)sz > resp_cap - 16U) sz = (uint32_t)(resp_cap - 16U);
        ssize_t n = pread(fs->handles[fh].fd, resp + 16, sz, (off_t)off);
        if (n < 0) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        return fuse_reply_ok(resp, unique, (size_t)n);
    }
    case 16U: { /* FUSE_WRITE */
        if (fs->read_only) return fuse_reply_err(resp, unique, L_EROFS);
        if (blen < 40U) return fuse_reply_err(resp, unique, L_EINVAL);
        uint64_t fh = vfs_rd64_le(body + 0);
        uint64_t off = vfs_rd64_le(body + 8);
        uint32_t sz = vfs_rd32_le(body + 16);
        if (fh >= VFS_MAX_HANDLES || !fs->handles[fh].used || fs->handles[fh].fd < 0)
            return fuse_reply_err(resp, unique, L_EBADF);
        if (40U + (size_t)sz > blen) sz = (uint32_t)(blen - 40U);
        ssize_t n = pwrite(fs->handles[fh].fd, body + 40, sz, (off_t)off);
        if (n < 0) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        vfs_wr32_le(resp + 16, (uint32_t)n);
        vfs_wr32_le(resp + 20, 0U);
        return fuse_reply_ok(resp, unique, 8U);
    }
    case 17U: { /* FUSE_STATFS */
        if (!vfs_join_sandboxed(fs->root_dir, parent->rel_path, NULL, rel, sizeof(rel), full, sizeof(full)))
            return fuse_reply_err(resp, unique, L_EACCES);
        struct statvfs sv;
        if (statvfs(full, &sv) != 0) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        uint8_t *out = resp + 16;
        memset(out, 0, 80U);
        vfs_wr64_le(out + 0,  (uint64_t)sv.f_blocks);
        vfs_wr64_le(out + 8,  (uint64_t)sv.f_bfree);
        vfs_wr64_le(out + 16, (uint64_t)sv.f_bavail);
        vfs_wr64_le(out + 24, (uint64_t)sv.f_files);
        vfs_wr64_le(out + 32, (uint64_t)sv.f_ffree);
        vfs_wr32_le(out + 40, (uint32_t)(sv.f_bsize ? sv.f_bsize : 4096U));
        vfs_wr32_le(out + 44, (uint32_t)(sv.f_namemax ? sv.f_namemax : 255U));
        vfs_wr32_le(out + 48, (uint32_t)(sv.f_frsize ? sv.f_frsize : 4096U));
        return fuse_reply_ok(resp, unique, 80U);
    }
    case 18U:   /* FUSE_RELEASE */
    case 29U: { /* FUSE_RELEASEDIR */
        if (blen >= 8U) {
            uint64_t fh = vfs_rd64_le(body);
            if (fh < VFS_MAX_HANDLES && fs->handles[fh].used) {
                if (fs->handles[fh].fd >= 0) close(fs->handles[fh].fd);
                fs->handles[fh].used = false;
                fs->handles[fh].fd = -1;
            }
        }
        return fuse_reply_ok(resp, unique, 0U);
    }
    case 20U:   /* FUSE_FSYNC */
    case 30U: { /* FUSE_FSYNCDIR */
        if (blen >= 8U) {
            uint64_t fh = vfs_rd64_le(body);
            if (fh < VFS_MAX_HANDLES && fs->handles[fh].used && fs->handles[fh].fd >= 0)
                (void)fsync(fs->handles[fh].fd);
        }
        return fuse_reply_ok(resp, unique, 0U);
    }
    case 27U: { /* FUSE_OPENDIR */
        if (!vfs_join_sandboxed(fs->root_dir, parent->rel_path, NULL, rel, sizeof(rel), full, sizeof(full)))
            return fuse_reply_err(resp, unique, L_EACCES);
        struct stat st;
        if (lstat(full, &st) != 0) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        if (!S_ISDIR(st.st_mode)) return fuse_reply_err(resp, unique, L_ENOTDIR);
        int fh = virtio_fs_alloc_handle(fs, -1, true, parent->nodeid);
        if (fh < 0) return fuse_reply_err(resp, unique, L_ENOSPC);
        memset(resp + 16, 0, 16U);
        vfs_wr64_le(resp + 16, (uint64_t)fh);
        return fuse_reply_ok(resp, unique, 16U);
    }
    case 28U: { /* FUSE_READDIR */
        if (blen < 24U) return fuse_reply_err(resp, unique, L_EINVAL);
        uint64_t start_off = vfs_rd64_le(body + 8);
        uint32_t max_sz = vfs_rd32_le(body + 16);
        if ((size_t)max_sz > resp_cap - 16U) max_sz = (uint32_t)(resp_cap - 16U);
        if (!vfs_join_sandboxed(fs->root_dir, parent->rel_path, NULL, rel, sizeof(rel), full, sizeof(full)))
            return fuse_reply_err(resp, unique, L_EACCES);
        DIR *dp = opendir(full);
        if (!dp) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        size_t out_pos = 0U;
        uint64_t idx = 0ULL;
        struct dirent *de;
        while ((de = readdir(dp)) != NULL) {
            idx++;
            if (idx <= start_off) continue;
            size_t nlen = strlen(de->d_name);
            size_t entsz = (24U + nlen + 7U) & ~7U;
            if (out_pos + entsz > (size_t)max_sz) break;
            uint32_t dtype = de->d_type;
            if (dtype == 0U) {
                char cfull[2048], crel[1024];
                struct stat cst;
                if (vfs_join_sandboxed(fs->root_dir, parent->rel_path, de->d_name, crel, sizeof(crel), cfull, sizeof(cfull)) &&
                    lstat(cfull, &cst) == 0) {
                    dtype = (uint32_t)((cst.st_mode >> 12) & 0xFU);
                }
            }
            uint8_t *ent = resp + 16 + out_pos;
            memset(ent, 0, entsz);
            vfs_wr64_le(ent + 0,  de->d_ino ? (uint64_t)de->d_ino : (1000ULL + idx));
            vfs_wr64_le(ent + 8,  idx);
            vfs_wr32_le(ent + 16, (uint32_t)nlen);
            vfs_wr32_le(ent + 20, dtype);
            memcpy(ent + 24, de->d_name, nlen);
            out_pos += entsz;
        }
        closedir(dp);
        return fuse_reply_ok(resp, unique, out_pos);
    }
    case 34U: { /* FUSE_ACCESS */
        uint32_t mask = (blen >= 4U) ? vfs_rd32_le(body) : 0U;
        if (fs->read_only && (mask & 2U)) return fuse_reply_err(resp, unique, L_EROFS);
        if (!vfs_join_sandboxed(fs->root_dir, parent->rel_path, NULL, rel, sizeof(rel), full, sizeof(full)))
            return fuse_reply_err(resp, unique, L_EACCES);
        int am = F_OK;
        if (mask & 4U) am |= R_OK;
        if (mask & 2U) am |= W_OK;
        if (mask & 1U) am |= X_OK;
        if (access(full, am) != 0) return fuse_reply_err(resp, unique, host_errno_to_linux(errno));
        return fuse_reply_ok(resp, unique, 0U);
    }
    default:
        return fuse_reply_err(resp, unique, L_ENOSYS);
    }
}
#endif /* !_WIN32 */

static void virtio_fs_update_irq(aerovm_virtio_fs_t *fs) {
    if (fs->plic) aerovm_plic_set_irq_level(fs->plic, fs->irq, fs->irq_status != 0U);
}

static void virtio_fs_process_queue(aerovm_virtio_fs_t *fs, uint32_t qidx) {
    if (qidx >= 2U) return;
    aerovm_vqueue_t *q = &fs->queues[qidx];
    if (!q->ready || q->num == 0U) return;
    bool any = false;
    for (uint32_t it = 0U; it < q->num; ++it) {
        uint32_t head = 0U;
        if (!ovq_next_avail(fs->machine, q, &head)) break;
        aerovm_vdesc_t descs[256];
        size_t cnt = ovq_fetch_chain(fs->machine, q, head, descs, 256U);
        size_t rlen = vfs_collect_req(fs->machine, descs, cnt, fs->req_buf, VFS_MAX_BUF);
        size_t wcap = vfs_writable_cap(descs, cnt);
        if (wcap > VFS_MAX_BUF) wcap = VFS_MAX_BUF;
        uint32_t written = 0U;
#if !defined(_WIN32)
        bool no_reply = false;
        size_t out_len = virtio_fs_handle_fuse(fs, fs->req_buf, rlen, fs->resp_buf, wcap, &no_reply);
        if (!no_reply && out_len > 0U) {
            written = vfs_scatter_resp(fs->machine, descs, cnt, fs->resp_buf, out_len);
        }
#else
        (void)rlen; (void)wcap;
#endif
        ovq_push_used(fs->machine, q, head, written);
        any = true;
    }
    if (any) {
        fs->irq_status |= 1U;
        virtio_fs_update_irq(fs);
    }
}

static uint8_t virtio_fs_cfg_byte(const aerovm_virtio_fs_t *fs, uint64_t off) {
    if (off < VFS_TAG_CAP) return (uint8_t)fs->tag[off];
    if (off >= 36ULL && off < 40ULL) {
        uint32_t nrq = 1U;
        return (uint8_t)((nrq >> ((off - 36ULL) * 8ULL)) & 0xFFU);
    }
    return 0U;
}

static uint64_t virtio_fs_read(void *ctx, uint64_t off, uint32_t width) {
    aerovm_virtio_fs_t *fs = (aerovm_virtio_fs_t *)ctx;
    if (off >= 0x100ULL) {
        uint64_t v = 0ULL;
        for (uint32_t i = 0U; i < width && i < 8U; ++i)
            v |= (uint64_t)virtio_fs_cfg_byte(fs, off - 0x100ULL + i) << (i * 8U);
        return v;
    }
    if (width != 4U) {
        if (width == 8U) return virtio_fs_read(ctx, off, 4U) | (virtio_fs_read(ctx, off + 4U, 4U) << 32);
        return (virtio_fs_read(ctx, off & ~3ULL, 4U) >> ((off & 3ULL) * 8ULL)) & ((width == 1U) ? 0xFFULL : 0xFFFFULL);
    }
    aerovm_vqueue_t *q = (fs->queue_sel < 2U) ? &fs->queues[fs->queue_sel] : NULL;
    switch (off) {
    case 0x000: return VFS_MAGIC;
    case 0x004: return 2U;
    case 0x008: return VIRTIO_ID_FS;
    case 0x00C: return VFS_VENDOR;
    case 0x010: return (fs->dev_feat_sel == 1U) ? 1U : 0U; /* VIRTIO_F_VERSION_1 (bit 32) */
    case 0x034: return q ? VFS_QUEUE_MAX : 0U;
    case 0x044: return (q && q->ready) ? 1U : 0U;
    case 0x060: return fs->irq_status;
    case 0x070: return fs->status;
    case 0x080: return q ? (uint32_t)q->desc_addr : 0U;
    case 0x084: return q ? (uint32_t)(q->desc_addr >> 32) : 0U;
    case 0x090: return q ? (uint32_t)q->avail_addr : 0U;
    case 0x094: return q ? (uint32_t)(q->avail_addr >> 32) : 0U;
    case 0x0A0: return q ? (uint32_t)q->used_addr : 0U;
    case 0x0A4: return q ? (uint32_t)(q->used_addr >> 32) : 0U;
    case 0x0FC: return fs->cfg_gen;
    default:    return 0U;
    }
}

static void virtio_fs_reset_op(void *ctx) {
    aerovm_virtio_fs_t *fs = (aerovm_virtio_fs_t *)ctx;
    fs->status = 0U; fs->dev_feat_sel = 0U; fs->drv_feat_sel = 0U;
    fs->drv_feat = 0ULL; fs->queue_sel = 0U; fs->irq_status = 0U;
    memset(fs->queues, 0, sizeof(fs->queues));
    virtio_fs_reset_nodes(fs);
    virtio_fs_update_irq(fs);
}

static void virtio_fs_write(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    aerovm_virtio_fs_t *fs = (aerovm_virtio_fs_t *)ctx;
    if (width == 8U) { virtio_fs_write(ctx, off, 4U, value); virtio_fs_write(ctx, off + 4U, 4U, value >> 32); return; }
    if (width != 4U) return;
    uint32_t v = (uint32_t)value;
    aerovm_vqueue_t *q = (fs->queue_sel < 2U) ? &fs->queues[fs->queue_sel] : NULL;
    switch (off) {
    case 0x014: fs->dev_feat_sel = v; break;
    case 0x020:
        if (fs->drv_feat_sel == 0U) fs->drv_feat = (fs->drv_feat & 0xFFFFFFFF00000000ULL) | v;
        else if (fs->drv_feat_sel == 1U) fs->drv_feat = (fs->drv_feat & 0xFFFFFFFFULL) | ((uint64_t)v << 32);
        break;
    case 0x024: fs->drv_feat_sel = v; break;
    case 0x030: fs->queue_sel = v; break;
    case 0x038: if (q) q->num = (v & 0xFFFFU) <= VFS_QUEUE_MAX ? (v & 0xFFFFU) : VFS_QUEUE_MAX; break;
    case 0x044: if (q) { q->ready = (v & 1U) != 0U; if (!q->ready) { q->last_avail_idx = 0U; q->last_used_idx = 0U; } } break;
    case 0x050: virtio_fs_process_queue(fs, v); break;
    case 0x064: fs->irq_status &= ~v; virtio_fs_update_irq(fs); break;
    case 0x070: if (v == 0U) virtio_fs_reset_op(fs); else fs->status = v & 0xFFU; break;
    case 0x080: if (q) q->desc_addr = (q->desc_addr & 0xFFFFFFFF00000000ULL) | v; break;
    case 0x084: if (q) q->desc_addr = (q->desc_addr & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    case 0x090: if (q) q->avail_addr = (q->avail_addr & 0xFFFFFFFF00000000ULL) | v; break;
    case 0x094: if (q) q->avail_addr = (q->avail_addr & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    case 0x0A0: if (q) q->used_addr = (q->used_addr & 0xFFFFFFFF00000000ULL) | v; break;
    case 0x0A4: if (q) q->used_addr = (q->used_addr & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    default: break;
    }
}

static void virtio_fs_emit_fdt(void *ctx, const aerovm_device_t *dev, aerovm_fdt_writer_t *fdt) {
    aerovm_virtio_fs_t *fs = (aerovm_virtio_fs_t *)ctx;
    char node[64];
    snprintf(node, sizeof(node), "virtio_mmio@%" PRIx64, dev->base);
    aerovm_fdt_begin_node(fdt, node);
    aerovm_fdt_prop_string(fdt, "compatible", "virtio,mmio");
    aerovm_fdt_prop_reg(fdt, dev->base, dev->size);
    aerovm_fdt_prop_plic_irq(fdt, (uint32_t)fs->irq);
    aerovm_fdt_end_node(fdt);
}

static const aerovm_device_ops_t k_virtio_fs_ops = {
    .read = virtio_fs_read,
    .write = virtio_fs_write,
    .reset = virtio_fs_reset_op,
    .emit_fdt = virtio_fs_emit_fdt,
};

aerovm_virtio_fs_t *aerovm_virtio_fs_create(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                              int irq, uint64_t base_addr,
                                              const char *host_dir, const char *mount_tag,
                                              bool read_only) {
    if (!machine || !host_dir || !*host_dir) return NULL;
#if !defined(_WIN32)
    struct stat st;
    if (stat(host_dir, &st) != 0 || !S_ISDIR(st.st_mode)) return NULL;
#endif
    aerovm_virtio_fs_t *fs = (aerovm_virtio_fs_t *)calloc(1U, sizeof(*fs));
    if (!fs) return NULL;
    fs->req_buf = (uint8_t *)malloc(VFS_MAX_BUF);
    fs->resp_buf = (uint8_t *)malloc(VFS_MAX_BUF);
    if (!fs->req_buf || !fs->resp_buf) {
        free(fs->req_buf); free(fs->resp_buf); free(fs);
        return NULL;
    }
    fs->machine = machine;
    fs->plic = plic;
    fs->irq = irq;
    fs->read_only = read_only;
    vfs_resolve_root_dir(host_dir, fs->root_dir, sizeof(fs->root_dir));
    const char *tag = (mount_tag && *mount_tag) ? mount_tag : "hostshare";
    memset(fs->tag, 0, sizeof(fs->tag));
    size_t tl = strlen(tag);
    if (tl > VFS_TAG_CAP) tl = VFS_TAG_CAP;
    memcpy(fs->tag, tag, tl);
    for (size_t i = 0U; i < VFS_MAX_HANDLES; ++i) fs->handles[i].fd = -1;
    virtio_fs_reset_nodes(fs);

    fs->dev.ops = &k_virtio_fs_ops;
    fs->dev.ctx = fs;
    fs->dev.base = base_addr;
    fs->dev.size = 0x1000ULL;
    fs->dev.name = "virtio-fs";
    return fs;
}

void aerovm_virtio_fs_destroy(aerovm_virtio_fs_t *fs) {
    if (!fs) return;
    for (size_t i = 0U; i < VFS_MAX_HANDLES; ++i) {
#if !defined(_WIN32)
        if (fs->handles[i].used && fs->handles[i].fd >= 0) close(fs->handles[i].fd);
#endif
    }
    for (size_t i = 0U; i < VFS_MAX_NODES; ++i) free(fs->nodes[i].rel_path);
    free(fs->req_buf);
    free(fs->resp_buf);
    free(fs);
}

aerovm_device_t *aerovm_virtio_fs_device(aerovm_virtio_fs_t *fs) {
    return fs ? &fs->dev : NULL;
}

