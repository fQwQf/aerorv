/*
 * Pure-C11 In-Process VirtIO-9P (Device ID 9, 9P2000.L)
 * Mounts natively in 9p-enabled kernels (`mount -t 9p -o trans=virtio <tag> /mnt`).
 */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#if !defined(_WIN32) && !defined(_DEFAULT_SOURCE)
#define _DEFAULT_SOURCE
#endif

#include "aerovm_virtio_fs_common.h"

/* ============================================================================
 * Part 2: Pure-C11 VirtIO-9P (Device ID 9, 9P2000.L)
 * ========================================================================== */

#define P9_MAX_FIDS 256U

typedef struct p9_fid {
    bool used;
    uint32_t fid;
    int fd;
    char *rel_path;
} p9_fid_t;

struct aerovm_virtio_9p {
    aerovm_device_t dev;
    aerovm_machine_t *machine;
    aerovm_plic_t *plic;
    int irq;
    bool read_only;
    char root_dir[VFS_ROOT_DIR_CAP];
    char tag[64];
    uint16_t tag_len;
    aerovm_vqueue_t vq;
    uint32_t status, dev_feat_sel, drv_feat_sel, queue_sel, irq_status, cfg_gen;
    uint64_t drv_feat;
    uint32_t msize;
    p9_fid_t fids[P9_MAX_FIDS];
    uint8_t *req_buf;
    uint8_t *resp_buf;
};

static void p9_close_fid(p9_fid_t *f) {
#if !defined(_WIN32)
    if (f->fd >= 0) close(f->fd);
#endif
    free(f->rel_path);
    memset(f, 0, sizeof(*f));
    f->fd = -1;
}

static p9_fid_t *p9_find_fid(aerovm_virtio_9p_t *p9, uint32_t fid) {
    for (size_t i = 0U; i < P9_MAX_FIDS; ++i) {
        if (p9->fids[i].used && p9->fids[i].fid == fid) return &p9->fids[i];
    }
    return NULL;
}

static p9_fid_t *p9_alloc_fid(aerovm_virtio_9p_t *p9, uint32_t fid, const char *rel) {
    p9_fid_t *ex = p9_find_fid(p9, fid);
    if (ex) p9_close_fid(ex);
    for (size_t i = 0U; i < P9_MAX_FIDS; ++i) {
        if (!p9->fids[i].used) {
            p9->fids[i].rel_path = strdup(rel);
            if (!p9->fids[i].rel_path) return NULL;
            p9->fids[i].used = true;
            p9->fids[i].fid = fid;
            p9->fids[i].fd = -1;
            return &p9->fids[i];
        }
    }
    return NULL;
}

#if !defined(_WIN32)
static void p9_pack_qid(uint8_t *dst, const struct stat *st) {
    uint8_t qt = S_ISDIR(st->st_mode) ? 0x80U : (S_ISLNK(st->st_mode) ? 0x02U : 0x00U);
    dst[0] = qt;
    vfs_wr32_le(dst + 1, (uint32_t)st->st_mtime);
    vfs_wr64_le(dst + 5, (uint64_t)st->st_ino);
}

static size_t p9_reply_err(uint8_t *resp, uint16_t tag, int lerr) {
    vfs_wr32_le(resp + 0, 11U);
    resp[4] = 7U; /* Rlerror */
    vfs_wr16_le(resp + 5, tag);
    vfs_wr32_le(resp + 7, (uint32_t)lerr);
    return 11U;
}

static size_t p9_reply_done(uint8_t *resp, uint8_t rtype, uint16_t tag, size_t body_len) {
    uint32_t tot = (uint32_t)(7U + body_len);
    vfs_wr32_le(resp + 0, tot);
    resp[4] = rtype;
    vfs_wr16_le(resp + 5, tag);
    return (size_t)tot;
}

static bool p9_read_str(const uint8_t *buf, size_t len, size_t *pos, char *out, size_t cap) {
    if (*pos + 2U > len) return false;
    uint16_t sl = vfs_rd16_le(buf + *pos);
    *pos += 2U;
    if (*pos + sl > len || (size_t)sl + 1U > cap) return false;
    memcpy(out, buf + *pos, sl);
    out[sl] = '\0';
    *pos += sl;
    return true;
}

static size_t p9_handle_msg(aerovm_virtio_9p_t *p9, const uint8_t *req, size_t rlen,
                            uint8_t *resp, size_t resp_cap) {
    if (rlen < 7U || resp_cap < 16U) return 0U;
    uint8_t type = req[4];
    uint16_t tag = vfs_rd16_le(req + 5);
    const uint8_t *b = req + 7;
    size_t blen = rlen - 7U;
    uint8_t *out = resp + 7;

    switch (type) {
    case 100U: { /* Tversion */
        size_t pos = 4U;
        char ver[64];
        if (blen < 6U || !p9_read_str(b, blen, &pos, ver, sizeof(ver)))
            return p9_reply_err(resp, tag, L_EINVAL);
        uint32_t msz = vfs_rd32_le(b);
        if (msz > VFS_MAX_BUF) msz = VFS_MAX_BUF;
        if (msz < 4096U) msz = 4096U;
        p9->msize = msz;
        const char *rv = (strncmp(ver, "9P2000.L", 8) == 0) ? "9P2000.L" : "unknown";
        uint16_t rvl = (uint16_t)strlen(rv);
        vfs_wr32_le(out + 0, msz);
        vfs_wr16_le(out + 4, rvl);
        memcpy(out + 6, rv, rvl);
        return p9_reply_done(resp, 101U, tag, 6U + rvl);
    }
    case 104U: { /* Tattach */
        if (blen < 8U) return p9_reply_err(resp, tag, L_EINVAL);
        uint32_t fid = vfs_rd32_le(b);
        struct stat st;
        if (lstat(p9->root_dir, &st) != 0) return p9_reply_err(resp, tag, host_errno_to_linux(errno));
        if (!p9_alloc_fid(p9, fid, "")) return p9_reply_err(resp, tag, L_ENOSPC);
        p9_pack_qid(out, &st);
        return p9_reply_done(resp, 105U, tag, 13U);
    }
    case 108U: /* Tflush */
        return p9_reply_done(resp, 109U, tag, 0U);
    case 110U: { /* Twalk */
        if (blen < 10U) return p9_reply_err(resp, tag, L_EINVAL);
        uint32_t fid = vfs_rd32_le(b + 0);
        uint32_t newfid = vfs_rd32_le(b + 4);
        uint16_t nwname = vfs_rd16_le(b + 8);
        if (nwname > 16U) return p9_reply_err(resp, tag, L_EINVAL);
        p9_fid_t *f = p9_find_fid(p9, fid);
        if (!f) return p9_reply_err(resp, tag, L_EBADF);
        char cur_rel[1024], next_rel[1024], full[2048];
        snprintf(cur_rel, sizeof(cur_rel), "%s", f->rel_path);
        size_t pos = 10U;
        uint16_t nwqid = 0U;
        for (uint16_t i = 0U; i < nwname; ++i) {
            char comp[256];
            if (!p9_read_str(b, blen, &pos, comp, sizeof(comp))) return p9_reply_err(resp, tag, L_EINVAL);
            if (!vfs_join_sandboxed(p9->root_dir, cur_rel, comp, next_rel, sizeof(next_rel), full, sizeof(full)))
                return p9_reply_err(resp, tag, L_EACCES);
            struct stat st;
            if (lstat(full, &st) != 0) {
                if (i == 0U) return p9_reply_err(resp, tag, host_errno_to_linux(errno));
                break;
            }
            p9_pack_qid(out + 2U + (size_t)nwqid * 13U, &st);
            nwqid++;
            snprintf(cur_rel, sizeof(cur_rel), "%s", next_rel);
        }
        if (nwqid == nwname) {
            if (!p9_alloc_fid(p9, newfid, cur_rel)) return p9_reply_err(resp, tag, L_ENOSPC);
        }
        vfs_wr16_le(out, nwqid);
        return p9_reply_done(resp, 111U, tag, 2U + (size_t)nwqid * 13U);
    }
    case 120U: { /* Tclunk */
        if (blen < 4U) return p9_reply_err(resp, tag, L_EINVAL);
        p9_fid_t *f = p9_find_fid(p9, vfs_rd32_le(b));
        if (f) p9_close_fid(f);
        return p9_reply_done(resp, 121U, tag, 0U);
    }
    case 24U: { /* Tgetattr */
        if (blen < 12U) return p9_reply_err(resp, tag, L_EINVAL);
        p9_fid_t *f = p9_find_fid(p9, vfs_rd32_le(b));
        if (!f) return p9_reply_err(resp, tag, L_EBADF);
        char rel[1024], full[2048];
        if (!vfs_join_sandboxed(p9->root_dir, f->rel_path, NULL, rel, sizeof(rel), full, sizeof(full)))
            return p9_reply_err(resp, tag, L_EACCES);
        struct stat st;
        if (lstat(full, &st) != 0) return p9_reply_err(resp, tag, host_errno_to_linux(errno));
        memset(out, 0, 141U);
        vfs_wr64_le(out + 0, 0x07FFULL); /* P9_STATS_BASIC */
        p9_pack_qid(out + 8, &st);
        vfs_wr32_le(out + 21, (uint32_t)st.st_mode);
        vfs_wr32_le(out + 25, 0U);
        vfs_wr32_le(out + 29, 0U);
        vfs_wr64_le(out + 33, (uint64_t)(st.st_nlink ? st.st_nlink : 1U));
        vfs_wr64_le(out + 41, (uint64_t)st.st_rdev);
        vfs_wr64_le(out + 49, (uint64_t)st.st_size);
        vfs_wr64_le(out + 57, 4096ULL);
        vfs_wr64_le(out + 65, (uint64_t)st.st_blocks);
        vfs_wr64_le(out + 73, (uint64_t)st.st_atime);
        vfs_wr64_le(out + 89, (uint64_t)st.st_mtime);
        vfs_wr64_le(out + 105, (uint64_t)st.st_ctime);
        return p9_reply_done(resp, 25U, tag, 141U);
    }
    case 12U: { /* Tlopen */
        if (blen < 8U) return p9_reply_err(resp, tag, L_EINVAL);
        p9_fid_t *f = p9_find_fid(p9, vfs_rd32_le(b));
        uint32_t gflags = vfs_rd32_le(b + 4);
        if (!f) return p9_reply_err(resp, tag, L_EBADF);
        char rel[1024], full[2048];
        if (!vfs_join_sandboxed(p9->root_dir, f->rel_path, NULL, rel, sizeof(rel), full, sizeof(full)))
            return p9_reply_err(resp, tag, L_EACCES);
        struct stat st;
        if (lstat(full, &st) != 0) return p9_reply_err(resp, tag, host_errno_to_linux(errno));
        if (!S_ISDIR(st.st_mode)) {
            int hf = translate_guest_open_flags(gflags, p9->read_only);
            if (hf < 0) return p9_reply_err(resp, tag, L_EROFS);
            if (f->fd >= 0) close(f->fd);
            f->fd = open(full, hf);
            if (f->fd < 0) return p9_reply_err(resp, tag, host_errno_to_linux(errno));
        }
        p9_pack_qid(out, &st);
        vfs_wr32_le(out + 13, p9->msize - 24U);
        return p9_reply_done(resp, 13U, tag, 17U);
    }
    case 14U: { /* Tlcreate */
        if (p9->read_only) return p9_reply_err(resp, tag, L_EROFS);
        size_t pos = 4U;
        char name[256];
        if (blen < 16U || !p9_read_str(b, blen, &pos, name, sizeof(name)) || pos + 12U > blen)
            return p9_reply_err(resp, tag, L_EINVAL);
        p9_fid_t *f = p9_find_fid(p9, vfs_rd32_le(b));
        if (!f) return p9_reply_err(resp, tag, L_EBADF);
        uint32_t gflags = vfs_rd32_le(b + pos);
        uint32_t mode   = vfs_rd32_le(b + pos + 4U);
        char rel[1024], full[2048];
        if (!vfs_join_sandboxed(p9->root_dir, f->rel_path, name, rel, sizeof(rel), full, sizeof(full)))
            return p9_reply_err(resp, tag, L_EACCES);
        int hf = translate_guest_open_flags(gflags, false) | O_CREAT;
        int fd = open(full, hf, (mode_t)(mode & 0777U) | 0600U);
        if (fd < 0) return p9_reply_err(resp, tag, host_errno_to_linux(errno));
        struct stat st;
        if (fstat(fd, &st) != 0) { int e = errno; close(fd); return p9_reply_err(resp, tag, host_errno_to_linux(e)); }
        if (f->fd >= 0) close(f->fd);
        f->fd = fd;
        free(f->rel_path);
        f->rel_path = strdup(rel);
        p9_pack_qid(out, &st);
        vfs_wr32_le(out + 13, p9->msize - 24U);
        return p9_reply_done(resp, 15U, tag, 17U);
    }
    case 116U: { /* Tread */
        if (blen < 16U) return p9_reply_err(resp, tag, L_EINVAL);
        p9_fid_t *f = p9_find_fid(p9, vfs_rd32_le(b));
        uint64_t off = vfs_rd64_le(b + 4);
        uint32_t cnt = vfs_rd32_le(b + 12);
        if (!f || f->fd < 0) return p9_reply_err(resp, tag, L_EBADF);
        if ((size_t)cnt > resp_cap - 11U) cnt = (uint32_t)(resp_cap - 11U);
        ssize_t n = pread(f->fd, out + 4, cnt, (off_t)off);
        if (n < 0) return p9_reply_err(resp, tag, host_errno_to_linux(errno));
        vfs_wr32_le(out, (uint32_t)n);
        return p9_reply_done(resp, 117U, tag, 4U + (size_t)n);
    }
    case 118U: { /* Twrite */
        if (p9->read_only) return p9_reply_err(resp, tag, L_EROFS);
        if (blen < 16U) return p9_reply_err(resp, tag, L_EINVAL);
        p9_fid_t *f = p9_find_fid(p9, vfs_rd32_le(b));
        uint64_t off = vfs_rd64_le(b + 4);
        uint32_t cnt = vfs_rd32_le(b + 12);
        if (!f || f->fd < 0) return p9_reply_err(resp, tag, L_EBADF);
        if (16U + (size_t)cnt > blen) cnt = (uint32_t)(blen - 16U);
        ssize_t n = pwrite(f->fd, b + 16, cnt, (off_t)off);
        if (n < 0) return p9_reply_err(resp, tag, host_errno_to_linux(errno));
        vfs_wr32_le(out, (uint32_t)n);
        return p9_reply_done(resp, 119U, tag, 4U);
    }
    case 40U: { /* Treaddir */
        if (blen < 16U) return p9_reply_err(resp, tag, L_EINVAL);
        p9_fid_t *f = p9_find_fid(p9, vfs_rd32_le(b));
        uint64_t start_off = vfs_rd64_le(b + 4);
        uint32_t max_cnt = vfs_rd32_le(b + 12);
        if (!f) return p9_reply_err(resp, tag, L_EBADF);
        if ((size_t)max_cnt > resp_cap - 11U) max_cnt = (uint32_t)(resp_cap - 11U);
        char rel[1024], full[2048];
        if (!vfs_join_sandboxed(p9->root_dir, f->rel_path, NULL, rel, sizeof(rel), full, sizeof(full)))
            return p9_reply_err(resp, tag, L_EACCES);
        DIR *dp = opendir(full);
        if (!dp) return p9_reply_err(resp, tag, host_errno_to_linux(errno));
        size_t dpos = 0U;
        uint64_t idx = 0ULL;
        struct dirent *de;
        while ((de = readdir(dp)) != NULL) {
            idx++;
            if (idx <= start_off) continue;
            uint16_t nl = (uint16_t)strlen(de->d_name);
            size_t rec_sz = 13U + 8U + 1U + 2U + nl;
            if (dpos + rec_sz > (size_t)max_cnt) break;
            char crel[1024], cfull[2048];
            struct stat cst;
            memset(&cst, 0, sizeof(cst));
            if (vfs_join_sandboxed(p9->root_dir, f->rel_path, de->d_name, crel, sizeof(crel), cfull, sizeof(cfull)))
                (void)lstat(cfull, &cst);
            uint8_t *e = out + 4U + dpos;
            p9_pack_qid(e, &cst);
            vfs_wr64_le(e + 13, idx);
            e[21] = de->d_type ? de->d_type : (uint8_t)((cst.st_mode >> 12) & 0xFU);
            vfs_wr16_le(e + 22, nl);
            memcpy(e + 24, de->d_name, nl);
            dpos += rec_sz;
        }
        closedir(dp);
        vfs_wr32_le(out, (uint32_t)dpos);
        return p9_reply_done(resp, 41U, tag, 4U + dpos);
    }
    case 72U: { /* Tmkdir */
        if (p9->read_only) return p9_reply_err(resp, tag, L_EROFS);
        size_t pos = 4U;
        char name[256];
        if (blen < 14U || !p9_read_str(b, blen, &pos, name, sizeof(name)) || pos + 4U > blen)
            return p9_reply_err(resp, tag, L_EINVAL);
        p9_fid_t *f = p9_find_fid(p9, vfs_rd32_le(b));
        if (!f) return p9_reply_err(resp, tag, L_EBADF);
        uint32_t mode = vfs_rd32_le(b + pos);
        char rel[1024], full[2048];
        if (!vfs_join_sandboxed(p9->root_dir, f->rel_path, name, rel, sizeof(rel), full, sizeof(full)))
            return p9_reply_err(resp, tag, L_EACCES);
        if (mkdir(full, (mode_t)(mode & 0777U) | 0700U) != 0)
            return p9_reply_err(resp, tag, host_errno_to_linux(errno));
        struct stat st;
        (void)lstat(full, &st);
        p9_pack_qid(out, &st);
        return p9_reply_done(resp, 73U, tag, 13U);
    }
    case 76U: { /* Tunlinkat */
        if (p9->read_only) return p9_reply_err(resp, tag, L_EROFS);
        size_t pos = 4U;
        char name[256];
        if (blen < 10U || !p9_read_str(b, blen, &pos, name, sizeof(name)) || pos + 4U > blen)
            return p9_reply_err(resp, tag, L_EINVAL);
        p9_fid_t *f = p9_find_fid(p9, vfs_rd32_le(b));
        if (!f) return p9_reply_err(resp, tag, L_EBADF);
        uint32_t uflags = vfs_rd32_le(b + pos);
        char rel[1024], full[2048];
        if (!vfs_join_sandboxed(p9->root_dir, f->rel_path, name, rel, sizeof(rel), full, sizeof(full)))
            return p9_reply_err(resp, tag, L_EACCES);
        int rc = (uflags & 0x200U) ? rmdir(full) : unlink(full);
        if (rc != 0) return p9_reply_err(resp, tag, host_errno_to_linux(errno));
        return p9_reply_done(resp, 77U, tag, 0U);
    }
    case 8U: { /* Tstatfs */
        struct statvfs sv;
        if (statvfs(p9->root_dir, &sv) != 0) return p9_reply_err(resp, tag, host_errno_to_linux(errno));
        memset(out, 0, 64U);
        vfs_wr32_le(out + 0,  0x01021997U);
        vfs_wr32_le(out + 4,  (uint32_t)(sv.f_bsize ? sv.f_bsize : 4096U));
        vfs_wr64_le(out + 8,  (uint64_t)sv.f_blocks);
        vfs_wr64_le(out + 16, (uint64_t)sv.f_bfree);
        vfs_wr64_le(out + 24, (uint64_t)sv.f_bavail);
        vfs_wr64_le(out + 32, (uint64_t)sv.f_files);
        vfs_wr64_le(out + 40, (uint64_t)sv.f_ffree);
        vfs_wr32_le(out + 56, 255U);
        return p9_reply_done(resp, 9U, tag, 60U);
    }
    case 50U: /* Tfsync */
        return p9_reply_done(resp, 51U, tag, 0U);
    default:
        return p9_reply_err(resp, tag, L_EOPNOTSUPP);
    }
}
#endif /* !_WIN32 */

static void virtio_9p_update_irq(aerovm_virtio_9p_t *p9) {
    if (p9->plic) aerovm_plic_set_irq_level(p9->plic, p9->irq, p9->irq_status != 0U);
}

static void virtio_9p_process(aerovm_virtio_9p_t *p9) {
    aerovm_vqueue_t *q = &p9->vq;
    if (!q->ready || q->num == 0U) return;
    bool any = false;
    for (uint32_t it = 0U; it < q->num; ++it) {
        uint32_t head = 0U;
        if (!ovq_next_avail(p9->machine, q, &head)) break;
        aerovm_vdesc_t descs[256];
        size_t cnt = ovq_fetch_chain(p9->machine, q, head, descs, 256U);
        size_t rlen = vfs_collect_req(p9->machine, descs, cnt, p9->req_buf, VFS_MAX_BUF);
        size_t wcap = vfs_writable_cap(descs, cnt);
        if (wcap > VFS_MAX_BUF) wcap = VFS_MAX_BUF;
        uint32_t written = 0U;
#if !defined(_WIN32)
        size_t out_len = p9_handle_msg(p9, p9->req_buf, rlen, p9->resp_buf, wcap);
        if (out_len > 0U) written = vfs_scatter_resp(p9->machine, descs, cnt, p9->resp_buf, out_len);
#else
        (void)rlen; (void)wcap;
#endif
        ovq_push_used(p9->machine, q, head, written);
        any = true;
    }
    if (any) {
        p9->irq_status |= 1U;
        virtio_9p_update_irq(p9);
    }
}

static uint8_t virtio_9p_cfg_byte(const aerovm_virtio_9p_t *p9, uint64_t off) {
    if (off == 0ULL) return (uint8_t)p9->tag_len;
    if (off == 1ULL) return (uint8_t)(p9->tag_len >> 8);
    if (off - 2ULL < p9->tag_len) return (uint8_t)p9->tag[off - 2ULL];
    return 0U;
}

static uint64_t virtio_9p_read(void *ctx, uint64_t off, uint32_t width) {
    aerovm_virtio_9p_t *p9 = (aerovm_virtio_9p_t *)ctx;
    if (off >= 0x100ULL) {
        uint64_t v = 0ULL;
        for (uint32_t i = 0U; i < width && i < 8U; ++i)
            v |= (uint64_t)virtio_9p_cfg_byte(p9, off - 0x100ULL + i) << (i * 8U);
        return v;
    }
    if (width != 4U) {
        if (width == 8U) return virtio_9p_read(ctx, off, 4U) | (virtio_9p_read(ctx, off + 4U, 4U) << 32);
        return (virtio_9p_read(ctx, off & ~3ULL, 4U) >> ((off & 3ULL) * 8ULL)) & ((width == 1U) ? 0xFFULL : 0xFFFFULL);
    }
    aerovm_vqueue_t *q = (p9->queue_sel == 0U) ? &p9->vq : NULL;
    switch (off) {
    case 0x000: return VFS_MAGIC;
    case 0x004: return 2U;
    case 0x008: return VIRTIO_ID_9P;
    case 0x00C: return VFS_VENDOR;
    case 0x010: return (p9->dev_feat_sel == 0U) ? 1U : ((p9->dev_feat_sel == 1U) ? 1U : 0U); /* MOUNT_TAG | VERSION_1 */
    case 0x034: return q ? VFS_QUEUE_MAX : 0U;
    case 0x044: return (q && q->ready) ? 1U : 0U;
    case 0x060: return p9->irq_status;
    case 0x070: return p9->status;
    case 0x080: return q ? (uint32_t)q->desc_addr : 0U;
    case 0x084: return q ? (uint32_t)(q->desc_addr >> 32) : 0U;
    case 0x090: return q ? (uint32_t)q->avail_addr : 0U;
    case 0x094: return q ? (uint32_t)(q->avail_addr >> 32) : 0U;
    case 0x0A0: return q ? (uint32_t)q->used_addr : 0U;
    case 0x0A4: return q ? (uint32_t)(q->used_addr >> 32) : 0U;
    case 0x0FC: return p9->cfg_gen;
    default:    return 0U;
    }
}

static void virtio_9p_reset_op(void *ctx) {
    aerovm_virtio_9p_t *p9 = (aerovm_virtio_9p_t *)ctx;
    p9->status = 0U; p9->dev_feat_sel = 0U; p9->drv_feat_sel = 0U;
    p9->drv_feat = 0ULL; p9->queue_sel = 0U; p9->irq_status = 0U;
    memset(&p9->vq, 0, sizeof(p9->vq));
    for (size_t i = 0U; i < P9_MAX_FIDS; ++i) p9_close_fid(&p9->fids[i]);
    virtio_9p_update_irq(p9);
}

static void virtio_9p_write(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    aerovm_virtio_9p_t *p9 = (aerovm_virtio_9p_t *)ctx;
    if (width == 8U) { virtio_9p_write(ctx, off, 4U, value); virtio_9p_write(ctx, off + 4U, 4U, value >> 32); return; }
    if (width != 4U) return;
    uint32_t v = (uint32_t)value;
    aerovm_vqueue_t *q = (p9->queue_sel == 0U) ? &p9->vq : NULL;
    switch (off) {
    case 0x014: p9->dev_feat_sel = v; break;
    case 0x020:
        if (p9->drv_feat_sel == 0U) p9->drv_feat = (p9->drv_feat & 0xFFFFFFFF00000000ULL) | v;
        else if (p9->drv_feat_sel == 1U) p9->drv_feat = (p9->drv_feat & 0xFFFFFFFFULL) | ((uint64_t)v << 32);
        break;
    case 0x024: p9->drv_feat_sel = v; break;
    case 0x030: p9->queue_sel = v; break;
    case 0x038: if (q) q->num = (v & 0xFFFFU) <= VFS_QUEUE_MAX ? (v & 0xFFFFU) : VFS_QUEUE_MAX; break;
    case 0x044: if (q) { q->ready = (v & 1U) != 0U; if (!q->ready) { q->last_avail_idx = 0U; q->last_used_idx = 0U; } } break;
    case 0x050: if (v == 0U) virtio_9p_process(p9); break;
    case 0x064: p9->irq_status &= ~v; virtio_9p_update_irq(p9); break;
    case 0x070: if (v == 0U) virtio_9p_reset_op(p9); else p9->status = v & 0xFFU; break;
    case 0x080: if (q) q->desc_addr = (q->desc_addr & 0xFFFFFFFF00000000ULL) | v; break;
    case 0x084: if (q) q->desc_addr = (q->desc_addr & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    case 0x090: if (q) q->avail_addr = (q->avail_addr & 0xFFFFFFFF00000000ULL) | v; break;
    case 0x094: if (q) q->avail_addr = (q->avail_addr & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    case 0x0A0: if (q) q->used_addr = (q->used_addr & 0xFFFFFFFF00000000ULL) | v; break;
    case 0x0A4: if (q) q->used_addr = (q->used_addr & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    default: break;
    }
}

static void virtio_9p_emit_fdt(void *ctx, const aerovm_device_t *dev, aerovm_fdt_writer_t *fdt) {
    aerovm_virtio_9p_t *p9 = (aerovm_virtio_9p_t *)ctx;
    char node[64];
    snprintf(node, sizeof(node), "virtio_mmio@%" PRIx64, dev->base);
    aerovm_fdt_begin_node(fdt, node);
    aerovm_fdt_prop_string(fdt, "compatible", "virtio,mmio");
    aerovm_fdt_prop_reg(fdt, dev->base, dev->size);
    aerovm_fdt_prop_plic_irq(fdt, (uint32_t)p9->irq);
    aerovm_fdt_end_node(fdt);
}

static const aerovm_device_ops_t k_virtio_9p_ops = {
    .read = virtio_9p_read,
    .write = virtio_9p_write,
    .reset = virtio_9p_reset_op,
    .emit_fdt = virtio_9p_emit_fdt,
};

aerovm_virtio_9p_t *aerovm_virtio_9p_create(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                              int irq, uint64_t base_addr,
                                              const char *host_dir, const char *mount_tag,
                                              bool read_only) {
    if (!machine || !host_dir || !*host_dir) return NULL;
#if !defined(_WIN32)
    struct stat st;
    if (stat(host_dir, &st) != 0 || !S_ISDIR(st.st_mode)) return NULL;
#endif
    aerovm_virtio_9p_t *p9 = (aerovm_virtio_9p_t *)calloc(1U, sizeof(*p9));
    if (!p9) return NULL;
    p9->req_buf = (uint8_t *)malloc(VFS_MAX_BUF);
    p9->resp_buf = (uint8_t *)malloc(VFS_MAX_BUF);
    if (!p9->req_buf || !p9->resp_buf) {
        free(p9->req_buf); free(p9->resp_buf); free(p9);
        return NULL;
    }
    p9->machine = machine;
    p9->plic = plic;
    p9->irq = irq;
    p9->read_only = read_only;
    p9->msize = 65536U;
    vfs_resolve_root_dir(host_dir, p9->root_dir, sizeof(p9->root_dir));
    const char *tag = (mount_tag && *mount_tag) ? mount_tag : "host9p";
    size_t tl = strlen(tag);
    if (tl >= sizeof(p9->tag)) tl = sizeof(p9->tag) - 1U;
    memcpy(p9->tag, tag, tl);
    p9->tag[tl] = '\0';
    p9->tag_len = (uint16_t)tl;
    for (size_t i = 0U; i < P9_MAX_FIDS; ++i) p9->fids[i].fd = -1;

    p9->dev.ops = &k_virtio_9p_ops;
    p9->dev.ctx = p9;
    p9->dev.base = base_addr;
    p9->dev.size = 0x1000ULL;
    p9->dev.name = "virtio-9p";
    return p9;
}

void aerovm_virtio_9p_destroy(aerovm_virtio_9p_t *p9) {
    if (!p9) return;
    for (size_t i = 0U; i < P9_MAX_FIDS; ++i) p9_close_fid(&p9->fids[i]);
    free(p9->req_buf);
    free(p9->resp_buf);
    free(p9);
}

aerovm_device_t *aerovm_virtio_9p_device(aerovm_virtio_9p_t *p9) {
    return p9 ? &p9->dev : NULL;
}
