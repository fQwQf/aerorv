#ifndef AEROVM_BLOCK_INTERNAL_H
#define AEROVM_BLOCK_INTERNAL_H
#include "aerovm.h"

#ifndef AEROVM_IOV_SEG_DEFINED
#define AEROVM_IOV_SEG_DEFINED
struct aerovm_iov_seg {
    void *base;
    size_t len;
};
#endif

struct aerovm_block_backend {
    void *user;
    uint64_t size_bytes;
    bool read_only;
    bool (*read)(void *user, uint64_t offset, void *dst, size_t len);
    bool (*write)(void *user, uint64_t offset, const void *src, size_t len);
    bool (*flush)(void *user);
    void (*destroy)(void *user);
    bool (*readv)(void *user, uint64_t offset, const struct aerovm_iov_seg *segs,
                  size_t seg_count, size_t total_len);
    bool (*writev)(void *user, uint64_t offset, const struct aerovm_iov_seg *segs,
                   size_t seg_count, size_t total_len);
    bool (*sync)(void *user);
};

size_t aerovm_ram_map_iov_internal(aerovm_machine_t *machine, uint64_t phys_addr,
                                   size_t len, bool write_to_ram,
                                   struct aerovm_iov_seg *out_segs, size_t max_segs);
#endif
