#ifndef OCRISCV_BLOCK_INTERNAL_H
#define OCRISCV_BLOCK_INTERNAL_H
#include "../include/ocriscv.h"

struct ocriscv_block_backend {
    void *user;
    uint64_t size_bytes;
    bool read_only;
    bool (*read)(void *user, uint64_t offset, void *dst, size_t len);
    bool (*write)(void *user, uint64_t offset, const void *src, size_t len);
    bool (*flush)(void *user);
    void (*destroy)(void *user);
};
#endif
