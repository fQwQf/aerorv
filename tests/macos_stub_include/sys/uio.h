#ifndef _STUB_SYS_UIO_H
#define _STUB_SYS_UIO_H
#include <stddef.h>
#include <unistd.h>
struct iovec { void *iov_base; size_t iov_len; };
long long preadv(int, const struct iovec *, int, long long);
long long pwritev(int, const struct iovec *, int, long long);
#endif
