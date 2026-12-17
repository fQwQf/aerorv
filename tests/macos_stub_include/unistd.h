#ifndef _STUB_UNISTD_H
#define _STUB_UNISTD_H
#include <stddef.h>
typedef long ssize_t;
int close(int);
#endif
long long read(int, void *, size_t);
long long write(int, const void *, size_t);
int fdatasync(int);
long long pread(int, void *, size_t, long long);
long long pwrite(int, const void *, size_t, long long);
