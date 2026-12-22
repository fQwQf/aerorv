#ifndef _STUB_UNISTD_H
#define _STUB_UNISTD_H
#include <stddef.h>
typedef long ssize_t;
typedef long long off_t;
#ifndef _SC_NPROCESSORS_ONLN
#define _SC_NPROCESSORS_ONLN 58
#endif
long sysconf(int);
int close(int);
int unlink(const char *);
long long read(int, void *, size_t);
long long write(int, const void *, size_t);
int fdatasync(int);
int fsync(int);
int ftruncate(int, off_t);
long long pread(int, void *, size_t, off_t);
long long pwrite(int, const void *, size_t, off_t);
#endif
