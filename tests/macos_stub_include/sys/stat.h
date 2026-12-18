#ifndef _STUB_SYS_STAT_H
#define _STUB_SYS_STAT_H
#include <unistd.h>
struct stat {
    off_t st_size;
};
int fstat(int, struct stat *);
#endif
