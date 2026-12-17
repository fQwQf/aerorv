#ifndef _STUB_ERRNO_H
#define _STUB_ERRNO_H
extern int *__error(void);
#define errno (*__error())
#define EINTR 4
#define ENOENT 2
#define EINVAL 22
#define EIO 5
#endif
