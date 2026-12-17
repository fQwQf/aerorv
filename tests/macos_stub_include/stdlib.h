#ifndef _STUB_STDLIB_H
#define _STUB_STDLIB_H
#include <stddef.h>
void *malloc(size_t);
void *calloc(size_t, size_t);
void *realloc(void *, size_t);
void free(void *);
void abort(void);
#endif
long long llabs(long long);
