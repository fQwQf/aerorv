#ifndef _STUB_TIME_H
#define _STUB_TIME_H
typedef long time_t;
struct timespec { time_t tv_sec; long tv_nsec; };
#define CLOCK_MONOTONIC 6
int clock_gettime(int, struct timespec *);
#endif
