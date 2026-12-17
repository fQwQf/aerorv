#ifndef _STUB_MATH_H
#define _STUB_MATH_H
double sqrt(double);
double fabs(double);
double floor(double);
double ceil(double);
float sqrtf(float);
float fabsf(float);
double fma(double, double, double);
float fmaf(float, float, float);
double trunc(double);
float truncf(float);
double copysign(double, double);
float copysignf(float, float);
#define isnan(x) __builtin_isnan(x)
#define isinf(x) __builtin_isinf(x)
#define isfinite(x) __builtin_isfinite(x)
#define INFINITY (__builtin_inff())
#define NAN (__builtin_nanf(""))
#endif
