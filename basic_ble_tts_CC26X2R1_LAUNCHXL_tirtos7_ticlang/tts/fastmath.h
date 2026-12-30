/* Fast single-precision transcendentals for the render hot paths.
 *
 * TI's libc.a math functions are full-precision software implementations
 * (exp2f/cosf/sinf/expf each cost roughly 150-400 cycles on the 48 MHz
 * M4F), and stage profiling showed they dominate render time (~57% of
 * cycles in the band-mix loop, predictor, and spectrum post-processing).
 *
 * These replacements use only single-precision FPU ops (no FMA on this
 * core, so polynomials are plain mul+add Horner) and reach ~1e-7 relative
 * error - far below int16 PCM quantization. The rendered audio is
 * unchanged to the ear; output checksums drift by a few LSBs on samples
 * that sit exactly on a truncation boundary.
 *
 * Valid for finite inputs in the ranges the synth actually produces;
 * fast_exp2f clamps its argument to [-125, 125].
 */
#ifndef TTS_FASTMATH_H
#define TTS_FASTMATH_H

#include <stdint.h>

static inline int32_t fm_f2i(float f) {
  int32_t i;
  __builtin_memcpy(&i, &f, 4);
  return i;
}
static inline float fm_i2f(int32_t i) {
  float f;
  __builtin_memcpy(&f, &i, 4);
  return f;
}

/* Round-to-nearest-even via the 1.5*2^23 magic add. Valid |x| < 2^22. */
static inline int fast_roundf(float x) {
  return fm_f2i(x + 12582912.0f) - 0x4B400000;
}

/* 2^x: exact exponent injection times a degree-7 polynomial for 2^f on
 * [-0.5, 0.5] (truncation error ~5e-9 relative). ~25 cycles. */
static inline float fast_exp2f(float x) {
  if (x < -125.0f) x = -125.0f;
  if (x > 125.0f) x = 125.0f;
  int n = fast_roundf(x);
  float f = x - (float)n; /* exact: both operands representable */
  /* 2^f = e^{f ln2}; Horner in f with ln2^k/k! coefficients. */
  float p = 1.32144e-6f;            /* ln2^8 / 40320 */
  p = p * f + 1.52522e-5f;          /* ln2^7 / 5040  */
  p = p * f + 1.5403530e-4f;        /* ln2^6 / 720   */
  p = p * f + 1.3333558e-3f;        /* ln2^5 / 120   */
  p = p * f + 9.6181291e-3f;        /* ln2^4 / 24    */
  p = p * f + 5.5504109e-2f;        /* ln2^3 / 6     */
  p = p * f + 2.4022651e-1f;        /* ln2^2 / 2     */
  p = p * f + 6.9314718e-1f;        /* ln2           */
  p = p * f + 1.0f;
  return p * fm_i2f((n + 127) << 23);
}

/* e^x via 2^(x*log2(e)). For |x| <= 30 the product rounding adds ~2e-6
 * relative error worst-case; deep in tanh saturation that is irrelevant. */
static inline float fast_expf(float x) {
  return fast_exp2f(x * 1.44269504f);
}

/* sin and cos of x together: round x/(pi/2) to the nearest integer k,
 * Cody-Waite reduce (2 constants; the 3rd is < 1e-11 for |k| < 1000),
 * degree-9/8 polynomials on [-pi/4, pi/4] (~1e-8 absolute), then apply
 * the quadrant swap/sign. ~40 cycles for both. */
static inline void fast_sincosf(float x, float *s, float *c) {
  int k = fast_roundf(x * 0.63661977f); /* x * 2/pi */
  float r = x - (float)k * 1.57079625129699707031e+00f;
  r -= (float)k * 7.54978941586159635335e-08f;
  float r2 = r * r;
  /* sin(r) = r * (1 + r2*(-1/6 + r2*(1/120 + r2*(-1/5040 + r2/362880)))) */
  float sp = 2.7557314e-6f;
  sp = sp * r2 - 1.9841270e-4f;
  sp = sp * r2 + 8.3333333e-3f;
  sp = sp * r2 - 1.6666667e-1f;
  sp = sp * r2 + 1.0f;
  sp = sp * r;
  /* cos(r) = 1 + r2*(-1/2 + r2*(1/24 + r2*(-1/720 + r2/40320))) */
  float cp = 2.4801587e-5f;
  cp = cp * r2 - 1.3888889e-3f;
  cp = cp * r2 + 4.1666668e-2f;
  cp = cp * r2 - 5.0000000e-1f;
  cp = cp * r2 + 1.0f;
  int q = k & 3;
  if (q == 0) {
    *s = sp;
    *c = cp;
  } else if (q == 1) {
    *s = cp;
    *c = -sp;
  } else if (q == 2) {
    *s = -sp;
    *c = -cp;
  } else {
    *s = -cp;
    *c = sp;
  }
}

static inline float fast_sinf(float x) {
  float s, c;
  fast_sincosf(x, &s, &c);
  return s;
}

#endif /* TTS_FASTMATH_H */