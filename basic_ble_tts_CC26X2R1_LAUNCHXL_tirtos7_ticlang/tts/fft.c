/* 256-point FFT and precomputed analysis tables, ported from the reference
 * tts.py.
 *
 * The reference uses conjugate (positive-exponent) twiddles, i.e. an
 * unnormalized inverse-DFT convention; the cepstral folding and the /256,
 * /128 normalization factors in filter_frame() are tuned to that convention,
 * so the twiddles are reproduced exactly: w = e^{+i*2*pi*u/(4n)} per radix-4
 * stage of sub-transform size n.
 *
 * The core is a radix-4 decimation-in-time FFT: four stages (sub-sizes
 * 1, 4, 16, 64) over a base-4 digit-reversed input permutation. Each
 * butterfly applies three complex multiplies (w, w^2, w^3) plus one free
 * 4-point DFT whose odd outputs differ only by an i-swap, versus radix-2's
 * four multiplies per four points per two stages - 25% fewer complex
 * multiplies and half the memory passes. Results match the previous
 * radix-2 implementation to ULP-level rounding.
 *
 * Tables (digit-reversal, twiddles, Hann-like window, band interpolation)
 * are built once by tts_fft_init() in double precision, then stored as
 * float.
 */
#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "config.h"
#include "tts_internal.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define FFT_N 256
#define NUM_R4_STAGES 4 /* sub-transform sizes 1, 4, 16, 64 */

static uint8_t rev_table[FFT_N];
/* Radix-4 twiddles: per stage, per u, the triple (w, w^2, w^3) with
 * w = e^{+i*pi*u/(2n)} for stage sub-size n. Stage n occupies 3n entries;
 * offsets are the running sums 3*(1+4+16) = 255 entries total. */
static cplx tw4[255];
static const int r4_off[NUM_R4_STAGES] = {0, 3, 15, 63};
static const int r4_n[NUM_R4_STAGES]   = {1, 4, 16, 64};
static float window_tab[FFT_N];

/* Band interpolation table: 129 positive-frequency bins (bin_t in header). */
static bin_t bins[129];

/* 41 log-spaced-ish band edges in Hz. */
static const float EDGES[42] = {
    0,   100, 200, 300, 400, 500, 600, 700, 800, 900, 1000, 1100, 1200,
    1300, 1400, 1500, 1600, 1700, 1800, 1900, 2000, 2100, 2200, 2300, 2400,
    2500, 2600, 2700, 2800, 2900, 3000, 3100, 3200, 3500, 3800, 4150, 4600,
    5200, 5900, 6700, 7600, 8000};

void tts_fft_init(void) {
  /* All tables below are idempotent functions of fixed constants.
   * Rebuilding them per tts_speak() costs hundreds of double-precision
   * sin/cos calls on a soft-double target, so build them once per process. */
  static bool init_done = false;
  if (init_done) return;
  init_done = true;

  /* Base-4 digit reversal (each 2-bit pair swapped): the input permutation
   * for radix-4 decimation-in-time. */
  for (int i = 0; i < FFT_N; i++) {
    rev_table[i] = (uint8_t)(((i & 3) << 6) | (((i >> 2) & 3) << 4) |
                             (((i >> 4) & 3) << 2) | ((i >> 6) & 3));
  }

  /* Twiddles: stage sub-size n (1, 4, 16, 64), u = 0..n-1:
   * w = e^{+i*pi*u/(2n)}, stored as the triple (w, w^2, w^3). Computed in
   * double to match the reference's float64 complex powers. */
  for (int s = 0; s < NUM_R4_STAGES; s++) {
    int n = r4_n[s];
    for (int u = 0; u < n; u++) {
      double ang = M_PI * (double)u / (2.0 * (double)n);
      for (int r = 1; r <= 3; r++) {
        double a = ang * (double)r;
        tw4[r4_off[s] + 3 * u + (r - 1)].re = (float)cos(a);
        tw4[r4_off[s] + 3 * u + (r - 1)].im = (float)sin(a);
      }
    }
  }

  /* window[i] = sin(pi*i/256). */
  for (int i = 0; i < FFT_N; i++) {
    window_tab[i] = (float)sin(M_PI * (double)i / 256.0);
  }

  /* Band interpolation table. */
  int e = 0;
  for (int j = 0; j < 129; j++) {
    float f = 16000.0f * (float)j / 256.0f;
    while (EDGES[e + 1] < f) e++;
    float a = (f - EDGES[e]) / (EDGES[e + 1] - EDGES[e]);
    float t1 = 0.30f * (f / 3500.0f) * (f / 3500.0f);
    if (t1 > 0.31f) t1 = 0.31f;
    float t2 = (f / 4800.0f) * (f / 4800.0f);
    if (t2 > 1.0f) t2 = 1.0f;
    bins[j].edge = (uint8_t)e;
    bins[j].l = 1.0f - a;
    bins[j].h = a;
    bins[j].gain = 0.998f - t1 - 0.54f * t2;
  }
}

const float *tts_window(void) { return window_tab; }
const bin_t *tts_bins(void) { return bins; }

void tts_fft(cplx *y) {
  /* Base-4 digit-reversal permutation (in place; rev is an involution). */
  for (int i = 0; i < FFT_N; i++) {
    int r = rev_table[i];
    if (i < r) {
      cplx t = y[i];
      y[i] = y[r];
      y[r] = t;
    }
  }

  /* Radix-4 butterflies. For each group of 4n points and each u in 0..n-1,
   * the four inputs p0..p3 are multiplied by (1, w, w^2, w^3) and combined
   * by a 4-point DFT whose odd outputs are i-swaps of each other:
   *   A = p0 + w^2*p2, B = p0 - w^2*p2,
   *   C = w*p1 + w^3*p3, D = w*p1 - w^3*p3
   *   Y[0] = A + C   Y[2] = A - C
   *   Y[1] = B + i*D Y[3] = B - i*D
   * with Y[t] written to position j + t*n + u. */
  for (int s = 0; s < NUM_R4_STAGES; s++) {
    const int n = r4_n[s];
    const cplx *w = &tw4[r4_off[s]];
    for (int j = 0; j < FFT_N; j += 4 * n) {
      for (int u = 0; u < n; u++) {
        const cplx *t = w + 3 * u; /* (w, w^2, w^3) */
        cplx p0 = y[j + u];
        cplx p1 = y[j + n + u];
        cplx p2 = y[j + 2 * n + u];
        cplx p3 = y[j + 3 * n + u];

        /* q1 = w*p1, q2 = w^2*p2, q3 = w^3*p3 */
        cplx q1, q2, q3;
        q1.re = t[0].re * p1.re - t[0].im * p1.im;
        q1.im = t[0].re * p1.im + t[0].im * p1.re;
        q2.re = t[1].re * p2.re - t[1].im * p2.im;
        q2.im = t[1].re * p2.im + t[1].im * p2.re;
        q3.re = t[2].re * p3.re - t[2].im * p3.im;
        q3.im = t[2].re * p3.im + t[2].im * p3.re;

        float A_re = p0.re + q2.re, A_im = p0.im + q2.im;
        float B_re = p0.re - q2.re, B_im = p0.im - q2.im;
        float C_re = q1.re + q3.re, C_im = q1.im + q3.im;
        float D_re = q1.re - q3.re, D_im = q1.im - q3.im;

        y[j + u].re = A_re + C_re;
        y[j + u].im = A_im + C_im;
        y[j + 2 * n + u].re = A_re - C_re;
        y[j + 2 * n + u].im = A_im - C_im;
        /* B +/- i*D, with i*D = (-D.im, D.re) */
        y[j + n + u].re = B_re - D_im;
        y[j + n + u].im = B_im + D_re;
        y[j + 3 * n + u].re = B_re + D_im;
        y[j + 3 * n + u].im = B_im - D_re;
      }
    }
  }
}