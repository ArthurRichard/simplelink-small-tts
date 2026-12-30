/* Spectrum predictor, ported from predict() in the reference tts.py.
 *
 * A 44 -> 40 -> 41 network. The input layer combines five context rows of A
 * (current / left / right phone, plus left- and right-phone duration rows)
 * with five shared bias rows, modulated by polynomial features of the
 * intra-phone position t. Hidden and output layers are plain dot products.
 */
#include <math.h>

#include "fastmath.h"
#include "tts_internal.h"
#include "weights.h"

#define A_COLS 44
#define U_ROWS 40
#define U_COLS 44
#define O_ROWS 41
#define O_COLS 40

/* 84 expf calls per frame (~300 cycles each in libc.a) dominated the
 * predictor; the fast kernel is ~25 cycles at ~1e-6 relative error on
 * network activations - far below int8 weight / int16 PCM granularity. */
static inline float tts_tanh(float x) {
  return 2.0f / (1.0f + fast_expf(-2.0f * x)) - 1.0f;
}

static inline float aw(int row, int col) {
  return (float)A_weights[row * A_COLS + col];
}

void tts_predict(uint8_t l, uint8_t c, uint8_t r, float b, float e, float s,
                 float d, float t, float *out) {
  float h[A_COLS];  /* input-layer encoding */
  float h2[U_ROWS]; /* hidden layer */

  float om2 = (1.0f - t) * (1.0f - t) * 0.25f; /* (1-t)^2 / 4 */
  float op2 = (1.0f + t) * (1.0f + t) * 0.25f; /* (1+t)^2 / 4 */
  float t2 = t * t;

  for (int n = 0; n < A_COLS; n++) {
    float x = aw(c, n);
    float y = aw(41 + c, n);
    float w = aw(82 + c, n);
    float u = aw(123 + l, n);
    float v = aw(164 + r, n);
    float a = aw(205, n);
    float f = aw(206, n);
    float g = aw(207, n);
    float m = aw(208, n);
    float j = aw(209, n);
    float acc = x + y * t + w * t2 + u * om2 + v * op2 +
                0.65f * (b * a + e * f + s * g) + d * m + j;
    h[n] = tts_tanh(acc * 2.2f / 15.0f);
  }

  for (int p = 0; p < U_ROWS; p++) {
    const int8_t *row = &U_weights[p * U_COLS];
    float acc = 0.0f;
    for (int n = 0; n < U_COLS; n++) {
      acc += (float)row[n] * h[n];
    }
    h2[p] = tts_tanh(acc * 1.45f / 15.0f);
  }

  for (int o = 0; o < O_ROWS; o++) {
    const int8_t *row = &O_weights[o * O_COLS];
    float acc = 0.0f;
    for (int p = 0; p < O_COLS; p++) {
      acc += (float)row[p] * h2[p];
    }
    out[o] = acc * 1.7f / 15.0f;
  }
}