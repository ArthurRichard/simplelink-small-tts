/* Spectrum post-processing, ported from spectrum() in the reference tts.py.
 *
 * Applies hand-tuned corrections to the 40 predicted log bands: a fixed EQ
 * tilt, an unsharp (local-contrast) filter with a phone-class gain, and a
 * long tail of per-phone formant / release-burst adjustments. Also derives
 * the voicing probability and an RMS proxy.
 */
#include <math.h>
#include <string.h>

#include "fastmath.h"
#include "tts_internal.h"

#define NBAND 40

/* Fixed spectral tilt / emphasis curve (40 values). */
static const float EQ[NBAND] = {
    -120, -95, -64, -34, -4, 17, 33, 50, 66, 77, 84, 93, 102, 109, 112, 113,
    116, 118, 119, 119, 121, 124, 126, 129, 135, 140, 145, 149, 148, 147,
    146, 146, 146, 129, 102, 89, 69, 57, 48, 34};

static inline bool ch_in(char c, const char *set) {
  return strchr(set, c) != NULL;
}

void tts_spectrum(char c, float t, float s, const float *pred, float *x,
                  float *v_out, float *rms_out) {
  /* Voicing: voiceless consonants are unvoiced; otherwise a soft gate on the
   * network's first output. */
  float v;
  if (ch_in(c, "psSktTfhB")) {
    v = 0.0f;
  } else {
    v = (pred[0] / 7.0f + 0.5f) * 1.14f - 0.066f;
    if (v < 0.0f) v = 0.0f;
    if (v > 1.0f) v = 1.0f;
  }

  /* Initial tilt removal + EQ, from pred[1..40]. */
  for (int i = 0; i < NBAND; i++) {
    float tilt = (float)(i + 1) * 0.39f + 1.75f;
    if (tilt > 6.3f) tilt = 6.3f;
    x[i] = pred[1 + i] - tilt + EQ[i] * 0.0084f;
  }

  /* Edge-replicated copy for the centered 9-point moving average. */
  float y[NBAND + 8];
  for (int k = 0; k < 4; k++) y[k] = x[0];
  memcpy(&y[4], x, NBAND * sizeof(float));
  for (int k = 0; k < 4; k++) y[NBAND + 4 + k] = x[NBAND - 1];

  /* Phone-class broadband gain. */
  float gain;
  if (ch_in(c, "ptkdbgfThvD")) gain = 0.95f;
  else if (ch_in(c, "szSZBC")) gain = 0.15f;
  else if (ch_in(c, "mnlN")) gain = 0.08f;
  else gain = 0.0f;
  if (s < 0.0f) gain -= 0.35f;

  /* Unsharp mask: emphasize each band's deviation from its local average. */
  for (int i = 0; i < NBAND; i++) {
    float sum = 0.0f;
    for (int k = 0; k < 9; k++) sum += y[i + k];
    float local = sum / 9.0f;
    x[i] = x[i] + gain + 0.235f * (x[i] - local);
  }

  if (ch_in(c, "szS")) {
    for (int i = 0; i < NBAND; i++) x[i] += 0.27f;
  }

  if (ch_in(c, "nm")) {
    v = 0.95f;
    for (int i = 0; i < NBAND; i++) {
      float add = (i < 4) ? 0.32f : (i > 11) ? 0.28f : 0.45f;
      x[i] += add;
    }
  }

  if (c == 'a') {
    static const float adj[7] = {-0.61f, -0.65f, -0.02f, 0.97f, 1.4f, 0.86f,
                                 0.28f};
    for (int i = 4; i < 11; i++) x[i] += adj[i - 4];
  }

  if (c == 'e') {
    for (int i = 5; i < 8; i++) x[i] += 0.23f;
  }

  if (ch_in(c, "bdg")) {
    float release = 0.93f - 8.0f * fabsf(t - 0.78f);
    if (release < -0.5f) release = -0.5f;
    float lo = (c == 'd') ? 0.51f : -0.47f;
    float hi = (c == 'd') ? -0.41f : 0.38f;
    for (int i = 0; i < NBAND; i++) {
      float edge = (i < 5) ? lo : (i > 11) ? hi : 0.0f;
      x[i] += release + edge;
    }
  }

  if (ch_in(c, "pb")) {
    float burst = 1.0f - 5.0f * fabsf(t - 0.68f);
    if (burst < 0.0f) burst = 0.0f;
    for (int i = 0; i < NBAND; i++) {
      float shape = (i > 5 && i < 14) ? 1.2f : (i > 17) ? -1.0f : 0.38f;
      x[i] += burst * shape;
    }
  }

  if (ch_in(c, "pk")) {
    float burst = 1.02f - 8.0f * fabsf(t - 0.68f);
    if (burst < -0.65f) burst = -0.65f;
    for (int i = 0; i < NBAND; i++) x[i] += burst;
  }

  if (c == 'p') {
    for (int i = 0; i < NBAND; i++) {
      x[i] += (i >= 3 && i < 12) ? -0.6f : 0.58f;
    }
  }

  if (c == 'v') {
    float h = 1.0f - 5.0f * (t - 0.5f) * (t - 0.5f);
    if (h < 0.0f) h = 0.0f;
    float vmax = 1.0f - 0.38f * h;
    if (v > vmax) v = vmax;
    for (int i = 0; i < NBAND; i++) {
      if (i < 6) {
        x[i] -= 0.28f * h;
      } else {
        float u = ((float)i - 32.0f) / 10.0f;
        float floor_v = -5.2f - u * u + 3.8f * (h - 1.0f);
        if (x[i] < floor_v) x[i] = floor_v;
      }
    }
  }

  if (ch_in(c, "Ii")) {
    for (int i = 0; i < NBAND; i++) {
      float add = (i < 5) ? 0.53f : (i > 10) ? -0.42f : -0.3f;
      x[i] += add;
    }
  }

  if (c == 'T') {
    for (int i = 26; i < NBAND; i++) x[i] += 0.42f;
  }

  if (c == 't') {
    float g = -27.0f * fabsf(t - 0.57f);
    if (g < -5.0f) g = -5.0f;
    for (int i = 0; i < 8; i++) x[i] += 0.3f;
    for (int i = 8; i < NBAND; i++) {
      float cand = x[i] + g * 0.18f + 0.25f;
      float cap = -1.72f + g;
      x[i] = (cand < cap) ? cand : cap;
    }
    for (int i = 24; i < NBAND; i++) {
      float cap = g - 1.86f;
      float pen = (float)(36 - i);
      if (pen < 0.0f) pen = 0.0f;
      cap -= pen * 0.07f;
      if (x[i] < cap) x[i] = cap;
    }
  }

  /* RMS proxy: (sum 4^a)^0.5 + 0.3, all raised to -0.15.
   * 4^x == 2^(2x); the fast kernel replaces 40 libm exp2f calls per frame. */
  float sum = 0.0f;
  for (int i = 0; i < NBAND; i++) {
    sum += fast_exp2f(2.0f * x[i]);
  }
  *v_out = v;
  *rms_out = powf(sqrtf(sum) + 0.3f, -0.15f);
}