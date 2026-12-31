/* Duration and pitch planning, ported from plan() in the reference tts.py.
 *
 * For each phone the H network predicts a log-duration and two pitch targets;
 * the contour is interpolated per 5 ms frame, smoothed with three passes of a
 * 13-point moving average (edge-replicated), then Gaussian pitch accents are
 * added at stressed, non-weak syllable peaks.
 */
#include <math.h>
#include <string.h>

#include "config.h"
#include "dicts.h"
#include "fastmath.h"
#include "tts_internal.h"
#include "weights.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define H_ROWS 141
#define H_COLS 18

/* Python's round() is half-to-even; nearbyintf under the default
 * FE_TONEAREST mode matches. */
static inline float py_round(float x) { return nearbyintf(x); }

/* Reference tanh: 2/(1 + 2.718281828^(-2x)) - 1, i.e. tanh(x).
 * fast_expf (~2e-6 rel err) keeps the planning stage off the slow libc
 * expf, consistent with predict.c/spectrum.c/synth.c. */
static inline float tts_tanh(float x) {
  return 2.0f / (1.0f + fast_expf(-2.0f * x)) - 1.0f;
}

static inline float hw(int row, int col) {
  return (float)H_weights[row * H_COLS + col];
}

/* Is phone id c a vowel (P[c] in V)? */
static inline bool phone_is_vowel(int c) {
  return strchr(V_STRING, P_STRING[c]) != NULL;
}

/* (1j ** (j*1.38)).real == cos(pi * j * 1.38 / 2). */
static inline float beat_value(int j) {
  float c, s;
  fast_sincosf((float)M_PI * (float)j * 1.38f * 0.5f, &s, &c);
  return c;
}

typedef struct {
  float pos; /* frame position (may be fractional) */
  float val; /* accent strength factor */
} beat_t;

int tts_plan(const phone_feat *phones, int nphones, char punc, plan_t *plan) {
  float g[15];
  float h[H_COLS];
  beat_t beats[64];
  int nbeats = 0;
  bool overflow = false;

  int n = nphones;
  if (n > TTS_MAX_PHONES) { n = TTS_MAX_PHONES; overflow = true; }
  if (n > TTS_MAX_PITCH) { n = TTS_MAX_PITCH; overflow = true; }

  bool q = (punc == '?');
  int pitch_len = 0;

  plan->nspans = 0;
  plan->nframes = 0;

  for (int i = 0; i < n; i++) {
    const phone_feat *pf = &phones[i];
    int c = pf->phone;
    int l = (i > 0) ? phones[i - 1].phone : 0;
    int d = n - 1 - i;
    int r = (d > 0) ? phones[i + 1].phone : 0;

    /* Feature vector g (15 elements), matching the reference tuple. */
    g[0] = pf->onset;
    g[1] = pf->coda;
    g[2] = pf->stress;
    g[3] = pf->last ? 1.0f : 0.0f;
    g[4] = pf->weak ? 1.0f : 0.0f;
    g[5] = pf->peak ? 1.0f : 0.0f;
    g[6] = (pf->word == 0) ? 1.0f : 0.0f;
    g[7] = (float)i / (float)n - 0.5f;
    g[8] = 1.0f / (1.0f + i * 0.4f);
    g[9] = 1.0f / (1.0f + d * 0.4f);
    g[10] = (d < 3) ? 1.0f : 0.0f;
    g[11] = q ? 1.0f : 0.0f;
    g[12] = q / (1.0f + d * 0.3f);
    g[13] = phone_is_vowel(c) ? 1.0f : 0.0f; /* P[c] in V */
    g[14] = 1.0f;

    /* Hidden layer: sum of three context rows plus a dot with the feature
     * rows H[123..137], through tanh, scaled by 1/16. */
    for (int m = 0; m < H_COLS; m++) {
      float acc = hw(c, m) + hw(41 + l, m) + hw(82 + r, m);
      for (int k = 0; k < 15; k++) {
        acc += g[k] * hw(123 + k, m);
      }
      h[m] = tts_tanh(acc / 16.0f);
    }

    /* Outputs: log duration and the two pitch targets. */
    float logdur = 0.0f, pa = 0.0f, pu = 0.0f;
    for (int m = 0; m < H_COLS; m++) {
      logdur += h[m] * hw(138, m);
      pa += h[m] * hw(139, m);
      pu += h[m] * hw(140, m);
    }
    logdur /= 16.0f;
    pa /= 16.0f;
    pu /= 16.0f;

    float weak = pf->weak ? 1.0f : 0.0f;
    /* 2^x == fast_exp2f(x); the ~5e-9 rel err is far below the int cast. */
    int dur = (int)py_round(16.0f * fast_exp2f(logdur / 1.7f) *
                            (1.0f - 0.14f * weak) + 1.5f);
    if (dur < 7) dur = 7;
    if (dur > 47) dur = 47;

    char ch = P_STRING[c];
    if (ch == 'v') dur += 4;
    if (ch == 't') {
      dur = (int)py_round((float)dur * 0.77f);
      if (dur < 8) dur = 8;
    }

    /* Clamp this phone to the remaining pitch budget so the span list and the
     * contour stay consistent: sum(span->nframes) == plan->nframes always.
     * A phone that does not fit is cut short; overflow flags the truncation. */
    int remaining = TTS_MAX_PITCH - pitch_len;
    /* Budget exhausted: stop here rather than emitting zero-frame spans. A
     * span with nframes <= 0 has no frames to interpolate, and render_phrase
     * derives its log2 approximation from nframes/17 — a zero there makes the
     * normalization loop spin forever. */
    if (remaining <= 0) { overflow = true; break; }
    int fill = (dur < remaining) ? dur : remaining;
    if (fill < dur) overflow = true;
    if (plan->nspans >= TTS_MAX_PHONES) { overflow = true; break; }

    /* Store the span. */
    span_t *sp = &plan->spans[plan->nspans];
    sp->left = (uint8_t)l;
    sp->phone = (uint8_t)c;
    sp->right = (uint8_t)r;
    sp->onset = pf->onset;
    sp->coda = pf->coda;
    sp->stress = pf->stress;
    sp->nframes = fill;
    sp->weak = pf->weak;
    plan->nspans++;

    /* Record a pitch accent beat for stressed, non-weak peaks. */
    if (pf->peak && !pf->weak && nbeats < 64) {
      beats[nbeats].pos = (float)pitch_len + (float)fill * 0.47f;
      beats[nbeats].val = beat_value(pf->word);
      nbeats++;
    }

    /* Interpolate the pitch target across this phone's frames. The nominal
     * duration dur sets the interpolation slope, so a truncated phone still
     * shows the leading part of its intended contour. */
    for (int k = 0; k < fill; k++) {
      float t = ((float)k + 0.5f) / (float)dur - 0.26f;
      plan->pitch[pitch_len] = pa + (pu - pa) * t * 2.0f;
      pitch_len++;
    }
  }

  int size = pitch_len;
  plan->nframes = size;

  /* Three passes of a 13-point moving average with 6-fold edge replication. */
  for (int pass = 0; pass < 3; pass++) {
    /* x = [p0]*6 + pitch + [p_last]*6 ; out[j] = mean(x[j .. j+12]).
     * x[j] for j in 0..size+11 maps to pitch[clamp(j-6, 0, size-1)]. */
    static float out[TTS_MAX_PITCH];
    for (int j = 0; j < size; j++) {
      float sum = 0.0f;
      for (int t = 0; t < 13; t++) {
        int idx = j + t - 6; /* index into pitch, before clamping */
        if (idx < 0) idx = 0;
        if (idx > size - 1) idx = size - 1;
        sum += plan->pitch[idx];
      }
      out[j] = sum / 13.0f;
    }
    memcpy(plan->pitch, out, (size_t)size * sizeof(float));
  }

  /* Add Gaussian pitch accents. */
  for (int b = 0; b < nbeats; b++) {
    float j = beats[b].pos;
    float y = beats[b].val;
    int ji = (int)j; /* truncation toward zero; j >= 0 here */
    int lo = ji - 61;
    if (lo < 0) lo = 0;
    int hi = ji + 62;
    if (hi > size) hi = size;
    for (int k = lo; k < hi; k++) {
      float u = ((float)k - j) / 25.0f;
      plan->pitch[k] += (0.18f + 0.41f * y) * fast_expf(-(u * u));
    }
  }

  return overflow ? -1 : 0;
}