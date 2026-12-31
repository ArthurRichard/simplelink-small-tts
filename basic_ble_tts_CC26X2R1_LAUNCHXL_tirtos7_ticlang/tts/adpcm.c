/* IMA ADPCM codec implementation (see adpcm.h). */
#include "adpcm.h"

/* IMA step-size table (89 entries) and per-nibble step-index adjustments
 * (16 entries), as used by the WAV ADPCM format. */
static const int16_t step_table[89] = {
    7,    8,    9,    10,   11,   12,   13,   14,   16,   17,   19,   21,
    23,   25,   28,   31,   34,   37,   41,   45,   50,   55,   60,   66,
    73,   80,   88,   97,   107,  118,  130,  143,  157,  173,  190,  209,
    230,  253,  279,  307,  337,  371,  408,  449,  494,  544,  598,  658,
    724,  796,  876,  963,  1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066,
    2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484,
    7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500,
    20350, 22385, 24623, 27086, 29794, 32767};

/* Speech-optimized: more aggressive adaptation for better tracking of speech dynamics */
static const int8_t index_table[16] = {-1, -1, -1, -1,  3,  5,  7, 10,
                                       -1, -1, -1, -1,  3,  5,  7, 10};

/* Reconstruction magnitude for magnitude-nibble m (0..7) at the current
 * step. Bit-for-bit what adpcm_dec_sample() applies, so the encoder can
 * predict exactly what the decoder will reconstruct. */
static inline int recon_mag(int step, int m) {
  int d = step;
  if (m & 4) d += step >> 1;
  if (m & 2) d += step >> 2;
  if (m & 1) d += step >> 3;
  return d;
}

static inline int16_t clamp16(int v) {
  if (v > 32767) return 32767;
  if (v < -32768) return (int16_t)-32768;
  return (int16_t)v;
}

/* Floor at index 5 (step size 12) to prevent granular noise in quiet passages */
static inline int clamp_idx(int v) {
  if (v < 5) return 5;
  if (v > 88) return 88;
  return v;
}

void adpcm_enc_init(adpcm_enc_t *e, uint8_t *buf, size_t cap) {
  e->st.pred = 0;
  e->st.idx = 12; /* Start at step size 28 for better speech dynamics tracking */
  e->buf = buf;
  e->cap = cap;
  e->samples = 0;
  e->overflow = 0;
}

void adpcm_enc_push(adpcm_enc_t *e, int16_t sample) {
  if (e->samples >= e->cap * 2) {
    e->overflow = 1;
    return;
  }

  const int step = step_table[e->st.idx];
  int delta = (int)sample - (int)e->st.pred;
  int nibble = 0;
  if (delta < 0) {
    nibble = 8; /* sign bit */
    delta = -delta;
  }

  /* Pick the magnitude nibble whose reconstruction is closest to |delta|
   * (linear scan over the 8 monotonic magnitudes; encoding is a one-shot
   * pass over the sentence, so the scan costs nothing next to the render). */
  int bestM = 0;
  int bestErr = delta > recon_mag(step, 0) ? delta - recon_mag(step, 0)
                                           : recon_mag(step, 0) - delta;
  for (int m = 1; m < 8; m++) {
    int rec = recon_mag(step, m);
    int err = delta > rec ? delta - rec : rec - delta;
    if (err < bestErr) {
      bestErr = err;
      bestM = m;
    }
  }
  nibble |= bestM;

  /* Advance the predictor with exactly the delta the decoder will apply. */
  int rec = recon_mag(step, bestM);
  e->st.pred = clamp16((int)e->st.pred + ((nibble & 8) ? -rec : rec));
  e->st.idx = (uint8_t)clamp_idx((int)e->st.idx + index_table[nibble]);

  /* Pack: high nibble = even sample, low nibble = odd sample. */
  size_t b = e->samples >> 1;
  if (e->samples & 1) {
    e->buf[b] = (uint8_t)(e->buf[b] | (uint8_t)nibble);
  } else {
    e->buf[b] = (uint8_t)((uint8_t)nibble << 4);
  }
  e->samples++;
}

int16_t adpcm_dec_sample(adpcm_state_t *st, const uint8_t *stream,
                         size_t sampleIdx) {
  const uint8_t byte = stream[sampleIdx >> 1];
  const int nibble = (sampleIdx & 1) ? (byte & 0x0F) : (byte >> 4);

  const int step = step_table[st->idx];
  int diff = recon_mag(step, nibble & 7);
  if (nibble & 8) diff = -diff;

  st->pred = clamp16((int)st->pred + diff);
  st->idx = (uint8_t)clamp_idx((int)st->idx + index_table[nibble]);
  return st->pred;
}