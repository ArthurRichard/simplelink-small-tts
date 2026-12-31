/* IMA ADPCM (4-bit adaptive differential PCM) codec.
 *
 * Used here as a compact staging form for rendered TTS audio: the sentence
 * is encoded once into a nibble stream (2 samples per byte, high nibble =
 * even-indexed sample) and decoded on the fly while filling I2S buffers.
 * This halves the RAM footprint of the PCM staging buffer (4 bits/sample
 * instead of 16). The codec is lossy: decoded samples differ from the
 * source PCM.
 *
 * The stream is continuous - no per-block headers. Encoder and decoder both
 * start from pred = 0, step index = 0, and the decoder state must advance
 * sample-by-sample in lockstep with the sample index (adpcm_dec_sample
 * takes the absolute sample index and updates the state in place).
 */
#ifndef TTS_ADPCM_H
#define TTS_ADPCM_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Bytes needed to store n samples (the last byte is half-used for odd n). */
#define ADPCM_BYTES(n) (((n) + 1) / 2)

/* Shared encoder/decoder state. Zero-initialization is the stream's
 * initial state (adpcm_dec_init sets exactly the zero values). */
typedef struct {
  int16_t pred; /* predictor (last reconstructed sample) */
  uint8_t idx;  /* adaptive step index, clamped 0..88 */
} adpcm_state_t;

/* Encoder: packs nibbles into buf. */
typedef struct {
  adpcm_state_t st;
  uint8_t *buf;
  size_t cap;      /* byte capacity of buf */
  size_t samples;  /* samples encoded so far */
  int overflow;    /* set when a push found no room; sample discarded */
} adpcm_enc_t;

/* Initialize the encoder to write into buf (cap bytes). */
void adpcm_enc_init(adpcm_enc_t *e, uint8_t *buf, size_t cap);

/* Encode one sample. If the buffer is full (samples >= 2 * cap), sets
 * overflow and discards the sample. */
void adpcm_enc_push(adpcm_enc_t *e, int16_t sample);

/* Initialize decoder state to the stream's initial state. */
static inline void adpcm_dec_init(adpcm_state_t *st) {
  st->pred = 0;
  st->idx = 12; /* Match encoder: start at step size 28 */
}

/* Decode sample `sampleIdx` (0-based, within the encoded range) from the
 * nibble stream, advancing *st. Callers must decode strictly sequentially
 * from sample 0 (or from a state captured at that sample). */
int16_t adpcm_dec_sample(adpcm_state_t *st, const uint8_t *stream,
                         size_t sampleIdx);

#ifdef __cplusplus
}
#endif

#endif /* TTS_ADPCM_H */