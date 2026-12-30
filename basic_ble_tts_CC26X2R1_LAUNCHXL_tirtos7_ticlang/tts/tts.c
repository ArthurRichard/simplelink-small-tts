/* Public API: tts_speak() and tts_speak_wav(). */
#include <string.h>

#include "tts.h"
#include "tts_internal.h"

int tts_speak(const char *text, int16_t *out, size_t out_capacity_samples) {
  if (!text || !out) return -1;
  return tts_render(text, out, out_capacity_samples);
}

int tts_speak_adpcm(const char *text, uint8_t *out, size_t out_capacity_bytes,
                    size_t *out_samples) {
  if (!text || !out) return -1;
  return tts_render_adpcm(text, out, out_capacity_bytes, out_samples);
}

int tts_speak_wav(const char *text, uint8_t *out, size_t out_capacity_bytes) {
  if (!text || !out) return -1;

  /* Render into a scratch buffer on the stack is impractical for long text;
   * instead render PCM into a caller-visible staging area. For simplicity we
   * require the WAV capacity to cover header + PCM and render into the tail.
   * Here we render PCM directly into `out + 44` when capacity allows. */
  if (out_capacity_bytes < 44) return -2;
  size_t pcm_cap = (out_capacity_bytes - 44) / 2; /* samples */
  int16_t *pcm = (int16_t *)(out + 44);
  int nbytes = tts_render(text, pcm, pcm_cap);
  if (nbytes < 0) return nbytes;

  size_t total = 44 + (size_t)nbytes;
  uint32_t u32;
#define PUT32(v)                 \
  do {                           \
    u32 = (uint32_t)(v);         \
    out[o++] = (uint8_t)u32;     \
    out[o++] = (uint8_t)(u32 >> 8);  \
    out[o++] = (uint8_t)(u32 >> 16); \
    out[o++] = (uint8_t)(u32 >> 24); \
  } while (0)
#define PUT16(v)               \
  do {                         \
    uint16_t u = (uint16_t)(v); \
    out[o++] = (uint8_t)u;      \
    out[o++] = (uint8_t)(u >> 8); \
  } while (0)

  size_t o = 0;
  memcpy(out + o, "RIFF", 4); o += 4;
  PUT32(total - 8);
  memcpy(out + o, "WAVEfmt ", 8); o += 8;
  PUT32(16);          /* fmt chunk size */
  PUT16(1);           /* PCM */
  PUT16(1);           /* mono */
  PUT32(TTS_SAMPLE_RATE);
  PUT32(TTS_SAMPLE_RATE * 2); /* byte rate */
  PUT16(2);           /* block align */
  PUT16(16);          /* bits per sample */
  memcpy(out + o, "data", 4); o += 4;
  PUT32(nbytes);
  /* PCM body is already in place at out+44. */
#undef PUT32
#undef PUT16
  return (int)total;
}