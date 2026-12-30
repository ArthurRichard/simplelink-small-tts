/* small-tts for Cortex-M4F (and desktop testing).
 *
 * Public API: tts_speak() renders English text to 16 kHz mono signed
 * 16-bit little-endian PCM, matching the reference Python implementation.
 */
#ifndef TTS_H
#define TTS_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Render text to PCM. Returns the number of bytes written to `out`
 * (always a multiple of 2), or a negative error code:
 *   -1  text contained no speakable words
 *   -2  output buffer too small
 * The sample rate is 16000 Hz, mono, signed 16-bit LE.
 *
 * `out` may be NULL to query nothing; pass a real buffer. Max bytes for a
 * text of length L is roughly L * 2000 (generous upper bound).
 */
int tts_speak(const char *text, int16_t *out, size_t out_capacity_samples);

/* Convenience: same as tts_speak but writes a full 44-byte WAV header plus
 * PCM into `out`. Returns total bytes written, or negative error code above.
 */
int tts_speak_wav(const char *text, uint8_t *out, size_t out_capacity_bytes);

/* Render text to a 4-bit IMA ADPCM stream: 2 samples per byte (high nibble
 * = even-indexed sample), decoded at 16 kHz mono. Returns bytes written, or
 * the negative error codes above. *out_samples receives the decoded sample
 * count (may be NULL). Stages audio at 4 bits/sample instead of 16 - a 4x
 * RAM saving on the staging buffer. Lossy: decoded samples differ from the
 * PCM of tts_speak(). Decode strictly sequentially from sample 0 (see
 * adpcm.h). */
int tts_speak_adpcm(const char *text, uint8_t *out, size_t out_capacity_bytes,
                    size_t *out_samples);

#ifdef __cplusplus
}
#endif

#endif /* TTS_H */