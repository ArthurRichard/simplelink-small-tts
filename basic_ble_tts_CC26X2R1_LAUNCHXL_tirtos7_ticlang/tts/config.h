/* Platform configuration. */
#ifndef CONFIG_H
#define CONFIG_H

/* Frame geometry (fixed by the model). */
#define TTS_SAMPLE_RATE   16000
#define TTS_FRAME_SAMPLES 80   /* 5 ms frames */
#define TTS_FFT_SIZE      256
#define TTS_NUM_BANDS     40   /* log-band spectrum output */
#define TTS_NUM_PHONES    41   /* |P| in the reference implementation */

/* ------------------------------------------------------------------ *
 * Memory pools sized for sentence-sized phrases.
 *
 * The reference keeps a whole recording in memory and asks callers to split
 * long texts, so this port plans one phrase at a time. A phrase is at most
 * ~29 words (the tokenizer flushes past 28), and measured worst cases for
 * ordinary English are ~2000 frames and ~200 phones per phrase; the limits
 * below leave comfortable headroom over that.
 *
 *   TTS_MAX_PITCH  smoothed pitch contour, one float per 5 ms frame.
 *   TTS_MAX_PHONES phone stream (and span list) of a single phrase.
 *
 * These bound the static pools below. A pathological phrase (e.g. the same
 * long word repeated ~30 times) can exceed them; tts_plan() then truncates
 * gracefully and tts_render() returns -2 rather than corrupting memory.
 * Raise these for chips with more RAM -- the pools are the dominant BSS cost
 * (see README.md for the budget).
 * ------------------------------------------------------------------ */
/* Sized for CC26X2R1 (80 KB SRAM, Cortex-M4F). TTS_MAX_PITCH bounds the
 * pitch contour and the smoothing scratch buffer; TTS_MAX_PHONES bounds the
 * phone/span arrays. Together they dominate BSS (~12 KB at these values).
 * A phrase longer than the pitch budget is truncated gracefully (tts_plan
 * returns -1); raise further only if the RAM map allows. */
#define TTS_MAX_PITCH     768  /* max planned frames per phrase (~3.8 s) */
#define TTS_MAX_PHONES    192  /* max phones per phrase */
#define TTS_W_HISTORY     384  /* excitation history (complex), ref uses 368 */

#endif /* CONFIG_H */