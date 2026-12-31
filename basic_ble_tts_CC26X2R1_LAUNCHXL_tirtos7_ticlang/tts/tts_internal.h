/* Internal interfaces shared between the small-tts translation units. */
#ifndef TTS_INTERNAL_H
#define TTS_INTERNAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "config.h"

/* ------------------------------------------------------------------ */
/* Complex number helpers (kept struct-based for portability).        */
/* ------------------------------------------------------------------ */
typedef struct {
  float re, im;
} cplx;

static inline cplx cplx_make(float re, float im) {
  cplx c;
  c.re = re;
  c.im = im;
  return c;
}

/* ------------------------------------------------------------------ */
/* Frontend: text -> phone feature stream                             */
/* ------------------------------------------------------------------ */

/* One phone with its contextual features, mirroring the tuple produced by
 * phones() in the reference: (phone id, onset, coda, stress, last, weak,
 * peak, word index).
 */
typedef struct {
  uint8_t  phone;   /* index into P */
  float    onset;   /* (i==0) - 0.5 */
  float    coda;    /* (i+1==len) - 0.5 */
  float    stress;  /* stress - 0.5 */
  bool     last;    /* last phone of the utterance */
  bool     weak;    /* reduced/function word */
  bool     peak;    /* carries a pitch accent beat */
  uint16_t word;    /* index of the word within the phrase */
} phone_feat;

/* Split text into phrases. A phrase is a list of (chunked) words plus the
 * terminating punctuation character. Words longer than 80 chars are split.
 * Returns the number of phrases; each phrase fills phrases[i] (word list,
 * max 28 words, each <= 80 chars) and punc[i].
 */
/* phrase_t is static BSS. The tokenizer flushes a phrase when it exceeds 28
 * words (frontend.c), so this must be >= 29 to avoid silent truncation. */
#define TTS_MAX_WORDS_PER_PHRASE 32
#define TTS_MAX_WORD_LEN         48

typedef struct {
  char  words[TTS_MAX_WORDS_PER_PHRASE][TTS_MAX_WORD_LEN + 1];
  int   nwords;
  char  punc; /* one of ".,!?;:\n" or 0 */
} phrase_t;

int  tts_tokenize(const char *text, phrase_t *out, int max_phrases);

/* Expand a phrase to its phone-feature stream. At most max_phones entries are
 * written to out, but the return value is the TOTAL number of phones the
 * phrase expands to, so the caller can detect truncation (return > max_phones)
 * even when the output buffer filled exactly. Returns 0 for an empty phrase. */
int  tts_phones(const phrase_t *ph, phone_feat *out, int max_phones);

/* Streaming tokenizer: yields one phrase at a time. */
typedef struct {
  const char *p;    /* scan position in the source text */
  bool done;
} tok_state_t;

void tts_tok_init(tok_state_t *st, const char *text);
bool tts_tok_next(tok_state_t *st, phrase_t *ph);

/* ------------------------------------------------------------------ */
/* Planning: phones -> per-frame durations and pitch contour          */
/* ------------------------------------------------------------------ */

typedef struct {
  uint8_t left;   /* left phone id (0 if none) */
  uint8_t phone;  /* this phone id */
  uint8_t right;  /* right phone id (0 if none) */
  float   onset;
  float   coda;
  float   stress;
  int     nframes;  /* duration in 5 ms frames */
  bool    weak;
} span_t;

typedef struct {
  span_t spans[TTS_MAX_PHONES];
  int    nspans;
  float  pitch[TTS_MAX_PITCH]; /* smoothed pitch contour, one value per frame */
  int    nframes;              /* total frames in the phrase */
} plan_t;

/* Plan durations/pitch for one phrase. The span list is always consistent
 * with the pitch contour: sum(span[i].nframes) == plan->nframes, so a caller
 * that walks the spans never reads past the filled contour. Returns 0 on
 * success, or -1 if the phrase was truncated to fit TTS_MAX_PITCH frames
 * (pathological input; the rendered audio is cut short but well-formed). */
int  tts_plan(const phone_feat *phones, int nphones, char punc, plan_t *plan);

/* ------------------------------------------------------------------ */
/* Acoustic model                                                      */
/* ------------------------------------------------------------------ */

/* Spectrum predictor: 44 -> 40 -> 41 network. out[0] feeds voicing,
 * out[1..40] are the log bands. */
void tts_predict(uint8_t l, uint8_t c, uint8_t r, float b, float e, float s,
                 float d, float t, float *out);

/* Spectrum post-processing: applies the hand-tuned band corrections.
 * Returns voicing v (0..1) and rms scale; x (40 bands) is modified in place.
 */
void tts_spectrum(char phone_char, float t, float s, const float *pred,
                  float *x, float *v, float *rms);

/* ------------------------------------------------------------------ */
/* Synthesis                                                           */
/* ------------------------------------------------------------------ */

/* One 5 ms frame of acoustic parameters. */
typedef struct {
  double f0;    /* Hz, clamped 117..259. Double: the pulse-train phase
                 * integrates f0 per sample and float32 would drift. */
  float  v;      /* voicing 0..1 */
  float  x[TTS_NUM_BANDS]; /* log bands (may be all-zero for pauses) */
  bool   has_spec;           /* false for pauses */
  float  rms;
} frame_t;

/* Render the whole text pipeline to PCM. Used by tts_speak(). */
int tts_render(const char *text, int16_t *out, size_t out_capacity_samples);

/* ADPCM output variant: renders the same audio into an IMA ADPCM nibble
 * stream (2 samples per byte, high nibble = even-indexed sample; see
 * adpcm.h) instead of raw PCM. *out_samples receives the decoded sample
 * count. Used by tts_speak_adpcm(). */
int tts_render_adpcm(const char *text, uint8_t *out, size_t out_capacity_bytes,
                     size_t *out_samples);

/* Streaming ADPCM sink callback. It receives contiguous chunks of a
 * continuous IMA ADPCM nibble stream. Return 0 on success or a negative
 * error to stop rendering. Implementations should block only for flow
 * control; they must not assume chunk boundaries have audio meaning. */
typedef int (*tts_sink_fn)(void *ctx, const uint8_t *adpcm, size_t len);

/* Stream text through the sink as 512-byte ADPCM chunks. The encoder state
 * remains continuous across chunks, and playback may start before the last
 * clause has finished rendering. *out_samples receives the decoded sample
 * count. Returns 0 on success, or -1 if the text had no speakable words. A
 * negative sink result is propagated unchanged. */
int tts_render_stream(const char *text, tts_sink_fn sink, void *ctx,
                      size_t *out_samples);

/* PCM streaming variant: emits raw int16 PCM (16-bit, 16 kHz, mono) to sink
 * in 1024-byte chunks (512 samples). Best quality - no compression artifacts.
 * *out_samples receives the sample count. Returns 0 on success, or negative
 * error codes. */
int tts_render_stream_pcm(const char *text, tts_sink_fn sink, void *ctx,
                          size_t *out_samples);

/* 256-point FFT matching the reference's conjugate-twiddle convention. */
void tts_fft(cplx *y);
void tts_fft_init(void);

/* Band interpolation table entry (129 positive-frequency bins). */
typedef struct {
  uint8_t edge; /* edge interval index into the 41-edge table */
  float l, h;   /* interpolation weights (1-a, a) */
  float gain;   /* per-bin spectral band gain */
} bin_t;

const float *tts_window(void); /* sin(pi*i/256), 256 entries */
const bin_t *tts_bins(void);   /* 129 entries */

/* ------------------------------------------------------------------ */
/* Stage-level render profiling (DWT cycle-counter deltas accumulated  */
/* by synth.c; the app prints them after tts_speak() returns).         */
/* ------------------------------------------------------------------ */
enum {
  PROF_INIT,      /* tts_fft_init */
  PROF_FRONT,     /* tts_phones (G2P) */
  PROF_PLAN,      /* tts_plan */
  PROF_FRAMEMATH, /* per-frame f0/ramp/rms modulation */
  PROF_PRED,      /* tts_predict */
  PROF_SPEC,      /* tts_spectrum */
  PROF_EXC,       /* gen_excitation */
  PROF_INTERP,    /* band interp into buf */
  PROF_FFT1,      /* cepstrum FFT */
  PROF_FFT2,      /* envelope FFT */
  PROF_SIG,       /* windowed excitation build */
  PROF_BAND,      /* band mixing loop (exp2f/cosf/sinf/sqrtf) */
  PROF_FFT3,      /* excitation FFT */
  PROF_FFT4,      /* final band FFT + copy */
  PROF_OA,        /* overlap-add + output + buffer shifts */
  PROF_N
};
extern uint32_t g_prof[PROF_N];

#endif /* TTS_INTERNAL_H */