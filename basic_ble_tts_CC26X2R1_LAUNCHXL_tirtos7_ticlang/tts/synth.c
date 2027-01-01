/* Source-filter synthesis, ported from filter_frame() and speak() in the
 * reference tts.py.
 *
 * Per 5 ms frame: an LCG noise channel and an interpolated pulse train are
 * packed into a complex excitation history; the spectrum is smoothed across
 * three frames, turned into a minimum-phase filter via cepstral folding, and
 * applied to the windowed excitation. The result is overlap-added (with the
 * reference's cur[-i] reordering), soft-limited, and quantized to int16.
 *
 * A three-frame acoustic delay (buf[-3]) and the warm-up excitation history
 * reproduce the reference's latency exactly.
 */
#include <math.h>
#include <string.h>

#include "adpcm.h"
#include "config.h"
#include "dicts.h"
#include "fastmath.h"
#include "tts_internal.h"

#define FRAME_SAMPLES 80
#define FFT_N 256
#define WARMUP_ZEROS 128 /* initial zero excitation history */

/* Silence streamed before the first phrase, in 5 ms frames.
 *
 * TTS_PRIMER_FRAMES primes the synthesis excitation history (its 384-sample
 * window settles well inside 20 frames, so more here changes nothing).
 * TTS_PREROLL_FRAMES is codec lead-in: the TLV320AIC3254 headphone driver
 * holds itself in slow power-up mode while its AC-coupling cap charges
 * (AudioCodec.c, AUDIOCODEC_HP_STARTUP), so speech sent during that window
 * is inaudible even though the I2S stream carries it. Both are frame counts
 * because the sink is paced in frames; the pre-roll only has to cover the
 * ramp, which is set by AUDIOCODEC_HP_STARTUP -- keep the two in step when
 * retuning that register. Override either at the compiler prompt to sweep. */
#ifndef TTS_PRIMER_FRAMES
#define TTS_PRIMER_FRAMES 20
#endif
#ifndef TTS_PREROLL_FRAMES
#define TTS_PREROLL_FRAMES 8
#endif
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define LN2 0.6931471805599453f

/* Stage-level render profiling. The app (i2secho.c) enables the DWT cycle
 * counter before tts_speak(); here we accumulate deltas per stage and print
 * them afterwards. PROF_T0/PROF_ADD are plain statements (not do-while) so
 * the caller's _pt stays in scope; each profiled function declares its own
 * uint32_t _pt. */
uint32_t g_prof[PROF_N];
#define PROF_CYCCNT (*(volatile uint32_t *)0xE0001004UL)
#define PROF_T0() (_pt = PROF_CYCCNT)
#define PROF_ADD(id) (g_prof[id] += PROF_CYCCNT - _pt)

typedef struct {
  uint32_t z;             /* LCG state (Lehmer, mod 2^31-1) */
  /* Pulse-train phase/period are kept in double: the reference accumulates
   * them in float64, and float32 accumulation drifts enough to shift pulse
   * firing by a sample. On Cortex-M4F (single-precision FPU) double add is a
   * library call (~1-3% CPU at 16 kHz); drop to float if that matters and
   * accept inaudible sub-sample pulse jitter. */
  double phase, step;
  cplx w[TTS_W_HISTORY];  /* excitation history (real=pulse, imag=noise) */
  int wlen;
  float y[FFT_N];         /* overlap-add buffer */
  frame_t hist[4];        /* last four frames */
  int hist_len;
  int16_t *out;
  size_t out_cap; /* capacity in samples */
  size_t out_len; /* samples written */
  int overflow;
  /* ADPCM output mode (tts_render_adpcm): when enc.buf is set, the emit
   * loop packs samples into an IMA ADPCM nibble stream instead of writing
   * raw PCM to out. Saves 4x the staging RAM on RAM-constrained targets. */
  adpcm_enc_t enc;
  /* Streaming mode (ADPCM or PCM): enc/chunk target instead of a caller buffer.
   * Each full window is handed to sink while the encoder state continues. */
  tts_sink_fn sink;
  void *sink_ctx;
  uint8_t chunk[1024]; /* PCM: 512 samples = 1024 bytes; ADPCM: 512 bytes = 1024 samples */
  size_t chunk_len;
  size_t stream_samples;
  int sink_error;
  bool pcm_streaming; /* true for PCM streaming, false for ADPCM streaming */
} synth_t;

static void synth_init(synth_t *s, int16_t *out, size_t cap) {
  memset(s, 0, sizeof(*s));
  s->z = 123;
  s->phase = 0.0f;
  s->step = 1.0f;
  s->wlen = WARMUP_ZEROS; /* w[0..127] are zero from the memset */
  s->out = out;
  s->out_cap = cap;
  s->out_len = 0;
  s->overflow = 0;
}

/* ADPCM-mode counterpart of synth_init(): output goes to a byte buffer
 * that receives the nibble stream (2 samples per byte). */
static void synth_init_adpcm(synth_t *s, uint8_t *out, size_t cap_bytes) {
  memset(s, 0, sizeof(*s));
  s->z = 123;
  s->phase = 0.0f;
  s->step = 1.0f;
  s->wlen = WARMUP_ZEROS;
  s->out_len = 0;
  s->overflow = 0;
  adpcm_enc_init(&s->enc, out, cap_bytes);
}

/* Streaming counterpart: the encoder fills one chunk window at a time.
 * adpcm_enc_init resets the codec state; after that each window reset keeps
 * pred/idx while resetting only the byte-window counters. */
static void synth_init_sink(synth_t *s, tts_sink_fn sink, void *ctx) {
  memset(s, 0, sizeof(*s));
  s->z = 123;
  s->phase = 0.0f;
  s->step = 1.0f;
  s->wlen = WARMUP_ZEROS;
  s->out_len = 0;
  s->overflow = 0;
  s->sink = sink;
  s->sink_ctx = ctx;
  s->pcm_streaming = false;
  adpcm_enc_init(&s->enc, s->chunk, sizeof(s->chunk));
}

/* PCM streaming counterpart: emit raw int16 PCM to sink in chunks. */
static void synth_init_sink_pcm(synth_t *s, tts_sink_fn sink, void *ctx) {
  memset(s, 0, sizeof(*s));
  s->z = 123;
  s->phase = 0.0f;
  s->step = 1.0f;
  s->wlen = WARMUP_ZEROS;
  s->out_len = 0;
  s->overflow = 0;
  s->sink = sink;
  s->sink_ctx = ctx;
  s->pcm_streaming = true;
}

static void synth_flush_chunk(synth_t *s) {
  if (s->chunk_len == 0) return;
  int rc = s->sink(s->sink_ctx, s->chunk, s->chunk_len);
  if (rc < 0) {
    s->sink_error = rc;
    s->overflow = 1;
  }
  s->chunk_len = 0;
  s->enc.samples = 0;
  s->enc.overflow = 0;
  memset(s->chunk, 0, sizeof(s->chunk));
}

/* Generate one frame's worth of excitation (80 complex samples).
 * Mirrors the inner loop of speak(): LCG noise on the imaginary channel,
 * linearly-interpolated pulses on the real channel. */
static void gen_excitation(synth_t *s, double f0) {
  /* Hoist the loop-invariant phase increment: one double multiply per frame
   * instead of per sample (cheaper on an M4F software-double FPU). */
  const double inc = f0 / (double)TTS_SAMPLE_RATE;
  /* sr/f0 and its sqrt are constant for the whole frame; hoisting them keeps
   * one double divide + one double sqrt per frame instead of per pulse.
   * The pulse path runs in float: only amplitudes come from these, where
   * float's 24-bit mantissa is far below int16 PCM quantization. The phase
   * accumulator itself stays double (see the synth_t comment). */
  const float sr_over_f0 = (float)((double)TTS_SAMPLE_RATE / f0);
  const float sr_over_f0_sqrt = sqrtf(sr_over_f0);
  for (int n = 0; n < FRAME_SAMPLES; n++) {
    uint64_t t = (uint64_t)s->z * 48271u;
    /* t % (2^31-1) via Mersenne fold: 2^31 == 1 (mod 2^31-1), so
     * t = hi*2^31 + lo is congruent to hi + lo (mod M). The sum is < 2^32,
     * so one conditional subtract finishes the reduction exactly. */
    uint32_t z = (uint32_t)(t >> 31) + (uint32_t)(t & 0x7FFFFFFFu);
    if (z >= 2147483647u) z -= 2147483647u;
    s->z = z;

    /* One uint->float convert per sample feeds both the noise channel and
     * the pulse jitter (z/2^30 - 1 in [-1, 1); /2^30 and /2^31 are exact
     * powers-of-two multiplies). Rounding z from 31 to 24 bits perturbs
     * the noise by ~2e-7 absolute - dither, inaudible. */
    float zf = (float)z;
    float zn1 = zf * 0x1p-30f - 1.0f;
    int wi = s->wlen + n;
    s->w[wi].re = 0.0f;
    s->w[wi].im = zn1 * 1.73205f;

    s->phase += inc;
    if (s->phase >= s->step) {
      s->phase -= s->step;
      s->step = 1.0 + 0.008 * (double)zn1;
      float tt = (float)s->phase * sr_over_f0;
      float a = sr_over_f0_sqrt * (0.90f + 0.20f * (zf * 0x1p-31f));
      s->w[wi].re += a * (1.0f - tt);
      s->w[wi - 1].re += a * tt;
    }
  }
  s->wlen += FRAME_SAMPLES;
}

/* Cepstral minimum-phase filtering of one frame.
 * prev / nxt may be NULL (pause boundaries); the reference falls back to the
 * current spectrum in that case (`prev or x`).
 * Writes 256 complex samples to `cur`. */
static void filter_frame(synth_t *s, const float *prev, const float *x,
                         const float *nxt, float v, cplx *cur) {
  const bin_t *bins = tts_bins();
  const float *window = tts_window();
  uint32_t _pt;

  /* Temporal smoothing across three frames, then pad to 42 bands. */
  PROF_T0();
  float xs[42];
  for (int i = 0; i < TTS_NUM_BANDS; i++) {
    float p = prev ? prev[i] : x[i];
    float nx = nxt ? nxt[i] : x[i];
    xs[1 + i] = p * 0.30f + x[i] * 0.40f + nx * 0.30f;
  }
  xs[0] = xs[1] - 2.0f;
  xs[41] = xs[40] - 1.6f;

  /* Interpolate onto the 129 positive-frequency bins, then fold to 256.
   * The fold makes the sequence even-symmetric, so the cepstrum is real.
   * The four 2 KB FFT working buffers below are static: on the stack they
   * would push a realistic M4F task stack over its limit. Each is fully
   * rewritten before use, so no state carries across frames. */
  static cplx buf[FFT_N];
  for (int j = 0; j < 129; j++) {
    int e = bins[j].edge;
    float gv = xs[e] * bins[j].l + xs[e + 1] * bins[j].h;
    buf[j] = cplx_make(gv, 0.0f);
  }
  for (int j = 1; j <= 127; j++) {
    buf[128 + j] = cplx_make(buf[128 - j].re, 0.0f); /* g[127..1] */
  }
  PROF_ADD(PROF_INTERP);
  PROF_T0();
  tts_fft(buf); /* buf now holds the real cepstrum */
  PROF_ADD(PROF_FFT1);

  /* Fold the real cepstrum and transform again for the minimum-phase
   * log-envelope. env is complex, so 2^env[i] is computed as a complex. */
  static cplx env[FFT_N];
  PROF_T0();
  env[0] = cplx_make(buf[0].re / 256.0f, 0.0f);
  for (int i = 1; i < 128; i++) env[i] = cplx_make(buf[i].re / 128.0f, 0.0f);
  env[128] = cplx_make(buf[128].re / 256.0f, 0.0f);
  for (int i = 129; i < FFT_N; i++) env[i] = cplx_make(0.0f, 0.0f);
  tts_fft(env);
  PROF_ADD(PROF_FFT2);

  /* Windowed excitation spectrum. */
  static cplx sig[FFT_N];
  PROF_T0();
  for (int i = 0; i < FFT_N; i++) {
    sig[i] = cplx_make(window[i] * s->w[i].re, window[i] * s->w[i].im);
  }
  PROF_ADD(PROF_SIG);
  PROF_T0();
  tts_fft(sig);
  PROF_ADD(PROF_FFT3);

  /* Mix excitation with envelope; voicing controls the mix.
   * band[i] = ((a+b)*sqrt(q) - i*(a-b)*sqrt(1-q)) * 2^env[i],
   * with a = sig[i], b = conj(sig[256-i]), q = gain[i] * v^0.73. */
  PROF_T0();
  float vpow = (v > 0.0f) ? powf(v, 0.73f) : 0.0f;
  static cplx band[FFT_N];
  band[0] = cplx_make(0.0f, 0.0f);
  for (int i = 1; i <= 128; i++) {
    cplx a = sig[i];
    cplx sg = sig[256 - i];
    cplx b = cplx_make(sg.re, -sg.im); /* conj(sig[256-i]) */
    float qr = bins[i].gain * vpow;
    if (qr > 1.0f) qr = 1.0f;
    float sq = sqrtf(qr);
    float sq1 = sqrtf(1.0f - qr);
    float sum_re = a.re + b.re;
    float sum_im = a.im + b.im;
    float dif_re = a.re - b.re;
    float dif_im = a.im - b.im;
    /* mix = (a+b)*sq - i*(a-b)*sq1 */
    float mix_re = sum_re * sq + dif_im * sq1;
    float mix_im = sum_im * sq - dif_re * sq1;
    /* amp = 2^env[i] = 2^re * (cos(ln2*im) + i*sin(ln2*im)).
     * Fast kernels: the libm exp2f/cosf/sinf trio costs ~1000 cycles per
     * bin; these cost ~60 at ~1e-7 relative error (inaudible). */
    float mag = fast_exp2f(env[i].re);
    float ang = LN2 * env[i].im;
    float amp_im, amp_re;
    fast_sincosf(ang, &amp_im, &amp_re);
    amp_re *= mag;
    amp_im *= mag;
    band[i] = cplx_make(mix_re * amp_re - mix_im * amp_im,
                        mix_re * amp_im + mix_im * amp_re);
  }
  /* Hermitian upper half: conj(band[127]), conj(band[126]), ..., conj(band[1]). */
  for (int j = 0; j < 127; j++) {
    band[129 + j] = cplx_make(band[127 - j].re, -band[127 - j].im);
  }
  PROF_ADD(PROF_BAND);

  PROF_T0();
  tts_fft(band);
  memcpy(cur, band, sizeof(cplx) * FFT_N);
  PROF_ADD(PROF_FFT4);
}

/* Process one 5 ms frame: this is the body of the reference speak() loop. */
#ifdef TTS_WDUMP
#include <stdio.h>
#ifndef WDUMP_FRAME
#define WDUMP_FRAME 881
#endif
static long g_wdump_count = 0;
#endif
static void synth_process_frame(synth_t *s, const frame_t *frame) {
  uint32_t _pt;
  /* Slide the four-frame history window. */
  if (s->hist_len < 4) {
    s->hist[s->hist_len] = *frame;
    s->hist_len++;
  } else {
    s->hist[0] = s->hist[1];
    s->hist[1] = s->hist[2];
    s->hist[2] = s->hist[3];
    s->hist[3] = *frame;
  }

  /* Excitation always advances, using the current frame's pitch. */
  PROF_T0();
  gen_excitation(s, frame->f0);
  PROF_ADD(PROF_EXC);

#ifdef TTS_WDUMP
  if (g_wdump_count == (long)WDUMP_FRAME) {
    FILE *fp = fopen("c_w.txt", "w");
    for (int i = 0; i < s->wlen; i++) {
      fprintf(fp, "%.17g %.17g\n", (double)s->w[i].re, (double)s->w[i].im);
    }
    fclose(fp);
    FILE *pf = fopen("c_phase.txt", "w");
    fprintf(pf, "%.17g %.17g\n", s->phase, s->step);
    fclose(pf);
  }
  g_wdump_count++;
#endif

  /* The reference skips filtering and output for the first two frames. */
  if (s->hist_len < 3) return;

  const frame_t *ff = &s->hist[s->hist_len - 3]; /* frame being filtered */
  const frame_t *pf = &s->hist[0];               /* prev spectrum */
  const frame_t *nf = &s->hist[s->hist_len - 2]; /* next spectrum */

  if (ff->has_spec) {
    /* Static, not stack: this is another 2 KB working buffer, and both the
     * producer thread and the regression path run the full render chain on
     * 4 KB stacks. Synthesis is single-threaded (one shared g_synth), so the
     * buffer never needs to be reentrant. */
    static cplx cur[FFT_N];
    filter_frame(s, pf->has_spec ? pf->x : NULL, ff->x,
                 nf->has_spec ? nf->x : NULL, ff->v, cur);
    /* Overlap-add with the reference's cur[-i] reordering:
     * y[i] += window[i] * cur[-i].real * rms * 80 / 256^2. */
    const float *window = tts_window();
    const float scale = ff->rms * 80.0f / (256.0f * 256.0f);
    PROF_T0();
    for (int i = 0; i < FFT_N; i++) {
      float cre = (i == 0) ? cur[0].re : cur[256 - i].re;
      s->y[i] += window[i] * cre * scale;
    }
    PROF_ADD(PROF_OA);
  }

  /* Emit 80 samples: gain, soft limit, quantize (truncation toward zero).
   * Output is either raw int16 PCM or an IMA ADPCM nibble stream, depending
   * on which init (synth_init / synth_init_adpcm) was used. The quantized
   * sample itself is identical in both modes; ADPCM only compresses storage. */
  PROF_T0();
  for (int i = 0; i < FRAME_SAMPLES; i++) {
    if (s->sink_error) break;
    if (!s->enc.buf && !s->pcm_streaming && s->out_len >= s->out_cap) {
      s->overflow = 1;
      break;
    }
    float a = s->y[i] * 1.74f;
    a = a / (1.0f + 0.18f * a * a);
    if (a > 0.995f) a = 0.995f;
    if (a < -0.995f) a = -0.995f;
    int v16 = (int)(a * 31700.0f);
    if (v16 > 32767) v16 = 32767;
    if (v16 < -32768) v16 = -32768;

    if (s->pcm_streaming) {
      /* 8-bit PCM streaming: convert 16-bit to unsigned 8-bit (centered at 128) */
      s->chunk[s->chunk_len++] = (uint8_t)((v16 >> 8) + 128);
      s->stream_samples++;
      /* Flush when chunk is full (1024 samples = 1024 bytes) */
      if (s->chunk_len >= 1024) {
        synth_flush_chunk(s);
        if (s->sink_error) {
          s->overflow = 1;
          break;
        }
      }
    } else if (s->enc.buf) {
      /* push() bounds-checks internally and sets overflow when full. */
      adpcm_enc_push(&s->enc, (int16_t)v16);
      if (s->enc.overflow) {
        if (s->sink != NULL) {
          /* Flush exactly this full window, then retry the rejected sample
           * in the next window. The encoder state stays continuous. */
          synth_flush_chunk(s);
          if (s->sink_error) {
            s->overflow = 1;
            break;
          }
          adpcm_enc_push(&s->enc, (int16_t)v16);
          if (s->enc.overflow) {
            /* Unreachable: an empty 512-byte window always has room. */
            s->overflow = 1;
            break;
          }
        } else {
          s->overflow = 1;
          break;
        }
      }
      if (s->sink != NULL) {
        s->chunk_len = s->enc.samples >> 1;
        s->stream_samples++;
      }
    } else {
      s->out[s->out_len++] = (int16_t)v16;
    }
  }

  /* Shift the overlap-add buffer and excitation history by one frame. */
  memmove(s->y, s->y + FRAME_SAMPLES, (FFT_N - FRAME_SAMPLES) * sizeof(float));
  memset(s->y + FFT_N - FRAME_SAMPLES, 0, FRAME_SAMPLES * sizeof(float));
  if (s->wlen > FRAME_SAMPLES) {
    memmove(s->w, s->w + FRAME_SAMPLES, (size_t)(s->wlen - FRAME_SAMPLES) * sizeof(cplx));
    s->wlen -= FRAME_SAMPLES;
  } else {
    s->wlen = 0;
  }
  PROF_ADD(PROF_OA);
}

/* ------------------------------------------------------------------ */
/* Phrase rendering: plan + predict + spectrum -> frames               */
/* ------------------------------------------------------------------ */

/* (1j ** (i*k)).imag == sin(pi*i*k/2). */
static inline float imag_pow(int i, float k) {
  return fast_sinf((float)M_PI * (float)i * k * 0.5f);
}

static void render_phrase(synth_t *s, const phrase_t *ph) {
  /* The phone stream (~7.5 KB) and phrase plan (~24 KB) are static pools:
   * together they would overflow a realistic M4F stack. Single-threaded. */
  static phone_feat phones[TTS_MAX_PHONES];
  static plan_t plan;
  uint32_t _pt;

  PROF_T0();
  int total = tts_phones(ph, phones, TTS_MAX_PHONES);
  PROF_ADD(PROF_FRONT);
  if (total == 0) return;
  int nphones = (total > TTS_MAX_PHONES) ? TTS_MAX_PHONES : total;
  if (total > TTS_MAX_PHONES) s->overflow = 1; /* tail words dropped */

  PROF_T0();
  int planRc = tts_plan(phones, nphones, ph->punc, &plan);
  PROF_ADD(PROF_PLAN);
  if (planRc != 0) s->overflow = 1;

  /* Phrase-terminal pitch contour depends on punctuation. */
  float tail = (ph->punc == '?') ? 49.0f : (ph->punc == ',') ? 24.0f : -8.0f;

  /* pow(ramp, 1.6) for ramp = 1 - left/69 depends only on the integer
   * `left`, so tabulate it once per process (in double, bit-identical to
   * the reference's pow call) instead of a ~3000-cycle software double
   * pow per frame. left >= 69 gives ramp <= 0 -> 0, matching the reference. */
  static double ramp16_tab[70];
  static bool ramp16_ready = false;
  if (!ramp16_ready) {
    for (int li = 0; li < 70; li++) {
      double ramp = 1.0 - (double)li / 69.0;
      ramp16_tab[li] = (ramp > 0.0) ? pow(ramp, 1.6) : 0.0;
    }
    ramp16_ready = true;
  }

  float pred[TTS_NUM_BANDS + 1];
  int i = 0; /* global frame index within the phrase */

  for (int sp = 0; sp < plan.nspans && !s->sink_error; sp++) {
    const span_t *span = &plan.spans[sp];
    int n = span->nframes;

    /* Defensive: a zero-length span carries no audio. Skipping it also keeps
     * the log2 normalization below away from g == 0, where g *= 2.0f would
     * never leave the loop. */
    if (n <= 0) continue;

    /* Approximate log2(n/17) on a small interval around 1. */
    float g = (float)n / 17.0f;
    int j = 0;
    while (g < 0.7f) { g *= 2.0f; j -= 1; }
    while (g > 1.4f) { g /= 2.0f; j += 1; }
    float d = 0.46f * ((float)j + 2.88539f * (g - 1.0f) / (g + 1.0f));

    for (int k = 0; k < n && !s->sink_error; k++) {
      float t = ((float)k + 0.5f) / (float)n;
      int left = plan.nframes - i;

      /* Fundamental frequency with vibrato and phrase-terminal contour.
       * Computed in double: the pulse-train phase integrates f0 per sample,
       * and float32 vibrato/storage drifts enough over a long phrase to shift
       * pulse firing by a sample. f0 is once per frame, so this is cheap. */
      PROF_T0();
      /* Vibrato in float (~1e-7 absolute on a +/-4 Hz term: the pulse
       * phase drifts by <0.01 samples over a phrase - inaudible); the
       * software double sin costs ~1500 cycles per frame. */
      float vib = fast_sinf((float)i * 0.056548668f); /* pi * 0.018 */
      double f0 = 179.0 + (double)plan.pitch[i] * 20.0 +
                  4.0 * (double)vib;
      double ramp16 = ((uint32_t)left < 69u) ? ramp16_tab[left] : 0.0;
      f0 += ramp16 * (double)tail;
      PROF_ADD(PROF_FRAMEMATH);

      PROF_T0();
      tts_predict(span->left, span->phone, span->right, span->onset, span->coda,
                  span->stress, d, t * 2.0f - 1.0f, pred);
      PROF_ADD(PROF_PRED);

      float x[TTS_NUM_BANDS];
      float v, rms;
      PROF_T0();
      tts_spectrum(P_STRING[span->phone], t, span->stress, pred, x, &v, &rms);
      PROF_ADD(PROF_SPEC);

      PROF_T0();

      /* One imag_pow per frame: the reference computes the identical call
       * twice, so evaluate it once and square. */
      float ipw = imag_pow(i, 0.029f);
      rms *= 0.87f + 0.19f * ipw * ipw;
      rms *= 1.0f - 0.24f * (span->weak ? 1.0f : 0.0f) + 0.094f * plan.pitch[i] +
             0.1f * span->stress;

      /* Fade out the last 32 frames of the phrase. */
      float fade_left = 1.0f - (float)left / 32.0f;
      if (fade_left < 0.0f) fade_left = 0.0f;
      rms *= 1.0f - 0.55f * fade_left * fade_left;

      if (f0 < 117.0) f0 = 117.0;
      if (f0 > 259.0) f0 = 259.0;
      PROF_ADD(PROF_FRAMEMATH);

      frame_t fr;
      fr.f0 = f0;
      fr.v = v;
      memcpy(fr.x, x, sizeof(fr.x));
      fr.has_spec = true;
      fr.rms = rms;
      synth_process_frame(s, &fr);
      i++;
    }
  }
}

/* Synth state (~5 KB) and the phrase buffer (~2.6 KB) are static rather
 * than stack: single-threaded use only. One instance shared by both render
 * modes - a per-mode copy would double the BSS cost. */
static synth_t g_synth;

/* Shared phrase loop: warm-up pauses, then each tokenized phrase plus its
 * trailing pause. Returns 0 on success, -1 if the text had no speakable
 * words. */
static int render_phrases(synth_t *s, const char *text) {
  static phrase_t ph;
  const frame_t pause = {183.0f, 0.0f, {0}, false, 0.0f};
  /* Primer + codec pre-roll; see the TTS_PRIMER_FRAMES / TTS_PREROLL_FRAMES
   * defines at the top of this file. */
  for (int i = 0; i < TTS_PRIMER_FRAMES + TTS_PREROLL_FRAMES; i++)
    synth_process_frame(s, &pause);

  tok_state_t st;
  tts_tok_init(&st, text);
  bool found = false;
  while (tts_tok_next(&st, &ph)) {
    found = true;
    render_phrase(s, &ph);
    if (s->sink_error) break;
    int np = (ph.punc == ',' || ph.punc == ';' || ph.punc == ':') ? 31 : 57;
    for (int i = 0; i < np && !s->sink_error; i++) {
      synth_process_frame(s, &pause);
    }
  }
  return found ? 0 : -1;
}

int tts_render(const char *text, int16_t *out, size_t out_capacity_samples) {
  uint32_t _pt;
  PROF_T0();
  tts_fft_init();
  PROF_ADD(PROF_INIT);

  synth_init(&g_synth, out, out_capacity_samples);

  int r = render_phrases(&g_synth, text);
  if (r != 0) return r;
  if (g_synth.overflow) return -2;
  return (int)(g_synth.out_len * 2); /* bytes */
}

/* ADPCM output variant: writes an IMA ADPCM nibble stream (2 samples per
 * byte, high nibble = even sample) to `out`; *out_samples receives the
 * decoded sample count. Returns bytes written, or the same negative error
 * codes as tts_render(). See adpcm.h for the stream format. */
int tts_render_adpcm(const char *text, uint8_t *out, size_t out_capacity_bytes,
                     size_t *out_samples) {
  uint32_t _pt;
  PROF_T0();
  tts_fft_init();
  PROF_ADD(PROF_INIT);

  synth_init_adpcm(&g_synth, out, out_capacity_bytes);

  int r = render_phrases(&g_synth, text);
  if (r != 0) return r;
  if (g_synth.overflow) return -2;
  if (out_samples) *out_samples = g_synth.enc.samples;
  return (int)ADPCM_BYTES(g_synth.enc.samples);
}

int tts_render_stream(const char *text, tts_sink_fn sink, void *ctx,
                      size_t *out_samples) {
  uint32_t _pt;
  if (!text || !sink) return -1;
  PROF_T0();
  tts_fft_init();
  PROF_ADD(PROF_INIT);

  synth_init_sink(&g_synth, sink, ctx);
  int r = render_phrases(&g_synth, text);
  if (r != 0) return r;
  if (g_synth.sink_error) return g_synth.sink_error;

  synth_flush_chunk(&g_synth);
  if (g_synth.sink_error) return g_synth.sink_error;
  if (out_samples) *out_samples = g_synth.stream_samples;
  return 0;
}

/* PCM streaming variant: emits raw int16 PCM to sink in 1024-byte chunks.
 * Best quality (no compression artifacts). *out_samples receives the sample
 * count. Returns 0 on success, or negative error codes. */
int tts_render_stream_pcm(const char *text, tts_sink_fn sink, void *ctx,
                          size_t *out_samples) {
  uint32_t _pt;
  if (!text || !sink) return -1;
  PROF_T0();
  tts_fft_init();
  PROF_ADD(PROF_INIT);

  synth_init_sink_pcm(&g_synth, sink, ctx);
  int r = render_phrases(&g_synth, text);
  if (r != 0) return r;
  if (g_synth.sink_error) return g_synth.sink_error;

  synth_flush_chunk(&g_synth);
  if (g_synth.sink_error) return g_synth.sink_error;
  if (out_samples) *out_samples = g_synth.stream_samples;
  return 0;
}
