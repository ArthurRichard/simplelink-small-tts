/* Grapheme-to-phoneme frontend, ported from the reference tts.py.
 *
 * Mirrors: read() (recursive spelling rules), phones() (context features),
 * and phrases() (tokenizer). Dictionary/rule lookups use sorted arrays with
 * binary search; no dynamic allocation.
 */
#include <stdlib.h>
#include <string.h>

#include "dicts.h"
#include "tts_internal.h"

/* ------------------------------------------------------------------ */
/* Lookup helpers                                                      */
/* ------------------------------------------------------------------ */

const char *dict_lookup(const dict_entry *table, int count, const char *key) {
  int lo = 0, hi = count - 1;
  while (lo <= hi) {
    int mid = (lo + hi) / 2;
    int cmp = strcmp(table[mid].key, key);
    if (cmp == 0) return table[mid].value;
    if (cmp < 0) lo = mid + 1;
    else hi = mid - 1;
  }
  return NULL;
}

#define WORDS(w) dict_lookup(word_table, WORD_COUNT, (w))
#define RULES(g) dict_lookup(rule_table, RULE_COUNT, (g))

static bool in_set(char c, const char *set) {
  return strchr(set, c) != NULL;
}

static bool ends_with(const char *s, const char *suf) {
  size_t ls = strlen(s), lf = strlen(suf);
  return ls >= lf && strcmp(s + ls - lf, suf) == 0;
}

/* Is any vowel present anywhere in the emitted phoneme string? */
static bool seen_vowel(const char *out) {
  for (const char *p = out; *p; p++) {
    if (in_set(*p, V_STRING)) return true;
  }
  return false;
}

/* Python's `prev in SET` where prev may be the empty string: '' is a
 * substring of everything, so an empty prev counts as "in" any set. */
static bool prev_in_set(char prev, bool has_prev, const char *set) {
  if (!has_prev) return true;
  return in_set(prev, set);
}

static bool prev_not_in_set(char prev, bool has_prev, const char *set) {
  return !prev_in_set(prev, has_prev, set);
}

/* ------------------------------------------------------------------ */
/* read(): word -> phoneme string                                     */
/* ------------------------------------------------------------------ */

#define READ_BUF 64
#define READ_MAX_DEPTH 8

static void read_into(const char *w, char *out, int depth);

static bool try_plural(const char *w, char *out, int depth) {
  if (!ends_with(w, "s")) return false;
  size_t n = strlen(w);
  if (n - 1 >= READ_BUF) return false;
  char stem[READ_BUF];
  memcpy(stem, w, n - 1);
  stem[n - 1] = '\0';

  /* Python precedence: (WORDS(stem)) OR ((n>4 && (es|ings)) && !(...)). */
  bool applicable = (WORDS(stem) != NULL) ||
                    (n > 4 && (ends_with(w, "es") || ends_with(w, "ings")) &&
                     !(ends_with(w, "ches") || ends_with(w, "shes") ||
                       ends_with(w, "xes") || ends_with(w, "sses") ||
                       ends_with(w, "zes")));
  if (!applicable) return false;

  char sub[READ_BUF];
  read_into(stem, sub, depth + 1);
  char last = sub[strlen(sub) - 1];
  const char *suffix;
  if (in_set(last, "ptkfT")) suffix = "s";
  else if (in_set(last, "szSZBC")) suffix = "Iz";
  else suffix = "z";
  strcpy(out, sub);
  strcat(out, suffix);
  return true;
}

static bool try_ing(const char *w, char *out, int depth) {
  size_t n = strlen(w);
  if (n <= 4 || !ends_with(w, "ing")) return false;
  if (n - 3 >= READ_BUF) return false;
  char root[READ_BUF];
  memcpy(root, w, n - 3);
  root[n - 3] = '\0';

  char sub[READ_BUF];
  if (WORDS(root) != NULL || ends_with(root, "y")) {
    read_into(root, sub, depth + 1);
    strcpy(out, sub);
    strcat(out, "IN");
    return true;
  }
  char re[READ_BUF + 2];
  strcpy(re, root);
  strcat(re, "e");
  if (WORDS(re) != NULL ||
      (in_set(root[n - 4], "vnz") && in_set(root[n - 5], "io"))) {
    read_into(re, sub, depth + 1);
    strcpy(out, sub);
    strcat(out, "IN");
    return true;
  }
  return false;
}

static bool try_ed(const char *w, char *out, int depth) {
  size_t n = strlen(w);
  if (n <= 4 || !ends_with(w, "ed")) return false;
  if (in_set(w[n - 3], "aeiouy")) return false;
  if (n - 2 >= READ_BUF) return false;
  char root[READ_BUF];
  memcpy(root, w, n - 2);
  root[n - 2] = '\0';

  char re[READ_BUF + 2];
  strcpy(re, root);
  strcat(re, "e");

  char sub[READ_BUF];
  if (WORDS(re) != NULL) read_into(re, sub, depth + 1);
  else read_into(root, sub, depth + 1);

  char last = sub[strlen(sub) - 1];
  const char *suffix;
  if (in_set(last, "td")) suffix = "Id";
  else if (in_set(last, "pkfsSTB")) suffix = "t";
  else suffix = "d";
  strcpy(out, sub);
  strcat(out, suffix);
  return true;
}

/* The letter-by-letter spelling loop: the tail of read() after the suffix
 * rules fail. Returns the number of phoneme bytes written to out.
 */
static size_t spell_loop(const char *w, char *out) {
  char buf[READ_BUF];
  size_t len = strlen(w);
  if (len + 1 >= READ_BUF) len = READ_BUF - 2;
  memcpy(buf, w, len);
  buf[len] = '_';
  buf[len + 1] = '\0';

  size_t olen = 0;
  out[0] = '\0';

  while (strlen(buf) > 1) {
    char a = buf[0];
    char b = buf[1];
    char c = buf[2] ? buf[2] : ' ';
    char d = buf[3] ? buf[3] : ' ';
    size_t bl = strlen(buf);

    /* n = longest rule match among 4,3,2 chars, else 1. Python's w[:k]
     * yields the whole string when k > len(w), so a rule key equal to the
     * entire remainder (e.g. "e_", "ow_") still matches. */
    int n = 1;
    char key[5];
    for (int k = 4; k >= 2; k--) {
      int plen = (k < (int)bl) ? k : (int)bl;
      memcpy(key, buf, (size_t)plen);
      key[plen] = '\0';
      if (RULES(key)) { n = k; break; }
    }

    char prev = olen > 0 ? out[olen - 1] : '\0';
    bool has_prev = olen > 0;
    bool seen = seen_vowel(out);

    const char *p = NULL; /* phoneme to append (may be empty) */

    if (n > 1) {
      /* key already holds buf[0:min(n,bl)], i.e. Python's w[:n]. */
      p = RULES(key); /* value may be the empty string */
    } else if (in_set(a, "aeiou") && !in_set(b, "aeiouywx") &&
               ((c == 'e' && in_set(d, "_ds")) || (c == 'y' && d == '_') ||
                (bl >= 5 && buf[1] == 't' && buf[2] == 'i' &&
                 buf[3] == 'o' && buf[4] == 'n'))) {
      /* Open-syllable vowel: map by vowel identity (a,e,i,o,u). */
      static const char *vmap[] = {"E", "i", "Y", "o", "yu"};
      p = vmap[(int)(strchr("aeiou", a) - "aeiou")];
    } else if (in_set(a, "cg") && in_set(b, "eiy")) {
      p = (a == 'c') ? "s" : "C";
    } else if (a == 'e' && in_set(b, "sd") && c == '_' && seen) {
      p = prev_in_set(prev, has_prev, (b == 's') ? "szSBCZ" : "td") ? "I" : "";
    } else if (strcmp(buf, "s_") == 0 &&
               prev_in_set(prev, has_prev, "iIeaAOoUuV@REYWQndgbvylmrN")) {
      p = "z";
    } else if (a == 'y' && !in_set(b, "aeiou_")) {
      p = "I";
    } else if (strcmp(buf, "y_") == 0) {
      p = seen ? "i" : "Y";
    } else if (strcmp(buf, "le_") == 0 &&
               prev_not_in_set(prev, has_prev, "iIeaAOoUuV@REYWQy")) {
      p = "@l";
    } else {
      char one[2] = {a, '\0'};
      const char *rv = RULES(one);
      p = rv ? rv : one; /* rules.get(a, a) */
      n += (a == b);      /* consume doubled consonants */
    }

    /* Append p (skipped when empty, matching out += p). */
    if (p && *p) {
      size_t pl = strlen(p);
      if (olen + pl < READ_BUF) {
        memcpy(out + olen, p, pl);
        olen += pl;
        out[olen] = '\0';
      }
    }

    /* Advance by n characters. */
    size_t adv = (size_t)n;
    if (adv > bl) adv = bl;
    memmove(buf, buf + adv, bl - adv + 1);
  }
  return olen;
}

/* read(): returns phoneme string for word w into out. */
static void read_into(const char *w, char *out, int depth) {
  const char *direct = WORDS(w);
  if (direct) { strcpy(out, direct); return; }
  if (depth >= READ_MAX_DEPTH) { spell_loop(w, out); return; }

  if (try_plural(w, out, depth)) return;
  if (try_ing(w, out, depth)) return;
  if (try_ed(w, out, depth)) return;

  spell_loop(w, out);
}

/* ------------------------------------------------------------------ */
/* phones(): context features per phone                               */
/* ------------------------------------------------------------------ */

/* Words whose stress falls on the second vowel (overrides the default).
 * Must match the reference list exactly. */
static const char *SECOND_STRESS_WORDS[] = {
    "computer", "about", "before", "hello", "believe", "remember", "behind",
    "connection", "without", "today", "together", "tomorrow", "tonight",
    "example", "around", "because", "begin", "repeat", "above", NULL};

static const char *WEAK_WORDS[] = {
    "a", "an", "the", "of", "and", "or", "to", "as", "is", "it", "on", "at",
    "in", "with", "for", "by", "are", "has", "that", "can", "will", "was",
    "from", "be", "do", "could", "would", "should", "were", NULL};

static bool in_word_list(const char *w, const char **list) {
  for (; *list; list++) {
    if (strcmp(w, *list) == 0) return true;
  }
  return false;
}

int tts_phones(const phrase_t *ph, phone_feat *out, int max_phones) {
  int n = 0;     /* phones written to out (<= max_phones) */
  int total = 0; /* total phones the phrase expands to (may exceed max) */
  char pbuf[READ_BUF * 4];

  for (int j = 0; j < ph->nwords; j++) {
    const char *w = ph->words[j];
    read_into(w, pbuf, 0);
    const char *p = pbuf;
    int plen = (int)strlen(p);

    /* Vowel positions within the phoneme string. */
    int vs[READ_BUF * 2];
    int nv = 0;
    int vmax = (int)(sizeof(vs) / sizeof(vs[0]));
    for (int i = 0; i < plen && nv < vmax; i++) {
      if (in_set(p[i], V_STRING)) vs[nv++] = i;
    }

    /* k: first non-'@' vowel, else first vowel, else 0. */
    int k = 0;
    if (nv > 0) {
      k = vs[0];
      for (int t = 0; t < nv; t++) {
        if (p[vs[t]] != '@') { k = vs[t]; break; }
      }
      if (nv > 1 && in_word_list(w, SECOND_STRESS_WORDS)) k = vs[1];
    }

    bool weak = in_word_list(w, WEAK_WORDS);
    bool last_word = (j == ph->nwords - 1);

    for (int i = 0; i < plen; i++) {
      char ch = p[i];
      const char *idx = strchr(P_STRING, ch);
      if (!idx) continue; /* phone outside the inventory */
      int c = (int)(idx - P_STRING);
      total++;
      if (n >= max_phones) continue; /* count it, but stop writing */

      /* Stress: within +/-2 of k, k is not '@', and no earlier vowel among
       * the first four is strictly closer to i under the skewed metric
       * dist(x) = |x-i| + 0.3*(x<i). */
      bool stress = false;
      if (abs(k - i) <= 2 && p[k] != '@') {
        stress = true;
        float dk = (float)abs(k - i) + (k < i ? 0.3f : 0.0f);
        int lim = nv < 4 ? nv : 4;
        for (int t = 0; t < lim; t++) {
          int x = vs[t];
          float dx = (float)abs(x - i) + (x < i ? 0.3f : 0.0f);
          if (!(dx >= dk)) { stress = false; break; }
        }
      }

      out[n].phone = (uint8_t)c;
      out[n].onset = (i == 0) ? 0.5f : -0.5f;
      out[n].coda = (i + 1 == plen) ? 0.5f : -0.5f;
      out[n].stress = stress ? 0.5f : -0.5f;
      out[n].last = last_word;       /* phone belongs to the final word */
      out[n].weak = weak;
      out[n].peak = (i == k);        /* this phone carries the pitch beat */
      out[n].word = (uint16_t)j;
      n++;
    }
  }
  return total;
}

/* ------------------------------------------------------------------ */
/* Tokenizer: text -> phrases (words + terminating punctuation)       */
/* ------------------------------------------------------------------ */

/* Digits are read as single words, one at a time. */
static const char *DIGIT_WORDS[] = {
    "zero", "one", "two", "three", "four", "five", "six", "seven", "eight",
    "nine"};

static bool is_ws(char c) {
  return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f' ||
         c == '\v';
}

static bool is_punct(char c) {
  return c == '.' || c == ',' || c == '!' || c == '?' || c == ';' ||
         c == ':' || c == '\n';
}

/* Append the accumulated word to a phrase, split into <=80-char chunks.
 * Returns false if the phrase buffer is full. */
static bool flush_word(phrase_t *ph, const char *w, int wlen) {
  for (int off = 0; off < wlen; off += TTS_MAX_WORD_LEN) {
    if (ph->nwords >= TTS_MAX_WORDS_PER_PHRASE) return false;
    int n = wlen - off;
    if (n > TTS_MAX_WORD_LEN) n = TTS_MAX_WORD_LEN;
    memcpy(ph->words[ph->nwords], w + off, (size_t)n);
    ph->words[ph->nwords][n] = '\0';
    ph->nwords++;
  }
  return true;
}

void tts_tok_init(tok_state_t *st, const char *text) {
  st->p = text;
  while (*st->p && is_ws(*st->p)) st->p++; /* leading strip */
  st->done = false;
}

bool tts_tok_next(tok_state_t *st, phrase_t *ph) {
  if (st->done) return false;
  ph->nwords = 0;
  ph->punc = 0;

  phrase_t cur;
  cur.nwords = 0;
  char word[TTS_MAX_WORD_LEN + 1];
  word[0] = '\0';

  const char *p = st->p;

  for (;;) {
    char c;
    bool at_end = (*p == '\0');

    if (at_end) {
      c = '.'; /* virtual terminator flushes the final word */
    } else {
      c = (*p >= 'A' && *p <= 'Z') ? (char)(*p + 32) : *p;
      /* UTF-8 right single quote (U+2019): skip like an ASCII apostrophe. */
      if ((unsigned char)*p == 0xE2 && (unsigned char)p[1] == 0x80 &&
          (unsigned char)p[2] == 0x99) {
        p += 3;
        continue;
      }
      p++;
    }

    if (c >= 'a' && c <= 'z') {
      int wl = (int)strlen(word);
      word[wl] = c;
      word[wl + 1] = '\0';
      if (wl + 1 >= TTS_MAX_WORD_LEN) {
        /* Chunk reached: emit it and keep going (matches w[i:i+80]). */
        if (!flush_word(&cur, word, TTS_MAX_WORD_LEN)) {
          *ph = cur;
          ph->punc = 0;
          st->p = p;
          return true;
        }
        word[0] = '\0';
      }
      if (at_end) break;
      continue;
    }

    /* Separator: flush the word, expand digits, maybe emit the phrase. */
    if (word[0] != '\0') {
      if (!flush_word(&cur, word, (int)strlen(word))) {
        *ph = cur;
        ph->punc = 0;
        st->p = p;
        return true;
      }
      word[0] = '\0';
    }
    if (c >= '0' && c <= '9') {
      if (cur.nwords < TTS_MAX_WORDS_PER_PHRASE) {
        strcpy(cur.words[cur.nwords], DIGIT_WORDS[c - '0']);
        cur.nwords++;
      }
    }

    if (cur.nwords > 0 && (is_punct(c) || cur.nwords > 28)) {
      *ph = cur;
      ph->punc = is_punct(c) ? c : 0;
      st->p = p;
      st->done = at_end;
      return true;
    }
    if (at_end) break;
  }

  st->p = p;
  st->done = true;
  return false;
}
