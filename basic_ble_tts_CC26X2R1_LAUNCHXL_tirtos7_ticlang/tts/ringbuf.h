/* Minimal single-producer / single-consumer byte ring buffer.
 *
 * Capacity must be a power of two. Head and tail are monotonically increasing
 * 32-bit counters, so their difference is the current fill and no element is
 * ever overwritten while it can still be read. The producer reads tail; the
 * consumer reads head. Each side writes only its own counter.
 */
#ifndef TTS_RINGBUF_H
#define TTS_RINGBUF_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef struct {
  uint8_t *buf;
  uint32_t cap; /* power of two */
  volatile uint32_t head; /* written by producer */
  volatile uint32_t tail; /* written by consumer */
} ring_t;

static inline void ring_init(ring_t *r, uint8_t *buf, uint32_t cap) {
  r->buf = buf;
  r->cap = cap;
  r->head = 0;
  r->tail = 0;
}

static inline uint32_t ring_fill(const ring_t *r) {
  return r->head - r->tail;
}

static inline uint32_t ring_space(const ring_t *r) {
  return r->cap - ring_fill(r);
}

/* Consumer-side nonblocking read. Returns the number of bytes copied. */
static inline uint32_t ring_read(ring_t *r, uint8_t *dst, uint32_t len) {
  uint32_t fill = ring_fill(r);
  uint32_t head = r->head;
  uint32_t tail = r->tail;
  uint32_t n = (len < fill) ? len : fill;
  uint32_t first = (n < (r->cap - (tail & (r->cap - 1))))
                       ? n : (r->cap - (tail & (r->cap - 1)));

  memcpy(dst, r->buf + (tail & (r->cap - 1)), first);
  if (n > first) {
    memcpy(dst + first, r->buf, n - first);
  }
  r->tail = tail + n;
  return n;
}

/* Producer-side nonblocking write. Returns the number of bytes written. */
static inline uint32_t ring_write(ring_t *r, const uint8_t *src, uint32_t len) {
  uint32_t space = ring_space(r);
  uint32_t head = r->head;
  uint32_t tail = r->tail;
  uint32_t n = (len < space) ? len : space;
  uint32_t pos = head & (r->cap - 1);
  uint32_t first = (n < (r->cap - pos)) ? n : (r->cap - pos);

  memcpy(r->buf + pos, src, first);
  if (n > first) {
    memcpy(r->buf, src + first, n - first);
  }
  r->head = head + n;
  return n;
}

#endif /* TTS_RINGBUF_H */