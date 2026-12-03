/*
 * ring_span.c
 *
 * New bytes in a circular DMA buffer since the last read. See ring_span.h.
 */

#include "ring_span.h"

ring_span_t ring_span_new(uint16_t last, uint16_t pos, uint16_t size) {
	ring_span_t s = { last, 0, 0, pos };

	if (pos >= last) {
		s.len1 = (uint16_t) (pos - last);
	} else {
		s.len1 = (uint16_t) (size - last);
		s.len2 = pos;
	}
	return s;
}
