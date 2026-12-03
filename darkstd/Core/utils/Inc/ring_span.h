/*
 * ring_span.h
 *
 * Which bytes of a circular DMA buffer are new since the last read. Pure
 * function only (no HAL, no FreeRTOS, no globals), same pattern as
 * spin_logic.h, so the host test in tests/test_ring_span.c can compile it
 * with the PC's gcc.
 *
 * Used by the referee UART (USART6 RX, circular DMA) in bsp_usart.c. There,
 * the HAL's "size" argument is the DMA position, not a byte count, and it
 * reads the same (64) for a transfer-complete event and for the IDLE event
 * that can follow it, so only the DMA counter tells new data from nothing.
 */

#ifndef UTILS_INC_RING_SPAN_H_
#define UTILS_INC_RING_SPAN_H_

#include <stdint.h>

/* New bytes are [start, start + len1), then [0, len2). new_last is the
 * consumer position to keep for the next call. */
typedef struct {
	uint16_t start;
	uint16_t len1;
	uint16_t len2;
	uint16_t new_last;
} ring_span_t;

/* last = consumer position, pos = DMA write position, both 0..size-1.
 *   pos >= last: one span [last, pos), len2 = 0
 *   pos <  last: wrapped, [last, size) then [0, pos)
 *   pos == last: nothing new (e.g. the IDLE event right after a TC event)
 * A full lap between two calls (size or more new bytes) cannot be detected:
 * exactly size looks like "nothing new". The caller must run at least twice
 * per lap; bsp_usart.c gets that from the DMA half-transfer and
 * transfer-complete events (TC alone is not enough, see test_ring_span.c). */
ring_span_t ring_span_new(uint16_t last, uint16_t pos, uint16_t size);

#endif /* UTILS_INC_RING_SPAN_H_ */
