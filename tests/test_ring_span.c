/*
 * test_ring_span.c - new bytes in the referee UART's circular RX DMA buffer
 * (darkstd/Core/utils/Src/ring_span.c), as read by HAL_UARTEx_RxEventCallback()
 * in bsp_usart.c.
 *
 * Unit cases first, then a byte-stream simulation: a DMA write pointer pushes
 * numbered bytes into a 64-byte ring, raising a half-transfer (HT) event at
 * index 32, a transfer-complete (TC) event at every wrap, and IDLE events at
 * the end of each burst (also right after a TC, and sometimes twice). Each
 * event runs the consumer exactly as bsp_usart.c does, after a random ISR
 * latency of a few bytes. The consumed stream must equal the input stream,
 * every byte exactly once and in order.
 */

#include <stdint.h>

#include "test.h"
#include "ring_span.h"

#define RING		64		// REF_DMA_BUF_SIZE
#define SIM_BYTES	20000u	// per seed
#define MAX_BURST	200u	// bytes per burst, so many bursts exceed one lap
#define MAX_LAT		8u		// ISR latency, bytes (8 bytes = 0.7 ms at 115200)
#define MAX_EVENTS	16

static int span_is(ring_span_t s, uint16_t start, uint16_t len1, uint16_t len2,
		uint16_t new_last) {
	return s.start == start && s.len1 == len1 && s.len2 == len2
			&& s.new_last == new_last;
}

static void test_units(void) {
	/* no new data */
	CHECK(span_is(ring_span_new(5, 5, RING), 5, 0, 0, 5));
	/* plain advance */
	CHECK(span_is(ring_span_new(10, 20, RING), 10, 10, 0, 20));
	CHECK(span_is(ring_span_new(0, 63, RING), 0, 63, 0, 63));
	/* wrap */
	CHECK(span_is(ring_span_new(60, 4, RING), 60, 4, 4, 4));
	CHECK(span_is(ring_span_new(63, 0, RING), 63, 1, 0, 0));
	/* TC at the wrap: last = 10, pos = 0 gives [10, 64) and nothing from 0 */
	CHECK(span_is(ring_span_new(10, 0, RING), 10, 54, 0, 0));
	/* the IDLE event right after a TC: last = pos = 0, nothing */
	CHECK(span_is(ring_span_new(0, 0, RING), 0, 0, 0, 0));
	/* the IDLE event right after an HT: last = pos = 32, nothing */
	CHECK(span_is(ring_span_new(32, 32, RING), 32, 0, 0, 32));
}

/* xorshift32, so the stream is the same on every host */
static uint32_t rng_state;

static uint32_t rng(uint32_t n) {
	rng_state ^= rng_state << 13;
	rng_state ^= rng_state >> 17;
	rng_state ^= rng_state << 5;
	return rng_state % n;
}

typedef struct {
	uint32_t ring[RING];	// byte number written at each index
	uint16_t wp;			// DMA write position = REF_DMA_BUF_SIZE - NDTR
	uint32_t produced;		// bytes written by the DMA
	uint16_t last;			// consumer position (ref_rx_last)
	uint32_t consumed;		// bytes queued by the consumer
	uint32_t errors;		// out-of-order / duplicated / skipped bytes
	uint32_t fire_at[MAX_EVENTS];	// pending ISR events, FIFO, by byte count
	int n_events;
	int ht_enabled;
} sim_t;

/* The callback in bsp_usart.c, with queue_append_byte() replaced by a check
 * that the byte is the next one expected. */
static void consumer(sim_t *m) {
	ring_span_t s = ring_span_new(m->last, m->wp, RING);
	for (uint16_t i = 0; i < s.len1; i++) {
		if (m->ring[s.start + i] != m->consumed) {
			m->errors++;
		}
		m->consumed++;
	}
	for (uint16_t i = 0; i < s.len2; i++) {
		if (m->ring[i] != m->consumed) {
			m->errors++;
		}
		m->consumed++;
	}
	m->last = s.new_last;
}

/* Queue an ISR that runs after `lat` more bytes. Both referee IRQs have the
 * same priority, so they run in the order they were raised. */
static void raise_event(sim_t *m, uint32_t lat) {
	uint32_t t = m->produced + lat;
	if (m->n_events > 0 && t < m->fire_at[m->n_events - 1]) {
		t = m->fire_at[m->n_events - 1];
	}
	if (m->n_events < MAX_EVENTS) {
		m->fire_at[m->n_events++] = t;
	}
}

static void run_due_events(sim_t *m) {
	while (m->n_events > 0 && m->fire_at[0] <= m->produced) {
		consumer(m);
		for (int i = 1; i < m->n_events; i++) {
			m->fire_at[i - 1] = m->fire_at[i];
		}
		m->n_events--;
	}
}

static void dma_write_byte(sim_t *m) {
	run_due_events(m);
	m->ring[m->wp] = m->produced++;
	m->wp = (uint16_t) ((m->wp + 1) % RING);
	if (m->wp == 0) {
		raise_event(m, rng(MAX_LAT + 1));	// TC
	} else if (m->wp == RING / 2 && m->ht_enabled) {
		raise_event(m, rng(MAX_LAT + 1));	// HT
	}
}

static void simulate(sim_t *m, uint32_t seed, int ht_enabled) {
	*m = (sim_t) { 0 };
	m->ht_enabled = ht_enabled;
	rng_state = seed;

	while (m->produced < SIM_BYTES) {
		uint32_t burst = 1 + rng(MAX_BURST);
		if (rng(8) == 0) {
			/* end the burst exactly on a wrap: IDLE right after the TC */
			burst = (uint32_t) (RING - m->wp);
		}
		for (uint32_t i = 0; i < burst; i++) {
			dma_write_byte(m);
		}
		/* line goes idle: IDLE event, sometimes reported twice */
		raise_event(m, 0);
		if (rng(4) == 0) {
			raise_event(m, 0);
		}
		run_due_events(m);
	}
	/* let every pending ISR run */
	m->produced += MAX_LAT + 1;
	run_due_events(m);
	m->produced -= MAX_LAT + 1;
}

static void test_stream_exactly_once(void) {
	static const uint32_t seeds[] = { 1, 2, 3, 0xC0FFEEu, 0xDEADBEEFu, 12345,
			0x2026u, 0x0202u };
	for (unsigned k = 0; k < sizeof seeds / sizeof seeds[0]; k++) {
		sim_t m;
		simulate(&m, seeds[k], 1);
		CHECK(m.produced >= SIM_BYTES);
		CHECK(m.consumed == m.produced);
		CHECK(m.errors == 0);
	}
}

/* Why bsp_usart.c leaves the HT interrupt on: with TC as the only event in a
 * long burst, two TC callbacks one lap apart can both see pos == last (or
 * pos a few bytes past it), and a whole lap of 64 bytes is lost. Referee
 * bursts of several back-to-back frames can be longer than 64 bytes. */
static void test_without_ht_a_lap_can_be_lost(void) {
	sim_t m;
	simulate(&m, 1, 0);
	CHECK(m.consumed < m.produced);
}

int main(void) {
	test_units();
	test_stream_exactly_once();
	test_without_ht_a_lap_can_be_lost();
	return TEST_RESULT();
}
