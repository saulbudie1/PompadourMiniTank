/*
 * test_ref_link.c - referee link reset policy
 * (darkstd/Core/utils/Src/ref_link.c), default REF_STUCK_MS 500 and
 * REF_SILENT_MS 2000.
 */

#include "test.h"
#include "ref_link.h"

/* One simulated link: the cumulative byte counter and the resets seen. */
typedef struct {
	ref_link_t s;
	uint32_t rx;
	int resets;
	uint32_t last_reset_ms;
} sim_t;

/* One wake at t: add bytes, frame_ok as given. Returns 1 on a RESET. */
static int wake(sim_t *m, uint32_t t, uint32_t bytes, uint8_t ok) {
	m->rx += bytes;
	if (ref_link_step(&m->s, t, m->rx, ok) == REF_LINK_RESET) {
		m->resets++;
		m->last_reset_ms = t;
		return 1;
	}
	return 0;
}

static void test_defaults(void) {
	CHECK(REF_STUCK_MS == 500);
	CHECK(REF_SILENT_MS == 2000);
}

/* The first call only seeds, whatever the time and counter. */
static void test_first_call_seeds(void) {
	ref_link_t s = { 0 };
	CHECK(ref_link_step(&s, 123456u, 999u, 0) == REF_LINK_NONE);
	CHECK(s.init == 1);
	CHECK(s.last_rx_bytes == 999u && s.last_rx_ms == 123456u
			&& s.last_ok_ms == 123456u);
	/* and a zeroed state at a late time is not taken as 2 s of silence */
	ref_link_t z = { 0 };
	CHECK(ref_link_step(&z, 50000u, 0, 0) == REF_LINK_NONE);
	CHECK(ref_link_step(&z, 50100u, 0, 0) == REF_LINK_NONE);
}

/* 10 Hz frames for 60 s: never a reset. */
static void test_steady_frames(void) {
	sim_t m = { 0 };
	wake(&m, 0, 0, 0);
	for (uint32_t t = 100; t <= 60000; t += 100) {
		wake(&m, t, 30, 1);
	}
	CHECK(m.resets == 0);
}

/* Wakes that end mid-frame (bytes, no frame) between good ones. */
static void test_mid_frame_wakes(void) {
	sim_t m = { 0 };
	wake(&m, 0, 0, 0);
	for (uint32_t t = 100; t <= 60000; t += 100) {
		wake(&m, t - 60, 20, 0);	// 128-byte notify, or a frame split by IDLE
		wake(&m, t - 30, 10, 0);
		wake(&m, t, 30, 1);
	}
	CHECK(m.resets == 0);
}

/* Bytes for 600 ms, no frame: one reset at 500 ms, then none once frames
 * come again. */
static void test_stuck_then_frames(void) {
	sim_t m = { 0 };
	wake(&m, 0, 0, 0);
	int early = 0;
	for (uint32_t t = 100; t <= 400; t += 100) {
		early += wake(&m, t, 40, 0);
	}
	CHECK(early == 0);
	CHECK(wake(&m, 500, 40, 0) == 1);
	CHECK(wake(&m, 600, 40, 0) == 0);
	for (uint32_t t = 700; t <= 10000; t += 100) {
		wake(&m, t, 30, 1);
	}
	CHECK(m.resets == 1);
	CHECK(m.last_reset_ms == 500);

	/* garbage that never decodes: a reset every 500 ms */
	sim_t g = { 0 };
	wake(&g, 0, 0, 0);
	for (uint32_t t = 100; t <= 3000; t += 100) {
		wake(&g, t, 40, 0);
	}
	CHECK(g.resets == 6);
	CHECK(g.last_reset_ms == 3000);
}

/* Frames until t = 1000, then nothing. The task wakes on the 1 s notify
 * timeout: resets 2 s, 4 s, ... after the last byte. */
static void test_silence(void) {
	sim_t m = { 0 };
	wake(&m, 0, 0, 0);
	for (uint32_t t = 100; t <= 1000; t += 100) {
		wake(&m, t, 30, 1);
	}
	CHECK(wake(&m, 2000, 0, 0) == 0);
	CHECK(wake(&m, 3000, 0, 0) == 1);
	CHECK(wake(&m, 4000, 0, 0) == 0);
	CHECK(wake(&m, 5000, 0, 0) == 1);
	CHECK(wake(&m, 6000, 0, 0) == 0);
	CHECK(wake(&m, 7000, 0, 0) == 1);
	CHECK(m.resets == 3);

	/* finer wakes give the same times: exactly REF_SILENT_MS apart */
	sim_t f = { 0 };
	wake(&f, 0, 0, 0);
	wake(&f, 100, 30, 1);
	int at_2100 = 0, at_4100 = 0;
	for (uint32_t t = 110; t <= 4100; t += 10) {
		if (wake(&f, t, 0, 0)) {
			at_2100 += t == 2100;
			at_4100 += t == 4100;
		}
	}
	CHECK(f.resets == 2);
	CHECK(at_2100 == 1 && at_4100 == 1);

	/* a line that goes quiet mid-frame is not "stuck": it waits for 2 s */
	sim_t q = { 0 };
	wake(&q, 0, 0, 0);
	wake(&q, 100, 30, 1);
	wake(&q, 105, 12, 0);	// half a frame, then the cable is pulled
	CHECK(wake(&q, 1105, 0, 0) == 0);
	CHECK(wake(&q, 2104, 0, 0) == 0);
	CHECK(wake(&q, 2105, 0, 0) == 1);
}

/* Silence, then the referee is plugged back in. The first wake may end
 * mid-frame; that must not count as stuck. */
static void test_recovery_after_silence(void) {
	sim_t m = { 0 };
	wake(&m, 0, 0, 0);
	wake(&m, 100, 30, 1);
	for (uint32_t t = 1100; t <= 6100; t += 1000) {
		wake(&m, t, 0, 0);
	}
	CHECK(m.resets == 3);				// 2100, 4100, 6100
	CHECK(m.last_reset_ms == 6100);
	CHECK(wake(&m, 6600, 17, 0) == 0);	// bytes 500 ms after the reset, mid-frame
	int later = 0;
	for (uint32_t t = 6650; t <= 20000; t += 100) {
		later += wake(&m, t, 30, 1);
	}
	CHECK(later == 0);
	CHECK(m.resets == 3);

	/* bytes back sooner than REF_STUCK_MS after a silent reset: still a
	 * full window from the first byte (reset at 2100, bytes at 2550) */
	sim_t r = { 0 };
	wake(&r, 0, 0, 0);
	wake(&r, 100, 30, 1);
	wake(&r, 1100, 0, 0);
	CHECK(wake(&r, 2100, 0, 0) == 1);
	CHECK(wake(&r, 2550, 17, 0) == 0);	// mid-frame
	CHECK(wake(&r, 2620, 13, 0) == 0);	// still mid-frame, 520 ms after the reset
	CHECK(wake(&r, 2700, 30, 1) == 0);
	CHECK(r.resets == 1);
}

/* now_ms wrapping through 2^32. */
static void test_wrap(void) {
	const uint32_t t0 = UINT32_MAX - 2999u;	// wraps 3 s in

	sim_t m = { 0 };
	wake(&m, t0, 0, 0);
	for (uint32_t k = 1; k <= 100; k++) {
		wake(&m, t0 + k * 100u, 30, 1);	// t0 + 10 s, through the wrap
	}
	CHECK(m.resets == 0);

	/* last frame just before the wrap, silence across it */
	sim_t s = { 0 };
	wake(&s, t0, 0, 0);
	wake(&s, t0 + 2900u, 30, 1);		// UINT32_MAX - 99
	CHECK(wake(&s, t0 + 3900u, 0, 0) == 0);
	CHECK(wake(&s, t0 + 4899u, 0, 0) == 0);
	CHECK(wake(&s, t0 + 4900u, 0, 0) == 1);	// 2000 ms later, after the wrap
	CHECK(s.last_reset_ms == 1900u);

	/* stuck across the wrap */
	sim_t g = { 0 };
	wake(&g, UINT32_MAX - 199u, 0, 0);
	int r = 0;
	for (uint32_t k = 1; k <= 4; k++) {
		r += wake(&g, UINT32_MAX - 199u + k * 100u, 40, 0);
	}
	CHECK(r == 0);
	CHECK(wake(&g, UINT32_MAX - 199u + 500u, 40, 0) == 1);	// = 300
}

/* The byte counter wrapping is just another change. */
static void test_rx_counter_wrap(void) {
	sim_t m = { 0 };
	m.rx = UINT32_MAX - 50u;
	wake(&m, 0, 0, 0);
	for (uint32_t t = 100; t <= 5000; t += 100) {
		wake(&m, t, 30, 1);
	}
	CHECK(m.resets == 0);
}

int main(void) {
	test_defaults();
	test_first_call_seeds();
	test_steady_frames();
	test_mid_frame_wakes();
	test_stuck_then_frames();
	test_silence();
	test_recovery_after_silence();
	test_wrap();
	test_rx_counter_wrap();
	return TEST_RESULT();
}
