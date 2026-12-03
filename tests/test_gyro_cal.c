/*
 * test_gyro_cal.c - power-on gyro bias calibration
 * (darkstd/Core/utils/Src/gyro_cal.c), with the default window 500, span 200
 * and timeout 3000 unless a test says otherwise.
 */

#include "test.h"
#include "gyro_cal.h"

static gyro_cal_status_t feed(gyro_cal_t *c, int16_t x, int16_t y,
		int16_t z) {
	const int16_t raw[3] = { x, y, z };
	return gyro_cal_step(c, raw);
}

static void init_default(gyro_cal_t *c) {
	gyro_cal_init(c, GYRO_CAL_WINDOW, GYRO_CAL_SPAN_LSB, GYRO_CAL_TIMEOUT);
}

/* Deterministic noise in [-amp, amp]. */
static uint32_t lcg = 12345u;
static int16_t noise(int16_t amp) {
	lcg = lcg * 1664525u + 1013904223u;
	return (int16_t) ((int32_t) ((lcg >> 8) % (uint32_t) (2 * amp + 1)) - amp);
}

static int offsets_are(const gyro_cal_t *c, int16_t x, int16_t y, int16_t z) {
	int16_t off[3];
	gyro_cal_result(c, off);
	return off[0] == x && off[1] == y && off[2] == z;
}

static void test_defaults(void) {
	CHECK(GYRO_CAL_WINDOW == 500);
	CHECK(GYRO_CAL_SPAN_LSB == 200);
	CHECK(GYRO_CAL_TIMEOUT == 3000);
}

static void test_constant_bias_ok_after_one_window(void) {
	gyro_cal_t c;
	init_default(&c);
	int running = 1;
	for (int i = 0; i < 499; i++) {
		if (feed(&c, 12, -7, 3) != GYRO_CAL_RUNNING) {
			running = 0;
		}
	}
	CHECK(running);
	CHECK(offsets_are(&c, 0, 0, 0));	// nothing until done
	CHECK(feed(&c, 12, -7, 3) == GYRO_CAL_OK);	// sample 500
	CHECK(offsets_are(&c, 12, -7, 3));
}

/* The old routine waited for x + y + z <= 20 LSB, so this bias hung the boot. */
static void test_large_bias_with_noise_ok(void) {
	gyro_cal_t c;
	init_default(&c);
	gyro_cal_status_t st = GYRO_CAL_RUNNING;
	int n = 0;
	while (st == GYRO_CAL_RUNNING && n < 10000) {
		st = feed(&c, (int16_t) (300 + noise(20)), noise(20), noise(20));
		n++;
	}
	CHECK(st == GYRO_CAL_OK);
	CHECK(n == 500);
	int16_t off[3];
	gyro_cal_result(&c, off);
	CHECK(off[0] >= 297 && off[0] <= 303);
	CHECK(off[1] >= -3 && off[1] <= 3);
	CHECK(off[2] >= -3 && off[2] <= 3);
}

/* Opposite-sign axes must not cancel: each axis gets its own mean. */
static void test_opposite_signs(void) {
	gyro_cal_t c;
	init_default(&c);
	gyro_cal_status_t st = GYRO_CAL_RUNNING;
	for (int i = 0; i < 500; i++) {
		st = feed(&c, 150, -150, 40);
	}
	CHECK(st == GYRO_CAL_OK);
	CHECK(offsets_are(&c, 150, -150, 40));
}

/* Square wave +/-500 on one axis (or a ramp) for the first two windows, then
 * still: the third window gives the offsets. */
static void test_motion_then_still(void) {
	gyro_cal_t c;
	init_default(&c);
	int running = 1;
	for (int i = 0; i < 1000; i++) {
		int16_t sq = (i / 25) % 2 ? 500 : -500;
		if (feed(&c, 20, (int16_t) (-30 + sq), 5) != GYRO_CAL_RUNNING) {
			running = 0;
		}
	}
	CHECK(running);
	gyro_cal_status_t st = GYRO_CAL_RUNNING;
	for (int i = 0; i < 500; i++) {
		st = feed(&c, 20, -30, 5);
	}
	CHECK(st == GYRO_CAL_OK);
	CHECK(offsets_are(&c, 20, -30, 5));

	/* ramp on z: 0, 1, 2, ... (span 499 per window) */
	init_default(&c);
	running = 1;
	for (int i = 0; i < 1000; i++) {
		if (feed(&c, 0, 0, (int16_t) (i % 500)) != GYRO_CAL_RUNNING) {
			running = 0;
		}
	}
	CHECK(running);
	for (int i = 0; i < 500; i++) {
		st = feed(&c, -8, 9, -10);
	}
	CHECK(st == GYRO_CAL_OK);
	CHECK(offsets_are(&c, -8, 9, -10));
}

/* Moving for the whole timeout: DEGRADED with the quietest window's means.
 * Each window has its own bias so the chosen one can be told apart. */
static void test_motion_whole_timeout_degraded(void) {
	static const int16_t amp[6] = { 500, 400, 300, 150, 350, 450 };	// span 2 x amp
	gyro_cal_t c;
	init_default(&c);
	gyro_cal_status_t st = GYRO_CAL_RUNNING;
	int running_until_end = 1;
	for (int i = 0; i < 3000; i++) {
		int w = i / 500;
		int16_t sq = (i / 10) % 2 ? amp[w] : (int16_t) -amp[w];
		st = feed(&c, (int16_t) (10 * w), (int16_t) (-5 * w), sq);
		if (i < 2999 && st != GYRO_CAL_RUNNING) {
			running_until_end = 0;
		}
	}
	CHECK(running_until_end);
	CHECK(st == GYRO_CAL_DEGRADED);
	CHECK(offsets_are(&c, 30, -15, 0));	// window 3, amp 150 (span 300)

	/* the first of two equally quiet windows is kept */
	init_default(&c);
	for (int i = 0; i < 3000; i++) {
		int w = i / 500;
		int16_t sq = (i / 10) % 2 ? 250 : -250;
		st = feed(&c, (int16_t) w, 0, sq);
	}
	CHECK(st == GYRO_CAL_DEGRADED);
	CHECK(offsets_are(&c, 0, 0, 0));
}

static void test_failed_without_a_full_window(void) {
	gyro_cal_t c;
	gyro_cal_init(&c, 500, 200, 400);	// times out before one window
	gyro_cal_status_t st = GYRO_CAL_RUNNING;
	int n = 0;
	while (st == GYRO_CAL_RUNNING && n < 10000) {
		st = feed(&c, 100, 100, 100);
		n++;
	}
	CHECK(st == GYRO_CAL_FAILED);
	CHECK(n == 400);
	CHECK(offsets_are(&c, 0, 0, 0));
}

/* A window that completes on the timeout sample still counts. */
static void test_window_on_timeout_sample(void) {
	gyro_cal_t c;
	gyro_cal_init(&c, 500, 200, 1000);
	gyro_cal_status_t st = GYRO_CAL_RUNNING;
	for (int i = 0; i < 500; i++) {
		st = feed(&c, 0, (int16_t) ((i % 2) ? 400 : -400), 0);
	}
	CHECK(st == GYRO_CAL_RUNNING);
	for (int i = 0; i < 500; i++) {
		st = feed(&c, 7, 7, 7);
	}
	CHECK(st == GYRO_CAL_OK);
	CHECK(offsets_are(&c, 7, 7, 7));
}

/* Span is max - min, inclusive limit. */
static void test_span_limit(void) {
	gyro_cal_t c;
	gyro_cal_status_t st = GYRO_CAL_RUNNING;
	gyro_cal_init(&c, 4, 200, 4);
	feed(&c, 0, -100, 0);
	feed(&c, 0, 100, 0);
	feed(&c, 0, 0, 0);
	st = feed(&c, 0, 0, 0);
	CHECK(st == GYRO_CAL_OK);			// span 200

	gyro_cal_init(&c, 4, 200, 4);
	feed(&c, 0, -100, 0);
	feed(&c, 0, 101, 0);
	feed(&c, 0, 0, 0);
	st = feed(&c, 0, 0, 0);
	CHECK(st == GYRO_CAL_DEGRADED);		// span 201
}

/* Means round to nearest, halves away from zero, on both signs. */
static void test_rounding(void) {
	static const struct {
		int16_t v[4];
		int16_t mean;
	} cases[] = {
		{ { -1, -2, -2, -2 }, -2 },	// -1.75
		{ { -1, -1, -2, -2 }, -2 },	// -1.5
		{ { -1, -1, -1, -2 }, -1 },	// -1.25
		{ { 1, 1, 2, 2 }, 2 },		// 1.5
		{ { 1, 1, 1, 2 }, 1 },		// 1.25
		{ { -3, 0, 0, 0 }, -1 },	// -0.75
		{ { -1, -1, 0, 0 }, -1 },	// -0.5
		{ { -1, 0, 0, 0 }, 0 },		// -0.25
	};
	for (unsigned k = 0; k < sizeof cases / sizeof cases[0]; k++) {
		gyro_cal_t c;
		gyro_cal_init(&c, 4, 200, 100);
		gyro_cal_status_t st = GYRO_CAL_RUNNING;
		for (int i = 0; i < 4; i++) {
			st = feed(&c, cases[k].v[i], (int16_t) -cases[k].v[i], 0);
		}
		CHECK(st == GYRO_CAL_OK);
		int16_t off[3];
		gyro_cal_result(&c, off);
		CHECK(off[0] == cases[k].mean);
		CHECK(off[1] == -cases[k].mean);
	}
}

/* int32_t sums at the extremes: 500 x 32767, and the largest window. */
static void test_no_overflow(void) {
	gyro_cal_t c;
	gyro_cal_status_t st = GYRO_CAL_RUNNING;
	init_default(&c);
	for (int i = 0; i < 500; i++) {
		st = feed(&c, INT16_MAX, INT16_MIN, INT16_MAX);
	}
	CHECK(st == GYRO_CAL_OK);
	CHECK(offsets_are(&c, INT16_MAX, INT16_MIN, INT16_MAX));

	gyro_cal_init(&c, UINT16_MAX, 0, UINT16_MAX);
	for (uint32_t i = 0; i < UINT16_MAX; i++) {
		st = feed(&c, INT16_MAX, INT16_MIN, -1);
	}
	CHECK(st == GYRO_CAL_OK);
	CHECK(offsets_are(&c, INT16_MAX, INT16_MIN, -1));
}

static void test_done_is_final(void) {
	gyro_cal_t c;
	init_default(&c);
	for (int i = 0; i < 500; i++) {
		feed(&c, 4, 5, 6);
	}
	CHECK(feed(&c, 1000, 1000, 1000) == GYRO_CAL_OK);
	CHECK(offsets_are(&c, 4, 5, 6));
	CHECK(c.elapsed == 500);
}

static void test_window_zero_is_one(void) {
	gyro_cal_t c;
	gyro_cal_init(&c, 0, 0, 10);
	CHECK(feed(&c, -3, 2, 1) == GYRO_CAL_OK);
	CHECK(offsets_are(&c, -3, 2, 1));
}

/* Moving for the whole default timeout: square wave +/-amp on axis sq_axis
 * (span 2 x amp) around the means x, y, z, the same in every window. */
static gyro_cal_status_t feed_moving(gyro_cal_t *c, int16_t x, int16_t y,
		int16_t z, int sq_axis, int16_t amp) {
	gyro_cal_status_t st = GYRO_CAL_RUNNING;
	for (int i = 0; i < GYRO_CAL_TIMEOUT; i++) {
		int16_t v[3] = { x, y, z };
		v[sq_axis] = (int16_t) (v[sq_axis] + ((i / 10) % 2 ? amp : -amp));
		st = feed(c, v[0], v[1], v[2]);
	}
	return st;
}

static void test_max_offset_default(void) {
	CHECK(GYRO_CAL_MAX_OFFSET_LSB == 100);
	CHECK(GYRO_CAL_REJECTED == 4);	// g_gyro_cal_status values are documented
	CHECK(GYRO_CAL_FAILED == 3);
	CHECK(GYRO_CAL_DEGRADED == 2);
	CHECK(GYRO_CAL_OK == 1);
	CHECK(GYRO_CAL_RUNNING == 0);
}

/* Bench 29 Oct (runs/16): board moved through the whole calibration, the
 * quietest window's means were 9 / -499 / -110. Rejected: offsets 0. */
static void test_bench_moving_boot_rejected(void) {
	gyro_cal_t c;
	init_default(&c);
	CHECK(feed_moving(&c, 9, -499, -110, 0, 150) == GYRO_CAL_REJECTED);
	CHECK(offsets_are(&c, 0, 0, 0));
	CHECK(c.elapsed == GYRO_CAL_TIMEOUT);	// still ends on the timeout
	CHECK(feed(&c, 0, 0, 0) == GYRO_CAL_REJECTED);	// final
}

/* No still window, but means that look like a bias: DEGRADED, kept. */
static void test_degraded_small_means_kept(void) {
	gyro_cal_t c;
	init_default(&c);
	CHECK(feed_moving(&c, 20, -15, 30, 1, 150) == GYRO_CAL_DEGRADED);
	CHECK(offsets_are(&c, 20, -15, 30));
}

/* |mean| == limit is kept, one more is rejected, on either sign and axis. */
static void test_max_offset_boundary(void) {
	gyro_cal_t c;
	init_default(&c);
	CHECK(feed_moving(&c, 100, 0, 0, 1, 150) == GYRO_CAL_DEGRADED);
	CHECK(offsets_are(&c, 100, 0, 0));

	init_default(&c);
	CHECK(feed_moving(&c, 0, -100, 0, 2, 150) == GYRO_CAL_DEGRADED);
	CHECK(offsets_are(&c, 0, -100, 0));

	init_default(&c);
	CHECK(feed_moving(&c, 101, 0, 0, 1, 150) == GYRO_CAL_REJECTED);
	CHECK(offsets_are(&c, 0, 0, 0));

	init_default(&c);
	CHECK(feed_moving(&c, 0, 0, -101, 0, 150) == GYRO_CAL_REJECTED);
	CHECK(offsets_are(&c, 0, 0, 0));
}

/* A still window is never rejected, however large its bias. */
static void test_still_large_bias_not_rejected(void) {
	gyro_cal_t c;
	init_default(&c);
	gyro_cal_status_t st = GYRO_CAL_RUNNING;
	for (int i = 0; i < 500; i++) {
		st = feed(&c, 3, (int16_t) (300 + noise(20)), -4);
	}
	CHECK(st == GYRO_CAL_OK);
	int16_t off[3];
	gyro_cal_result(&c, off);
	CHECK(off[0] == 3 && off[2] == -4);
	CHECK(off[1] >= 297 && off[1] <= 303);
}

/* Means at the int16_t extremes: |INT16_MIN| does not overflow. */
static void test_reject_extreme_means(void) {
	gyro_cal_t c;
	init_default(&c);
	CHECK(feed_moving(&c, 0, INT16_MIN, 0, 0, 150) == GYRO_CAL_REJECTED);
	CHECK(offsets_are(&c, 0, 0, 0));

	init_default(&c);
	CHECK(feed_moving(&c, 0, 0, INT16_MAX, 1, 150) == GYRO_CAL_REJECTED);
	CHECK(offsets_are(&c, 0, 0, 0));
}

/* The limit can be changed after init (bsp_imu.c passes the config's). */
static void test_set_max_offset(void) {
	gyro_cal_t c;
	init_default(&c);
	gyro_cal_set_max_offset(&c, 500);
	CHECK(feed_moving(&c, 9, -499, -110, 0, 150) == GYRO_CAL_DEGRADED);
	CHECK(offsets_are(&c, 9, -499, -110));

	init_default(&c);
	gyro_cal_set_max_offset(&c, 0);
	CHECK(feed_moving(&c, 0, 0, 1, 0, 150) == GYRO_CAL_REJECTED);

	init_default(&c);
	gyro_cal_set_max_offset(&c, 0);
	CHECK(feed_moving(&c, 0, 0, 0, 0, 150) == GYRO_CAL_DEGRADED);
	CHECK(offsets_are(&c, 0, 0, 0));
}

int main(void) {
	test_defaults();
	test_constant_bias_ok_after_one_window();
	test_large_bias_with_noise_ok();
	test_opposite_signs();
	test_motion_then_still();
	test_motion_whole_timeout_degraded();
	test_failed_without_a_full_window();
	test_window_on_timeout_sample();
	test_span_limit();
	test_rounding();
	test_no_overflow();
	test_done_is_final();
	test_window_zero_is_one();
	test_max_offset_default();
	test_bench_moving_boot_rejected();
	test_degraded_small_means_kept();
	test_max_offset_boundary();
	test_still_large_bias_not_rejected();
	test_reject_extreme_means();
	test_set_max_offset();
	return TEST_RESULT();
}
