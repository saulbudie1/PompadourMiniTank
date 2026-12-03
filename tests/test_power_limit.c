/*
 * test_power_limit.c - gate for the referee power-buffer limit
 * (darkstd/Core/utils/Src/power_limit_logic.c) and the limit
 * update_power_limiter() builds on it (referee_processing_task.c).
 */

#include <string.h>
#include "test.h"
#include "power_limit_logic.h"

/* BUFFER_FULL and BUFFER_MIN as in darknus_2026_config.h (not includable on
 * the host). BUFFER_MIN is a double literal there too. */
#define TEST_BUFFER_FULL	45
#define TEST_BUFFER_MIN		0.25

/* The limit update_power_limiter() computes with REF_POWER_LIM, for the
 * frame counter and buffer_energy of one 0x0202 frame. The curve is the
 * task's expression, with the float -> double promotion written out (the
 * task file is not built with -Wdouble-promotion), and float_minmax()'s
 * clamp to [BUFFER_MIN, 1]. */
static float limit_for(power_buffer_gate_t *g, uint32_t txno, uint16_t e) {
	float buffer_limit = 1;
	if (power_buffer_gate_step(g, txno, e) && e < TEST_BUFFER_FULL) {
		buffer_limit = (float) ((double) ((float) e / TEST_BUFFER_FULL)
				* (1 - TEST_BUFFER_MIN) + TEST_BUFFER_MIN);
	}
	if (buffer_limit > 1.0f) {
		buffer_limit = 1.0f;
	}
	if (buffer_limit < (float) TEST_BUFFER_MIN) {
		buffer_limit = (float) TEST_BUFFER_MIN;
	}
	return buffer_limit;
}

/* The curve value for e joules, straight from the formula. */
static float curve(uint16_t e) {
	return (float) ((double) e / TEST_BUFFER_FULL * (1 - TEST_BUFFER_MIN)
			+ TEST_BUFFER_MIN);
}

/* Offline MC02 (bench 29 Oct, runs/10): fresh frames, buffer 0 forever. */
static void test_zero_forever_is_unlimited(void) {
	power_buffer_gate_t g;
	power_buffer_gate_init(&g, 0);
	int all_one = 1;
	for (uint32_t txno = 1; txno <= 3000; txno++) {	// 5 min at 10 Hz
		if (limit_for(&g, txno, 0) != 1.0f) {
			all_one = 0;
		}
	}
	CHECK(all_one);
	CHECK(g.seen == 0);
}

/* 0, then 60 (above full), then 30: 1, 1, then the curve for 30 J. */
static void test_zero_then_real_values(void) {
	power_buffer_gate_t g;
	power_buffer_gate_init(&g, 0);
	CHECK_NEAR(limit_for(&g, 1, 0), 1.0, 0);
	CHECK_NEAR(limit_for(&g, 2, 60), 1.0, 0);
	CHECK(g.seen == 1);
	CHECK_NEAR(limit_for(&g, 3, 30), curve(30), 0);
	CHECK_NEAR(curve(30), 0.75, 1e-6);	// 30 / 45 * 0.75 + 0.25
}

/* Full, then really empty: the floor applies again. */
static void test_empty_after_full_drops_to_floor(void) {
	power_buffer_gate_t g;
	power_buffer_gate_init(&g, 0);
	CHECK_NEAR(limit_for(&g, 1, 0), 1.0, 0);
	CHECK_NEAR(limit_for(&g, 2, 45), 1.0, 0);	// not below BUFFER_FULL
	CHECK_NEAR(limit_for(&g, 3, 0), TEST_BUFFER_MIN, 0);
	CHECK_NEAR(limit_for(&g, 4, 1), curve(1), 0);
}

/* Once the gate is open the limit follows the formula for every buffer
 * value. Within 1e-6: the task divides in float first, so a few values are
 * 1 ulp from the all-double formula (e.g. 12 J); 0, 1 and 30 J are exact. */
static void test_curve_matches_after_seen(void) {
	power_buffer_gate_t g;
	power_buffer_gate_init(&g, 0);
	limit_for(&g, 1, 50);
	int ok = 1;
	for (uint16_t e = 0; e < 200; e++) {
		float want = e < TEST_BUFFER_FULL ? curve(e) : 1.0f;
		float d = limit_for(&g, (uint32_t) e + 2u, e) - want;
		if (d > 1e-6f || d < -1e-6f) {
			ok = 0;
		}
	}
	CHECK(ok);
}

/* No new frames: a counter that doesn't move never opens the gate, even if
 * buffer_energy reads non-zero. */
static void test_frozen_txno_is_unseen(void) {
	power_buffer_gate_t g;
	power_buffer_gate_init(&g, 0);
	for (int i = 0; i < 100; i++) {
		CHECK_NEAR(limit_for(&g, 0, 30), 1.0, 0);	// no frame since boot
	}
	CHECK(g.seen == 0);

	CHECK_NEAR(limit_for(&g, 5, 0), 1.0, 0);	// a frame with 0
	for (int i = 0; i < 100; i++) {
		CHECK_NEAR(limit_for(&g, 5, 30), 1.0, 0);	// same frame number
	}
	CHECK(g.seen == 0);
	CHECK_NEAR(limit_for(&g, 6, 30), curve(30), 0);	// a fresh frame
	CHECK(g.seen == 1);
}

/* Once open it stays open: a later frozen counter or 0 doesn't close it. */
static void test_seen_is_final(void) {
	power_buffer_gate_t g;
	power_buffer_gate_init(&g, 0);
	CHECK(power_buffer_gate_step(&g, 1, 20) == 1);
	CHECK(power_buffer_gate_step(&g, 1, 0) == 1);
	CHECK(power_buffer_gate_step(&g, 2, 0) == 1);
	CHECK_NEAR(limit_for(&g, 3, 0), TEST_BUFFER_MIN, 0);
}

/* The counter wraps (any change counts), init with a non-zero counter, and
 * a zeroed struct (the task's static) is the same as init with 0. */
static void test_txno_edges(void) {
	power_buffer_gate_t g;
	power_buffer_gate_init(&g, UINT32_MAX);
	CHECK(power_buffer_gate_step(&g, UINT32_MAX, 30) == 0);
	CHECK(power_buffer_gate_step(&g, 0, 30) == 1);

	power_buffer_gate_init(&g, 7);
	CHECK(power_buffer_gate_step(&g, 7, 30) == 0);
	CHECK(power_buffer_gate_step(&g, 8, 30) == 1);

	power_buffer_gate_t z;
	memset(&z, 0, sizeof z);
	CHECK(power_buffer_gate_step(&z, 0, 30) == 0);
	CHECK(power_buffer_gate_step(&z, 1, 30) == 1);
}

int main(void) {
	test_zero_forever_is_unlimited();
	test_zero_then_real_values();
	test_empty_after_full_drops_to_floor();
	test_curve_matches_after_seen();
	test_frozen_txno_is_unseen();
	test_seen_is_final();
	test_txno_edges();
	return TEST_RESULT();
}
