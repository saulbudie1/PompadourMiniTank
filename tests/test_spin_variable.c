/*
 * test_spin_variable.c - SPIN_VARIABLE_ENABLE (spec Phase 3 item 5).
 * Built with -DSPIN_VARIABLE_ENABLE and the default SPIN_VAR_* values
 * (0.6..1.0, 400..1200 ms). The random source is a fixed sequence.
 */

#include "test.h"
#include "spin_test_util.h"

#ifndef SPIN_VARIABLE_ENABLE
#error "build this test with -DSPIN_VARIABLE_ENABLE"
#endif

#define FRAME_MS	14	// one DR16 frame

/* Fixed pseudo-random sequence (xorshift32), so the test is repeatable. */
static uint32_t rng_state = 0x12345678u;
static uint32_t next_rand(void) {
	rng_state ^= rng_state << 13;
	rng_state ^= rng_state >> 17;
	rng_state ^= rng_state << 5;
	return rng_state;
}

static void test_multiplier_range_and_timing(void) {
	/* Q-spin for 60 s of frames: rate stays within base x [0.6, 1.0], never
	 * changes sign, and changes only after 400..1200 ms */
	spin_state_t s = { 0 };
	const float base = fminf(SPIN_KB_FRAC * SPIN_RATE_MAX, SPIN_RATE_MAX) * SPIN_DIRECTION;
	float prev_rate = 0.0f;
	uint32_t last_change = 0;
	int changes = 0, range_ok = 1, sign_ok = 1, gap_ok = 1;

	for (uint32_t t = 0; t < 60000; t += FRAME_MS) {
		spin_inputs_t in = keyboard_in(t == 0 ? SPIN_KEY_Q : 0);
		in.rand_u32 = next_rand();
		spin_cmd_t cmd = frame(&s, &in, t);
		float u = cmd.rate / base;
		if (u < SPIN_VAR_MIN - 1e-6f || u > SPIN_VAR_MAX + 1e-6f) {
			range_ok = 0;
		}
		if (cmd.rate * base <= 0.0f) {
			sign_ok = 0;
		}
		if (t > 0 && cmd.rate != prev_rate) {
			uint32_t gap = t - last_change;
			if (gap < SPIN_VAR_T_MIN_MS || gap > SPIN_VAR_T_MAX_MS + FRAME_MS) {
				gap_ok = 0;
				printf("  change after %u ms\n", (unsigned) gap);
			}
			last_change = t;
			changes++;
		}
		prev_rate = cmd.rate;
	}
	printf("  %d multiplier changes in 60 s\n", changes);
	CHECK(range_ok);
	CHECK(sign_ok);
	CHECK(gap_ok);
	/* 400..1200 ms holds -> between 50 and 150 changes in a minute */
	CHECK(changes >= 50 && changes <= 150);
}

static void test_random_value_mapping(void) {
	/* r = 0: lowest multiplier, shortest hold */
	spin_state_t s = { 0 };
	spin_inputs_t in = keyboard_in(SPIN_KEY_Q);
	const float base = fminf(SPIN_KB_FRAC * SPIN_RATE_MAX, SPIN_RATE_MAX) * SPIN_DIRECTION;
	in.rand_u32 = 0;
	CHECK_NEAR(frame(&s, &in, 1000).rate, base * SPIN_VAR_MIN, 1e-6);
	CHECK(s.var_next_ms == 1000 + SPIN_VAR_T_MIN_MS);

	/* r = all ones: highest multiplier, hold 400 + 65535 % 801 = 1054 ms */
	spin_state_t h = { 0 };
	in.rand_u32 = 0xFFFFFFFFu;
	CHECK_NEAR(frame(&h, &in, 1000).rate, base * SPIN_VAR_MAX, 1e-6);
	CHECK(h.var_next_ms == 1000 + 1054);

	/* held until then, whatever the random input says */
	in = keyboard_in(0);
	in.rand_u32 = 0;
	CHECK_NEAR(frame(&h, &in, 2053).rate, base * SPIN_VAR_MAX, 1e-6);
	CHECK_NEAR(frame(&h, &in, 2054).rate, base * SPIN_VAR_MIN, 1e-6);
}

static void test_dial_spin_is_variable_too(void) {
	spin_state_t s = { 0 };
	spin_inputs_t in = remote_in(0);
	frame(&s, &in, 0);
	in.side_dial = 660;
	in.rand_u32 = 0;
	CHECK_NEAR(frame(&s, &in, 0).rate,
			SPIN_RATE_MAX * SPIN_DIAL_INVERT * SPIN_DIRECTION * SPIN_VAR_MIN,
			1e-6);
}

static void test_var_off_and_restart(void) {
	/* var_off (set by C with SPIN_KB_MAP) -> plain rate */
	spin_state_t s = { 0 };
	s.var_off = 1;
	spin_inputs_t in = keyboard_in(SPIN_KEY_Q);
	in.rand_u32 = 0;
	CHECK_NEAR(frame(&s, &in, 0).rate,
			fminf(SPIN_KB_FRAC * SPIN_RATE_MAX, SPIN_RATE_MAX) * SPIN_DIRECTION, 1e-6);

	/* stopping clears the multiplier, so the next spin picks a new one at
	 * once instead of waiting out the old hold time */
	spin_state_t v = { 0 };
	in.rand_u32 = 0xFFFFFFFFu;
	frame(&v, &in, 0);
	CHECK(v.var_u > 0.0f);
	spin_inputs_t e = keyboard_in(SPIN_KEY_E);
	frame(&v, &e, 100);
	CHECK(v.var_u == 0.0f);
	in.rand_u32 = 0;
	CHECK_NEAR(frame(&v, &in, 200).rate,
			fminf(SPIN_KB_FRAC * SPIN_RATE_MAX, SPIN_RATE_MAX) * SPIN_DIRECTION * SPIN_VAR_MIN,
			1e-6);
}

static void test_tick_wraparound(void) {
	/* the hold time still works across the 32-bit ms counter wrapping */
	spin_state_t s = { 0 };
	spin_inputs_t in = keyboard_in(SPIN_KEY_Q);
	in.rand_u32 = 0;	// hold 400 ms
	uint32_t t0 = 0xFFFFFF00u;
	float r0 = frame(&s, &in, t0).rate;
	in.rand_u32 = 0xFFFFFFFFu;
	CHECK(frame(&s, &in, t0 + 399u).rate == r0);
	CHECK(frame(&s, &in, t0 + 400u).rate != r0);
}

int main(void) {
	test_multiplier_range_and_timing();
	test_random_value_mapping();
	test_dial_spin_is_variable_too();
	test_var_off_and_restart();
	test_tick_wraparound();
	return TEST_RESULT();
}
