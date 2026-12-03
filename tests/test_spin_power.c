/*
 * test_spin_power.c - SPIN_POWER_AWARE (spec Phase 3 item 6).
 * Built with -DSPIN_POWER_AWARE and the default SPIN_PWR_* values
 * (floor 0.3 at <= 20 J, full at >= 45 J, stale after 500 ms).
 */

#include "test.h"
#include "spin_test_util.h"

#ifndef SPIN_POWER_AWARE
#error "build this test with -DSPIN_POWER_AWARE"
#endif

static void test_power_scale(void) {
	CHECK_NEAR(spin_power_scale(0.0f, 20.0f, 45.0f, 0.3f), 0.3f, 1e-6);
	CHECK_NEAR(spin_power_scale(20.0f, 20.0f, 45.0f, 0.3f), 0.3f, 1e-6);
	CHECK_NEAR(spin_power_scale(32.5f, 20.0f, 45.0f, 0.3f), 0.65f, 1e-6);
	CHECK_NEAR(spin_power_scale(45.0f, 20.0f, 45.0f, 0.3f), 1.0f, 1e-6);
	CHECK_NEAR(spin_power_scale(60.0f, 20.0f, 45.0f, 0.3f), 1.0f, 1e-6);
	CHECK_NEAR(spin_power_scale(250.0f, 20.0f, 45.0f, 0.3f), 1.0f, 1e-6);

	/* monotonic over 0..60 J */
	int ok = 1;
	float prev = spin_power_scale(0.0f, 20.0f, 45.0f, 0.3f);
	for (int j = 1; j <= 60; j++) {
		float v = spin_power_scale((float) j, 20.0f, 45.0f, 0.3f);
		if (v < prev) {
			ok = 0;
		}
		prev = v;
	}
	CHECK(ok);

	/* bad config (full <= min) is a step, not a divide by zero */
	CHECK(spin_power_scale(10.0f, 30.0f, 30.0f, 0.3f) == 0.3f);
	CHECK(spin_power_scale(30.0f, 30.0f, 30.0f, 0.3f) == 1.0f);
}

/* Q-spin frame at time t with a buffer reading and frame counter. */
static spin_cmd_t kb_frame(spin_state_t *s, float buffer, uint32_t txno,
		uint32_t t) {
	spin_inputs_t in = keyboard_in(SPIN_KEY_Q);
	in.buffer_energy = buffer;
	in.power_txno = txno;
	return frame(s, &in, t);
}

static void test_cap_follows_buffer(void) {
	const float base = fminf(SPIN_KB_FRAC * SPIN_RATE_MAX, SPIN_RATE_MAX) * SPIN_DIRECTION;
	spin_state_t s = { 0 };
	kb_frame(&s, 60.0f, 0, 0);	// first call after a reset only seeds txno
	CHECK_NEAR(kb_frame(&s, 60.0f, 1, 0).rate, base, 1e-6);
	CHECK_NEAR(kb_frame(&s, 32.5f, 2, 100).rate, SPIN_RATE_MAX * 0.65f
			* SPIN_DIRECTION, 1e-6);
	CHECK_NEAR(kb_frame(&s, 10.0f, 3, 200).rate, SPIN_RATE_MAX * 0.3f
			* SPIN_DIRECTION, 1e-6);
	/* back up -> full again */
	CHECK_NEAR(kb_frame(&s, 50.0f, 4, 300).rate, base, 1e-6);
}

static void test_cap_follows_live_rate_max(void) {
	/* the buffer scale multiplies rate_max, not SPIN_RATE_MAX */
	const float cap = 0.5f;
	spin_state_t s = { 0 };
	spin_inputs_t in = keyboard_in(SPIN_KEY_Q);
	in.rate_max = cap;
	in.buffer_energy = 60.0f;
	frame(&s, &in, 0);			// first call after a reset only seeds txno
	in.power_txno = 1;
	CHECK_NEAR(frame(&s, &in, 0).rate,
			fminf(SPIN_KB_FRAC * cap, cap) * SPIN_DIRECTION, 1e-6);
	in.power_txno = 2;
	in.buffer_energy = 32.5f;	// 0.65 x cap
	CHECK_NEAR(frame(&s, &in, 100).rate, cap * 0.65f * SPIN_DIRECTION, 1e-6);
	in.power_txno = 3;
	in.buffer_energy = 10.0f;	// floor x cap
	CHECK_NEAR(frame(&s, &in, 200).rate, cap * SPIN_PWR_FLOOR * SPIN_DIRECTION,
			1e-6);
}

static void test_cap_not_scale(void) {
	/* it is a cap: a slow dial spin under the lowered cap is left alone */
	spin_state_t s = { 0 };
	spin_inputs_t in = remote_in(0);
	frame(&s, &in, 0);			// first call after a reset only seeds txno
	in.power_txno = 1;
	in.buffer_energy = 32.5f;	// cap 0.65 x 0.2 = 0.13
	frame(&s, &in, 0);
	in.side_dial = 405;			// (405 - 150) / 510 x 0.2 = 0.1
	CHECK_NEAR(frame(&s, &in, 10).rate,
			0.1f * SPIN_DIAL_INVERT * SPIN_DIRECTION, 1e-5);
	in.side_dial = 660;			// 0.2 -> capped at 0.13
	CHECK_NEAR(frame(&s, &in, 20).rate,
			0.13f * SPIN_DIAL_INVERT * SPIN_DIRECTION, 1e-5);
}

static void test_stale_uses_floor(void) {
	const float floor_rate = SPIN_RATE_MAX * SPIN_PWR_FLOOR * SPIN_DIRECTION;
	const float base = fminf(SPIN_KB_FRAC * SPIN_RATE_MAX, SPIN_RATE_MAX) * SPIN_DIRECTION;

	/* never a frame (counter stuck at 0) -> floor, even with a full buffer */
	spin_state_t s = { 0 };
	CHECK_NEAR(kb_frame(&s, 60.0f, 0, 0).rate, floor_rate, 1e-6);
	CHECK_NEAR(kb_frame(&s, 60.0f, 0, 5000).rate, floor_rate, 1e-6);

	/* frame at t = 1000, then nothing: fresh up to 500 ms, floor after */
	spin_state_t f = { 0 };
	kb_frame(&f, 60.0f, 6, 900);	// first call after a reset only seeds txno
	CHECK_NEAR(kb_frame(&f, 60.0f, 7, 1000).rate, base, 1e-6);
	CHECK_NEAR(kb_frame(&f, 60.0f, 7, 1500).rate, base, 1e-6);
	CHECK_NEAR(kb_frame(&f, 60.0f, 7, 1501).rate, floor_rate, 1e-6);
	/* next frame -> fresh again */
	CHECK_NEAR(kb_frame(&f, 60.0f, 8, 1600).rate, base, 1e-6);
}

/* After control_reset() (zeroed state) the first power_txno is only a
 * baseline: a frozen count must not unlock the full cap. */
static void test_reset_frozen_txno(void) {
	const float floor_rate = SPIN_RATE_MAX * SPIN_PWR_FLOOR * SPIN_DIRECTION;

	/* link dead, counter frozen at 37 with a full buffer: floor for 1 s */
	spin_state_t s = { 0 };
	int all_floor = 1;
	for (uint32_t t = 0; t <= 1000; t += 10) {
		if (fabsf(kb_frame(&s, 60.0f, 37, t).rate - floor_rate) > 1e-6f) {
			all_floor = 0;
		}
	}
	CHECK(all_floor);

	/* live frames, then the link stops at txno 42 and the robot is reset:
	 * floor straight away (the old code gave the full cap until t = 1110) */
	const float base = fminf(SPIN_KB_FRAC * SPIN_RATE_MAX, SPIN_RATE_MAX) * SPIN_DIRECTION;
	spin_state_t r = { 0 };
	kb_frame(&r, 60.0f, 40, 400);
	CHECK_NEAR(kb_frame(&r, 60.0f, 41, 500).rate, base, 1e-6);
	CHECK_NEAR(kb_frame(&r, 60.0f, 42, 600).rate, base, 1e-6);
	r = (spin_state_t) { 0 };
	CHECK_NEAR(kb_frame(&r, 60.0f, 42, 610).rate, floor_rate, 1e-6);
	CHECK_NEAR(kb_frame(&r, 60.0f, 42, 700).rate, floor_rate, 1e-6);
	CHECK_NEAR(kb_frame(&r, 60.0f, 42, 1100).rate, floor_rate, 1e-6);
}

static void test_reset_live_txno(void) {
	const float floor_rate = SPIN_RATE_MAX * SPIN_PWR_FLOOR * SPIN_DIRECTION;
	const float base = fminf(SPIN_KB_FRAC * SPIN_RATE_MAX, SPIN_RATE_MAX) * SPIN_DIRECTION;

	/* reset, then the counter goes up every 100 ms (10 Hz) with a full
	 * buffer: floor until the first increment, full cap from it on */
	spin_state_t s = { 0 };
	int floor_before = 1, full_after = 1;
	for (uint32_t t = 0; t <= 1000; t += 10) {
		float rate = kb_frame(&s, 60.0f, 37 + t / 100, t).rate;
		if (t < 100 && fabsf(rate - floor_rate) > 1e-6f) {
			floor_before = 0;
		}
		if (t >= 100 && fabsf(rate - base) > 1e-6f) {
			full_after = 0;
		}
	}
	CHECK(floor_before);
	CHECK(full_after);
}

static void test_boot_txno_zero(void) {
	const float floor_rate = SPIN_RATE_MAX * SPIN_PWR_FLOOR * SPIN_DIRECTION;
	const float base = fminf(SPIN_KB_FRAC * SPIN_RATE_MAX, SPIN_RATE_MAX) * SPIN_DIRECTION;

	/* no frame yet since boot (txno 0), then the first real frame */
	spin_state_t s = { 0 };
	CHECK_NEAR(kb_frame(&s, 60.0f, 0, 0).rate, floor_rate, 1e-6);
	CHECK_NEAR(kb_frame(&s, 60.0f, 0, 150).rate, floor_rate, 1e-6);
	CHECK_NEAR(kb_frame(&s, 60.0f, 1, 160).rate, base, 1e-6);
	CHECK_NEAR(kb_frame(&s, 60.0f, 1, 660).rate, base, 1e-6);
	CHECK_NEAR(kb_frame(&s, 60.0f, 1, 661).rate, floor_rate, 1e-6);
}

int main(void) {
	test_power_scale();
	test_cap_follows_buffer();
	test_cap_follows_live_rate_max();
	test_cap_not_scale();
	test_stale_uses_floor();
	test_reset_frozen_txno();
	test_reset_live_txno();
	test_boot_txno_zero();
	return TEST_RESULT();
}
