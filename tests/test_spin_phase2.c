/*
 * test_spin_phase2.c - host tests for the Phase 2 maths in spin_logic.c:
 * low-pass, vertical gyro rate, feedforward sign, drift lead, spin ramp and
 * the spin_command() interlocks (docs/SPINSPIN_SPEC.md, Phase 2).
 */

#include "test.h"
#include <stddef.h>
#include "spin_logic.h"
#include "darknus_2026_spin.h"

#define TEST_PI 3.14159265f

static const spin_interlocks_t lock_ok = { 1, 1, 1 };

static spin_inputs_t remote_in(int16_t dial) {
	spin_inputs_t in = { 0 };
	in.side_dial = dial;
	in.left_switch = SPIN_LSW_STANDBY;
	in.right_switch = SPIN_RSW_ALL_ON;
	in.rate_max = SPIN_RATE_MAX;
	return in;
}

static spin_inputs_t keyboard_in(uint16_t keys) {
	spin_inputs_t in = { 0 };
	in.keys = keys;
	in.left_switch = SPIN_LSW_STANDBY;
	in.right_switch = SPIN_RSW_ALL_ON;
	in.keyboard_mode = 1;
	in.rate_max = SPIN_RATE_MAX;
	return in;
}

static spin_cmd_t dial_frame(spin_state_t *s, int16_t dial,
		const spin_interlocks_t *lock) {
	spin_inputs_t in = remote_in(dial);
	return spin_command(s, &in, lock, 0);
}

/* ---- lpf1_step ---- */

static void test_lpf_step_time_constant(void) {
	/* step input reaches 63% after tau (+/- 1 loop) at dt 0.002, tau 0.015 */
	const float dt = 0.002f, tau = 0.015f;
	float st = 0.0f, y = 0.0f;
	int n = 0;
	while (y < 0.6321206f && n < 1000) {
		y = lpf1_step(&st, 1.0f, dt, tau);
		n++;
	}
	CHECK_NEAR(n * dt, tau, dt);

	/* and settles on the input */
	for (int i = 0; i < 1000; i++) {
		y = lpf1_step(&st, 1.0f, dt, tau);
	}
	CHECK_NEAR(y, 1.0f, 1e-4);
}

static void test_lpf_passthrough(void) {
	/* tau <= 0 -> passthrough, and the state follows */
	float st = 0.0f;
	CHECK(lpf1_step(&st, 1.5f, 0.002f, 0.0f) == 1.5f);
	CHECK(st == 1.5f);
	CHECK(lpf1_step(&st, -2.0f, 0.002f, -1.0f) == -2.0f);
}

/* ---- gimbal_vertical_rate ---- */

static void test_vertical_rate(void) {
	/* pitch 0 -> gz */
	CHECK_NEAR(gimbal_vertical_rate(1.5f, 0.7f, 0.0f, 1), 1.5f, 1e-6);
	/* pitch 0.5 with gx 0 -> 0.8776 * gz */
	CHECK_NEAR(gimbal_vertical_rate(2.0f, 0.0f, 0.5f, 1), 0.87758f * 2.0f,
			1e-4);
	/* the x term: -YAW_FF_PROJ_X_SIGN * sin(pitch) * gx */
	CHECK_NEAR(gimbal_vertical_rate(0.0f, 1.0f, 0.5f, 1),
			-YAW_FF_PROJ_X_SIGN * 0.47943f, 1e-4);
	/* project 0 -> gz, whatever the pitch and gx */
	CHECK(gimbal_vertical_rate(1.25f, 3.0f, 0.5f, 0) == 1.25f);
}

/* ---- chassis-rate estimate and feedforward ---- */

static void test_omega_rel(void) {
	/* 60 rpm at the motor = one turn per second */
	CHECK_NEAR(spin_omega_rel(60.0f, 1.0f), 2.0f * TEST_PI * YAW_REL_SIGN,
			1e-5);
	/* a 2:1 belt halves it */
	CHECK_NEAR(spin_omega_rel(60.0f, 2.0f), TEST_PI * YAW_REL_SIGN, 1e-5);
	CHECK_NEAR(spin_omega_rel(-30.0f, 1.0f), -TEST_PI * YAW_REL_SIGN, 1e-5);
}

static void test_feedforward_sign(void) {
	/* Chassis turning CCW under a gimbal that holds still in the world:
	 * omega_g 0, theta falling, so omega_rel negative. */
	float omega_c = spin_chassis_rate(0.0f, -4.3f);
	CHECK_NEAR(omega_c, 4.3f, 1e-6);
	/* -> feedforward negative x gain: turn the gimbal CW relative to the
	 * chassis */
	CHECK_NEAR(spin_yaw_ff(omega_c, 750.0f), -750.0f * 4.3f, 1e-2);
	CHECK(spin_yaw_ff(omega_c, 750.0f) < 0.0f);
	/* gain 0 (the default) -> no feedforward */
	CHECK(spin_yaw_ff(omega_c, 0.0f) == 0.0f);
	/* gimbal turning with the chassis (nothing relative) -> omega_c = omega_g */
	CHECK_NEAR(spin_chassis_rate(1.0f, 0.0f), 1.0f, 1e-6);
}

/* ---- spin_lead_angle ---- */

static void test_lead_angle(void) {
	/* 3.0 + 2.0 * 0.1 = 3.2 -> wraps to 3.2 - 2 pi */
	CHECK_NEAR(spin_lead_angle(3.0f, 2.0f, 0.1f), 3.2f - 2.0f * TEST_PI, 1e-5);
	/* and the other way */
	CHECK_NEAR(spin_lead_angle(-3.0f, -2.0f, 0.1f), -3.2f + 2.0f * TEST_PI,
			1e-5);
	/* inside the range: plain theta + omega_rel * td */
	CHECK_NEAR(spin_lead_angle(0.5f, -4.3f, 0.04f), 0.5f - 0.172f, 1e-5);
	/* td = 0 returns theta exactly, including at the ends of the range */
	CHECK(spin_lead_angle(1.0f, 4.0f, 0.0f) == 1.0f);
	CHECK(spin_lead_angle(TEST_PI, 4.0f, 0.0f) == TEST_PI);
	CHECK(spin_lead_angle(-TEST_PI, 4.0f, 0.0f) == -TEST_PI);
}

/* ---- spin_ramp ---- */

static void test_ramp_brake(void) {
	/* 0.55 -> 0 with brake 2.4 at dt 0.005: 0.538 after one step, 0 in about
	 * 46 steps, never past 0 and never up again */
	float v = spin_ramp(0.0f, 0.55f, 1.2f, 2.4f, 0.005f);
	CHECK_NEAR(v, 0.538f, 1e-5);
	int steps = 1, bad = 0;
	while (v != 0.0f && steps < 1000) {
		float prev = v;
		v = spin_ramp(0.0f, v, 1.2f, 2.4f, 0.005f);
		steps++;
		if (v < 0.0f || v > prev) {
			bad = 1;
		}
	}
	printf("  brake 0.55 -> 0: %d steps\n", steps);
	CHECK(steps >= 45 && steps <= 47);
	CHECK(!bad);
	/* holds at the target */
	CHECK(spin_ramp(0.0f, 0.0f, 1.2f, 2.4f, 0.005f) == 0.0f);
}

static void test_ramp_up(void) {
	/* 0 -> 0.2 at 1.2: about 34 steps, never past 0.2 */
	float v = 0.0f;
	int steps = 0, bad = 0;
	while (v != 0.2f && steps < 1000) {
		float prev = v;
		v = spin_ramp(0.2f, v, 1.2f, 2.4f, 0.005f);
		steps++;
		if (v > 0.2f || v < prev) {
			bad = 1;
		}
	}
	printf("  up 0 -> 0.2: %d steps\n", steps);
	CHECK(steps >= 33 && steps <= 35);
	CHECK(!bad);

	/* same the other way, for a negative target */
	CHECK_NEAR(spin_ramp(-0.2f, 0.0f, 1.2f, 2.4f, 0.005f), -0.006f, 1e-6);
}

static void test_ramp_reversal(void) {
	/* 0.3 -> -0.3: brakes at 2.4 down to exactly 0, then speeds up the other
	 * way at 1.2 */
	float v = 0.3f;
	int steps = 0;
	while (v > 0.0f && steps < 1000) {
		float prev = v;
		v = spin_ramp(-0.3f, v, 1.2f, 2.4f, 0.005f);
		steps++;
		CHECK(prev - v <= 0.012f + 1e-6f);
	}
	CHECK(v == 0.0f);
	CHECK(steps >= 24 && steps <= 26);
	v = spin_ramp(-0.3f, v, 1.2f, 2.4f, 0.005f);
	CHECK_NEAR(v, -0.006f, 1e-6);

	/* small step that would cross zero stops at zero */
	CHECK(spin_ramp(-0.3f, 0.005f, 1.2f, 2.4f, 0.005f) == 0.0f);
	CHECK(spin_ramp(0.3f, -0.005f, 1.2f, 2.4f, 0.005f) == 0.0f);
}

static void test_ramp_partial_slowdown(void) {
	/* slowing from 0.55 to 0.2 (same sign) uses the brake rate and stops at
	 * the target */
	CHECK_NEAR(spin_ramp(0.2f, 0.55f, 1.2f, 2.4f, 0.005f), 0.538f, 1e-5);
	CHECK(spin_ramp(0.2f, 0.205f, 1.2f, 2.4f, 0.005f) == 0.2f);
}

/* ---- spin_command interlocks ---- */

static void test_interlocks_block(void) {
	const spin_interlocks_t missing[3] = { { 0, 1, 1 }, { 1, 0, 1 },
			{ 1, 1, 0 } };
	const uint8_t bit[3] = { SPIN_LOCK_GIMBAL_OFF, SPIN_LOCK_NOT_IMU,
			SPIN_LOCK_YAW_OFFLINE };
	for (int i = 0; i < 3; i++) {
		/* dial: armed and asking for full spin */
		spin_state_t s = { 0 };
		dial_frame(&s, 0, &lock_ok);
		spin_cmd_t cmd = dial_frame(&s, 660, &missing[i]);
		CHECK(cmd.active == 0);
		CHECK(cmd.rate == 0.0f);
		CHECK(cmd.lock_bits == bit[i]);

		/* keyboard: Q pressed */
		spin_state_t k = { 0 };
		spin_inputs_t q = keyboard_in(SPIN_KEY_Q);
		cmd = spin_command(&k, &q, &missing[i], 0);
		CHECK(cmd.active == 0);
		CHECK(cmd.lock_bits == bit[i]);
	}

	/* all present -> no bits, spin allowed */
	spin_state_t s = { 0 };
	dial_frame(&s, 0, &lock_ok);
	spin_cmd_t cmd = dial_frame(&s, 660, &lock_ok);
	CHECK(cmd.active == 1);
	CHECK(cmd.lock_bits == 0);

	/* several missing at once -> several bits; NULL -> all of them */
	const spin_interlocks_t none = { 0, 0, 0 };
	const uint8_t all = SPIN_LOCK_GIMBAL_OFF | SPIN_LOCK_NOT_IMU
			| SPIN_LOCK_YAW_OFFLINE;
	CHECK(dial_frame(&s, 660, &none).lock_bits == all);
	spin_state_t n = { 0 };
	cmd = dial_frame(&n, 660, NULL);
	CHECK(cmd.active == 0);
	CHECK(cmd.lock_bits == all);
}

static void test_interlock_trip_needs_new_request(void) {
	const spin_interlocks_t yaw_off = { 1, 1, 0 };

	/* Dial spinning, yaw motor drops out: spin exits. When it comes back
	 * with the dial still turned, spin waits for the dial to re-centre. */
	spin_state_t s = { 0 };
	dial_frame(&s, 0, &lock_ok);
	CHECK(dial_frame(&s, 500, &lock_ok).active == 1);
	spin_cmd_t cmd = dial_frame(&s, 500, &yaw_off);
	CHECK(cmd.active == 0);
	CHECK(cmd.exited == 1);
	CHECK(dial_frame(&s, 500, &lock_ok).active == 0);
	CHECK(dial_frame(&s, 0, &lock_ok).active == 0);
	CHECK(dial_frame(&s, 500, &lock_ok).active == 1);

	/* Q latched, yaw motor drops out: the latch is dropped, so spin does not
	 * restart until Q is pressed again. */
	spin_state_t k = { 0 };
	spin_inputs_t q = keyboard_in(SPIN_KEY_Q);
	spin_inputs_t none = keyboard_in(0);
	CHECK(spin_command(&k, &q, &lock_ok, 0).active == 1);
	cmd = spin_command(&k, &none, &yaw_off, 0);
	CHECK(cmd.active == 0);
	CHECK(cmd.exited == 1);
	CHECK(spin_command(&k, &none, &lock_ok, 0).active == 0);
	CHECK(spin_command(&k, &q, &lock_ok, 0).active == 1);
}

int main(void) {
	test_lpf_step_time_constant();
	test_lpf_passthrough();
	test_vertical_rate();
	test_omega_rel();
	test_feedforward_sign();
	test_lead_angle();
	test_ramp_brake();
	test_ramp_up();
	test_ramp_reversal();
	test_ramp_partial_slowdown();
	test_interlocks_block();
	test_interlock_trip_needs_new_request();
	return TEST_RESULT();
}
