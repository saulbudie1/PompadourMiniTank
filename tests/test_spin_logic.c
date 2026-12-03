/*
 * test_spin_logic.c - host tests for darkstd/Core/utils/Src/spin_logic.c
 *
 * Built with the default config (SPIN_DIAL_INVERT 1, SPIN_DIRECTION 1).
 * test_spin_invert.c covers SPIN_DIAL_INVERT -1.
 */

#include "test.h"
#include <math.h>
#include <stddef.h>
#include "spin_logic.h"
#include "darknus_2026_spin.h"

#define CAP SPIN_RATE_MAX
#define DIAL_SIGN (SPIN_DIAL_INVERT * SPIN_DIRECTION)

/* All interlocks met (gimbal on, IMU mode, yaw motor online). */
static const spin_interlocks_t lock_ok = { 1, 1, 1 };

/* Remote mode, chassis on, left switch in STANDBY, cap at its boot value. */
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

/* One frame of dial input on an already-armed state. */
static spin_cmd_t dial_frame(spin_state_t *s, int16_t dial) {
	spin_inputs_t in = remote_in(dial);
	return spin_command(s, &in, &lock_ok, 0);
}

/* Fresh state with the dial already seen at centre. */
static spin_state_t armed_state(void) {
	spin_state_t s = { 0 };
	dial_frame(&s, 0);
	return s;
}

static void test_idle_is_inactive(void) {
	/* Dial at rest, no keys, switches in the template's "all on" position:
	 * spin must not take the chassis. */
	spin_state_t s = { 0 };
	spin_inputs_t in = { 0 };
	spin_interlocks_t lock = { 1, 1, 1 };
	in.left_switch = SPIN_LSW_STANDBY;
	in.right_switch = SPIN_RSW_ALL_ON;
	in.rate_max = SPIN_RATE_MAX;
	spin_cmd_t cmd = spin_command(&s, &in, &lock, 0);
	CHECK(cmd.active == 0);
	CHECK(cmd.rate == 0.0f);
	CHECK(cmd.entered == 0);
	CHECK(cmd.exited == 0);
}

static void test_lpf_passthrough(void) {
	/* tau <= 0 -> passthrough */
	float st = 0.0f;
	CHECK(lpf1_step(&st, 1.5f, 0.002f, 0.0f) == 1.5f);
	CHECK(lpf1_step(&st, -2.0f, 0.002f, -1.0f) == -2.0f);
}

static void test_vertical_rate_unprojected(void) {
	/* project 0 -> gz, whatever the pitch */
	CHECK(gimbal_vertical_rate(1.25f, 3.0f, 0.5f, 0) == 1.25f);
}

static void test_lead_zero_td(void) {
	/* td = 0 leaves theta unchanged */
	CHECK_NEAR(spin_lead_angle(1.0f, 4.0f, 0.0f), 1.0f, 1e-6);
}

static void test_dial_deadband(void) {
	const int16_t inside[] = { 0, 99, -99, 149, -149, 150, -150 };
	for (unsigned i = 0; i < sizeof inside / sizeof inside[0]; i++) {
		spin_state_t s = armed_state();
		spin_cmd_t cmd = dial_frame(&s, inside[i]);
		CHECK(cmd.active == 0);
		CHECK(cmd.rate == 0.0f);
	}
	/* Just outside: spinning, but no jump at the deadband edge. */
	spin_state_t s = armed_state();
	spin_cmd_t cmd = dial_frame(&s, 151);
	CHECK(cmd.active == 1);
	CHECK(cmd.rate > 0.0f && cmd.rate < 0.01f * CAP);
	cmd = dial_frame(&s, -151);
	CHECK(cmd.active == 1);
	CHECK(cmd.rate < 0.0f && cmd.rate > -0.01f * CAP);
}

static void test_dial_full_scale(void) {
	spin_state_t s = armed_state();
	CHECK_NEAR(dial_frame(&s, 660).rate, CAP, 1e-6);
	CHECK_NEAR(dial_frame(&s, -660).rate, -CAP, 1e-6);
	/* Out-of-range readings don't exceed the cap. */
	CHECK_NEAR(dial_frame(&s, 700).rate, CAP, 1e-6);
	CHECK_NEAR(dial_frame(&s, -700).rate, -CAP, 1e-6);
}

static void test_dial_monotonic(void) {
	spin_state_t s = armed_state();
	float prev = dial_frame(&s, -660).rate;
	int ok = 1;
	for (int d = -659; d <= 660; d++) {
		float rate = dial_frame(&s, (int16_t) d).rate;
		if (rate < prev) {
			ok = 0;
		}
		prev = rate;
	}
	CHECK(ok);
}

static void test_dial_map_direct(void) {
	CHECK(spin_dial_map(0, 150, 0.2f) == 0.0f);
	CHECK(spin_dial_map(150, 150, 0.2f) == 0.0f);
	CHECK_NEAR(spin_dial_map(405, 150, 0.2f), 0.1f, 1e-6);
	CHECK_NEAR(spin_dial_map(-405, 150, 0.2f), -0.1f, 1e-6);
	/* A deadband covering the whole dial never spins. */
	CHECK(spin_dial_map(660, 660, 0.2f) == 0.0f);
}

static void test_arming_latch(void) {
	/* Chassis enabled with the dial already at 400: ignored. */
	spin_state_t s = { 0 };
	CHECK(dial_frame(&s, 400).active == 0);
	CHECK(dial_frame(&s, 400).active == 0);
	/* One frame at centre arms it... */
	CHECK(dial_frame(&s, 0).active == 0);
	/* ...and the next 400 spins. */
	CHECK(dial_frame(&s, 400).active == 1);
}

static void test_arming_resets_when_chassis_off(void) {
	spin_state_t s = armed_state();
	CHECK(dial_frame(&s, 400).active == 1);
	spin_inputs_t off = remote_in(400);
	off.right_switch = 3;	// ge_RSW_GIMBAL: chassis off
	CHECK(spin_command(&s, &off, &lock_ok, 0).active == 0);
	/* Back on with the dial still turned: must re-centre first. */
	CHECK(dial_frame(&s, 400).active == 0);
	CHECK(dial_frame(&s, 0).active == 0);
	CHECK(dial_frame(&s, 400).active == 1);
}

static void test_left_switch_not_standby(void) {
	const int8_t others[] = { 1, 3 };	// ge_LSW_UNSAFE, ge_LSW_CONFIG
	for (unsigned i = 0; i < sizeof others / sizeof others[0]; i++) {
		spin_state_t s = armed_state();
		const int16_t dials[] = { 0, 400, -660, 660 };
		for (unsigned j = 0; j < sizeof dials / sizeof dials[0]; j++) {
			spin_inputs_t in = remote_in(dials[j]);
			in.left_switch = others[i];
			spin_cmd_t cmd = spin_command(&s, &in, &lock_ok, 0);
			CHECK(cmd.active == 0);
			CHECK(cmd.rate == 0.0f);
		}
		/* Back in STANDBY with the dial turned: needs a centre frame. */
		CHECK(dial_frame(&s, 660).active == 0);
		CHECK(dial_frame(&s, 0).active == 0);
		CHECK(dial_frame(&s, 660).active == 1);
	}
}

static void test_keyboard_latch(void) {
	spin_state_t s = { 0 };
	spin_inputs_t none = keyboard_in(0);
	spin_inputs_t q = keyboard_in(SPIN_KEY_Q);
	spin_inputs_t e = keyboard_in(SPIN_KEY_E);

	CHECK(spin_command(&s, &none, &lock_ok, 0).active == 0);
	spin_cmd_t cmd = spin_command(&s, &q, &lock_ok, 0);
	CHECK(cmd.active == 1);
	CHECK_NEAR(cmd.rate, SPIN_KB_FRAC * SPIN_RATE_MAX * SPIN_DIRECTION, 1e-6);
	/* Q released: stays on. */
	for (int i = 0; i < 10; i++) {
		CHECK(spin_command(&s, &none, &lock_ok, 0).active == 1);
	}
	CHECK(spin_command(&s, &e, &lock_ok, 0).active == 0);
	CHECK(spin_command(&s, &none, &lock_ok, 0).active == 0);

	/* The dial does nothing in keyboard mode. */
	spin_inputs_t dial = keyboard_in(0);
	dial.side_dial = 660;
	CHECK(spin_command(&s, &dial, &lock_ok, 0).active == 0);
	CHECK(spin_command(&s, &dial, &lock_ok, 0).active == 0);
}

static void test_keyboard_latch_resets_when_chassis_off(void) {
	spin_state_t s = { 0 };
	spin_inputs_t q = keyboard_in(SPIN_KEY_Q);
	spin_inputs_t none = keyboard_in(0);
	spin_inputs_t off = keyboard_in(0);
	off.right_switch = 1;	// ge_RSW_SHUTDOWN
	CHECK(spin_command(&s, &q, &lock_ok, 0).active == 1);
	CHECK(spin_command(&s, &off, &lock_ok, 0).active == 0);
	CHECK(spin_command(&s, &none, &lock_ok, 0).active == 0);
}

static void test_edges(void) {
	spin_state_t s = armed_state();
	int entered = 0, exited = 0;
	/* Off -> on -> on -> off -> off -> on -> off, sign change mid-spin. */
	const int16_t dials[] = { 0, 400, 500, -500, 0, 0, 660, 660, 0 };
	for (unsigned i = 0; i < sizeof dials / sizeof dials[0]; i++) {
		spin_cmd_t cmd = dial_frame(&s, dials[i]);
		CHECK(!(cmd.entered && cmd.exited));
		CHECK(!cmd.entered || cmd.active);
		CHECK(!cmd.exited || !cmd.active);
		entered += cmd.entered;
		exited += cmd.exited;
	}
	CHECK(entered == 2);
	CHECK(exited == 2);

	/* Turning the chassis off mid-spin is an exit too. */
	spin_state_t k = { 0 };
	spin_inputs_t q = keyboard_in(SPIN_KEY_Q);
	spin_inputs_t off = keyboard_in(0);
	off.right_switch = 1;
	CHECK(spin_command(&k, &q, &lock_ok, 0).entered == 1);
	CHECK(spin_command(&k, &q, &lock_ok, 0).entered == 0);
	CHECK(spin_command(&k, &off, &lock_ok, 0).exited == 1);
	CHECK(spin_command(&k, &off, &lock_ok, 0).exited == 0);
}

/* ---- Live cap: rate_max (g_spin_rate_max in the firmware) ---- */

/* Rate for one dial reading at a given rate_max, from an armed state. */
static float dial_rate_at(float rate_max, int16_t dial) {
	spin_state_t s = armed_state();
	spin_inputs_t in = remote_in(dial);
	in.rate_max = rate_max;
	return spin_command(&s, &in, &lock_ok, 0).rate;
}

/* First Q frame at a given rate_max, from a fresh state. */
static spin_cmd_t q_at(float rate_max) {
	spin_state_t s = { 0 };
	spin_inputs_t in = keyboard_in(SPIN_KEY_Q);
	in.rate_max = rate_max;
	return spin_command(&s, &in, &lock_ok, 0);
}

static void test_rate_cap_function(void) {
	CHECK(spin_rate_cap(SPIN_RATE_MAX) == SPIN_RATE_MAX);
	CHECK(spin_rate_cap(0.5f) == 0.5f);
	CHECK(spin_rate_cap(SPIN_RATE_HARD_MAX) == SPIN_RATE_HARD_MAX);
	CHECK(spin_rate_cap(0.0f) == 0.0f);
	CHECK(spin_rate_cap(-0.0f) == 0.0f);
	CHECK(spin_rate_cap(-0.3f) == 0.0f);
	CHECK(spin_rate_cap(NAN) == 0.0f);
	CHECK(spin_rate_cap(-INFINITY) == 0.0f);
	CHECK(spin_rate_cap(5.0f) == SPIN_RATE_HARD_MAX);
	CHECK(spin_rate_cap(INFINITY) == SPIN_RATE_HARD_MAX);
}

static void test_rate_max_sets_dial_and_q_rates(void) {
	const float caps[] = { 0.1f, 0.35f, 1.0f, 2.0f };
	for (unsigned i = 0; i < sizeof caps / sizeof caps[0]; i++) {
		const float c = caps[i];
		CHECK_NEAR(dial_rate_at(c, 660), c * DIAL_SIGN, 1e-6);
		CHECK_NEAR(dial_rate_at(c, -660), -c * DIAL_SIGN, 1e-6);
		CHECK_NEAR(dial_rate_at(c, 405), 0.5f * c * DIAL_SIGN, 1e-6);
		spin_cmd_t q = q_at(c);
		CHECK(q.active == 1);
		CHECK_NEAR(q.rate, fminf(SPIN_KB_FRAC * c, c) * SPIN_DIRECTION, 1e-6);
	}

	/* Changed while spinning: the next frame uses the new cap, and it is
	 * the same spin (no edge). */
	spin_state_t s = armed_state();
	spin_inputs_t in = remote_in(660);
	CHECK_NEAR(spin_command(&s, &in, &lock_ok, 0).rate, CAP * DIAL_SIGN, 1e-6);
	in.rate_max = 0.5f;
	spin_cmd_t cmd = spin_command(&s, &in, &lock_ok, 0);
	CHECK_NEAR(cmd.rate, 0.5f * DIAL_SIGN, 1e-6);
	CHECK(cmd.active == 1 && cmd.entered == 0);

	spin_state_t k = { 0 };
	spin_inputs_t q = keyboard_in(SPIN_KEY_Q);
	spin_command(&k, &q, &lock_ok, 0);
	spin_inputs_t none = keyboard_in(0);	// Q latched, released
	none.rate_max = 0.5f;
	cmd = spin_command(&k, &none, &lock_ok, 0);
	CHECK(cmd.active == 1 && cmd.entered == 0);
	CHECK_NEAR(cmd.rate, fminf(SPIN_KB_FRAC * 0.5f, 0.5f) * SPIN_DIRECTION, 1e-6);
}

static void test_bad_rate_max_no_spin(void) {
	/* No fallback to SPIN_RATE_MAX: 0, negative or NaN means no spin. */
	const float bad[] = { 0.0f, -0.2f, NAN, -INFINITY };
	for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		spin_state_t s = armed_state();
		spin_inputs_t in = remote_in(660);
		in.rate_max = bad[i];
		spin_cmd_t cmd = spin_command(&s, &in, &lock_ok, 0);
		CHECK(cmd.active == 0);
		CHECK(cmd.rate == 0.0f);
		/* Q still latches (spin owns yaw) but the rate is 0. */
		CHECK(q_at(bad[i]).rate == 0.0f);
	}
}

static void test_rate_max_above_hard_max(void) {
	CHECK_NEAR(dial_rate_at(5.0f, 660), SPIN_RATE_HARD_MAX * DIAL_SIGN, 1e-6);
	CHECK_NEAR(dial_rate_at(5.0f, -660), -SPIN_RATE_HARD_MAX * DIAL_SIGN, 1e-6);
	CHECK_NEAR(dial_rate_at(INFINITY, 660), SPIN_RATE_HARD_MAX * DIAL_SIGN,
			1e-6);
	CHECK_NEAR(q_at(5.0f).rate, fminf(SPIN_KB_FRAC * SPIN_RATE_HARD_MAX,
			SPIN_RATE_HARD_MAX) * SPIN_DIRECTION, 1e-6);
}

static void test_zero_cap_does_not_arm(void) {
	/* Chassis enabled with the dial turned while the cap is 0: raising the
	 * cap must not start a spin until the dial has been centred. */
	spin_state_t s = { 0 };
	spin_inputs_t in = remote_in(660);
	in.rate_max = 0.0f;
	CHECK(spin_command(&s, &in, &lock_ok, 0).active == 0);
	CHECK(s.armed == 0);
	in.rate_max = SPIN_RATE_MAX;
	CHECK(spin_command(&s, &in, &lock_ok, 0).active == 0);
	in.side_dial = 0;
	CHECK(spin_command(&s, &in, &lock_ok, 0).active == 0);
	in.side_dial = 660;
	CHECK(spin_command(&s, &in, &lock_ok, 0).active == 1);
}

static void test_default_rate_max_matches_old(void) {
	/* Before the live cap, the dial used the constant SPIN_RATE_MAX, the
	 * latch armed when that rate was 0, and Q spun at SPIN_KB_RATE, which
	 * defaulted to SPIN_RATE_MAX. At the boot value every result must be
	 * the same float, bit for bit. */
	CHECK(SPIN_RATE_MAX == 0.20f);
	CHECK(SPIN_KB_FRAC == 1.0f);
	CHECK(spin_rate_cap(SPIN_RATE_MAX) == 0.20f);

	int rates_same = 1, arming_same = 1;
	spin_state_t s = armed_state();
	for (int d = -700; d <= 700; d++) {
		const int16_t dial = (int16_t) d;
		const float old_rate = spin_dial_map(dial, SPIN_DIAL_DEADBAND,
				SPIN_RATE_MAX) * SPIN_DIAL_INVERT * SPIN_DIRECTION;
		spin_inputs_t in = remote_in(dial);
		spin_cmd_t cmd = spin_command(&s, &in, &lock_ok, 0);
		if (cmd.rate != old_rate || cmd.active != (old_rate != 0.0f)) {
			rates_same = 0;
		}

		spin_state_t f = { 0 };
		spin_command(&f, &in, &lock_ok, 0);
		const uint8_t old_armed = spin_dial_map(dial, SPIN_DIAL_DEADBAND,
				SPIN_RATE_MAX) == 0.0f;
		if (f.armed != old_armed) {
			arming_same = 0;
		}
	}
	CHECK(rates_same);
	CHECK(arming_same);
	CHECK(q_at(SPIN_RATE_MAX).rate == SPIN_RATE_MAX * SPIN_DIRECTION);
}

int main(void) {
	test_idle_is_inactive();
	test_lpf_passthrough();
	test_vertical_rate_unprojected();
	test_lead_zero_td();
	test_dial_deadband();
	test_dial_full_scale();
	test_dial_monotonic();
	test_dial_map_direct();
	test_arming_latch();
	test_arming_resets_when_chassis_off();
	test_left_switch_not_standby();
	test_keyboard_latch();
	test_keyboard_latch_resets_when_chassis_off();
	test_edges();
	test_rate_cap_function();
	test_rate_max_sets_dial_and_q_rates();
	test_bad_rate_max_no_spin();
	test_rate_max_above_hard_max();
	test_zero_cap_does_not_arm();
	test_default_rate_max_matches_old();
	return TEST_RESULT();
}
