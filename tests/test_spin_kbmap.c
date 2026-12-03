/*
 * test_spin_kbmap.c - SPIN_KB_MAP (spec Phase 3 item 2).
 *
 * Built with -DSPIN_KB_MAP -DSPIN_KB_FRAC=0.5f, so the plain Q rate
 * (SPIN_KB_FRAC x cap = 0.1) is different from the Shift rate (the cap,
 * SPIN_RATE_MAX = 0.2).
 */

#include "test.h"
#include "spin_test_util.h"

#ifndef SPIN_KB_MAP
#error "build this test with -DSPIN_KB_MAP"
#endif

static void test_shift_ctrl_rates(void) {
	spin_state_t s = { 0 };
	spin_inputs_t in = keyboard_in(SPIN_KEY_Q);
	CHECK_NEAR(frame(&s, &in, 0).rate, 0.1f * SPIN_DIRECTION, 1e-6);

	/* Shift held while spinning -> full SPIN_RATE_MAX */
	in = keyboard_in(SPIN_KEY_SHIFT);
	CHECK_NEAR(frame(&s, &in, 0).rate, SPIN_RATE_MAX * SPIN_DIRECTION, 1e-6);

	/* Ctrl held -> slow patrol */
	in = keyboard_in(SPIN_KEY_CTRL);
	CHECK_NEAR(frame(&s, &in, 0).rate,
			SPIN_KB_PATROL * SPIN_RATE_MAX * SPIN_DIRECTION, 1e-6);

	/* both -> Ctrl wins (the slower one) */
	in = keyboard_in(SPIN_KEY_SHIFT | SPIN_KEY_CTRL);
	CHECK_NEAR(frame(&s, &in, 0).rate,
			SPIN_KB_PATROL * SPIN_RATE_MAX * SPIN_DIRECTION, 1e-6);

	/* released -> back to the Q rate, still spinning */
	in = keyboard_in(0);
	spin_cmd_t cmd = frame(&s, &in, 0);
	CHECK(cmd.active == 1);
	CHECK_NEAR(cmd.rate, 0.1f * SPIN_DIRECTION, 1e-6);

	/* never past the cap */
	in = keyboard_in(SPIN_KEY_SHIFT);
	CHECK(fabsf(frame(&s, &in, 0).rate) <= SPIN_RATE_MAX);
}

static void test_rates_follow_live_cap(void) {
	/* Q, Shift and Ctrl are all fractions of rate_max, not SPIN_RATE_MAX */
	const float cap = 0.5f;
	spin_state_t s = { 0 };
	spin_inputs_t in = keyboard_in(SPIN_KEY_Q);
	in.rate_max = cap;
	CHECK_NEAR(frame(&s, &in, 0).rate, SPIN_KB_FRAC * cap * SPIN_DIRECTION,
			1e-6);
	in = keyboard_in(SPIN_KEY_SHIFT);
	in.rate_max = cap;
	CHECK_NEAR(frame(&s, &in, 0).rate, cap * SPIN_DIRECTION, 1e-6);
	in = keyboard_in(SPIN_KEY_CTRL);
	in.rate_max = cap;
	CHECK_NEAR(frame(&s, &in, 0).rate, SPIN_KB_PATROL * cap * SPIN_DIRECTION,
			1e-6);
}

static void test_modifiers_do_not_start_spin(void) {
	/* Shift or Ctrl alone don't spin; only Q does */
	spin_state_t s = { 0 };
	spin_inputs_t in = keyboard_in(SPIN_KEY_SHIFT);
	CHECK(frame(&s, &in, 0).active == 0);
	in = keyboard_in(SPIN_KEY_CTRL);
	CHECK(frame(&s, &in, 0).active == 0);
}

static void test_c_toggles_on_edge(void) {
	spin_state_t s = { 0 };
	CHECK(s.var_off == 0);	// variable spin starts on

	/* press and hold C for several frames: one toggle */
	spin_inputs_t c = keyboard_in(SPIN_KEY_C);
	spin_inputs_t none = keyboard_in(0);
	for (int i = 0; i < 5; i++) {
		frame(&s, &c, 0);
	}
	CHECK(s.var_off == 1);
	frame(&s, &none, 0);
	CHECK(s.var_off == 1);

	/* press again: toggles back */
	frame(&s, &c, 0);
	CHECK(s.var_off == 0);
	frame(&s, &none, 0);

	/* C in remote mode does nothing */
	spin_inputs_t rc = remote_in(0);
	rc.keys = SPIN_KEY_C;
	frame(&s, &rc, 0);
	CHECK(s.var_off == 0);

	/* C held while the chassis is off, then re-enabled with C still held:
	 * no toggle */
	spin_inputs_t c_off = keyboard_in(SPIN_KEY_C);
	c_off.right_switch = RSW_SHUTDOWN;
	frame(&s, &c_off, 0);
	frame(&s, &c, 0);
	CHECK(s.var_off == 0);
}

int main(void) {
	test_shift_ctrl_rates();
	test_rates_follow_live_cap();
	test_modifiers_do_not_start_spin();
	test_c_toggles_on_edge();
	return TEST_RESULT();
}
