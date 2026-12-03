/*
 * test_spin_any_switch.c - SPIN_DIAL_ANY_SWITCH (spec Phase 3 item 3).
 * Built with -DSPIN_DIAL_ANY_SWITCH.
 */

#include "test.h"
#include "spin_test_util.h"

#ifndef SPIN_DIAL_ANY_SWITCH
#error "build this test with -DSPIN_DIAL_ANY_SWITCH"
#endif

static void test_dial_spins_in_every_position(void) {
	const int8_t lsw[] = { LSW_UNSAFE, LSW_CONFIG, SPIN_LSW_STANDBY };
	for (unsigned i = 0; i < sizeof lsw / sizeof lsw[0]; i++) {
		spin_state_t s = { 0 };
		spin_inputs_t in = remote_in(0);
		in.left_switch = lsw[i];
		frame(&s, &in, 0);	// arm
		in.side_dial = 660;
		spin_cmd_t cmd = frame(&s, &in, 0);
		CHECK(cmd.active == 1);
		CHECK_NEAR(cmd.rate,
				SPIN_RATE_MAX * SPIN_DIAL_INVERT * SPIN_DIRECTION, 1e-6);
	}
}

static void test_switching_mid_spin_keeps_spinning(void) {
	/* flipping the left switch while spinning doesn't stop or re-arm it */
	spin_state_t s = { 0 };
	spin_inputs_t in = remote_in(0);
	frame(&s, &in, 0);
	in.side_dial = 400;
	CHECK(frame(&s, &in, 0).entered == 1);
	in.left_switch = LSW_UNSAFE;
	spin_cmd_t cmd = frame(&s, &in, 0);
	CHECK(cmd.active == 1);
	CHECK(cmd.exited == 0);
}

static void test_arming_still_applies(void) {
	/* enabled with the dial already turned, in UNSAFE: still waits for centre */
	spin_state_t s = { 0 };
	spin_inputs_t in = remote_in(400);
	in.left_switch = LSW_UNSAFE;
	CHECK(frame(&s, &in, 0).active == 0);
	in.side_dial = 0;
	CHECK(frame(&s, &in, 0).active == 0);
	in.side_dial = 400;
	CHECK(frame(&s, &in, 0).active == 1);
}

int main(void) {
	test_dial_spins_in_every_position();
	test_switching_mid_spin_keeps_spinning();
	test_arming_still_applies();
	return TEST_RESULT();
}
