/*
 * test_spin_invert.c - spin_logic.c built with SPIN_DIAL_INVERT -1
 * (see TEST_FLAGS_test_spin_invert in the Makefile).
 */

#include <stddef.h>
#include "test.h"
#include "spin_logic.h"
#include "darknus_2026_spin.h"

#if SPIN_DIAL_INVERT != -1
#error "build this test with -DSPIN_DIAL_INVERT=-1"
#endif

static const spin_interlocks_t lock_ok = { 1, 1, 1 };

static spin_cmd_t dial_frame(spin_state_t *s, int16_t dial) {
	spin_inputs_t in = { 0 };
	in.side_dial = dial;
	in.left_switch = SPIN_LSW_STANDBY;
	in.right_switch = SPIN_RSW_ALL_ON;
	in.rate_max = SPIN_RATE_MAX;
	return spin_command(s, &in, &lock_ok, 0);
}

int main(void) {
	spin_state_t s = { 0 };
	dial_frame(&s, 0);	// arm
	CHECK_NEAR(dial_frame(&s, 660).rate, -SPIN_RATE_MAX * SPIN_DIRECTION, 1e-6);
	CHECK_NEAR(dial_frame(&s, -660).rate, SPIN_RATE_MAX * SPIN_DIRECTION, 1e-6);
	CHECK(dial_frame(&s, 400).rate < 0.0f);
	/* The keyboard rate doesn't use the dial sign. */
	spin_inputs_t q = { 0 };
	q.keys = SPIN_KEY_Q;
	q.right_switch = SPIN_RSW_ALL_ON;
	q.keyboard_mode = 1;
	q.rate_max = SPIN_RATE_MAX;
	CHECK_NEAR(spin_command(&s, &q, &lock_ok, 0).rate,
			SPIN_KB_FRAC * SPIN_RATE_MAX * SPIN_DIRECTION, 1e-6);
	return TEST_RESULT();
}
