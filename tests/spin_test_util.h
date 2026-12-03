/*
 * spin_test_util.h - input builders shared by the Phase 3 host tests.
 */

#ifndef TESTS_SPIN_TEST_UTIL_H_
#define TESTS_SPIN_TEST_UTIL_H_

#include <math.h>
#include <stddef.h>
#include "spin_logic.h"
#include "darknus_2026_spin.h"

#define LSW_UNSAFE		1	// ge_LSW_UNSAFE
#define LSW_CONFIG		3	// ge_LSW_CONFIG
#define RSW_SHUTDOWN	1	// ge_RSW_SHUTDOWN

/* All interlocks met (gimbal on, IMU mode, yaw motor online). */
static const spin_interlocks_t lock_ok = { 1, 1, 1 };

/* Remote mode, chassis on, left switch in STANDBY, cap at its boot value. */
static inline spin_inputs_t remote_in(int16_t dial) {
	spin_inputs_t in = { 0 };
	in.side_dial = dial;
	in.left_switch = SPIN_LSW_STANDBY;
	in.right_switch = SPIN_RSW_ALL_ON;
	in.rate_max = SPIN_RATE_MAX;
	return in;
}

/* Keyboard mode, chassis on. */
static inline spin_inputs_t keyboard_in(uint16_t keys) {
	spin_inputs_t in = remote_in(0);
	in.keys = keys;
	in.keyboard_mode = 1;
	return in;
}

static inline spin_cmd_t frame(spin_state_t *s, const spin_inputs_t *in,
		uint32_t now_ms) {
	return spin_command(s, in, &lock_ok, now_ms);
}

#endif /* TESTS_SPIN_TEST_UTIL_H_ */
