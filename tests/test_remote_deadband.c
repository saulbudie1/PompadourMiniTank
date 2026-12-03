/*
 * test_remote_deadband.c - the DR16 stick deadband (remote_deadband() in
 * darkstd/Core/utils/Src/remote_logic.c), applied to right_x/right_y in
 * remote_gimbal_input() and left_x/left_y in remote_chassis_input()
 * (control_remote.c). Outside the band the output is rescaled so full stick
 * still gives full scale.
 */

#include <stdint.h>

#include "test.h"
#include "remote_logic.h"

#define D		10		// REMOTE_DEADBAND
#define FULL	660		// RC_LIMITS

static int16_t db(int16_t v) {
	return remote_deadband(v, D, FULL);
}

static void test_inside_band_is_zero(void) {
	CHECK(db(0) == 0);
	CHECK(db(1) == 0);
	CHECK(db(-1) == 0);
	CHECK(db(D) == 0);		// edge: |v| <= D
	CHECK(db(-D) == 0);
}

static void test_just_outside_is_small(void) {
	/* no jump at the edge of the band: 1 * 660 / 650 = 1.02 -> 1 */
	CHECK(db(D + 1) == 1);
	CHECK(db(-(D + 1)) == -1);
	CHECK(db(D + 2) == 2);
	/* 90 * 660 / 650 = 91.38 -> 91 */
	CHECK(db(100) == 91);
	CHECK(db(-100) == -91);
}

static void test_full_stick_is_full_scale(void) {
	CHECK(db(660) == 660);
	CHECK(db(-660) == -660);
	/* half way through the live range: 325 + 10 -> 330 */
	CHECK(db(335) == 330);
}

static void test_monotonic_odd_no_jump(void) {
	int16_t prev = db(-FULL);
	for (int16_t v = -FULL + 1; v <= FULL; v++) {
		int16_t out = db(v);
		CHECK(out >= prev);
		CHECK(out - prev <= 2);		// slope 660 / 650: steps of 1, now and then 2
		CHECK(out == -db((int16_t) -v));
		CHECK(out <= FULL && out >= -FULL);
		prev = out;
	}
}

static void test_rounding(void) {
	/* every output is the nearest integer to the exact value */
	for (int16_t v = D + 1; v <= FULL; v++) {
		double exact = (double) (v - D) * FULL / (FULL - D);
		double err = db(v) - exact;
		CHECK(err <= 0.5 && err >= -0.5);
	}
}

static void test_clamped(void) {
	/* bad frames can carry any int16_t: clamped to +/-full, no overflow */
	CHECK(db(661) == 660);
	CHECK(db(-700) == -660);
	CHECK(db(INT16_MAX) == 660);
	CHECK(db(INT16_MIN) == -660);
}

static void test_degenerate(void) {
	/* no deadband: pass-through, still clamped */
	CHECK(remote_deadband(5, 0, FULL) == 5);
	CHECK(remote_deadband(-660, 0, FULL) == -660);
	CHECK(remote_deadband(700, -3, FULL) == 660);
	/* no live range left: 0 */
	CHECK(remote_deadband(600, 660, FULL) == 0);
	CHECK(remote_deadband(600, D, 0) == 0);
}

int main(void) {
	test_inside_band_is_zero();
	test_just_outside_is_small();
	test_full_stick_is_full_scale();
	test_monotonic_odd_no_jump();
	test_rounding();
	test_clamped();
	test_degenerate();
	return TEST_RESULT();
}
