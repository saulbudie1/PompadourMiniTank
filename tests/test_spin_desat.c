/*
 * test_spin_desat.c - wheel_desaturate_spin_priority() (spec Phase 3 item 4,
 * SPIN_PRIORITY_DESAT). The function itself has no flag; the firmware only
 * calls it with the flag on.
 *
 * Models WHEELS_MECANUM_RECT only; the 45 degree tables are checked in
 * test_wheel_mix.c.
 *
 * Wheel mixing copied from darknus_2026_wheels.h (WHEELS_MECANUM_RECT), in
 * the positional order FR, FL, BL, BR used by chassis_motion_control():
 *   trans = forward * VY_MULT + horizontal * VX_MULT
 *   yaw   = spin * YAW_MULT, YAW_MULT = -K, K = (22.5 + 20.5) / 47.75 = 0.9005
 */

#include "test.h"
#include "spin_test_util.h"

#define K 0.9005f

static const float VX[4] = { 1, 1, -1, -1 };	// FR, FL, BL, BR
static const float VY[4] = { -1, 1, 1, -1 };

static void mix(float fwd, float hor, float spin, float trans[4], float yaw[4]) {
	for (int i = 0; i < 4; i++) {
		trans[i] = fwd * VY[i] + hor * VX[i];
		yaw[i] = spin * -K;
	}
}

static float worst_wheel(const float trans[4], const float yaw[4]) {
	float w = 0.0f;
	for (int i = 0; i < 4; i++) {
		w = fmaxf(w, fabsf(trans[i] + yaw[i]));
	}
	return w;
}

static void test_spec_case(void) {
	/* diagonal (0.34, 0.34) + spin 0.55 -> yaw terms unchanged, worst wheel
	 * exactly 1.0 */
	float trans[4], yaw[4], yaw0[4], trans0[4];
	mix(0.34f, 0.34f, 0.55f, trans, yaw);
	for (int i = 0; i < 4; i++) {
		yaw0[i] = yaw[i];
		trans0[i] = trans[i];
	}
	CHECK(worst_wheel(trans, yaw) > 1.0f);	// saturates before

	wheel_desaturate_spin_priority(trans, yaw, 1.0f);
	for (int i = 0; i < 4; i++) {
		CHECK(yaw[i] == yaw0[i]);
	}
	CHECK_NEAR(worst_wheel(trans, yaw), 1.0f, 1e-5);

	/* translation scaled uniformly (direction kept), by (1 - 0.55 K) / 0.68 */
	float k = (1.0f - 0.55f * K) / 0.68f;
	for (int i = 0; i < 4; i++) {
		CHECK_NEAR(trans[i], trans0[i] * k, 1e-5);
	}
}

static void test_no_change_when_inside(void) {
	float trans[4], yaw[4];
	mix(0.2f, 0.1f, 0.3f, trans, yaw);
	float t0 = trans[1], y0 = yaw[1];
	CHECK(worst_wheel(trans, yaw) <= 1.0f);
	wheel_desaturate_spin_priority(trans, yaw, 1.0f);
	CHECK(trans[1] == t0);
	CHECK(yaw[1] == y0);
}

static void test_yaw_alone_too_big(void) {
	/* spin alone past the limit: translation dropped, yaw scaled to the limit */
	float trans[4], yaw[4];
	mix(0.3f, 0.0f, 1.5f, trans, yaw);	// |yaw| = 1.35
	wheel_desaturate_spin_priority(trans, yaw, 1.0f);
	for (int i = 0; i < 4; i++) {
		CHECK(trans[i] == 0.0f);
		CHECK_NEAR(fabsf(yaw[i]), 1.0f, 1e-6);
	}
}

static void test_many_directions(void) {
	/* sweep drive directions at full speed with spin 0.55: yaw never changes,
	 * no wheel past 1, and the worst wheel sits exactly on 1 */
	int ok = 1;
	for (int a = 0; a < 360; a += 15) {
		float ang = (float) a * 3.14159265f / 180.0f;
		float trans[4], yaw[4];
		mix(0.49f * cosf(ang), 0.49f * sinf(ang), 0.55f, trans, yaw);
		float y0 = yaw[0];
		float before = worst_wheel(trans, yaw);
		wheel_desaturate_spin_priority(trans, yaw, 1.0f);
		float after = worst_wheel(trans, yaw);
		if (yaw[0] != y0 || after > 1.0f + 1e-5f
				|| (before > 1.0f && fabsf(after - 1.0f) > 1e-5f)) {
			ok = 0;
			printf("  angle %d: before %g after %g\n", a, (double) before,
					(double) after);
		}
	}
	CHECK(ok);
}

int main(void) {
	test_spec_case();
	test_no_change_when_inside();
	test_yaw_alone_too_big();
	test_many_directions();
	return TEST_RESULT();
}
