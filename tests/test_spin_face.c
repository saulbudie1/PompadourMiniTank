/*
 * test_spin_face.c - spin_nearest_face() and spin_wrap_pi(), used by
 * SPIN_EXIT_NEAREST_FACE (spec Phase 3 item 8). The firmware keeps the face
 * in control_input_task.c and follows to it with
 * error = spin_wrap_pi(theta - face).
 */

#include "test.h"
#include "spin_test_util.h"

#define PI_F		3.14159265f
#define QUARTER		(0.5f * PI_F)

static void test_wrap(void) {
	CHECK(spin_wrap_pi(0.5f) == 0.5f);
	CHECK(spin_wrap_pi(PI_F) == PI_F);
	CHECK(spin_wrap_pi(-PI_F) == -PI_F);
	CHECK_NEAR(spin_wrap_pi(3.5f), 3.5f - 2.0f * PI_F, 1e-6);
	CHECK_NEAR(spin_wrap_pi(-3.5f), -3.5f + 2.0f * PI_F, 1e-6);
	CHECK_NEAR(spin_wrap_pi(7.0f), 7.0f - 2.0f * PI_F, 1e-5);
}

static void test_nearest_face(void) {
	CHECK_NEAR(spin_nearest_face(0.0f), 0.0f, 1e-6);
	CHECK_NEAR(spin_nearest_face(0.1f), 0.0f, 1e-6);
	CHECK_NEAR(spin_nearest_face(-0.7f), 0.0f, 1e-6);
	CHECK_NEAR(spin_nearest_face(0.78f), 0.0f, 1e-6);		// just under pi/4
	CHECK_NEAR(spin_nearest_face(0.79f), QUARTER, 1e-6);	// just over
	CHECK_NEAR(spin_nearest_face(1.4f), QUARTER, 1e-6);
	CHECK_NEAR(spin_nearest_face(2.3f), QUARTER, 1e-6);
	CHECK_NEAR(spin_nearest_face(-1.4f), -QUARTER, 1e-6);
	/* near the back: +pi and -pi are the same face */
	CHECK_NEAR(fabsf(spin_nearest_face(3.0f)), PI_F, 1e-6);
	CHECK_NEAR(fabsf(spin_nearest_face(-3.0f)), PI_F, 1e-6);
	CHECK_NEAR(fabsf(spin_nearest_face(2.5f)), PI_F, 1e-6);
}

static void test_follow_error_to_face(void) {
	/* the follow error is small near the chosen face, also across +/-pi */
	float face = spin_nearest_face(1.6f);
	CHECK_NEAR(spin_wrap_pi(1.6f - face), 1.6f - QUARTER, 1e-5);
	face = spin_nearest_face(3.1f);		// pi
	CHECK_NEAR(spin_wrap_pi(-3.1f - face), 2.0f * PI_F - 3.1f - PI_F, 1e-5);
	CHECK(fabsf(spin_wrap_pi(-3.1f - face)) < 0.1f);
	/* face 0 (flag off, or after a reset) gives plain theta */
	CHECK(spin_wrap_pi(1.2f - 0.0f) == 1.2f);
}

int main(void) {
	test_wrap();
	test_nearest_face();
	test_follow_error_to_face();
	return TEST_RESULT();
}
