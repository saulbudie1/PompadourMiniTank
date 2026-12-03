/*
 * test_chassis_motor.c - todo 8, chassis wheel motor helpers
 * (darkstd/Core/utils/Src/chassis_motor_logic.c).
 */

#include "test.h"
#include "chassis_motor_logic.h"

#include <math.h>

#define TIMEOUT	50000u	// CHASSIS_FB_TIMEOUT_US

static void test_rotor_rpm_scale_one_is_identity(void) {
	const int16_t raw[] = { 0, 1, -1, 1234, -1234, INT16_MAX, INT16_MIN };
	for (unsigned i = 0; i < sizeof raw / sizeof raw[0]; i++) {
		CHECK(dm3519_rotor_rpm(raw[i], 1.0f) == raw[i]);
	}
}

static void test_rotor_rpm_rounds_to_nearest(void) {
	CHECK(dm3519_rotor_rpm(3, 0.5f) == 2);		// 1.5 -> 2
	CHECK(dm3519_rotor_rpm(-3, 0.5f) == -2);	// -1.5 -> -2
	CHECK(dm3519_rotor_rpm(5, 0.25f) == 1);		// 1.25 -> 1
	CHECK(dm3519_rotor_rpm(-7, 0.25f) == -2);	// -1.75 -> -2
	CHECK(dm3519_rotor_rpm(1, 0.192f) == 0);
	// 1-to-4 as documented: 100 output rpm reads 10000 -> 1920 rotor rpm
	CHECK(dm3519_rotor_rpm(10000, (3591.0f / 187.0f) / 100.0f) == 1920);
	CHECK(dm3519_rotor_rpm(-10000, (3591.0f / 187.0f) / 100.0f) == -1920);
}

static void test_rotor_rpm_saturates(void) {
	CHECK(dm3519_rotor_rpm(INT16_MAX, 2.0f) == INT16_MAX);
	CHECK(dm3519_rotor_rpm(INT16_MIN, 2.0f) == INT16_MIN);
	CHECK(dm3519_rotor_rpm(20000, 1.9f) == INT16_MAX);
	CHECK(dm3519_rotor_rpm(-20000, 1.9f) == INT16_MIN);
	CHECK(dm3519_rotor_rpm(INT16_MAX, -1.0f) == -32767);
	CHECK(dm3519_rotor_rpm(INT16_MIN, -1.0f) == INT16_MAX);	// +32768 saturates
}

static void test_rotor_rpm_non_finite_is_zero(void) {
	CHECK(dm3519_rotor_rpm(100, NAN) == 0);
	CHECK(dm3519_rotor_rpm(100, INFINITY) == 0);
	CHECK(dm3519_rotor_rpm(0, INFINITY) == 0);
}

static void test_scale_leaves_sub_limit_alone(void) {
	float rpm[4] = { 100.0f, -200.0f, 300.0f, -599.0f };
	chassis_scale_to_limit(rpm, 600.0f);
	CHECK(rpm[0] == 100.0f && rpm[1] == -200.0f && rpm[2] == 300.0f
			&& rpm[3] == -599.0f);

	float at[4] = { 600.0f, -600.0f, 0.0f, 1.0f };
	chassis_scale_to_limit(at, 600.0f);
	CHECK(at[0] == 600.0f && at[1] == -600.0f && at[2] == 0.0f && at[3] == 1.0f);
}

static void test_scale_keeps_ratios_and_signs(void) {
	float rpm[4] = { 1000.0f, -500.0f, 250.0f, -2000.0f };
	chassis_scale_to_limit(rpm, 600.0f);
	CHECK_NEAR(rpm[0], 300.0f, 1e-3);
	CHECK_NEAR(rpm[1], -150.0f, 1e-3);
	CHECK_NEAR(rpm[2], 75.0f, 1e-3);
	CHECK_NEAR(rpm[3], -600.0f, 1e-3);

	// a pure strafe stays a pure strafe
	float strafe[4] = { 9000.0f, -9000.0f, 9000.0f, -9000.0f };
	chassis_scale_to_limit(strafe, 6200.0f);
	CHECK_NEAR(strafe[0], 6200.0f, 1e-2);
	CHECK_NEAR(strafe[1], -6200.0f, 1e-2);
	CHECK_NEAR(strafe[2], 6200.0f, 1e-2);
	CHECK_NEAR(strafe[3], -6200.0f, 1e-2);
}

static void test_scale_bad_limit_gives_zero(void) {
	const float limits[] = { 0.0f, -5.0f, NAN };
	for (unsigned i = 0; i < sizeof limits / sizeof limits[0]; i++) {
		float rpm[4] = { 10.0f, -20.0f, 30.0f, -40.0f };
		chassis_scale_to_limit(rpm, limits[i]);
		CHECK(rpm[0] == 0.0f && rpm[1] == 0.0f && rpm[2] == 0.0f
				&& rpm[3] == 0.0f);
	}
}

static void test_fresh_all_recent(void) {
	const uint32_t last[4] = { 1000000u, 1001000u, 1002000u, 1003000u };
	CHECK(chassis_feedback_fresh(last, 1004000u, TIMEOUT) == 1);
	CHECK(chassis_feedback_fresh(last, 1000000u + TIMEOUT, TIMEOUT) == 1);	// exactly at timeout
}

static void test_fresh_one_stale_wheel(void) {
	const uint32_t last[4] = { 1000000u, 1000000u, 900000u, 1000000u };
	CHECK(chassis_feedback_fresh(last, 1000000u, TIMEOUT) == 0);
}

static void test_fresh_never_seen_wheel(void) {
	const uint32_t last[4] = { 1000000u, 0u, 1000000u, 1000000u };
	CHECK(chassis_feedback_fresh(last, 1000100u, TIMEOUT) == 0);
}

static void test_fresh_across_timer_wrap(void) {
	// last just before the 32-bit wrap, now just after it
	const uint32_t last[4] = { 0xFFFFFF00u, 0xFFFFFFF0u, 0xFFFF8000u, 0xFFFFFFFFu };
	CHECK(chassis_feedback_fresh(last, 100u, TIMEOUT) == 1);	// ages 356..32868

	const uint32_t old[4] = { 0xFFFF0000u, 0xFFFFFF00u, 0xFFFFFF00u, 0xFFFFFF00u };
	CHECK(chassis_feedback_fresh(old, 100u, TIMEOUT) == 0);	// 65636 us old
}

static void test_fresh_timestamp_slightly_ahead(void) {
	// CAN interrupt wrote last_time after now was read
	const uint32_t last[4] = { 1000005u, 1000000u, 1000000u, 1000000u };
	CHECK(chassis_feedback_fresh(last, 1000000u, TIMEOUT) == 1);

	// same, across the wrap
	const uint32_t wrap[4] = { 3u, 0xFFFFFFF0u, 0xFFFFFFF0u, 0xFFFFFFF0u };
	CHECK(chassis_feedback_fresh(wrap, 0xFFFFFFF8u, TIMEOUT) == 1);
}

static void test_fresh_far_ahead_is_stale(void) {
	// 'ahead' by more than the timeout can only be a timestamp so old (over
	// 2^31 us, ~36 min) that it wrapped round: stale
	const uint32_t last[4] = { 1000000u + TIMEOUT + 1u, 1000000u, 1000000u, 1000000u };
	CHECK(chassis_feedback_fresh(last, 1000000u, TIMEOUT) == 0);

	const uint32_t ancient[4] = { 0x10000000u, 0x90000000u, 0x90000000u, 0x90000000u };
	CHECK(chassis_feedback_fresh(ancient, 0x90000000u, TIMEOUT) == 0);	// 2^31 us old
}

static void test_clamp_unit(void) {
	CHECK(clamp_unit(NAN) == 0.0f);
	CHECK(clamp_unit(INFINITY) == 0.0f);
	CHECK(clamp_unit(-INFINITY) == 0.0f);
	CHECK(clamp_unit(-1.0f) == 0.0f);
	CHECK(clamp_unit(2.0f) == 1.0f);
	CHECK(clamp_unit(0.0f) == 0.0f);
	CHECK(clamp_unit(1.0f) == 1.0f);
	CHECK(clamp_unit(0.25f) == 0.25f);
}

int main(void) {
	test_rotor_rpm_scale_one_is_identity();
	test_rotor_rpm_rounds_to_nearest();
	test_rotor_rpm_saturates();
	test_rotor_rpm_non_finite_is_zero();
	test_scale_leaves_sub_limit_alone();
	test_scale_keeps_ratios_and_signs();
	test_scale_bad_limit_gives_zero();
	test_fresh_all_recent();
	test_fresh_one_stale_wheel();
	test_fresh_never_seen_wheel();
	test_fresh_across_timer_wrap();
	test_fresh_timestamp_slightly_ahead();
	test_fresh_far_ahead_is_stale();
	test_clamp_unit();
	return TEST_RESULT();
}
