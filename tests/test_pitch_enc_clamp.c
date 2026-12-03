/*
 * test_pitch_enc_clamp.c - the pitch target clamp from the encoder limits
 * (pitch_enc_target_range() and pitch_clamp_target() in
 * darkstd/Core/utils/Src/pitch_logic.c), used by calculate_direct_pitch() in
 * gimbal_control_task.c when PITCH_ENC_LIMITS is defined.
 *
 * Model: the encoder (adj_ang) reads the barrel against the chassis, the IMU
 * (imu_heading.pit) against the world. With the chassis pitched by tilt
 * (nose-up positive) and the encoder zero at offset:
 *     adj_ang = offset + sign * (imu_pit - tilt)
 */

#include <math.h>
#include <stdint.h>

#include "test.h"
#include "pitch_logic.h"

#define IMU_MIN		-0.50f		// PITCH_MIN_ANG
#define IMU_MAX		0.50f		// PITCH_MAX_ANG
#define TOL			1e-5

/* the bottom and top stops (minus the margin), barrel against the chassis */
#define REL_BOTTOM	-0.45f
#define REL_TOP		0.45f

static float enc_of(float imu_pit, float tilt, float offset, int8_t sign) {
	return offset + (float) sign * (imu_pit - tilt);
}

/* PITCH_ENC_MIN / MAX as the GUI writes them: raw adj_ang at the stops,
 * sorted, whatever the sign */
static void enc_limits(float offset, int8_t sign, float *lo, float *hi) {
	float b = enc_of(REL_BOTTOM, 0.0f, offset, sign);
	float t = enc_of(REL_TOP, 0.0f, offset, sign);
	*lo = (b < t) ? b : t;
	*hi = (b < t) ? t : b;
}

static pitch_range_t range_at(float imu_pit, float tilt, float offset, int8_t sign) {
	float lo, hi;
	enc_limits(offset, sign, &lo, &hi);
	return pitch_enc_target_range(imu_pit, enc_of(imu_pit, tilt, offset, sign),
			lo, hi, sign, IMU_MIN, IMU_MAX);
}

static void test_level_ground(void) {
	/* Chassis level: the encoder limits (+/-0.45) are inside the IMU ones */
	pitch_range_t r = range_at(0.1f, 0.0f, 0.0f, 1);
	CHECK_NEAR(r.min, -0.45, TOL);
	CHECK_NEAR(r.max, 0.45, TOL);
	CHECK_NEAR(pitch_clamp_target(0.6f, r), 0.45, TOL);
	CHECK_NEAR(pitch_clamp_target(-0.6f, r), -0.45, TOL);
	CHECK(pitch_clamp_target(0.2f, r) == 0.2f);
	/* the same wherever the barrel is now, and whatever the encoder zero */
	r = range_at(-0.3f, 0.0f, 1.7f, 1);
	CHECK_NEAR(r.min, -0.45, TOL);
	CHECK_NEAR(r.max, 0.45, TOL);
}

static void test_tilted_nose_down(void) {
	/* Chassis 10 deg nose-down. In the world frame the stops are at
	 * -0.45 - 0.1745 = -0.6245 and 0.45 - 0.1745 = 0.2755. */
	float tilt = -10.0f * 3.14159265f / 180.0f;
	pitch_range_t r = range_at(0.0f, tilt, 0.0f, 1);
	CHECK_NEAR(r.min, IMU_MIN, TOL);			// the IMU limit is tighter
	CHECK_NEAR(r.max, 0.45 + (double) tilt, TOL);	// the top stop is tighter
	/* IMU limits alone allow 0.5: the encoder would read 0.6745, past the
	 * top stop at 0.45, so the barrel hits it */
	CHECK(enc_of(IMU_MAX, tilt, 0.0f, 1) > REL_TOP);
	float t = pitch_clamp_target(IMU_MAX, r);
	CHECK_NEAR(t, 0.2755, 1e-4);
	CHECK(enc_of(t, tilt, 0.0f, 1) <= REL_TOP + 1e-5f);
	/* still the same range with the barrel elsewhere */
	pitch_range_t r2 = range_at(-0.2f, tilt, 0.0f, 1);
	CHECK_NEAR(r2.max, r.max, TOL);
	CHECK_NEAR(r2.min, r.min, TOL);
}

static void test_sign_minus_one(void) {
	/* Encoder mounted the other way: adj_ang falls as the barrel rises.
	 * PITCH_ENC_MIN is then the TOP stop and PITCH_ENC_MAX the bottom:
	 * enc_min = -0.45, enc_max = 0.45 (offset 0). Level chassis, barrel at
	 * 0.2, adj_ang = -0.2:
	 *   a = 0.2 + (-0.45 - -0.2) * -1 = 0.45
	 *   b = 0.2 + ( 0.45 - -0.2) * -1 = -0.45
	 * so the ends swap: [-0.45, 0.45]. */
	pitch_range_t r = range_at(0.2f, 0.0f, 0.0f, -1);
	CHECK_NEAR(r.min, -0.45, TOL);
	CHECK_NEAR(r.max, 0.45, TOL);
	/* asymmetric stops and an offset, tilted nose-down: same answer as the
	 * sign +1 model of the same barrel */
	float tilt = -0.1745f;
	float lo = enc_of(0.40f, 0.0f, 0.3f, -1);	// top stop 0.40 -> -0.10
	float hi = enc_of(-0.45f, 0.0f, 0.3f, -1);	// bottom stop -0.45 -> 0.75
	r = pitch_enc_target_range(0.1f, enc_of(0.1f, tilt, 0.3f, -1), lo, hi, -1,
			IMU_MIN, IMU_MAX);
	CHECK_NEAR(r.max, 0.40 + (double) tilt, TOL);
	CHECK_NEAR(r.min, IMU_MIN, TOL);
	/* a wrong sign would let the target past the top stop: with +1 the
	 * range is mirrored about the barrel */
	pitch_range_t wrong = pitch_enc_target_range(0.1f, enc_of(0.1f, tilt, 0.3f, -1),
			lo, hi, 1, IMU_MIN, IMU_MAX);
	CHECK(wrong.max > r.max + 0.05f);
	/* any negative sign counts as -1 */
	pitch_range_t r3 = pitch_enc_target_range(0.1f, enc_of(0.1f, tilt, 0.3f, -1),
			lo, hi, -5, IMU_MIN, IMU_MAX);
	CHECK(r3.min == r.min && r3.max == r.max);
}

static void test_empty_intersection(void) {
	/* Chassis tilted 1.2 rad nose-up (or limits set badly): the stops are at
	 * 0.75 .. 1.65 in the world frame, all above PITCH_MAX_ANG. No overlap:
	 * the encoder range wins, the IMU limits would drive into the stop. */
	pitch_range_t r = range_at(1.0f, 1.2f, 0.0f, 1);
	CHECK_NEAR(r.min, 0.75, TOL);
	CHECK_NEAR(r.max, 1.65, TOL);
	CHECK_NEAR(pitch_clamp_target(0.0f, r), 0.75, TOL);
	/* the other way, sign -1 */
	r = range_at(-1.0f, -1.2f, 0.0f, -1);
	CHECK_NEAR(r.min, -1.65, TOL);
	CHECK_NEAR(r.max, -0.75, TOL);
	CHECK_NEAR(pitch_clamp_target(0.3f, r), -0.75, TOL);
}

static void test_never_past_a_stop(void) {
	/* Sweep tilt, barrel position, target, sign and encoder zero: after the
	 * clamp the encoder never goes past a stop, and when the ranges overlap
	 * the target also stays inside the IMU limits. */
	static const int8_t signs[] = { 1, -1 };
	static const float offsets[] = { 0.0f, 1.3f, -2.0f };
	for (unsigned s = 0; s < 2; s++) {
		for (unsigned o = 0; o < 3; o++) {
			for (float tilt = -0.4f; tilt <= 0.41f; tilt += 0.1f) {
				for (float pit = -0.5f; pit <= 0.51f; pit += 0.25f) {
					for (float target = -1.0f; target <= 1.01f; target += 0.1f) {
						pitch_range_t r = range_at(pit, tilt, offsets[o], signs[s]);
						float t = pitch_clamp_target(target, r);
						float rel = t - tilt;	// barrel against the chassis
						CHECK(rel >= REL_BOTTOM - 1e-4f && rel <= REL_TOP + 1e-4f);
						if (REL_TOP + tilt >= IMU_MIN && REL_BOTTOM + tilt <= IMU_MAX) {
							CHECK(t >= IMU_MIN - 1e-6f && t <= IMU_MAX + 1e-6f);
						}
					}
				}
			}
		}
	}
}

int main(void) {
	test_level_ground();
	test_tilted_nose_down();
	test_sign_minus_one();
	test_empty_intersection();
	test_never_past_a_stop();
	return TEST_RESULT();
}
