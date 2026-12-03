/*
 * pitch_logic.c
 *
 * See pitch_logic.h. Host-tested in tests/test_pitch_damping.c,
 * tests/test_pitch_enc_clamp.c and tests/test_pitch_gravity.c.
 */

#include <math.h>

#include "pitch_logic.h"

float pitch_gravity_ff(float pit, float k_cos, float k_sin) {
	return k_cos * cosf(pit) + k_sin * sinf(pit);
}

float pitch_damped_output(float pid_out, float ff, float gyro_rate, float kg,
		float limit) {
	float u = pid_out + ff;

	if (kg != 0.0f) {
		u -= kg * gyro_rate;
	}
	if (u < -limit) u = -limit;
	if (u > limit) u = limit;
	return u;
}

pitch_range_t pitch_enc_target_range(float imu_pit, float adj_ang,
		float enc_min, float enc_max, int8_t enc_sign, float imu_min,
		float imu_max) {
	/* sign is +/-1, so dividing by it is multiplying by it */
	float sign = (enc_sign < 0) ? -1.0f : 1.0f;
	float a = imu_pit + (enc_min - adj_ang) * sign;
	float b = imu_pit + (enc_max - adj_ang) * sign;
	pitch_range_t enc;
	pitch_range_t out;

	enc.min = (a < b) ? a : b;	// sign -1 swaps the ends
	enc.max = (a < b) ? b : a;
	out.min = (enc.min > imu_min) ? enc.min : imu_min;
	out.max = (enc.max < imu_max) ? enc.max : imu_max;
	if (out.min > out.max) {
		return enc;		// no overlap: keep the barrel off the stops
	}
	return out;
}

float pitch_clamp_target(float target, pitch_range_t r) {
	if (target > r.max) {
		return r.max;
	}
	if (target < r.min) {
		return r.min;
	}
	return target;
}
