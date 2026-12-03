/*
 * chassis_motor_logic.c
 *
 * Todo 8: pure helpers for the chassis wheel motors. See chassis_motor_logic.h.
 *
 * Floats only: float types, f-suffixed literals, fabsf. The F407 FPU is single
 * precision; double maths becomes slow software calls.
 */

#include "chassis_motor_logic.h"

#include <math.h>
#include <stddef.h>

int16_t dm3519_rotor_rpm(int16_t raw_speed, float scale) {
	float rpm = (float) raw_speed * scale;
	if (!isfinite(rpm)) {
		return 0;
	}
	rpm = (rpm >= 0.0f) ? rpm + 0.5f : rpm - 0.5f;	// cast below truncates
	if (rpm >= 32767.0f) {
		return INT16_MAX;
	}
	if (rpm <= -32768.0f) {
		return INT16_MIN;
	}
	return (int16_t) rpm;
}

void chassis_scale_to_limit(float rpm[4], float limit) {
	if (!(limit > 0.0f)) {
		for (size_t i = 0; i < 4; i++) {
			rpm[i] = 0.0f;
		}
		return;
	}

	float peak = 0.0f;
	for (size_t i = 0; i < 4; i++) {
		float mag = fabsf(rpm[i]);
		if (mag > peak) {
			peak = mag;
		}
	}
	if (peak > limit) {
		float k = limit / peak;
		for (size_t i = 0; i < 4; i++) {
			rpm[i] *= k;
		}
	}
}

uint8_t chassis_feedback_fresh(const uint32_t last_us[4], uint32_t now_us,
		uint32_t timeout_us) {
	for (size_t i = 0; i < 4; i++) {
		if (last_us[i] == 0u) {
			return 0;	// never reported
		}
		int32_t age = (int32_t) (now_us - last_us[i]);
		uint32_t gap = (age < 0) ? (uint32_t) (-(int64_t) age) : (uint32_t) age;
		if (gap > timeout_us) {
			return 0;
		}
	}
	return 1;
}

float clamp_unit(float x) {
	if (!isfinite(x)) {
		return 0.0f;
	}
	if (x < 0.0f) {
		return 0.0f;
	}
	if (x > 1.0f) {
		return 1.0f;
	}
	return x;
}
