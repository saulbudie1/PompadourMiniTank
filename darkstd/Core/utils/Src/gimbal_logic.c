/*
 * gimbal_logic.c
 *
 * See gimbal_logic.h. Host-tested in tests/test_gyro_brake.c and
 * tests/test_target_ff.c.
 */

#include "gimbal_logic.h"
#include "spin_logic.h"

float gimbal_gyro_brake(float u, float rate, float kg, float limit) {
	if (kg != 0.0f) {
		u -= kg * rate;
	}
	if (u < -limit) u = -limit;
	if (u > limit) u = limit;
	return u;
}

void gyro_lpf_reset(gyro_lpf_t *f) {
	f->y = 0.0f;
	f->started = 0;
}

float gyro_lpf_step(gyro_lpf_t *f, float x, uint32_t now_us, float nominal_dt,
		float tau) {
	float dt = nominal_dt;

	if (f->started) {
		float measured = (float) (now_us - f->last_us) * 1e-6f;
		if (measured > 0.0f && measured < 0.1f) {
			dt = measured;
		}
	} else {
		f->y = x;
	}
	f->last_us = now_us;
	f->started = 1;
	return lpf1_step(&f->y, x, dt, tau);
}

void tgt_rate_reset(tgt_rate_t *r) {
	r->y = 0.0f;
	r->started = 0;
	r->moving = 0;
}

void tgt_rate_update(tgt_rate_t *r, float inc, uint32_t now_us,
		float nominal_dt, float tau, uint32_t timeout_us) {
	float dt = nominal_dt;

	if (r->started) {
		float measured = (float) (now_us - r->last_us) * 1e-6f;
		if (measured >= 1e-3f && measured < 0.1f) {
			dt = measured;
		}
	}
	if (r->moving && (now_us - r->last_move_us) > timeout_us) {
		r->moving = 0;
	}
	if (!r->moving) {
		r->y = 0.0f;	// at rest: start the filter from 0
	}
	if (inc != 0.0f) {
		r->last_move_us = now_us;
		r->moving = 1;
	}
	r->last_us = now_us;
	r->started = 1;
	lpf1_step(&r->y, inc / dt, dt, tau);
}

float tgt_rate_get(tgt_rate_t *r, uint32_t now_us, uint32_t timeout_us) {
	if (r->moving && (now_us - r->last_move_us) > timeout_us) {
		r->moving = 0;
	}
	return r->moving ? r->y : 0.0f;
}

float tgt_rate_clamped(float w, float target, float lo, float hi) {
	if ((target >= hi && w > 0.0f) || (target <= lo && w < 0.0f)) {
		return 0.0f;
	}
	return w;
}

float gimbal_target_ff(float u, float w, float kv, float kf, float w0) {
	if (kv != 0.0f) {
		u += kv * w;
	}
	if (kf != 0.0f) {
		float s;
		if (w0 > 0.0f) {
			s = w / w0;
		} else {
			s = (w > 0.0f) ? 1.0f : (w < 0.0f) ? -1.0f : 0.0f;
		}
		if (s > 1.0f) s = 1.0f;
		if (s < -1.0f) s = -1.0f;
		u += kf * s;
	}
	return u;
}
