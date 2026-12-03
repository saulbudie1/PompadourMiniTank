/*
 * test_gyro_brake.c - the gimbal gyro brake and gyro low-pass
 * (gimbal_gyro_brake(), gyro_lpf_step() in darkstd/Core/utils/Src/gimbal_logic.c),
 * used by yaw_control() and calculate_direct_pitch() in gimbal_control_task.c:
 *     yaw:   u = rpm_pid.output - yaw_gyro_kd * lpf(omega_g), +/-YAW_MAX_CURRENT
 *     pitch: pitch_damped_output(..., lpf(gyro_raw_pitch), pitch_gyro_kd, 20000)
 */

#include <math.h>
#include <stdint.h>
#include <string.h>

#include "test.h"
#include "gimbal_logic.h"
#include "pitch_logic.h"

#define LIMIT	20000.0f	// YAW_MAX_CURRENT
#define DT_NOM	0.002f		// GIMBAL_DELAY * 1e-3f

static int same_bits(float a, float b) {
	return memcmp(&a, &b, sizeof a) == 0;
}

static const float U[] = { 0.0f, -0.0f, 1234.5f, -987.25f, 19999.0f, -20000.0f, 1e-7f, 3.4e-39f };
static const float RATE[] = { 0.0f, 0.37f, -5.0f, 34.9f, INFINITY, -INFINITY, NAN };

static void test_kg_zero_is_today(void) {
	/* yaw today: yaw_motor->output = rpm_pid.output, already inside
	 * +/-YAW_MAX_CURRENT (speed_pid clamps it to max_out) */
	for (unsigned i = 0; i < sizeof U / sizeof U[0]; i++) {
		for (unsigned k = 0; k < sizeof RATE / sizeof RATE[0]; k++) {
			CHECK(same_bits(gimbal_gyro_brake(U[i], RATE[k], 0.0f, LIMIT), U[i]));
		}
	}
	/* outside the limit it is just the clamp */
	CHECK(gimbal_gyro_brake(25000.0f, 1.0f, 0.0f, LIMIT) == LIMIT);
	CHECK(gimbal_gyro_brake(-25000.0f, 1.0f, 0.0f, LIMIT) == -LIMIT);
}

static void test_tau_zero_is_passthrough(void) {
	static const float x[] = { 0.0f, 1.5f, -0.0f, -3.25f, 1e-30f, 3.4e-39f, 34.9f, -12.0f, 0.1f };
	static const uint32_t step_us[] = { 2000, 1000, 3000, 0, 250000, 2000, 1, 5000, 2000 };
	gyro_lpf_t f;
	uint32_t now = 123456u;

	gyro_lpf_reset(&f);
	for (unsigned i = 0; i < sizeof x / sizeof x[0]; i++) {
		now += step_us[i];
		CHECK(same_bits(gyro_lpf_step(&f, x[i], now, DT_NOM, 0.0f), x[i]));
	}
	/* negative tau is off too */
	CHECK(same_bits(gyro_lpf_step(&f, -7.5f, now + 2000u, DT_NOM, -1.0f), -7.5f));
}

static void test_both_off_is_today_bit_for_bit(void) {
	/* the whole yaw and pitch paths with kg 0 and tau 0 */
	gyro_lpf_t fy, fp;
	uint32_t now = 0xFFFFF000u;	// crosses the timer wrap below

	gyro_lpf_reset(&fy);
	gyro_lpf_reset(&fp);
	for (unsigned i = 0; i < sizeof U / sizeof U[0]; i++) {
		for (unsigned k = 0; k < sizeof RATE / sizeof RATE[0]; k++) {
			now += 2000u;
			float ry = gyro_lpf_step(&fy, RATE[k], now, DT_NOM, 0.0f);
			float rp = gyro_lpf_step(&fp, RATE[k], now, DT_NOM, 0.0f);
			CHECK(same_bits(gimbal_gyro_brake(U[i], ry, 0.0f, LIMIT), U[i]));
			/* pitch: filter off gives exactly the unfiltered call, any kg */
			CHECK(same_bits(pitch_damped_output(U[i], 3000.0f, rp, 3500.0f, LIMIT),
					pitch_damped_output(U[i], 3000.0f, RATE[k], 3500.0f, LIMIT)));
		}
	}
}

static void test_sign_opposes_motion(void) {
	/* turret moving +yaw (omega_g > 0, same sign as d yaw/dt, which a
	 * positive output causes): the brake pushes negative */
	CHECK_NEAR(gimbal_gyro_brake(0.0f, 2.0f, 300.0f, LIMIT), -600.0f, 1e-3);
	CHECK(gimbal_gyro_brake(1000.0f, 2.0f, 300.0f, LIMIT) < 1000.0f);
	/* moving -yaw: positive */
	CHECK_NEAR(gimbal_gyro_brake(0.0f, -2.0f, 300.0f, LIMIT), 600.0f, 1e-3);
	CHECK(gimbal_gyro_brake(1000.0f, -2.0f, 300.0f, LIMIT) > 1000.0f);
	/* at rest: nothing */
	CHECK(gimbal_gyro_brake(1000.0f, 0.0f, 300.0f, LIMIT) == 1000.0f);
	/* proportional to the rate and the gain */
	CHECK_NEAR(gimbal_gyro_brake(0.0f, 3.0f, 300.0f, LIMIT), -900.0f, 1e-3);
	CHECK_NEAR(gimbal_gyro_brake(0.0f, 3.0f, 600.0f, LIMIT), -1800.0f, 1e-3);
}

static void test_clamp(void) {
	/* the clamp is on the sum */
	CHECK(gimbal_gyro_brake(19000.0f, -10.0f, 300.0f, LIMIT) == LIMIT);
	CHECK(gimbal_gyro_brake(-19000.0f, 10.0f, 300.0f, LIMIT) == -LIMIT);
	/* the brake can bring a saturated output back inside */
	CHECK_NEAR(gimbal_gyro_brake(20000.0f, 5.0f, 300.0f, LIMIT), 18500.0f, 1e-3);
	/* exactly at the limit is kept */
	CHECK(gimbal_gyro_brake(19400.0f, -2.0f, 300.0f, LIMIT) == LIMIT);
	CHECK(gimbal_gyro_brake(-19400.0f, 2.0f, 300.0f, LIMIT) == -LIMIT);
}

static void test_step_response(void) {
	/* fixed 2 ms loop, tau 20 ms: y_n = 1 - (tau / (tau + dt))^n */
	const float tau = 0.02f;
	gyro_lpf_t f;
	uint32_t now = 1000u;
	double a = (double) tau / ((double) tau + 0.002);
	double pred = 1.0;
	float prev = 0.0f;
	float y = 0.0f;

	gyro_lpf_reset(&f);
	CHECK(gyro_lpf_step(&f, 0.0f, now, DT_NOM, tau) == 0.0f);	// seeds at 0
	for (int n = 1; n <= 50; n++) {
		now += 2000u;
		y = gyro_lpf_step(&f, 1.0f, now, DT_NOM, tau);
		pred *= a;
		CHECK_NEAR(y, 1.0 - pred, 1e-5);
		CHECK(y > prev && y < 1.0f);
		prev = y;
		if (n == 10) {	// t = tau: about 63 %
			CHECK(y > 0.60f && y < 0.64f);
		}
	}
	CHECK(y > 0.99f);	// 5 tau
}

static void test_step_response_jitter(void) {
	/* uneven loop times: each step uses its measured dt */
	static const uint32_t step_us[] = { 1500, 2500, 2000, 3000, 1000, 2200, 1800 };
	const float tau = 0.01f;
	gyro_lpf_t f;
	uint32_t now = 0xFFFFFF00u;	// wraps during the run
	double pred = 1.0;

	gyro_lpf_reset(&f);
	gyro_lpf_step(&f, 0.0f, now, DT_NOM, tau);
	for (int r = 0; r < 4; r++) {
		for (unsigned i = 0; i < sizeof step_us / sizeof step_us[0]; i++) {
			now += step_us[i];
			float y = gyro_lpf_step(&f, 1.0f, now, DT_NOM, tau);
			double dt = step_us[i] * 1e-6;
			pred *= (double) tau / ((double) tau + dt);
			CHECK_NEAR(y, 1.0 - pred, 1e-5);
		}
	}
}

/* With y = 0 and input 1, one step gives dt / (tau + dt): read dt back. */
static float dt_used(gyro_lpf_t *f, uint32_t now, float tau) {
	f->y = 0.0f;
	float y = gyro_lpf_step(f, 1.0f, now, DT_NOM, tau);
	return y * tau / (1.0f - y);
}

static void test_dt_guards(void) {
	const float tau = 0.01f;
	gyro_lpf_t f;

	gyro_lpf_reset(&f);
	gyro_lpf_step(&f, 0.0f, 5000u, DT_NOM, tau);
	CHECK_NEAR(dt_used(&f, 8000u, tau), 0.003, 1e-6);			// measured
	CHECK_NEAR(dt_used(&f, 8000u, tau), DT_NOM, 1e-6);		// 0: nominal
	CHECK_NEAR(dt_used(&f, 208000u, tau), DT_NOM, 1e-6);		// 200 ms: nominal
	CHECK_NEAR(dt_used(&f, 307999u, tau), 0.099999, 1e-6);	// just under 0.1 s
	f.last_us = 0xFFFFFC18u;									// 1000 us before the wrap
	CHECK_NEAR(dt_used(&f, 1000u, tau), 0.002, 1e-6);			// across the wrap
}

static void test_reset_seeds(void) {
	gyro_lpf_t f;

	gyro_lpf_reset(&f);
	CHECK(gyro_lpf_step(&f, 4.0f, 100u, DT_NOM, 0.05f) == 4.0f);	// no ramp from 0
	gyro_lpf_step(&f, 0.0f, 2100u, DT_NOM, 0.05f);
	gyro_lpf_reset(&f);
	CHECK(f.y == 0.0f && f.started == 0);
	CHECK(gyro_lpf_step(&f, -2.5f, 999999u, DT_NOM, 0.05f) == -2.5f);
}

int main(void) {
	test_kg_zero_is_today();
	test_tau_zero_is_passthrough();
	test_both_off_is_today_bit_for_bit();
	test_sign_opposes_motion();
	test_clamp();
	test_step_response();
	test_step_response_jitter();
	test_dt_guards();
	test_reset_seeds();
	return TEST_RESULT();
}
