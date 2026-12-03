/*
 * test_target_ff.c - the gimbal target-rate estimate and target feedforward
 * (tgt_rate_update(), tgt_rate_get(), tgt_rate_clamped(), gimbal_target_ff()
 * in darkstd/Core/utils/Src/gimbal_logic.c), used by gimbal_turn_ang()
 * (control_input_task.c) and calculate_direct_pitch() / yaw_control()
 * (gimbal_control_task.c):
 *     pitch: pitch_damped_output(pid + PITCH_CONST,
 *                gimbal_target_ff(gravity_ff, w, pitch_vel_ff,
 *                        pitch_friction_ff, PITCH_FRICTION_W0), ...)
 *     yaw:   gimbal_gyro_brake(gimbal_target_ff(rpm_pid.output, w,
 *                yaw_vel_ff, 0, 0), lpf(omega_g), yaw_gyro_kd, YAW_MAX_CURRENT)
 */

#include <math.h>
#include <stdint.h>
#include <string.h>

#include "test.h"
#include "gimbal_logic.h"
#include "pitch_logic.h"

#define TAU			0.03f		// GIMBAL_TGT_RATE_TAU
#define FRAME_DT	0.014f		// GIMBAL_TGT_RATE_NOMINAL_DT, one DR16 frame
#define FRAME_US	14000u
#define TIMEOUT_US	50000u		// GIMBAL_TGT_RATE_TIMEOUT_US
#define GIMBAL_US	2000u		// GIMBAL_DELAY
#define W0			0.05f		// PITCH_FRICTION_W0
#define LIMIT		20000.0f

static int same_bits(float a, float b) {
	return memcmp(&a, &b, sizeof a) == 0;
}

/* deterministic frame-time jitter, 10..18 ms */
static uint32_t lcg_state = 12345u;
static uint32_t jitter_us(void) {
	lcg_state = lcg_state * 1664525u + 1013904223u;
	return 10000u + (lcg_state >> 8) % 8001u;
}

static void test_steady_stick(void) {
	/* full yaw stick: REMOTE_YAW_SPEED 0.043 rad per frame = 3.07 rad/s */
	const float inc = 0.043f;
	const float w = inc / FRAME_DT;
	tgt_rate_t r;
	uint32_t now = 1000000u;

	tgt_rate_reset(&r);
	CHECK(tgt_rate_get(&r, now, TIMEOUT_US) == 0.0f);
	tgt_rate_update(&r, inc, now, FRAME_DT, TAU, TIMEOUT_US);
	/* first update starts from rest: one filter step */
	CHECK_NEAR(tgt_rate_get(&r, now, TIMEOUT_US), w * FRAME_DT / (TAU + FRAME_DT), 1e-4);
	for (int i = 0; i < 40; i++) {
		now += FRAME_US;
		tgt_rate_update(&r, inc, now, FRAME_DT, TAU, TIMEOUT_US);
	}
	CHECK_NEAR(tgt_rate_get(&r, now, TIMEOUT_US), w, 1e-4f * w);
	/* the gimbal task reads it every 2 ms between frames: held */
	for (uint32_t t = 0; t < FRAME_US; t += GIMBAL_US) {
		CHECK_NEAR(tgt_rate_get(&r, now + t, TIMEOUT_US), w, 1e-4f * w);
	}
	/* sign follows the increment */
	for (int i = 0; i < 40; i++) {
		now += FRAME_US;
		tgt_rate_update(&r, -inc, now, FRAME_DT, TAU, TIMEOUT_US);
	}
	CHECK_NEAR(tgt_rate_get(&r, now, TIMEOUT_US), -w, 1e-4f * w);
}

static void test_release(void) {
	/* steady stick, then released: zero increments every frame */
	const float inc = 0.020f;	// full pitch stick, 1.43 rad/s
	const float w = inc / FRAME_DT;
	tgt_rate_t r;
	uint32_t now = 0u - 40u * FRAME_US - 20000u;	// the release crosses the timer wrap

	tgt_rate_reset(&r);
	for (int i = 0; i < 40; i++) {
		tgt_rate_update(&r, inc, now, FRAME_DT, TAU, TIMEOUT_US);
		now += FRAME_US;
	}
	const uint32_t last_move = now - FRAME_US;
	float prev = tgt_rate_get(&r, last_move, TIMEOUT_US);
	CHECK_NEAR(prev, w, 1e-3f * w);

	/* first zero frame: one filter step towards 0 */
	tgt_rate_update(&r, 0.0f, now, FRAME_DT, TAU, TIMEOUT_US);
	CHECK_NEAR(tgt_rate_get(&r, now, TIMEOUT_US), prev * TAU / (TAU + FRAME_DT), 1e-3f * w);

	/* the gimbal task reads every 2 ms: falls monotonically, exactly 0 once
	 * 50 ms have passed since the last nonzero increment, and stays 0 */
	uint32_t frame_due = now + FRAME_US;
	int zero_seen = 0;
	for (uint32_t t = GIMBAL_US; t <= 200000u; t += GIMBAL_US) {
		uint32_t at = now + t;
		if (at - frame_due < 0x80000000u) {	// at >= frame_due, wrap-safe
			tgt_rate_update(&r, 0.0f, frame_due, FRAME_DT, TAU, TIMEOUT_US);
			frame_due += FRAME_US;
		}
		float v = tgt_rate_get(&r, at, TIMEOUT_US);
		CHECK(v <= prev && v >= 0.0f);
		prev = v;
		if (at - last_move > TIMEOUT_US) {
			CHECK(v == 0.0f);
			zero_seen = 1;
		}
	}
	CHECK(zero_seen);
	/* 0 within 50 ms + tau of release, as asked (in fact within 50 ms) */
	CHECK(tgt_rate_get(&r, last_move + TIMEOUT_US + (uint32_t) (TAU * 1e6f), TIMEOUT_US) == 0.0f);

	/* moving again starts from rest, not from the old y */
	tgt_rate_update(&r, inc, frame_due, FRAME_DT, TAU, TIMEOUT_US);
	CHECK_NEAR(tgt_rate_get(&r, frame_due, TIMEOUT_US), w * FRAME_DT / (TAU + FRAME_DT), 1e-3f * w);
}

static void test_remote_stall(void) {
	/* no gimbal_turn_ang() calls at all (remote lost, SBC mode): held, then
	 * exactly 0 after the timeout, and a later timer wrap doesn't revive it */
	tgt_rate_t r;
	uint32_t now = 5000u;

	tgt_rate_reset(&r);
	for (int i = 0; i < 30; i++) {
		now += FRAME_US;
		tgt_rate_update(&r, 0.03f, now, FRAME_DT, TAU, TIMEOUT_US);
	}
	float held = tgt_rate_get(&r, now, TIMEOUT_US);
	CHECK(held > 2.0f);
	CHECK(tgt_rate_get(&r, now + TIMEOUT_US, TIMEOUT_US) == held);
	CHECK(tgt_rate_get(&r, now + TIMEOUT_US + 1u, TIMEOUT_US) == 0.0f);
	CHECK(r.moving == 0);
	CHECK(tgt_rate_get(&r, now + 10u, TIMEOUT_US) == 0.0f);	// a wrap later
	/* the writer also restarts from 0 after a stall */
	tgt_rate_t s;
	tgt_rate_reset(&s);
	tgt_rate_update(&s, 0.03f, 100000u, FRAME_DT, TAU, TIMEOUT_US);
	tgt_rate_update(&s, 0.03f, 114000u, FRAME_DT, TAU, TIMEOUT_US);
	tgt_rate_update(&s, 0.0f, 300000u, FRAME_DT, TAU, TIMEOUT_US);	// 186 ms later
	CHECK(s.moving == 0 && s.y == 0.0f);
	CHECK(tgt_rate_get(&s, 300000u, TIMEOUT_US) == 0.0f);
}

static void test_jitter_mouse(void) {
	/* mouse: counts pile up over the frame, so the increment is w * dt. The
	 * measured dt makes the estimate exact whatever the frame timing,
	 * including across the timer wrap. */
	const float w = -2.2f;
	tgt_rate_t r;
	uint32_t now = 0xFFF00000u;

	tgt_rate_reset(&r);
	tgt_rate_update(&r, w * FRAME_DT, now, FRAME_DT, TAU, TIMEOUT_US);
	for (int i = 0; i < 400; i++) {
		uint32_t d = jitter_us();
		now += d;
		tgt_rate_update(&r, w * (float) d * 1e-6f, now, FRAME_DT, TAU, TIMEOUT_US);
		if (i > 40) {
			CHECK_NEAR(tgt_rate_get(&r, now, TIMEOUT_US), w, 1e-3f * -w);
		}
	}
}

static void test_jitter_stick(void) {
	/* stick: a fixed increment per frame, frames 10..18 ms apart. The
	 * target really moves at inc / dt for each frame; the estimate's time
	 * average is within 2 % of the true average rate and every sample lies
	 * between the slowest and fastest frame rates. */
	const float inc = 0.043f;
	tgt_rate_t r;
	uint32_t now = 777u;
	double angle = 0.0, t_total = 0.0, est_int = 0.0;

	tgt_rate_reset(&r);
	tgt_rate_update(&r, inc, now, FRAME_DT, TAU, TIMEOUT_US);
	for (int i = 0; i < 60; i++) {	// settle
		uint32_t d = jitter_us();
		now += d;
		tgt_rate_update(&r, inc, now, FRAME_DT, TAU, TIMEOUT_US);
	}
	for (int i = 0; i < 2000; i++) {
		uint32_t d = jitter_us();
		float v = tgt_rate_get(&r, now, TIMEOUT_US);	// held until the next frame
		CHECK(v >= inc / 0.018f - 1e-3f && v <= inc / 0.010f + 1e-3f);
		est_int += (double) v * d * 1e-6;
		now += d;
		angle += (double) inc;
		t_total += d * 1e-6;
		tgt_rate_update(&r, inc, now, FRAME_DT, TAU, TIMEOUT_US);
	}
	double true_rate = angle / t_total;
	CHECK_NEAR(est_int / t_total, true_rate, 0.02 * true_rate);
}

static void test_dt_guards(void) {
	/* raw = inc / dt; with tau 0 the estimate is raw, so dt can be read off */
	tgt_rate_t r;

	tgt_rate_reset(&r);
	tgt_rate_update(&r, 0.014f, 1000u, FRAME_DT, 0.0f, TIMEOUT_US);
	CHECK_NEAR(r.y, 1.0, 1e-5);								// first: nominal
	tgt_rate_update(&r, 0.010f, 11000u, FRAME_DT, 0.0f, TIMEOUT_US);
	CHECK_NEAR(r.y, 1.0, 1e-5);								// 10 ms measured
	tgt_rate_update(&r, 0.014f, 11500u, FRAME_DT, 0.0f, TIMEOUT_US);
	CHECK_NEAR(r.y, 1.0, 1e-5);								// 0.5 ms: nominal
	tgt_rate_update(&r, 0.001f, 12500u, FRAME_DT, 0.0f, TIMEOUT_US);
	CHECK_NEAR(r.y, 1.0, 1e-4);								// 1 ms measured
	tgt_rate_update(&r, 0.014f, 12500u, FRAME_DT, 0.0f, TIMEOUT_US);
	CHECK_NEAR(r.y, 1.0, 1e-5);								// 0: nominal
	tgt_rate_update(&r, 0.014f, 212500u, FRAME_DT, 0.0f, TIMEOUT_US);
	CHECK_NEAR(r.y, 1.0, 1e-5);								// 200 ms: nominal
	r.last_us = 0xFFFFE0C0u;								// 8000 us before the wrap
	tgt_rate_update(&r, 0.016f, 8000u, FRAME_DT, 0.0f, TIMEOUT_US);
	CHECK_NEAR(r.y, 1.0, 1e-4);								// 16 ms across the wrap
}

static void test_reset(void) {
	tgt_rate_t r;

	tgt_rate_reset(&r);
	for (int i = 0; i < 20; i++) {
		tgt_rate_update(&r, 0.04f, 1000u + (uint32_t) i * FRAME_US, FRAME_DT, TAU, TIMEOUT_US);
	}
	CHECK(tgt_rate_get(&r, 1000u + 19u * FRAME_US, TIMEOUT_US) > 2.0f);
	tgt_rate_reset(&r);
	CHECK(r.y == 0.0f && r.started == 0 && r.moving == 0);
	CHECK(tgt_rate_get(&r, 1000u + 19u * FRAME_US, TIMEOUT_US) == 0.0f);
}

static void test_clamped(void) {
	const float lo = -0.35f, hi = 0.686f;	// PITCH_MIN_ANG, PITCH_MAX_ANG

	CHECK(tgt_rate_clamped(1.4f, 0.2f, lo, hi) == 1.4f);		// inside
	CHECK(tgt_rate_clamped(-1.4f, 0.2f, lo, hi) == -1.4f);
	CHECK(tgt_rate_clamped(1.4f, hi, lo, hi) == 0.0f);		// into the top
	CHECK(tgt_rate_clamped(-1.4f, hi, lo, hi) == -1.4f);		// away from it
	CHECK(tgt_rate_clamped(-1.4f, lo, lo, hi) == 0.0f);		// into the bottom
	CHECK(tgt_rate_clamped(1.4f, lo, lo, hi) == 1.4f);
	CHECK(tgt_rate_clamped(0.0f, hi, lo, hi) == 0.0f);
}

static void test_ff_shape(void) {
	/* velocity term */
	CHECK_NEAR(gimbal_target_ff(100.0f, 2.0f, 3500.0f, 0.0f, W0), 7100.0f, 1e-3);
	CHECK_NEAR(gimbal_target_ff(0.0f, -1.5f, 3160.0f, 0.0f, 0.0f), -4740.0f, 1e-3);
	/* friction: smoothed sign over |w| < W0, full beyond */
	CHECK(gimbal_target_ff(0.0f, 0.0f, 0.0f, 3000.0f, W0) == 0.0f);
	CHECK_NEAR(gimbal_target_ff(0.0f, 0.025f, 0.0f, 3000.0f, W0), 1500.0f, 1e-2);
	CHECK_NEAR(gimbal_target_ff(0.0f, -0.0125f, 0.0f, 3000.0f, W0), -750.0f, 1e-2);
	CHECK_NEAR(gimbal_target_ff(0.0f, 0.05f, 0.0f, 3000.0f, W0), 3000.0f, 1e-2);
	CHECK(gimbal_target_ff(0.0f, 1.4f, 0.0f, 3000.0f, W0) == 3000.0f);
	CHECK(gimbal_target_ff(0.0f, -30.0f, 0.0f, 3000.0f, W0) == -3000.0f);
	/* w0 <= 0: the plain sign */
	CHECK(gimbal_target_ff(0.0f, 1e-6f, 0.0f, 2500.0f, 0.0f) == 2500.0f);
	CHECK(gimbal_target_ff(0.0f, -1e-6f, 0.0f, 2500.0f, -1.0f) == -2500.0f);
	CHECK(gimbal_target_ff(0.0f, 0.0f, 0.0f, 2500.0f, 0.0f) == 0.0f);
	/* both */
	CHECK_NEAR(gimbal_target_ff(-200.0f, 1.0f, 3500.0f, 3000.0f, W0), 6300.0f, 1e-2);
}

static void test_gains_zero_is_today(void) {
	/* all gains 0 = today's output, bit for bit, whatever the target rate */
	static const float U[] = { 0.0f, -0.0f, 1234.5f, -987.25f, 19999.0f, -20000.0f, 1e-7f, 3.4e-39f, 25000.0f };
	static const float W[] = { 0.0f, -0.0f, 0.01f, 3.07f, -1.43f, INFINITY, -INFINITY, NAN };
	static const float RATE[] = { 0.0f, 0.37f, -5.0f, 34.9f };

	for (unsigned i = 0; i < sizeof U / sizeof U[0]; i++) {
		for (unsigned k = 0; k < sizeof W / sizeof W[0]; k++) {
			CHECK(same_bits(gimbal_target_ff(U[i], W[k], 0.0f, 0.0f, W0), U[i]));
			for (unsigned j = 0; j < sizeof RATE / sizeof RATE[0]; j++) {
				/* pitch: gravity_ff (U[i] here) through the FF, any brake gain */
				CHECK(same_bits(pitch_damped_output(-321.0f,
						gimbal_target_ff(U[i], W[k], 0.0f, 0.0f, W0), RATE[j], 3500.0f, LIMIT),
						pitch_damped_output(-321.0f, U[i], RATE[j], 3500.0f, LIMIT)));
				/* yaw: rpm_pid.output through the FF, then the brake */
				CHECK(same_bits(gimbal_gyro_brake(
						gimbal_target_ff(U[i], W[k], 0.0f, 0.0f, 0.0f), RATE[j], 2200.0f, LIMIT),
						gimbal_gyro_brake(U[i], RATE[j], 2200.0f, LIMIT)));
			}
		}
	}
}

static void test_ff_cancels_brake_at_steady_rate(void) {
	/* steady target ramp at w, turret following: target rate = gyro = w.
	 * VEL_FF = Kg with the brake on gives the both-off output. */
	static const float W[] = { 0.5f, 1.43f, 3.07f, -3.07f };
	static const float U[] = { 0.0f, 960.0f * 3.07f, -1500.0f };

	for (unsigned k = 0; k < sizeof W / sizeof W[0]; k++) {
		for (unsigned i = 0; i < sizeof U / sizeof U[0]; i++) {
			float yaw = gimbal_gyro_brake(gimbal_target_ff(U[i], W[k], 2200.0f, 0.0f, 0.0f),
					W[k], 2200.0f, LIMIT);
			CHECK_NEAR(yaw, gimbal_gyro_brake(U[i], W[k], 0.0f, LIMIT), 1e-2);
			float pit = pitch_damped_output(U[i],
					gimbal_target_ff(500.0f, W[k], 3500.0f, 0.0f, W0), W[k], 3500.0f, LIMIT);
			CHECK_NEAR(pit, pitch_damped_output(U[i], 500.0f, W[k], 0.0f, LIMIT), 1e-2);
		}
	}
}

/* Closed loop: J dw/dt = u - c w (GM6020 voltage in, natural damping c),
 * P control on the heading error every 2 ms, stick target stepping once per
 * 14 ms frame through the estimator, as in the firmware. Returns the mean
 * error and mean output over the last 100 frames of a 3 s ramp. */
typedef struct {
	float e;
	float u;
} ss_t;

static ss_t ramp_sim(float kp, float c, float kg, float kv, float w) {
	const double J = 5.0;
	const float inc = w * FRAME_DT;
	double th = 0.0, om = 0.0, target = 0.0;
	double e_sum = 0.0, u_sum = 0.0;
	int n = 0;
	tgt_rate_t r;
	uint32_t now = 0u;

	tgt_rate_reset(&r);
	for (int step = 0; step < 1500; step++) {	// 3 s
		if (now % FRAME_US == 0u) {
			target += (double) inc;	// gimbal_turn_ang()
			tgt_rate_update(&r, inc, now, FRAME_DT, TAU, TIMEOUT_US);
		}
		float e = (float) (target - th);
		float u_pid = kp * e;
		if (u_pid > LIMIT) u_pid = LIMIT;
		if (u_pid < -LIMIT) u_pid = -LIMIT;
		float u = gimbal_gyro_brake(gimbal_target_ff(u_pid,
				tgt_rate_get(&r, now, TIMEOUT_US), kv, 0.0f, 0.0f),
				(float) om, kg, LIMIT);
		if (step >= 800) {	// last 700 steps = 100 frames
			e_sum += (double) e;
			u_sum += (double) u;
			n++;
		}
		for (int s = 0; s < 20; s++) {	// plant, 100 us substeps
			om += ((double) u - (double) c * om) / J * 1e-4;
			th += om * 1e-4;
		}
		now += GIMBAL_US;
	}
	return (ss_t) { (float) (e_sum / n), (float) (u_sum / n) };
}

static void test_closed_loop_ramp(void) {
	/* yaw: KP 15000, c 960 (measured 14 Nov), Kg 2200, 3.07 rad/s */
	const float kp = 15000.0f, c = 960.0f, kg = 2200.0f, w = 3.07f;
	ss_t off = ramp_sim(kp, c, 0.0f, 0.0f, w);
	ss_t brake = ramp_sim(kp, c, kg, 0.0f, w);
	ss_t both = ramp_sim(kp, c, kg, kg, w);
	ss_t full = ramp_sim(kp, c, kg, c + kg, w);

	/* the lag the prompt describes: e ~ (c + Kg) * w / KP, ~0.6 rad */
	CHECK_NEAR(off.e, c * w / kp, 0.03f * c * w / kp);
	CHECK_NEAR(brake.e, (c + kg) * w / kp, 0.03f * (c + kg) * w / kp);
	CHECK(brake.e > 0.6f);
	/* VEL_FF = Kg with the brake on: same steady state as both off */
	CHECK_NEAR(both.e, off.e, 0.01f * off.e);
	CHECK_NEAR(both.u, off.u, 0.01f * off.u);
	CHECK_NEAR(off.u, c * w, 0.01f * c * w);
	/* VEL_FF = c + Kg: no steady lag at all */
	CHECK(fabsf(full.e) < 0.02f * brake.e);

	/* pitch numbers: KP 50000, Kg 3500 (c here is a guess, not measured) */
	ss_t p_off = ramp_sim(50000.0f, 500.0f, 0.0f, 0.0f, 1.43f);
	ss_t p_both = ramp_sim(50000.0f, 500.0f, 3500.0f, 3500.0f, 1.43f);
	CHECK_NEAR(p_both.e, p_off.e, 0.01f * p_off.e);
	CHECK_NEAR(p_both.u, p_off.u, 0.01f * p_off.u);
}

int main(void) {
	test_steady_stick();
	test_release();
	test_remote_stall();
	test_jitter_mouse();
	test_jitter_stick();
	test_dt_guards();
	test_reset();
	test_clamped();
	test_ff_shape();
	test_gains_zero_is_today();
	test_ff_cancels_brake_at_steady_rate();
	test_closed_loop_ramp();
	return TEST_RESULT();
}
