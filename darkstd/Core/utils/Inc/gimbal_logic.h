/*
 * gimbal_logic.h
 *
 * Gyro brake, gyro low-pass, target-rate and target feedforward helpers for
 * yaw_control() and calculate_direct_pitch() (gimbal_control_task.c) and
 * gimbal_turn_ang() (control_input_task.c). Pure functions only (no HAL, no
 * FreeRTOS, no globals), same pattern as pitch_logic.h, so the host tests in
 * tests/test_gyro_brake.c and tests/test_target_ff.c can compile them with
 * the PC's gcc.
 */

#ifndef UTILS_INC_GIMBAL_LOGIC_H_
#define UTILS_INC_GIMBAL_LOGIC_H_

#include <stdint.h>

/* Loop output with a gyro brake:
 *     u - kg * rate,  clamped to +/-limit
 * u: the loop output before the brake. rate: gyro rate, rad/s, with the
 * same sign as the motion a positive u causes, so kg > 0 opposes the motion.
 * kg: output counts per rad/s.
 * kg == 0 skips the term, so the result is clamp(u): exactly u when u is
 * already inside the limit, even with a NaN or infinite rate. */
float gimbal_gyro_brake(float u, float rate, float kg, float limit);

/* First-order low-pass on a gyro rate, timed with a microsecond clock. */
typedef struct {
	float y;			// filtered rate, rad/s
	uint32_t last_us;	// clock at the last step
	uint8_t started;	// 0: the next step seeds y with its input
} gyro_lpf_t;

/* The next gyro_lpf_step() starts from its own input (no stale state). */
void gyro_lpf_reset(gyro_lpf_t *f);

/* One filter step. dt = now_us - last_us (unsigned, so safe across the
 * timer wrap) in seconds, when started and 0 < dt < 0.1 s; else nominal_dt.
 * The first step after a reset seeds y = x. Then lpf1_step(&y, x, dt, tau)
 * (spin_logic.c): tau <= 0 returns x exactly, so the filter is off. */
float gyro_lpf_step(gyro_lpf_t *f, float x, uint32_t now_us, float nominal_dt,
		float tau);

/* Target rate of one gimbal axis, rad/s, estimated from the operator's
 * target increments (gimbal_turn_ang(), once per DR16 frame) for the
 * velocity and friction feedforward. Each update: raw = increment / dt,
 * low-passed with tau. "Moving" means a nonzero increment within the last
 * timeout_us; when not moving the rate is exactly 0 and the filter restarts
 * from 0. A zero increment still steps the filter, so on stick release the
 * rate decays with tau and is 0 at the latest timeout_us after the last
 * nonzero increment. */
typedef struct {
	float y;				// filtered target rate, rad/s
	uint32_t last_us;		// clock at the last update
	uint32_t last_move_us;	// clock at the last nonzero increment
	uint8_t started;		// 0: no update since the reset
	uint8_t moving;			// 0: no nonzero increment within the timeout
} tgt_rate_t;

/* Rate 0, next update starts from rest. */
void tgt_rate_reset(tgt_rate_t *r);

/* One increment inc (rad) at now_us. dt = now_us - last_us (unsigned, safe
 * across the timer wrap) in seconds, when started and 1 ms <= dt < 0.1 s;
 * else nominal_dt (the DR16 frame period). tau <= 0: no filter. */
void tgt_rate_update(tgt_rate_t *r, float inc, uint32_t now_us,
		float nominal_dt, float tau, uint32_t timeout_us);

/* The rate at now_us: y while moving, else exactly 0. Clears moving once
 * the timeout has passed, so a later timer wrap can't bring y back. */
float tgt_rate_get(tgt_rate_t *r, uint32_t now_us, uint32_t timeout_us);

/* The rate the feedforward should use when the target sits on a clamp: 0 if
 * target >= hi and w > 0, or target <= lo and w < 0 (the clamp stops the
 * target there, so feeding w forward would push into the limit), else w. */
float tgt_rate_clamped(float w, float target, float lo, float hi);

/* Target feedforward:
 *     u + kv * w + kf * s(w),  s(w) = w / w0 clamped to +/-1
 * w: target rate, rad/s. kv: output counts per rad/s. kf: output counts
 * (the friction to break away from). s() is a sign smoothed over
 * |w| < w0 (rad/s), so a target at rest gets no friction push; w0 <= 0 uses
 * the plain sign. kv == 0 and kf == 0 returns u exactly. No clamp: the
 * caller's clamp follows. */
float gimbal_target_ff(float u, float w, float kv, float kf, float w0);

#endif /* UTILS_INC_GIMBAL_LOGIC_H_ */
