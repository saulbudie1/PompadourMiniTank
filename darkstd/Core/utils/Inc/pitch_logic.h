/*
 * pitch_logic.h
 *
 * Pitch output helpers for calculate_direct_pitch() (gimbal_control_task.c,
 * PITCH_SINGLE_PID_LOOP). Pure function only (no HAL, no FreeRTOS, no
 * globals), same pattern as spin_logic.h, so the host test in
 * tests/test_pitch_damping.c can compile it with the PC's gcc.
 */

#ifndef UTILS_INC_PITCH_LOGIC_H_
#define UTILS_INC_PITCH_LOGIC_H_

#include <stdint.h>

/* Pitch gravity feedforward, GM6020 voltage counts:
 *     k_cos * cos(pit) + k_sin * sin(pit)
 * pit: imu_heading.pit (rad, nose-up positive). k_cos, k_sin:
 * PITCH_GRAVITY_FF_COS / PITCH_GRAVITY_FF_SIN. Controller frame (barrel-up
 * positive, before PITCH_MOTOR_DIR). k_sin 0 is the old single-term
 * PITCH_GRAVITY_FF * cos(pit); both 0 give 0. */
float pitch_gravity_ff(float pit, float k_cos, float k_sin);

/* Pitch motor output with gyro-rate damping:
 *     u = pid_out + ff - kg * gyro_rate,  clamped to +/-limit
 * pid_out: the angle PID's output plus PITCH_CONST. ff: the gravity
 * feedforward, pitch_gravity_ff(). All in the controller frame (barrel-up
 * positive); calculate_direct_pitch() applies PITCH_MOTOR_DIR after. gyro_rate:
 * imu_heading.gyro_raw_pitch, rad/s, same sign as d(imu_heading.pit)/dt
 * (nose-up positive), so kg > 0 opposes the barrel's motion. kg: GM6020
 * voltage counts per rad/s.
 * kg == 0 skips the term, so the result is exactly today's
 * clamp(pid_out + ff), even with a NaN or infinite gyro reading. The clamp
 * is today's: below -limit -> -limit, above limit -> limit. */
float pitch_damped_output(float pid_out, float ff, float gyro_rate, float kg,
		float limit);

/* Allowed pitch target range, IMU frame (rad of imu_heading.pit). */
typedef struct {
	float min;
	float max;
} pitch_range_t;

/* Pitch target range from the encoder limits (PITCH_ENC_LIMITS,
 * calculate_direct_pitch() in gimbal_control_task.c). The encoder reads the
 * barrel against the chassis, the IMU against the world, so on a tilted
 * chassis the IMU limits alone can drive the barrel into a stop.
 *   imu_pit:  imu_heading.pit now
 *   adj_ang:  pitch_motor.angle_data.adj_ang now
 *   enc_min, enc_max: PITCH_ENC_MIN / PITCH_ENC_MAX, raw adj_ang (rad) at
 *             the stops (minus a margin), enc_min < enc_max whatever the sign
 *   enc_sign: PITCH_ENC_SIGN, +1 if adj_ang rises when imu_heading.pit
 *             rises, -1 if it falls (anything < 0 counts as -1, else +1)
 *   imu_min, imu_max: PITCH_MIN_ANG / PITCH_MAX_ANG
 * A target t moves the encoder to adj_ang + sign * (t - imu_pit), so the
 * encoder range in the IMU frame is
 *   imu_pit + (enc_min - adj_ang) / sign .. imu_pit + (enc_max - adj_ang) / sign
 * with the ends swapped for sign -1. Returns that range intersected with
 * [imu_min, imu_max]; if they don't overlap, the encoder range alone (the
 * stops are hard, the IMU limits are not). */
pitch_range_t pitch_enc_target_range(float imu_pit, float adj_ang,
		float enc_min, float enc_max, int8_t enc_sign, float imu_min,
		float imu_max);

/* target clamped into r (r.min <= r.max). */
float pitch_clamp_target(float target, pitch_range_t r);

#endif /* UTILS_INC_PITCH_LOGIC_H_ */
