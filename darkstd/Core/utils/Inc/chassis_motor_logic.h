/*
 * chassis_motor_logic.h
 *
 * Todo 8: helpers for the chassis wheel motors (M3508 on C620s, or DM-S3519 on
 * DM3520 drivers in 1-to-4 mode). Pure functions only (no HAL, no FreeRTOS,
 * no globals), same pattern as spin_logic.h, so the host test in
 * tests/test_chassis_motor.c can compile them with the PC's gcc.
 *
 * Wheel speeds are rotor-equivalent rpm (output rpm * gearbox), the unit the
 * rest of the chassis code already uses for the M3508.
 */

#ifndef UTILS_INC_CHASSIS_MOTOR_LOGIC_H_
#define UTILS_INC_CHASSIS_MOTOR_LOGIC_H_

#include <stdint.h>

/* Raw DM3519 speed field -> rotor-equivalent rpm: raw_speed * scale, rounded
 * to the nearest integer (halves away from zero) and saturated to the int16
 * range. A non-finite result gives 0. */
int16_t dm3519_rotor_rpm(int16_t raw_speed, float scale);

/* If the largest |rpm[i]| is above limit, scale all four by limit / peak, so
 * the drive direction is kept (clamping each wheel alone would turn a strafe
 * into a curve). Below the limit nothing changes. limit <= 0 or NaN sets all
 * four to 0. */
void chassis_scale_to_limit(float rpm[4], float limit);

/* 1 if all four wheels reported within timeout_us of now_us, else 0.
 * last_us[i] == 0 means wheel i has never reported: stale.
 * Wrap-safe across the 32-bit microsecond timer. A timestamp up to timeout_us
 * AHEAD of now_us ((int32_t)(now_us - last_us) < 0: the CAN interrupt wrote it
 * after now_us was read) counts as fresh; further ahead than that it can only
 * be a very old timestamp that has wrapped round, so it is stale. */
uint8_t chassis_feedback_fresh(const uint32_t last_us[4], uint32_t now_us,
		uint32_t timeout_us);

/* Non-finite -> 0, otherwise clamped to [0, 1]. */
float clamp_unit(float x);

#endif /* UTILS_INC_CHASSIS_MOTOR_LOGIC_H_ */
