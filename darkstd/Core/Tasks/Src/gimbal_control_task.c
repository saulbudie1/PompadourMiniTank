/*
 * gimbal_control_task.c
 *
 *  Created on: Jan 1, 2022
 *      Author: wx
 */

/* Private includes ----------------------------------------------------------*/
#include <math.h>
#include "board_lib.h"
#include "gimbal_control_task.h"
#include "INS_task.h"
#include "imu_processing_task.h"
#include "control_input_task.h"
#include "motor_control.h"
#include "typedefs.h"
#include "motor_config.h"
#include "spin_logic.h"
#include "pitch_logic.h"
#include "gimbal_logic.h"
#include "movement_control_task.h"

/* Two-term pitch gravity feedforward (PITCH_GRAVITY_FF_COS/_SIN). A config
 * with the old single-term PITCH_GRAVITY_FF gets it as the cos term. */
#if defined(PITCH_GRAVITY_FF) && defined(PITCH_GRAVITY_FF_COS)
#error "PITCH_GRAVITY_FF is the old name of PITCH_GRAVITY_FF_COS: define only one"
#endif
#ifndef PITCH_GRAVITY_FF_COS
#ifdef PITCH_GRAVITY_FF
#define PITCH_GRAVITY_FF_COS	PITCH_GRAVITY_FF
#else
#define PITCH_GRAVITY_FF_COS	0	// configs without pitch gravity feedforward
#endif
#endif
#ifndef PITCH_GRAVITY_FF_SIN
#define PITCH_GRAVITY_FF_SIN	0
#endif
#ifndef PITCH_MOTOR_DIR
#define PITCH_MOTOR_DIR		1	// configs where positive pitch voltage lifts the barrel
#endif
#ifndef PITCH_GYRO_KD
#define PITCH_GYRO_KD		0	// configs without pitch gyro damping
#endif
#ifndef YAW_GYRO_KD
#define YAW_GYRO_KD			0	// configs without the yaw gyro brake
#endif
#ifndef PITCH_GYRO_LPF_TAU
#define PITCH_GYRO_LPF_TAU	0	// pitch brake gyro unfiltered
#endif
#ifndef YAW_GYRO_LPF_TAU
#define YAW_GYRO_LPF_TAU	0	// yaw brake gyro unfiltered
#endif
#ifndef PITCH_VEL_FF
#define PITCH_VEL_FF		0	// configs without target-velocity feedforward
#endif
#ifndef PITCH_FRICTION_FF
#define PITCH_FRICTION_FF	0	// configs without pitch friction feedforward
#endif
#ifndef PITCH_FRICTION_W0
#define PITCH_FRICTION_W0	0.05f
#endif
#ifndef YAW_VEL_FF
#define YAW_VEL_FF			0
#endif
#if defined(PITCH_ENC_LIMITS) && !defined(PITCH_SINGLE_PID_LOOP)
#error "PITCH_ENC_LIMITS is only applied in the PITCH_SINGLE_PID_LOOP path"
#endif

/* Gyro brake gains and gyro low-pass time constants, see PITCH_GYRO_KD,
 * YAW_GYRO_KD, PITCH_GYRO_LPF_TAU and YAW_GYRO_LPF_TAU. Set once here and
 * never rewritten, so a live write from the debugger or bench GUI sticks. */
volatile float pitch_gyro_kd = PITCH_GYRO_KD;
volatile float yaw_gyro_kd = YAW_GYRO_KD;
volatile float pitch_gyro_lpf_tau = PITCH_GYRO_LPF_TAU;
volatile float yaw_gyro_lpf_tau = YAW_GYRO_LPF_TAU;
/* Target feedforward gains, see PITCH_VEL_FF, PITCH_FRICTION_FF and
 * YAW_VEL_FF. Same rule: set once here, live-writable. */
volatile float pitch_vel_ff = PITCH_VEL_FF;
volatile float pitch_friction_ff = PITCH_FRICTION_FF;
volatile float yaw_vel_ff = YAW_VEL_FF;

/* Private variables ---------------------------------------------------------*/
static float prev_yaw;

// Gyro low-pass state for the two brakes, reset while the gimbal is off
static gyro_lpf_t pitch_gyro_lpf;
static gyro_lpf_t yaw_gyro_lpf;

// Chassis-rate estimate for the yaw feedforward, see yaw_chassis_rate_ff()
static float yaw_ff_omega_c_filt;
static uint32_t yaw_ff_last_us;
static uint8_t yaw_ff_started;

#ifdef YAW_FEEDFORWARD
static pid_data_t g_yaw_ff_pid = {
			.kp = YAW_FF_SPD_KP,
			.ki = YAW_FF_SPD_KI,
			.kd = YAW_FF_SPD_KD,
			.int_max = YAW_FF_INT_MAX,
			.max_out = YAW_FF_MAX_OUTPUT
};
#endif

/* External variables --------------------------------------------------------*/
// non DM motors
motor_data_t yaw_motor;
motor_data_t pitch_motor;
// normal motors (non DM, non LK)

/* Private function prototypes -----------------------------------------------*/
void yaw_init();
void pitch_init();
void send_current_to_yaw_motor();
void send_current_to_gimbal_motors();

void gimbal_control(motor_data_t *pitch_motor, motor_data_t *yaw_motor);
void pitch_control(motor_data_t *pitch_motor);
void calculate_direct_pitch(motor_data_t *pitch_motor);
uint8_t limit_pitch(float *rel_pitch_angle, motor_data_t *pitch_motor);
void yaw_control(motor_data_t *yaw_motor);
void gimbal_angle_control(motor_data_t *pitch_motor, motor_data_t *yaw_motor);
static void gimbal_pid_reset(pid_data_t *pid);
static void yaw_chassis_rate_ff(motor_data_t *yaw_motor, float omega_g);
static void yaw_ff_reset(void);
#ifdef IMU_GYRO_CORRECTION
static uint8_t gimbal_robot_still(void);
#endif

/* Private user code ---------------------------------------------------------*/

/* Clear a PID's stored state (both errors, integral, output and the
 * initialized flag). Called every cycle while the gimbal is disabled, so that
 * when it is re-enabled the first speed_pid() call re-seeds its timestamp
 * instead of using dt = the whole time the gimbal was off. */
static void gimbal_pid_reset(pid_data_t *pid) {
	pid_reset(pid);
}

/* Same idea for the feedforward's chassis-rate filter and its timestamp. */
static void yaw_ff_reset(void) {
	yaw_ff_omega_c_filt = 0.0f;
	yaw_ff_started = 0;
}

/* Spinspin chassis-rate feedforward (docs/SPINSPIN_SPEC.md 2.1). Call after
 * the yaw PID has set yaw_motor->output.
 *
 * Estimates the chassis yaw rate as omega_c = omega_g - omega_rel (gimbal
 * gyro minus yaw encoder rate), low-passes it, and with YAW_FF_ENABLE adds
 * YAW_FF_GAIN * (-omega_c) to the yaw output, so the yaw motor turns the
 * gimbal against the chassis instead of waiting for a heading error to build
 * up. The estimate runs either way so it can be watched in spin_dbg.
 *
 * YAW_FF_GAIN is positive when a positive yaw output turns the gimbal CCW
 * relative to the chassis, which is what the yaw PID (positive KP on a
 * CCW-positive heading error) already relies on.
 *
 * omega_g: the gimbal's world-vertical yaw rate, rad/s, from yaw_control()
 * (computed once there and shared with the yaw gyro brake). */
static void yaw_chassis_rate_ff(motor_data_t *yaw_motor, float omega_g) {
	// measured loop time: yaw_control() skips cycles with no new IMU sample
	uint32_t now = get_microseconds();
	float dt = GIMBAL_DELAY * 1e-3f;
	if (yaw_ff_started) {
		float measured = (float) (now - yaw_ff_last_us) * 1e-6f;
		if (measured > 0.0f && measured < 0.1f) {
			dt = measured;
		}
	}
	yaw_ff_last_us = now;
	yaw_ff_started = 1;

#ifdef BENCH_NO_MOTORS
	float theta = 0.0f;
	float omega_rel = 0.0f;
#else
	float theta = yaw_motor->angle_data.adj_ang;
	// raw_data.rpm, not angle_data.hires_rpm: SPEED_LPF is 0 so rpm is the
	// unfiltered motor speed, and the hires_rpm maths looks wrong
	float omega_rel = spin_omega_rel(yaw_motor->raw_data.rpm, YAW_REL_GEAR);
#endif
	float omega_c_raw = spin_chassis_rate(omega_g, omega_rel);
	float omega_c_filt = lpf1_step(&yaw_ff_omega_c_filt, omega_c_raw, dt,
			YAW_FF_TAU);
	float ff_out = 0.0f;

#ifdef YAW_FF_ENABLE
	ff_out = spin_yaw_ff(omega_c_filt, YAW_FF_GAIN);
	yaw_motor->output += ff_out;
	// the PID clamps only its own output; clamp the sum too
	if (yaw_motor->output > YAW_MAX_CURRENT) {
		yaw_motor->output = YAW_MAX_CURRENT;
	} else if (yaw_motor->output < -YAW_MAX_CURRENT) {
		yaw_motor->output = -YAW_MAX_CURRENT;
	}
#endif

	spin_dbg.theta = theta;
	spin_dbg.omega_rel = omega_rel;
	spin_dbg.omega_c_raw = omega_c_raw;
	spin_dbg.omega_c_filt = omega_c_filt;
	spin_dbg.ff_out = ff_out;
	spin_dbg.heading_err = gimbal_ctrl_data.delta_yaw;
}

void gimbal_control_task(void *argument) {
	TickType_t start_time;
	pitch_init();
	yaw_init();

	while (1) {
#if PITCH_MOTOR_TYPE == TYPE_LK_MG5010E_SPD || \
    PITCH_MOTOR_TYPE == TYPE_LK_MG5010E_ANG || \
    PITCH_MOTOR_TYPE == TYPE_LK_MG5010E_MULTI_ANG
		lk_read_motor_sang(&pitch_motor);
#endif
		start_time = xTaskGetTickCount();

		if (gimbal_ctrl_data.enabled) {
			if (gimbal_ctrl_data.imu_mode) {
				gimbal_control(&pitch_motor, &yaw_motor);
			} else {
				gimbal_angle_control(&pitch_motor, &yaw_motor);
			}
		} else {
			// set gimbal motor outputs to 0
#if YAW_MOTOR_TYPE == TYPE_DM4310_MIT
			dm_yaw_motor.angle_pid.output = 0;
            dm4310_clear_para(&dm_yaw_motor);
#else
			yaw_motor.output = 0;
			gimbal_pid_reset(&yaw_motor.rpm_pid);
			gimbal_pid_reset(&yaw_motor.angle_pid);
			yaw_ff_reset();
			gyro_lpf_reset(&yaw_gyro_lpf);
#endif
#if PITCH_MOTOR_TYPE == TYPE_DM4310_MIT
			dm_pitch_motor.angle_pid.output = 0;
			dm4310_clear_para(&dm_pitch_motor);
#else
            pitch_motor.output = 0;
			gimbal_pid_reset(&pitch_motor.rpm_pid);
			gimbal_pid_reset(&pitch_motor.angle_pid);
			gyro_lpf_reset(&pitch_gyro_lpf);
#endif
		}

#ifdef IMU_GYRO_CORRECTION
		// tell the IMU filter whether the robot is still, and the yaw encoder angle
		imu_set_motion_ref(gimbal_robot_still(), yaw_motor.angle_data.adj_ang);
#endif
		prev_yaw = imu_heading.yaw;
		status_led(2, off_led);

		send_current_to_gimbal_motors();

		vTaskDelayUntil(&start_time, GIMBAL_DELAY);
	}
	//should not run here
	osThreadTerminate(NULL);
}

void yaw_init() {
#if defined(YAW_MOTOR_ID) && (YAW_MOTOR_TYPE != TYPE_DM4310_MIT)
	yaw_motor.motor_type = YAW_MOTOR_TYPE;
	yaw_motor.can = YAW_MOTOR_CAN;

	yaw_motor.angle_data.center_ang = YAW_CENTER;
	yaw_motor.angle_data.phy_max_ang = YAW_MAX_ANG;
	yaw_motor.angle_data.phy_min_ang = YAW_MIN_ANG; //angle before it overflows
	yaw_motor.angle_data.wheel_circ = 0;
#ifndef YAW_SINGLE_PID_LOOP
	yaw_motor.angle_pid.kp = YAW_ANGLE_KP;
	yaw_motor.angle_pid.ki = YAW_ANGLE_KI;
	yaw_motor.angle_pid.kd = YAW_ANGLE_KD;
	yaw_motor.angle_pid.int_max = YAW_ANGLE_INT_MAX;
	yaw_motor.angle_pid.max_out = YAW_MAX_RPM;
#endif
	yaw_motor.rpm_pid.kp = YAWRPM_KP;
	yaw_motor.rpm_pid.ki = YAWRPM_KI;
	yaw_motor.rpm_pid.kd = YAWRPM_KD;
	// D on the heading error buzzes without this (darknus_2026_config.h)
	yaw_motor.rpm_pid.d_lpf_tau = YAW_D_LPF_TAU;
	yaw_motor.rpm_pid.int_max = YAWRPM_INT_MAX;
	yaw_motor.rpm_pid.max_out = YAW_MAX_CURRENT;

	set_motor_config(&yaw_motor);

#ifdef YAW_BELT
	yaw_motor.angle_data.gearbox_ratio = yaw_motor.angle_data.gearbox_ratio * YAW_BELT_GEAR_RATIO;
	yaw_motor.angle_data.min_ticks = -4096 * yaw_motor.angle_data.gearbox_ratio;
	yaw_motor.angle_data.max_ticks = 4096 * yaw_motor.angle_data.gearbox_ratio;
	yaw_motor.angle_data.tick_range = yaw_motor.angle_data.max_ticks
			- yaw_motor.angle_data.min_ticks;
#endif

#elif YAW_MOTOR_TYPE == TYPE_DM4310_MIT
	dm_set_yaw_motor();
#endif
}

void pitch_init() {
#if defined(PITCH_MOTOR_ID) && (PITCH_MOTOR_TYPE != TYPE_DM4310_MIT)
	pitch_motor.motor_type = PITCH_MOTOR_TYPE;
	pitch_motor.can = PITCH_MOTOR_CAN;

	pitch_motor.angle_data.center_ang = PITCH_CENTER;
	pitch_motor.angle_data.wheel_circ = 0;
	pitch_motor.angle_data.phy_max_ang = PITCH_MAX_ANG;
	pitch_motor.angle_data.phy_min_ang = PITCH_MIN_ANG;
#ifndef PITCH_SINGLE_PID_LOOP
	pitch_motor.angle_pid.kp = PITCH_ANGLE_KP;
	pitch_motor.angle_pid.ki = PITCH_ANGLE_KI;
	pitch_motor.angle_pid.kd = PITCH_ANGLE_KD;
	pitch_motor.angle_pid.int_max = PITCH_ANGLE_INT_MAX;
	pitch_motor.angle_pid.max_out = PITCH_MAX_RPM;
#endif
	pitch_motor.rpm_pid.kp = PITCHRPM_KP;
	pitch_motor.rpm_pid.ki = PITCHRPM_KI;
	pitch_motor.rpm_pid.kd = PITCHRPM_KD;
	pitch_motor.rpm_pid.int_max = PITCHRPM_INT_MAX;
	pitch_motor.rpm_pid.max_out = PITCH_MAX_CURRENT;

	set_motor_config(&pitch_motor);

#elif PITCH_MOTOR_TYPE == TYPE_DM4310_MIT
	dm_set_pitch_motor();
#endif
}

void send_current_to_gimbal_motors() {
	CAN_TxHeaderTypeDef CAN_tx_message;
	uint8_t CAN_send_data[8];
	uint32_t send_mail_box[3];
	if ((PITCH_MOTOR_TYPE == YAW_MOTOR_TYPE) && (PITCH_MOTOR_TYPE != TYPE_DM4310_MIT) && (PITCH_MOTOR_CAN == YAW_MOTOR_CAN)) {
		// if motors have the same type, CAN, and are not TYPE_DM4310_MIT

		// Clear entire packet first
		memset(CAN_send_data, 0, 8);

		// fill data packet with pitch data
		CAN_set_motor_output(&CAN_tx_message, CAN_send_data, PITCH_MOTOR_ID, pitch_motor.motor_type, pitch_motor.output);

		// fill data packet with yaw data
		CAN_set_motor_output(&CAN_tx_message, CAN_send_data, YAW_MOTOR_ID, yaw_motor.motor_type, yaw_motor.output);

		HAL_CAN_AddTxMessage(PITCH_MOTOR_CAN, &CAN_tx_message, CAN_send_data,
				send_mail_box);
	} else {

		// send pitch motor data
#if PITCH_MOTOR_TYPE == TYPE_DM4310_MIT
		dm4310_ctrl_send(PITCH_MOTOR_CAN, &dm_pitch_motor);
#elif PITCH_MOTOR_TYPE == TYPE_DM4310_DJI_MODE
		// Clear entire packet first
		memset(CAN_send_data, 0, 8);

		// fill data packet with pitch data
		CAN_set_motor_output(&CAN_tx_message, CAN_send_data, PITCH_MOTOR_ID, pitch_motor.motor_type, pitch_motor.output);

		HAL_CAN_AddTxMessage(PITCH_MOTOR_CAN, &CAN_tx_message, CAN_send_data,
				send_mail_box);
#else
		// Clear entire packet first
		memset(CAN_send_data, 0, 8);

		// fill data packet with pitch data
		CAN_set_motor_output(&CAN_tx_message, CAN_send_data, PITCH_MOTOR_ID, pitch_motor.motor_type, pitch_motor.output);

		HAL_CAN_AddTxMessage(PITCH_MOTOR_CAN, &CAN_tx_message, CAN_send_data,
				send_mail_box);
#endif

		// send yaw motor data
#if YAW_MOTOR_TYPE == TYPE_DM4310_MIT
		dm4310_ctrl_send(YAW_MOTOR_CAN, &dm_yaw_motor);
#else
		// Clear entire packet first
		memset(CAN_send_data, 0, 8);

		// fill data packet with yaw data
		CAN_set_motor_output(&CAN_tx_message, CAN_send_data, YAW_MOTOR_ID, yaw_motor.motor_type, yaw_motor.output);

		HAL_CAN_AddTxMessage(YAW_MOTOR_CAN, &CAN_tx_message, CAN_send_data,
				send_mail_box);
#endif
	}
}

/**
 * This function controls the gimbals based on IMU reading
 * @param 	pitch_motor		Pointer to pitch motor struct
 * 			yaw_motor		Pointer to yaw motor struct
 */
void gimbal_control(motor_data_t *pitch_motor, motor_data_t *yaw_motor) {
	/* Skip if the IMU has not produced a new yaw reading yet - running the
	 * loop again on the same data would only add a spurious D-term kick. */
	if (prev_yaw == imu_heading.yaw) {
		return;
	}

	// Yaw control
	yaw_control(yaw_motor);

	// Pitch control
	calculate_direct_pitch(pitch_motor);
}


void calculate_direct_pitch(motor_data_t *pitch_motor) {
#if PITCH_MOTOR_TYPE == TYPE_DM4310_MIT
	dm4310_set(&dm_pitch_motor);
//	float target_pitch = gimbal_ctrl_data.pitch;
	uint8_t pit_lim = 0;
//    if (target_pitch > dm_pitch_motor.angle_data.phy_max_ang) {
//        target_pitch = dm_pitch_motor.angle_data.phy_max_ang;
//    } else if(target_pitch < dm_pitch_motor.angle_data.phy_min_ang) {
//        target_pitch = dm_pitch_motor.angle_data.phy_min_ang;
//    }

#ifdef SENTRY
	// this is calculation for sentry pitch
	xSemaphoreTake(gimbal_ctrl_data.pitch_semaphore,portMAX_DELAY);
	float rel_pitch_angle = dm_pitch_motor.angle_data.adj_ang
				+ gimbal_ctrl_data.pitch - INS.Pitch;

	if (rel_pitch_angle > dm_pitch_motor.angle_data.phy_max_ang) {
		rel_pitch_angle = dm_pitch_motor.angle_data.phy_max_ang;
		pit_lim = 1;
	}
	if (rel_pitch_angle < dm_pitch_motor.angle_data.phy_min_ang) {
		rel_pitch_angle = dm_pitch_motor.angle_data.phy_min_ang;
		pit_lim = 1;
	}
	if (pit_lim == 1) {
		gimbal_ctrl_data.pitch = rel_pitch_angle + INS.Pitch
				- (dm_pitch_motor.angle_data.adj_ang);
	}

	yaw_pid(gimbal_ctrl_data.pitch, INS.Pitch, &dm_pitch_motor.angle_pid);
	xSemaphoreGive(gimbal_ctrl_data.pitch_semaphore);

	dm_pitch_motor.ctrl.tor_set = 0.4842f*imu_heading.pit - 2.3124f - dm_pitch_motor.angle_pid.output;
	dm_pitch_motor.ctrl.tor_set += 1.1;
#else
	xSemaphoreTake(gimbal_ctrl_data.pitch_semaphore, portMAX_DELAY);
	float rel_pitch_angle = gimbal_ctrl_data.pitch;

	if (rel_pitch_angle > dm_pitch_motor.angle_data.phy_max_ang) {
		rel_pitch_angle = dm_pitch_motor.angle_data.phy_max_ang;
		pit_lim = 1;
	}
	if (rel_pitch_angle < dm_pitch_motor.angle_data.phy_min_ang) {
		rel_pitch_angle = dm_pitch_motor.angle_data.phy_min_ang;
		pit_lim = 1;
	}
	if (pit_lim == 1) {
		gimbal_ctrl_data.pitch = rel_pitch_angle;
	}

	speed_pid(gimbal_ctrl_data.pitch, imu_heading.pit,
			&dm_pitch_motor.angle_pid);
	xSemaphoreGive(gimbal_ctrl_data.pitch_semaphore);
	dm_pitch_motor.ctrl.tor_set = dm_pitch_motor.angle_pid.output
			+ (-0.8841 * imu_heading.pit * imu_heading.pit
					- 0.8798 * imu_heading.pit + 1.3045);
#endif

#else

	xSemaphoreTake(gimbal_ctrl_data.pitch_semaphore,portMAX_DELAY);
#ifdef PITCH_SINGLE_PID_LOOP
	// Single-loop direct angle control

#ifdef PITCH_ENC_LIMITS
	/* Encoder limits first: the target range that keeps adj_ang inside
	 * PITCH_ENC_MIN..PITCH_ENC_MAX, intersected with the IMU limits below
	 * (pitch_enc_target_range(), pitch_logic.c). On a tilted chassis the IMU
	 * limits alone can drive the barrel into a stop. If the two don't
	 * overlap the encoder range wins, so the IMU clamp below is not applied
	 * again (it would undo that). */
	pitch_range_t pit_range = pitch_enc_target_range(imu_heading.pit,
			pitch_motor->angle_data.adj_ang, PITCH_ENC_MIN, PITCH_ENC_MAX,
			PITCH_ENC_SIGN, pitch_motor->angle_data.phy_min_ang,
			pitch_motor->angle_data.phy_max_ang);
	gimbal_ctrl_data.pitch = pitch_clamp_target(gimbal_ctrl_data.pitch,
			pit_range);
	float pit_lo = pit_range.min;
	float pit_hi = pit_range.max;
#else
	// Check if at upper limit
	if (gimbal_ctrl_data.pitch >= pitch_motor->angle_data.phy_max_ang) {
		gimbal_ctrl_data.pitch = pitch_motor->angle_data.phy_max_ang;  // Clamp to max
	}
	// Check if at lower limit
	if (gimbal_ctrl_data.pitch <= pitch_motor->angle_data.phy_min_ang) {
		gimbal_ctrl_data.pitch = pitch_motor->angle_data.phy_min_ang;  // Clamp to min
	}
	float pit_lo = pitch_motor->angle_data.phy_min_ang;
	float pit_hi = pitch_motor->angle_data.phy_max_ang;
#endif
	float pit_tgt = gimbal_ctrl_data.pitch;	// clamped, for the feedforward

	speed_pid(gimbal_ctrl_data.pitch, imu_heading.pit, &pitch_motor->rpm_pid);

#else
//	yangle_pid(gimbal_ctrl_data.pitch,imu_heading.pit, pitch_motor,
//			imu_heading.pit, &prev_pit,0);
	imu_angle_pid(gimbal_ctrl_data.pitch,imu_heading.pit, pitch_motor, imu_heading.gyro_raw_pitch, 0);
#endif
	xSemaphoreGive(gimbal_ctrl_data.pitch_semaphore);

	/* Gravity feedforward, COS * cos(pitch) + SIN * sin(pitch), in the
	 * controller frame (barrel-up positive). See PITCH_GRAVITY_FF_COS/_SIN in
	 * the robot config. */
	float gravity_ff = pitch_gravity_ff(imu_heading.pit, PITCH_GRAVITY_FF_COS,
			PITCH_GRAVITY_FF_SIN);
#ifdef PITCH_SINGLE_PID_LOOP
	/* Gyro-rate damping, see PITCH_GYRO_KD: gyro_raw_pitch has the same sign
	 * as d(imu_heading.pit)/dt (imu_processing_task.c), so no flip here.
	 * Same +/-20000 clamp as before; pitch_gyro_kd 0 is the old output.
	 * The gyro is low-passed first with PITCH_GYRO_LPF_TAU (flywheel spin-up
	 * shakes the brake); pitch_gyro_lpf_tau 0 passes it through exactly. */
	float pitch_rate = gyro_lpf_step(&pitch_gyro_lpf,
			imu_heading.gyro_raw_pitch, get_microseconds(),
			GIMBAL_DELAY * 1e-3f, pitch_gyro_lpf_tau);
	/* Target feedforward, see PITCH_VEL_FF and PITCH_FRICTION_FF:
	 *     + pitch_vel_ff * w + pitch_friction_ff * s(w)
	 * w is the operator's target rate (barrel-up positive, same frame), 0
	 * when the target sits on a pitch limit and w points into it (the clamp
	 * holds the target there). Added to gravity_ff, so it is inside the
	 * +/-20000 clamp and before PITCH_MOTOR_DIR. Both gains 0 = gravity_ff
	 * exactly. */
	float pit_w = tgt_rate_clamped(gimbal_target_rate_pitch(), pit_tgt,
			pit_lo, pit_hi);
	float pit_ff = gimbal_target_ff(gravity_ff, pit_w, pitch_vel_ff,
			pitch_friction_ff, PITCH_FRICTION_W0);
	float temp_pit_output = pitch_damped_output(
			pitch_motor->rpm_pid.output + PITCH_CONST, pit_ff,
			pitch_rate, pitch_gyro_kd, 20000.0f);
#else
	float temp_pit_output = pitch_motor->rpm_pid.output + PITCH_CONST
			+ gravity_ff;
	if (temp_pit_output < -20000.0f) temp_pit_output = -20000.0f;
	if (temp_pit_output >  20000.0f) temp_pit_output =  20000.0f;
#endif

	/* Everything above is barrel-up positive; PITCH_MOTOR_DIR maps it to
	 * motor voltage, after the clamp (both PITCH_SINGLE_PID_LOOP branches). */
	pitch_motor->output = PITCH_MOTOR_DIR * temp_pit_output;
#endif

}

void yaw_control(motor_data_t *yaw_motor) {
#if YAW_MOTOR_TYPE == TYPE_DM4310_MIT
	dm4310_set(&dm_yaw_motor);
	float turn_ang = imu_heading.yaw - prev_yaw;

	while (turn_ang > PI) {
		turn_ang -= 2 * PI;
	}
	while (turn_ang < -PI) {
		turn_ang += 2 * PI;
	}

	xSemaphoreTake(gimbal_ctrl_data.yaw_semaphore,portMAX_DELAY);
	gimbal_ctrl_data.delta_yaw -= turn_ang;

	 yaw_pid(gimbal_ctrl_data.delta_yaw, 0, &dm_yaw_motor.angle_pid);
	 xSemaphoreGive(gimbal_ctrl_data.yaw_semaphore);

	 dm_yaw_motor.ctrl.vel_set = dm_yaw_motor.angle_pid.output +
			chassis_ctrl_data.yaw * (YAW_SPINSPIN_CONSTANT/CHASSIS_SPINSPIN_MAX);
	 dm_yaw_motor.ctrl.tor_set = FEEDFORWARD_CONST * dm_yaw_motor.para.vel;
#else

	float turn_ang = imu_heading.yaw - prev_yaw;
	if (turn_ang > PI) {
		turn_ang -= 2 * PI;
	} else if (turn_ang < -PI) {
		turn_ang += 2 * PI;
	}

	/* The yaw gyro brake applies only on the YAW_SINGLE_PID_LOOP manual path
	 * below, not to the SBC imu_angle_pid() branch. */
	uint8_t yaw_brake = 0;

	xSemaphoreTake(gimbal_ctrl_data.yaw_semaphore, portMAX_DELAY);
	gimbal_ctrl_data.delta_yaw -= turn_ang;

	if (gimbal_ctrl_data.delta_yaw > PI) {
		gimbal_ctrl_data.delta_yaw = PI;
	}
	if (gimbal_ctrl_data.delta_yaw < -PI) {
		gimbal_ctrl_data.delta_yaw = -PI;
	}

#ifdef HAS_SBC
	if (control_mode == SBC_CTRL_MODE) {
		float target_yaw = imu_heading.yaw + gimbal_ctrl_data.delta_yaw;
		while (target_yaw > PI)  target_yaw -= 2.0f * PI;
		while (target_yaw < -PI) target_yaw += 2.0f * PI;
		imu_angle_pid(target_yaw, imu_heading.yaw, yaw_motor, imu_heading.gyro_raw_yaw, 1);
	} else {
#endif
#ifdef YAW_SINGLE_PID_LOOP
	speed_pid(gimbal_ctrl_data.delta_yaw, 0, &yaw_motor->rpm_pid);
	yaw_brake = 1;
#else
	imu_angle_pid(gimbal_ctrl_data.delta_yaw, 0, yaw_motor, imu_heading.gyro_raw_yaw, 0);
#endif
#ifdef HAS_SBC
	}
#endif
	xSemaphoreGive(gimbal_ctrl_data.yaw_semaphore);

	/* Gimbal yaw rate about the world vertical, used by the gyro brake here
	 * and by yaw_chassis_rate_ff(). imu_processing_task.c, IMU_ORIENTATION 1
	 * (the #else mapping): board x-axis rate -> gyro_raw_roll
	 * (gx * IMU_ROLL_INVERT), board z-axis rate -> gyro_raw_yaw
	 * (-gz * IMU_YAW_INVERT), both rad/s. gyro_raw_yaw has the same sign as
	 * imu_heading.yaw (CCW-positive). */
	float omega_g = gimbal_vertical_rate(imu_heading.gyro_raw_yaw,
			imu_heading.gyro_raw_roll, imu_heading.pit, YAW_FF_PROJECT);
	/* Low-passed for the brake only (YAW_GYRO_LPF_TAU; 0 = omega_g exactly).
	 * The feedforward keeps the raw omega_g and its own YAW_FF_TAU filter. */
	float yaw_rate = gyro_lpf_step(&yaw_gyro_lpf, omega_g, get_microseconds(),
			GIMBAL_DELAY * 1e-3f, yaw_gyro_lpf_tau);

	yaw_motor->output = yaw_motor->rpm_pid.output;
	if (yaw_brake) {
		/* Target-velocity feedforward, see YAW_VEL_FF: + yaw_vel_ff * w, w the
		 * operator's target rate in the delta_yaw direction (a positive
		 * output raises yaw). 0 = rpm_pid.output exactly. */
		float yaw_u = gimbal_target_ff(yaw_motor->rpm_pid.output,
				gimbal_target_rate_yaw(), yaw_vel_ff, 0.0f, 0.0f);
		/* Yaw gyro brake, see YAW_GYRO_KD: delta_yaw = target - yaw and the
		 * loop is stable with KP > 0, so a positive output raises
		 * imu_heading.yaw; omega_g has the same sign as d(yaw)/dt, so
		 * -yaw_gyro_kd * omega_g opposes the turret's motion. Clamps the sum
		 * to +/-YAW_MAX_CURRENT; yaw_gyro_kd 0 and yaw_vel_ff 0 is the old
		 * output. */
		yaw_motor->output = gimbal_gyro_brake(yaw_u, yaw_rate, yaw_gyro_kd,
				YAW_MAX_CURRENT);
	}
	yaw_chassis_rate_ff(yaw_motor, omega_g);

#ifdef YAW_FEEDFORWARD
//	speed_pid(yaw_motor->raw_data.rpm + yaw_motor->angle_pid.output, g_chassis_rot, &g_yaw_ff_pid);
//	yaw_motor->output += g_yaw_ff_pid.output;
//	yaw_motor->output = (yaw_motor->output < - 20000) ? -20000 : (yaw_motor->output > 20000) ? 20000:yaw_motor->output;
#endif
#endif
}

void gimbal_angle_control(motor_data_t *pitch_motor, motor_data_t *yaw_motor) {

	if (gimbal_ctrl_data.pitch > pitch_motor->angle_data.max_ang) {
		gimbal_ctrl_data.pitch = pitch_motor->angle_data.max_ang;
	}
	if (gimbal_ctrl_data.pitch < pitch_motor->angle_data.min_ang) {
		gimbal_ctrl_data.pitch = pitch_motor->angle_data.min_ang;
	}

	if (gimbal_ctrl_data.yaw > yaw_motor->angle_data.max_ang) {
		gimbal_ctrl_data.yaw = yaw_motor->angle_data.max_ang;
	}
	if (gimbal_ctrl_data.yaw < yaw_motor->angle_data.min_ang) {
		gimbal_ctrl_data.yaw = yaw_motor->angle_data.min_ang;
	}
	angle_pid(gimbal_ctrl_data.pitch, pitch_motor->angle_data.adj_ang,
			pitch_motor, 1);
	angle_pid(gimbal_ctrl_data.yaw, yaw_motor->angle_data.adj_ang, yaw_motor,
			1);

	pitch_motor->output = pitch_motor->rpm_pid.output;
	yaw_motor->output = yaw_motor->rpm_pid.output;
}

#ifdef IMU_GYRO_CORRECTION
/* 1 when nothing on the robot is moving or being told to move: the IMU filter
 * only learns the gyro bias then (imu_processing_task.c). */
static uint8_t gimbal_robot_still(void) {
	for (uint8_t i = 0; i < 4; i++) {
		if (chassis_wheel[i].raw_data.rpm > IMU_STILL_WHEEL_RPM
				|| chassis_wheel[i].raw_data.rpm < -IMU_STILL_WHEEL_RPM) {
			return 0;
		}
	}
	if (chassis_ctrl_data.enabled
			&& (fabsf(chassis_ctrl_data.forward) > 0.01f
					|| fabsf(chassis_ctrl_data.horizontal) > 0.01f
					|| fabsf(chassis_ctrl_data.yaw) > 0.01f)) {
		return 0;
	}
	if (yaw_motor.raw_data.rpm != 0 || pitch_motor.raw_data.rpm != 0) {
		return 0;
	}
	if (g_remote_cmd.right_x > IMU_STILL_STICK || g_remote_cmd.right_x < -IMU_STILL_STICK
			|| g_remote_cmd.right_y > IMU_STILL_STICK || g_remote_cmd.right_y < -IMU_STILL_STICK) {
		return 0;
	}
	return 1;
}
#endif
