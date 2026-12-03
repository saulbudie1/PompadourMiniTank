/*
 * motor_control.c
 *
 *  Created on: May 23, 2021
 *      Author: wx
 *
 *
 *  @note
 *  	- This files containes the various pid loops for motor control
 *  	- Currently there are cascading pid loops, and single pid loops
 *  	- Cascading pid loops
 *  		- Basically the same; only differs in the way that current rpm is
 *  		calculated for the speed pid loop
 *  		- yangle_pid():
 *  			- position from imu_heading is used to calculate rpm data
 *  		- imu_angle_pid()
 *  			- rpm data is obtained directly from the gyro in the imu
 *  		- angle_pid():
 *  			- raw rpm data from motor is used
 *  	- single pid loops
 *  		-  speed_pid()
 */

#include "board_lib.h"
#include "motor_control.h"
#include "robot_config.h"
#include "imu_processing_task.h"

/* Function for angle PID (i.e. aiming for a target angle rather than RPM)
 * Function calculates target RPM, then calls the speed PID
 * function to set the motor's rpm until it reaches the target angle
 *
 * Possible angle wrapping (if loopback is set)
 * Uses imu_rpm data directly instead of calculating from imu_heading
 *
 * @param setpoint target value
 * @param curr_pt current angle
 * @param *motor pointer to the struct that contain the data for target motor
 * @param imu_rpm corresponding gyro raw rpm data from imu
 */
void imu_angle_pid(double setpoint, double curr_pt, motor_data_t *motor, float imu_rpm, uint8_t loopback) {
    /* ---------- 1. Compute angle error ---------- */
	double ang_err = (setpoint - curr_pt);
	if (loopback){
		if (ang_err > PI) 			ang_err -= 2.0f * PI;
		else if (ang_err < -PI) 	ang_err += 2.0f * PI;
	}

    /* ---------- 2. Compute dt ---------- */
	uint32_t now = get_microseconds();
	uint32_t last = motor->angle_pid.last_time[0];
	motor->angle_pid.last_time[0] = now;

	float dt;
	if (now > last) {
		dt = (now - last) * 1e-6f;   // microseconds → seconds
	} else {
		dt = GIMBAL_DELAY * 1e-3f;   // fallback (ms → s)
	}

    /* ---------- 3. Angle PID (outer loop) ---------- */
    motor->angle_pid.error[1] = motor->angle_pid.error[0];
    motor->angle_pid.error[0] = ang_err;

    /* P */
    float p_out = motor->angle_pid.kp * ang_err;

    /* D */
    float d_out = motor->angle_pid.kd *
        (motor->angle_pid.error[0] - motor->angle_pid.error[1]) / dt;

    /* I */
    motor->angle_pid.integral += ang_err * dt * motor->angle_pid.ki;
    float_minmax(&motor->angle_pid.integral,
                 motor->angle_pid.int_max,
                -motor->angle_pid.int_max);
    float i_out = motor->angle_pid.integral;

    /* Angle PID output = target RPM */
    float target_rpm = p_out + d_out + i_out;
    float_minmax(&target_rpm,
                 motor->angle_pid.max_out,
                -motor->angle_pid.max_out);

    motor->angle_pid.output = target_rpm;

    /* ---------- 4. Speed PID (inner loop) ---------- */
    speed_pid(target_rpm, imu_rpm, &motor->rpm_pid);
}


//COMMENT OUT BELOW direct_angle_pid FOR PREVIOUS LOGIC
/* Function for direct angle PID (single-loop for position control)
 * Outputs torque/current directly from angle error and angular velocity
 * Used when PITCH_SINGLE_PID_LOOP is defined
 *
 * @param setpoint target angle (radians)
 * @param curr_angle current angle from IMU (radians)
 * @param curr_gyro current angular velocity from IMU gyroscope (rad/s)
 * @param *pid pointer to the pid struct (typically rpm_pid)
 */
void direct_angle_pid(double setpoint, double curr_angle, double curr_gyro, pid_data_t *pid) {
    /* ---------- 1. Update timestamps ---------- */
    pid->last_time[1] = pid->last_time[0];
    pid->last_time[0] = get_microseconds();

    /* ---------- 2. Calculate dt ---------- */
    float dt;
    if (pid->last_time[0] > pid->last_time[1]) {
        dt = (pid->last_time[0] - pid->last_time[1]) * 1e-6f;  // microseconds → seconds
    } else {
        dt = GIMBAL_DELAY * 1e-3f;  // fallback to expected loop time (ms → s)
    }

    /* ---------- 3. Calculate angle error ---------- */
    pid->error[1] = pid->error[0];
    pid->error[0] = setpoint - curr_angle;

    /* ---------- 4. P term: Proportional to angle error ---------- */
    float Pout = pid->error[0] * pid->kp;

    /* ---------- 5. D term: Damping based on angular velocity ---------- */
    // CRITICAL: Negative gyro for damping
    float Dout = -curr_gyro * pid->kd;
//    static float filtered_gyro = 0;
//    float alpha = 0.3f;  // Filter strength (0.1-0.5, lower = more filtering)
//    filtered_gyro = alpha * curr_gyro + (1.0f - alpha) * filtered_gyro;
//
//    float Dout = -filtered_gyro * pid->kd;

    /* ---------- 6. I term: Gravity compensation ---------- */
    pid->integral += pid->error[0] * pid->ki * dt;
    float_minmax(&pid->integral, pid->int_max, -pid->int_max);
    float Iout = pid->integral;

    /* ---------- 7. Combine and output ---------- */
    pid->output = Pout + Iout + Dout;
    float_minmax(&pid->output, pid->max_out, -pid->max_out);
}
//END HERE!!!!!!!!!!!!!!!!!!!!!!!!!!!!!


/* Function for angle PID (i.e. aiming for a target angle rather than RPM)
 * Function calculates target RPM, then calls the speed PID
 * function to set the motor's rpm until it reaches the target angle
 *
 * Possible angle wrapping (if loopback is set)
 *
 * @param setpoint target value
 * @param curr_pt current angle
 * @param *motor pointer to the struct that contain the data for target motor
 */
void angle_pid(double setpoint, double curr_pt, motor_data_t *motor, uint8_t loopback) {
	// todo: 2. Implement pid
	if (motor == NULL) return;

	double error = setpoint - curr_pt;

	if (loopback) {
		while (error > PI) {
			error -= 2.0 * PI;
		}

		while (error < -PI) {
			error += 2.0 * PI;
		}
	}

	speed_pid(error, 0.0, &motor->angle_pid);

	speed_pid(motor->angle_pid.output,motor->raw_data.rpm,&motor->rpm_pid);
}

/*
 * Function for speed PID
 * For motors that might see constant torque, i.e. chassis motors
 * make sure an integral value is initialised (VERY SMALL, like 0.0001 or smaller)
 * as their systems usually have a steady state error
 *
 *
 * @param setpoint target RPM
 * @param motor's current RPM
 * @param *pid pointer to the rpm_pid struct within the motor's data struct
 */
/* A PID that has not run for longer than this is treated as freshly started:
 * its integral, error history and D filter are cleared before it is used.
 * Every loop in this codebase runs every 2-5 ms, so 100 ms only trips when a
 * loop was switched off (chassis/gimbal disabled, chassis-follow paused during
 * spinspin) and is being switched back on. Without this, the first call back
 * would use dt = the whole time it was off and integrate e * dt_off in one go. */
#define PID_STALE_US	100000u

static float limit_value(float value, float limit) {
	if (value > limit) return limit;
	if (value < -limit) return -limit;
	return value;
}

/* Clear a PID's stored state so its next speed_pid() call starts fresh.
 * Gains and limits are kept. Call this whenever a loop is disabled. */
void pid_reset(pid_data_t *pid) {
	if (pid == NULL) return;
	pid->error[0] = 0.0f;
	pid->error[1] = 0.0f;
	pid->integral = 0.0f;
	pid->d_filtered = 0.0f;
	pid->output = 0.0f;
	pid->initialized = 0;
}

void speed_pid(double setpoint, double curr_pt, pid_data_t *pid) {
	// todo: 1. Implement pid
	if (pid == NULL) return;

	/* All maths is single precision: the F407's FPU has no double support,
	 * so double arithmetic would run as slow software library calls. */
	uint32_t now = get_microseconds();
	float error = (float) setpoint - (float) curr_pt;
	uint32_t elapsed_us = now - pid->last_time[0];	// unsigned: safe across timer wrap

	if (pid->initialized && elapsed_us > PID_STALE_US) {
		pid_reset(pid);
	}

	/* First call (or first call after a reset): seed the history, P only. */
	if (pid->initialized == 0) {
		pid->integral = 0.0f;
		pid->d_filtered = 0.0f;
		pid->error[1] = error;
		pid->error[0] = error;
		pid->last_time[1] = now;
		pid->last_time[0] = now;
		pid->initialized = 1;
		pid->output = limit_value(pid->kp * error, pid->max_out);
		return;
	}

	if (elapsed_us == 0u) return;
	float dt = (float) elapsed_us * 1e-6f;

	/* P */
	float p_out = pid->kp * error;

	/* D, on the error. Several callers pass (error, 0) as (setpoint, measurement)
	 * - angle_pid's outer loop, gimbal yaw, chassis-follow - so D on measurement
	 * would be zero for them. The low-pass filter (time constant d_lpf_tau)
	 * handles the noise instead; d_lpf_tau = 0 leaves it unfiltered. */
	float d_raw = (error - pid->error[0]) / dt;
	if (pid->d_lpf_tau > 0.0f) {
		float alpha = dt / (pid->d_lpf_tau + dt);
		pid->d_filtered += alpha * (d_raw - pid->d_filtered);
	} else {
		pid->d_filtered = d_raw;
	}
	float d_out = pid->kd * pid->d_filtered;

	/* I, stored with ki already applied, so int_max is in output units (same
	 * meaning as in imu_angle_pid/direct_angle_pid) and changing ki live does not
	 * make the output jump. Conditional integration (anti-windup): if the output
	 * would be saturated and the error pushes it further the same way, keep the
	 * old integral instead of growing it. */
	float i_new = limit_value(pid->integral + pid->ki * error * dt, pid->int_max);
	float u_try = p_out + i_new + d_out;
	uint8_t saturated = (u_try > pid->max_out) || (u_try < -pid->max_out);
	if (!(saturated && (u_try * error > 0.0f))) {
		pid->integral = i_new;
	}

	pid->output = limit_value(p_out + pid->integral + d_out, pid->max_out);

	pid->error[1] = pid->error[0];
	pid->error[0] = error;
	pid->last_time[1] = pid->last_time[0];
	pid->last_time[0] = now;
}

/**
 * Limits the input float variable to [motor_min, motor_max]
 * @params motor_in: the pointer to the variable to be limited
 * @params motor_max: the upper limit
 * @params motor_min: the lower limit (callers wanting a symmetric limit pass -max)
 */

void float_minmax(float *motor_in, float motor_max, float motor_min) {
	if (*motor_in > motor_max) {
		*motor_in = motor_max;
	} else if (*motor_in < motor_min) {
		*motor_in = motor_min;
	}
}
