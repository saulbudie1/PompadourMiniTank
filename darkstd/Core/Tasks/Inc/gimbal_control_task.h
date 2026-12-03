/*
 * gimbal_control_task.h
 *
 *  Created on: Jan 1, 2022
 *      Author: wx
 */

#ifndef TASKS_INC_GIMBAL_CONTROL_TASK_H_
#define TASKS_INC_GIMBAL_CONTROL_TASK_H_

extern motor_data_t yaw_motor;
extern motor_data_t pitch_motor;
extern volatile float pitch_gyro_kd;	// PITCH_GYRO_KD, tunable live
extern volatile float yaw_gyro_kd;		// YAW_GYRO_KD, tunable live
extern volatile float pitch_gyro_lpf_tau;	// PITCH_GYRO_LPF_TAU, s, tunable live
extern volatile float yaw_gyro_lpf_tau;	// YAW_GYRO_LPF_TAU, s, tunable live
extern volatile float pitch_vel_ff;		// PITCH_VEL_FF, counts per rad/s, tunable live
extern volatile float pitch_friction_ff;	// PITCH_FRICTION_FF, counts, tunable live
extern volatile float yaw_vel_ff;		// YAW_VEL_FF, counts per rad/s, tunable live

void gimbal_control_task(void *argument);
#endif /* TASKS_INC_GIMBAL_CONTROL_TASK_H_ */
