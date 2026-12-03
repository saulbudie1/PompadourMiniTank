/*
 * control_input_task.h
 *
 *  Created on: 4 Jul 2021
 *      Author: wx
 */

#ifndef TASKS_INC_CONTROL_INPUT_TASK_H_
#define TASKS_INC_CONTROL_INPUT_TASK_H_

#include "spin_logic.h"

#ifdef __cplusplus
extern "C" {
#endif

extern chassis_control_t chassis_ctrl_data;
extern gun_control_t launcher_ctrl_data;
extern gimbal_control_t gimbal_ctrl_data;

extern uint8_t aimbot_mode;
extern uint8_t control_mode;

void control_input_task(void *argument);
spin_cmd_t chassis_spin_command(uint8_t keyboard_mode);
float chassis_center_yaw();
void chassis_centering_config();
void chassis_set_ctrl(float forward, float horizontal, float yaw);
void control_reset();
void control_mode_change(int16_t left_dial_input);
//ADDs angle to gimbal ctrl
void gimbal_turn_ang(float pit_radians, float yaw_radians);
//SETs angle to gimbal ctrl
void gimbal_set_ang(float pit_radians, float yaw_radians);
// target rate (rad/s) from the gimbal_turn_ang() increments; takes the semaphore
float gimbal_target_rate_pitch(void);
float gimbal_target_rate_yaw(void);
void chassis_yaw_pid_init();
void ramp(float *curr_val, float target_val, float max_ramp);

#ifdef __cplusplus
}
#endif

#endif /* TASKS_INC_CONTROL_INPUT_TASK_H_ */
