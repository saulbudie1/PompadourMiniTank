/*
 * control_keyboard.c
 *
 *  Created on: 6 Jul 2023
 *      Author: wx
 */

#include "board_lib.h"
#include "control_keyboard.h"
#include "control_input_task.h"
#include "movement_control_task.h"
#include "imu_processing_task.h"
#include "motor_config.h"
#include "motor_control.h"
#include "launcher_logic.h"

void keyboard_control_input() {
	mouse_gimbal_input();
	keyboard_chassis_input();
	mouse_launcher_control_input();
}

void keyboard_chassis_input() {
	spin_cmd_t spin = chassis_spin_command(1);

	if (g_remote_cmd.right_switch != ge_RSW_ALL_ON) {
		chassis_ctrl_data.enabled = 0;
		chassis_ctrl_data.horizontal = 0;
		chassis_ctrl_data.forward = 0;
		chassis_ctrl_data.yaw = 0;
	} else {
		chassis_ctrl_data.enabled = 1;
		float horizontal_input = 0.0;
		float forward_input = 0.0;
		float yaw_input = 0.0;


		if (g_remote_cmd.keyboard_keys & KEY_OFFSET_W) {
			forward_input += KEYBD_MAX_SPD;
		}
		if (g_remote_cmd.keyboard_keys & KEY_OFFSET_S) {
			forward_input -= KEYBD_MAX_SPD;
		}

		if (g_remote_cmd.keyboard_keys & KEY_OFFSET_A) {
			horizontal_input -= KEYBD_MAX_SPD;
		}
		if (g_remote_cmd.keyboard_keys & KEY_OFFSET_D) {
			horizontal_input += KEYBD_MAX_SPD;
		}

		if (g_remote_cmd.mouse_right) {
			aimbot_mode = 1;
		} else {
			aimbot_mode = 0;
		}

		// todo 5 (done): Q latches spin on, E off; the decision is
		// spin_command() in spin_logic.c. Otherwise follow the gimbal.
		if (spin.active) {
			yaw_input = spin.rate;
		} else {
			yaw_input = chassis_center_yaw();
		}

		chassis_set_ctrl(forward_input, horizontal_input, yaw_input);
	}
}

void mouse_gimbal_input() {
	if (g_remote_cmd.right_switch == ge_RSW_SHUTDOWN) {
		gimbal_ctrl_data.enabled = 0;
	} else {
		gimbal_ctrl_data.enabled = 1;

		float pitch_mouse = (float) g_remote_cmd.mouse_vert * MOUSE_Y_INVERT
				* PITCH_INVERT * MOUSE_Y_SENSITIVITY / 32768;
		float yaw_mouse = (float) g_remote_cmd.mouse_hori * MOUSE_X_INVERT
				* YAW_INVERT * MOUSE_X_SENSITIVITY / 32768;
		g_remote_cmd.mouse_vert = 0;
		g_remote_cmd.mouse_hori = 0;
		gimbal_turn_ang(pitch_mouse, yaw_mouse);
	}
}

/* Left switch down = launcher off, middle = flywheels only, up = the left
 * mouse button fires (launcher_keyboard_command() in launcher_logic.c). */
void mouse_launcher_control_input() {
	launcher_cmd_t cmd = launcher_keyboard_command(g_remote_cmd.left_switch,
			g_remote_cmd.right_switch, g_remote_cmd.mouse_left);

	launcher_ctrl_data.enabled = cmd.enabled;
	launcher_ctrl_data.override = cmd.override;
	launcher_ctrl_data.firing = cmd.firing;
}
