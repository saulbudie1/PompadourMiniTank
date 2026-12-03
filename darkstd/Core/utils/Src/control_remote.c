/*
 * control_remote.c
 *
 *  Created on: 6 Jul 2023
 *      Author: wx
 */


#include "board_lib.h"
#include "control_remote.h"
#include "control_input_task.h"
#include "imu_processing_task.h"
#include "motor_config.h"
#include "motor_control.h"
#include "launcher_logic.h"
#include "remote_logic.h"

void remote_control_input() {
	remote_gimbal_input();
	remote_chassis_input();
	remote_launcher_control_input();
}

void remote_chassis_input() {
	spin_cmd_t spin = chassis_spin_command(0);

	if (g_remote_cmd.right_switch != ge_RSW_ALL_ON) {
		chassis_ctrl_data.enabled = 0;
		chassis_ctrl_data.forward = 0;
		chassis_ctrl_data.horizontal = 0;
		chassis_ctrl_data.yaw = 0;
	} else {
		chassis_ctrl_data.enabled = 1;
		float horizontal_input = 0.0;
		float forward_input = 0.0;
		float yaw_input = 0.0;

		// REMOTE_DEADBAND on copies: g_remote_cmd keeps the raw sticks
		forward_input = (float) remote_deadband(g_remote_cmd.left_y,
				REMOTE_DEADBAND, RC_LIMITS) / RC_LIMITS;
		horizontal_input = (float) remote_deadband(g_remote_cmd.left_x,
				REMOTE_DEADBAND, RC_LIMITS) / RC_LIMITS;

		// todo 4 (done): side dial spins the chassis in STANDBY; the decision
		// is spin_command() in spin_logic.c. Otherwise follow the gimbal.
		if (spin.active) {
			yaw_input = spin.rate;
		} else {
			yaw_input = chassis_center_yaw();
		}
		chassis_set_ctrl(forward_input, horizontal_input, yaw_input);
	}
}

void remote_gimbal_input() {
	if (g_remote_cmd.right_switch == ge_RSW_SHUTDOWN) {
		gimbal_ctrl_data.enabled = 0;
	} else {
		gimbal_ctrl_data.enabled = 1;

		/* rad added to the target once per DR16 frame: control_input_task()
		 * runs when dbus_remote_ISR() notifies it, every ~14 ms, so full
		 * stick is about REMOTE_*_SPEED * 70 rad/s. REMOTE_DEADBAND on
		 * copies: g_remote_cmd keeps the raw sticks. */
		int16_t right_y = remote_deadband(g_remote_cmd.right_y,
				REMOTE_DEADBAND, RC_LIMITS);
		int16_t right_x = remote_deadband(g_remote_cmd.right_x,
				REMOTE_DEADBAND, RC_LIMITS);
		float pitch_remote = ((float) right_y / 660) * PITCH_INVERT
				* REMOTE_PITCH_SPEED;
		float yaw_remote = ((float) right_x / 660) * YAW_INVERT
				* REMOTE_YAW_SPEED;
		gimbal_turn_ang(pitch_remote, yaw_remote);
	}
}


/* launcher_logic.c can't include typedefs.h, so it keeps its own copies of the
 * switch values. Fail the build if they drift apart. */
_Static_assert(LAUNCHER_LSW_UP == ge_LSW_UNSAFE, "LAUNCHER_LSW_UP");
_Static_assert(LAUNCHER_LSW_MIDDLE == ge_LSW_CONFIG, "LAUNCHER_LSW_MIDDLE");
_Static_assert(LAUNCHER_LSW_DOWN == ge_LSW_STANDBY, "LAUNCHER_LSW_DOWN");
_Static_assert(LAUNCHER_RSW_SHUTDOWN == ge_RSW_SHUTDOWN, "LAUNCHER_RSW_SHUTDOWN");

static launcher_switch_state_t launcher_switch_state;	// zero = fire disarmed

/* Called from control_reset(): every right-switch shutdown frame and every
 * remote timeout disarms firing. */
void remote_launcher_reset() {
	launcher_switch_state = (launcher_switch_state_t) { 0 };
}

/* Launcher states, set from the two switches:
 * right switch shutdown -> launcher off
 * left switch up -> fire, middle -> flywheels only, down -> off
 * todo 6 (done): the mapping and the fire interlock are in launcher_logic.c.
 */
void remote_launcher_control_input() {
	launcher_cmd_t cmd = launcher_switch_command(&launcher_switch_state,
			g_remote_cmd.left_switch, g_remote_cmd.right_switch);

	/* Write all three every frame so nothing is left over from another mode
	 * (keyboard mode never touches override). */
	launcher_ctrl_data.enabled = cmd.enabled;
	launcher_ctrl_data.override = cmd.override;
	launcher_ctrl_data.firing = cmd.firing;
}

