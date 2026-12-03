/*
 * launcher_logic.c
 *
 * Todo 6: DR16 switches -> launcher command, and the keyboard-mode gate
 * (finding 17). See launcher_logic.h for the mappings and the fire interlock.
 *
 * Why override and not just enabled: in launcher_control_task.c the flywheel
 * FSM only leaves WHEEL_STANDBY when override or firing is set. In
 * WHEEL_STANDBY the wheels still turn at FRICTION_SB_SPIN (0.5) of firing
 * speed whenever enabled = 1, because FRICTION_SB_SPIN_ON = 2 (always). So:
 *   - "off" has to be enabled = 0, which zeroes every launcher motor output;
 *   - "flywheels only" has to set override = 1, or the wheels sit at half
 *     speed and the first shot waits for FEEDER_SPINUP to reach full speed;
 *   - "fire" keeps override = 1 as well, so letting go of fire (up -> middle)
 *     stays in WHEEL_FIRING instead of dropping to WHEEL_CLEARING, which in
 *     flywheel_control() runs the wheels at the 50 % standby speed.
 */

#include <math.h>

#include "launcher_logic.h"

static const launcher_cmd_t launcher_off = { 0, 0, 0 };

launcher_cmd_t launcher_switch_command(launcher_switch_state_t *state,
		int8_t left_switch, int8_t right_switch) {
	launcher_cmd_t cmd = launcher_off;

	/* Right switch up: everything off. control_input_task.c already calls
	 * control_reset() instead of the remote handlers here; this is belt and
	 * braces so the function is correct on its own. */
	if (right_switch == LAUNCHER_RSW_SHUTDOWN) {
		state->fire_armed = 0;
		return cmd;
	}

	switch (left_switch) {
	case LAUNCHER_LSW_DOWN:
		/* Off. A safe position, so firing may be armed. */
		state->fire_armed = 1;
		break;

	case LAUNCHER_LSW_MIDDLE:
		/* Flywheels only, at firing speed. Also a safe position. */
		state->fire_armed = 1;
		cmd.enabled = 1;
		cmd.override = 1;
		break;

	case LAUNCHER_LSW_UP:
		/* Fire, but only once the switch has been out of "up" since the
		 * last reset. Disarmed: stay fully off (wheels too) so it's obvious
		 * the launcher is waiting for the switch to be cycled. */
		if (state->fire_armed) {
			cmd.enabled = 1;
			cmd.override = 1;
			cmd.firing = LAUNCHER_FIRE_MULT;
		}
		break;

	default:
		/* 0 or a corrupted value: off, and disarm. */
		state->fire_armed = 0;
		break;
	}

	return cmd;
}

launcher_cmd_t launcher_keyboard_command(int8_t left_switch,
		int8_t right_switch, uint8_t mouse_left) {
	launcher_cmd_t cmd = launcher_off;

	if (right_switch == LAUNCHER_RSW_SHUTDOWN) {
		return cmd;
	}
	if (left_switch == LAUNCHER_LSW_MIDDLE || left_switch == LAUNCHER_LSW_UP) {
		cmd.enabled = 1;
	}
	if (left_switch == LAUNCHER_LSW_UP && mouse_left) {
		cmd.firing = LAUNCHER_FIRE_MULT;
	}
	return cmd;
}

/* est = floor(A0 + c * dt / h - s / 60 * dt), dt in seconds. Each term is
 * written as (rate * dt_us) / (divisor * 1e6) so that whole-number results
 * (e.g. 40 heat/s for 1 s at 10 heat/shot = 4) come out exact in float and
 * the floor doesn't drop them to one less. */
int32_t launcher_ammo_estimate(int32_t ammo_at_frame, uint32_t dt_us,
		uint16_t cooling_per_s, uint16_t heat_per_shot, uint16_t shots_per_min) {
	if (heat_per_shot == 0) {
		return ammo_at_frame;
	}

	float dt = (float) dt_us;
	float cooled = (float) cooling_per_s * dt / ((float) heat_per_shot * 1e6f);
	float fired = (float) shots_per_min * dt / 60e6f;
	float est = floorf((float) ammo_at_frame + cooled - fired);

	if (est > LAUNCHER_AMMO_EST_MAX) {
		est = LAUNCHER_AMMO_EST_MAX;
	} else if (est < -LAUNCHER_AMMO_EST_MAX) {
		est = -LAUNCHER_AMMO_EST_MAX;
	}
	return (int32_t) est;
}
