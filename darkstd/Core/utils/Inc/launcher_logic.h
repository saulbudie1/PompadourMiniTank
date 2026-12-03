/*
 * launcher_logic.h
 *
 * Todo 6: turn the DR16 switches into a launcher command. Pure function only
 * (no HAL, no FreeRTOS, no globals), same pattern as spin_logic.h, so the host
 * test in tests/test_launcher_switch.c can compile it with the PC's gcc.
 *
 * Remote-mode launcher states:
 *   right switch up (SHUTDOWN)  -> launcher off
 *   left switch up              -> fire (flywheels at speed + feeder)
 *   left switch middle          -> flywheels only, held at firing speed
 *   left switch down            -> launcher off
 *
 * Fire interlock: if the left switch is already up when the launcher comes
 * alive (boot, after a right-switch shutdown, after a remote dropout, after a
 * mode change), nothing runs until the left switch is moved out of up once.
 * So you can never flip the robot on and have it start shooting.
 */

#ifndef UTILS_INC_LAUNCHER_LOGIC_H_
#define UTILS_INC_LAUNCHER_LOGIC_H_

#include <stdint.h>

/* Raw DR16 switch values by PHYSICAL position (DR16 frame: 1 = up,
 * 3 = middle, 2 = down). Copies of the typedefs.h enums, because typedefs.h
 * pulls in FreeRTOS. control_remote.c checks they match with _Static_assert.
 * Note the enum names don't describe the launcher action:
 *   ge_LSW_UNSAFE  = 1 = up
 *   ge_LSW_CONFIG  = 3 = middle
 *   ge_LSW_STANDBY = 2 = down (also the remote spinspin position)  */
#define LAUNCHER_LSW_UP			1	// ge_LSW_UNSAFE
#define LAUNCHER_LSW_MIDDLE		3	// ge_LSW_CONFIG
#define LAUNCHER_LSW_DOWN		2	// ge_LSW_STANDBY
#define LAUNCHER_RSW_SHUTDOWN	1	// ge_RSW_SHUTDOWN

/* launcher_ctrl_data.firing is a feeder speed multiplier in
 * launcher_control(): feeder = firing * FEEDER_SPEED / FEEDER_SPEED_RATIO
 * rpm at the output, so 1 = FEEDER_SPEED projectiles per minute. */
#define LAUNCHER_FIRE_MULT		1

/* What to write into launcher_ctrl_data. */
typedef struct {
	uint8_t enabled;	// 0 = launcher task drives every launcher motor to 0
	uint8_t override;	// 1 = flywheel FSM goes to WHEEL_FIRING (full speed)
	int16_t firing;		// 0 = feeder stopped, else feeder speed multiplier
} launcher_cmd_t;

/* State kept between calls. Zero it to reset (= disarmed). */
typedef struct {
	uint8_t fire_armed;	// left switch seen out of "up" since the last reset
} launcher_switch_state_t;

launcher_cmd_t launcher_switch_command(launcher_switch_state_t *state,
		int8_t left_switch, int8_t right_switch);

/* Keyboard-mode launcher (README finding 17). The left mouse button is the
 * fire command, and the left switch says what it may do:
 *   left switch down    -> launcher off
 *   left switch middle  -> flywheels at standby speed, the mouse does not fire
 *   left switch up      -> the left mouse button fires
 * Right switch up (SHUTDOWN), 0 or a corrupted left-switch value -> off.
 * No arm-by-cycling as in launcher_switch_command(): the mouse click is the
 * deliberate act. override stays 0, as before (the flywheels go to full
 * speed when firing starts). mouse_left: non-zero = pressed. */
launcher_cmd_t launcher_keyboard_command(int8_t left_switch,
		int8_t right_switch, uint8_t mouse_left);

/* Heat estimate for check_overheat() in launcher_control_task.c, between two
 * 0x0202 heat frames. Single precision only, no uint32_t products, so a long
 * gap (or no frame since boot) cannot wrap. The result is floored and clamped
 * to +/- LAUNCHER_AMMO_EST_MAX, so the cast to int32_t is always defined. */
#define LAUNCHER_AMMO_EST_MAX	1000000.0f

/* Projectiles of heat headroom, dead-reckoned dt_us after the last heat frame.
 *   ammo_at_frame  headroom computed from that frame (projectiles)
 *   cooling_per_s  barrel cooling, heat units per second
 *   heat_per_shot  heat per projectile (10 for 17 mm); 0 returns ammo_at_frame
 *   shots_per_min  assumed fire rate over the interval (projectiles / minute) */
int32_t launcher_ammo_estimate(int32_t ammo_at_frame, uint32_t dt_us,
		uint16_t cooling_per_s, uint16_t heat_per_shot, uint16_t shots_per_min);

#endif /* UTILS_INC_LAUNCHER_LOGIC_H_ */
