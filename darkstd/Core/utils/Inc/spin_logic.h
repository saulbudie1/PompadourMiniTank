/*
 * spin_logic.h
 *
 * Spinspin (chassis spin) decision and maths helpers. Pure functions only:
 * no HAL, no FreeRTOS, no globals except what is passed in, so the host tests
 * in tests/ can compile spin_logic.c with the PC's gcc.
 *
 * Conventions (sign, units) are at the top of spin_logic.c.
 * Design: docs/SPINSPIN_SPEC.md
 */

#ifndef UTILS_INC_SPIN_LOGIC_H_
#define UTILS_INC_SPIN_LOGIC_H_

#include <stdint.h>

/* Copies of firmware constants this file needs. typedefs.h and robot_config.h
 * pull in HAL/FreeRTOS headers, so they can't be included here; the firmware
 * checks these match with _Static_assert in control_input_task.c. */
#define SPIN_LSW_STANDBY	2					// ge_LSW_STANDBY
#define SPIN_RSW_ALL_ON		2					// ge_RSW_ALL_ON
#define SPIN_KEY_Q			((uint16_t)1 << 6)	// KEY_OFFSET_Q
#define SPIN_KEY_E			((uint16_t)1 << 7)	// KEY_OFFSET_E
#define SPIN_KEY_SHIFT		((uint16_t)1 << 4)	// KEY_OFFSET_SHIFT
#define SPIN_KEY_CTRL		((uint16_t)1 << 5)	// KEY_OFFSET_CTRL
#define SPIN_KEY_C			((uint16_t)1 << 13)	// KEY_OFFSET_C
#define SPIN_DIAL_RANGE		660					// RC_LIMITS: side dial reads +/-660

/* What the operator is asking for, gathered once per DR16 frame. */
typedef struct {
	int16_t  side_dial;		// +/-660, 0 at rest
	uint16_t keys;			// g_remote_cmd.keyboard_keys
	int8_t   left_switch;	// ge_LSW_*
	int8_t   right_switch;	// ge_RSW_*
	uint8_t  keyboard_mode;	// 1 = KEYBOARD_CTRL_MODE, 0 = remote
	uint32_t rand_u32;		// fresh random number each frame (SPIN_VARIABLE_ENABLE)
	float    buffer_energy;	// ref_power_data.buffer_energy, J (SPIN_POWER_AWARE)
	uint32_t power_txno;	// ref_power_data_txno: changes on each 0x0202 frame
	uint32_t dmg_txno;		// ref_dmg_data_txno: changes on each 0x0206 frame (SPIN_AUTO_ON_HIT)
	uint8_t  dmg_type;		// ref_dmg_data.dmg_type of the latest 0x0206; 0 = projectile
	float    rate_max;		// live spin cap (g_spin_rate_max), via spin_rate_cap(); 0 = no spin
} spin_inputs_t;

/* Conditions that must all hold before spin may own the chassis yaw. */
typedef struct {
	uint8_t gimbal_enabled;		// gimbal_ctrl_data.enabled
	uint8_t gimbal_imu_mode;	// GIMBAL_MODE == 1
	uint8_t yaw_motor_online;	// g_motor_fault bit 8 clear
} spin_interlocks_t;

/* Reason bits for spin_dbg.interlock_bits: set = that condition is missing. */
#define SPIN_LOCK_GIMBAL_OFF	(1u << 0)
#define SPIN_LOCK_NOT_IMU		(1u << 1)
#define SPIN_LOCK_YAW_OFFLINE	(1u << 2)

/* State kept between calls to spin_command(). Zero it to reset. */
typedef struct {
	uint8_t armed;			// dial seen centred since chassis enabled
	uint8_t kb_spin;		// Q/E latched state
	uint8_t was_active;		// for enter/exit edge detection
	uint8_t c_was_down;		// C key last frame, for the variable-mode toggle edge
	uint8_t var_off;		// C toggled variable spin off (0 = on, so a reset turns it on)
	float var_u;			// current variable-spin multiplier, 0 = pick a new one
	uint32_t var_next_ms;	// when to pick the next multiplier
	uint32_t pwr_txno;		// last power_txno seen
	uint32_t pwr_ms;		// when it last changed
	uint8_t pwr_init;		// power_txno baseline taken since the reset
	uint8_t pwr_seen;		// a 0x0202 frame has arrived since the reset
	uint32_t dmg_txno;		// last dmg_txno seen
	uint8_t dmg_seen;		// dmg_txno has been recorded since the reset
	uint8_t hit_on;			// spinning because of a hit, until hit_until_ms
	uint32_t hit_until_ms;
} spin_state_t;

typedef struct {
	uint8_t active;			// 1 = spin owns yaw; 0 = caller uses follow
	float   rate;			// normalised, signed, already capped
	uint8_t entered, exited;	// edges, for PID resets
	uint8_t lock_bits;		// SPIN_LOCK_* conditions missing this frame
} spin_cmd_t;

/* Decide whether spin owns the chassis yaw this frame, and at what rate.
 * Call once per DR16 frame in every right-switch position, so the latches
 * reset while the chassis is off. Spin is refused while any interlock in
 * lock is missing (lock == NULL counts as all missing). */
spin_cmd_t spin_command(spin_state_t *s, const spin_inputs_t *in,
		const spin_interlocks_t *lock, uint32_t now_ms);

float spin_rate_cap(float x);	// NaN or <= 0 -> 0, above SPIN_RATE_HARD_MAX -> SPIN_RATE_HARD_MAX
float spin_dial_map(int16_t dial, int16_t deadband, float max_rate);	// 0 inside deadband
float spin_ramp(float target, float current, float up_rate, float brake_rate, float dt);
float spin_lead_angle(float theta, float omega_rel, float td);
float lpf1_step(float *state, float x, float dt, float tau);	// tau <= 0 -> passthrough
float gimbal_vertical_rate(float gyro_z, float gyro_x, float pitch, uint8_t project);
float spin_omega_rel(float motor_rpm, float gear_ratio);	// yaw motor rpm -> d(theta)/dt, rad/s
float spin_chassis_rate(float omega_g, float omega_rel);	// omega_c = omega_g - omega_rel
float spin_yaw_ff(float omega_c, float gain);				// yaw output that cancels omega_c
float spin_wrap_pi(float a);								// wrap to [-pi, pi]
float spin_nearest_face(float theta);						// nearest multiple of pi/2, wrapped
void  wheel_desaturate_spin_priority(float trans[4], float yaw[4], float limit);
float spin_power_scale(float buffer_j, float z_min, float z_full, float floor_scale);

/* Live values for Live Expressions / STM32CubeMonitor. Each task writes its
 * own fields every loop. Defined in movement_control_task.c. */
typedef struct {
	float cmd_yaw, act_yaw;				// normalised
	float theta, omega_rel;				// rad, rad/s
	float omega_c_raw, omega_c_filt;	// rad/s
	float ff_out;						// yaw output units
	float heading_err;					// gimbal_ctrl_data.delta_yaw, rad
	float lead;							// rad
	uint8_t spin_active, interlock_bits;
} spin_dbg_t;
extern volatile spin_dbg_t spin_dbg;

#endif /* UTILS_INC_SPIN_LOGIC_H_ */
