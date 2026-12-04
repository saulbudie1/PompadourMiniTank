/*
 * darknus_2026_spin.h
 *
 * SPINSPIN CONFIGURATION for DarkNUS Standard.
 * Design: docs/SPINSPIN_SPEC.md
 *
 * Kept apart from darknus_2026_config.h (which includes it) because the host
 * tests in tests/ compile spin_logic.c with the PC's gcc, and this file must
 * not pull in any HAL or FreeRTOS header. Only plain #defines go here.
 *
 * Every value is a safe default, not a tuned one. The real numbers come from
 * the bring-up tests named on each line. Each define is wrapped in #ifndef so
 * the host tests can override it with -D.
 *
 * The spin cap is live: g_spin_rate_max (defined in movement_control_task.c)
 * can be written while the robot runs, from the debugger (Live Expressions)
 * or the bench GUI Tune tab (once tools/bench3 has a row for it), and goes
 * back to SPIN_RATE_MAX on reset.
 * spin_rate_cap() in spin_logic.c reads NaN or <= 0 as 0 (no spin) and
 * limits it to SPIN_RATE_HARD_MAX.
 *
 * Settings this feature also uses that live elsewhere:
 *   CHASSIS_YAW_MAX_RPM, SPIN_ACCELERATION ... darknus_2026_config.h
 *   SPIN_ANGLE_LEAD .......................... robot_config.h (drift lead T_d, s)
 */

#ifndef ROBOT_CONFIG_DARKNUS_2026_SPIN_H_
#define ROBOT_CONFIG_DARKNUS_2026_SPIN_H_

/* ---- Direction and dial ---- */
#ifndef SPIN_DIRECTION
#define SPIN_DIRECTION			1		// +1 spin CCW (seen from above), -1 CW. Set by: sign test on robot
#endif
#ifndef SPIN_DIAL_INVERT
#define SPIN_DIAL_INVERT		1		// dial direction -> spin direction (+1/-1). Set by: bench
#endif
#ifndef SPIN_DIAL_DEADBAND
#define SPIN_DIAL_DEADBAND		150		// dial counts treated as centre. Set by: bench (dial rest + noise)
#endif

/* ---- Rates (normalised chassis units, 1.0 = top wheel speed) ----
 * The live spin cap is the variable g_spin_rate_max (movement_control_task.c).
 * SPIN_RATE_MAX is only its boot value. */
#ifndef SPIN_RATE_MAX
#ifdef USE_HAL_DRIVER
#define SPIN_RATE_MAX			0.50f	// robot build: initial value of g_spin_rate_max; the live cap is the variable. Raised from 0.20 on the robot, 4 Dec 2026 (about 2.7 rad/s at 3/4 dial). Power draw at this rate not measured yet
#else
#define SPIN_RATE_MAX			0.20f	// host tests (no USE_HAL_DRIVER): the value their expected numbers were written for
#endif
#endif
#ifndef SPIN_RATE_HARD_MAX
#define SPIN_RATE_HARD_MAX		2.2f	// highest cap g_spin_rate_max may set: ~1/OMNI_K (0.451); above it a wheel saturates on spin alone
#endif
#ifndef SPIN_KB_FRAC
#define SPIN_KB_FRAC			1.0f	// keyboard (Q) spin rate as a fraction of the live cap. Set by: robot
#endif
#ifndef CHASSIS_YAW_BRAKE
#define CHASSIS_YAW_BRAKE		2.4f	// spin-down rate, normalised/s, never instant. Set by: robot
#endif

/* ---- Gimbal chassis-rate feedforward (Phase 2) ---- */
//#define YAW_FF_ENABLE					// gimbal chassis-rate feedforward on/off (default off)
#ifndef YAW_FF_GAIN
#define YAW_FF_GAIN				0.0f	// yaw output units per rad/s (datasheet guess ~750). Set by: bench fit
#endif
#ifndef YAW_FF_TAU
#define YAW_FF_TAU				0.015f	// low-pass time constant on omega_c, s. Set by: robot
#endif
#ifndef YAW_REL_SIGN
#define YAW_REL_SIGN			1		// sign of encoder rate vs CCW convention (motor is upside down). Set by: bench/robot
#endif
#ifndef YAW_FF_PROJECT
#define YAW_FF_PROJECT			0		// 1 = project gyro onto vertical (only if Dev C pitches with the barrel). Set by: mech answer
#endif
#ifndef YAW_FF_PROJ_X_SIGN
#define YAW_FF_PROJ_X_SIGN		1		// sign of the omega_x term in the projection. Set by: bench tilt test
#endif

/* ---- Drift lead (Phase 2). T_d itself is SPIN_ANGLE_LEAD in robot_config.h ---- */
#ifndef SPIN_LEAD_TAU
#define SPIN_LEAD_TAU			0.02f	// low-pass on omega_rel used for the lead, s. Set by: robot
#endif

/* ---- Bench only ---- */
//#define BENCH_NO_MOTORS				// yaw motor treated online, theta = 0. Never for a match

/* ---- Phase 3 features, each off by default ---- */
//#define SPIN_KB_MAP					// keyboard: Shift = full spin, Ctrl = slow patrol, C = variable on/off
#ifndef SPIN_KB_PATROL
#define SPIN_KB_PATROL			0.3f	// Ctrl patrol rate as a fraction of the live cap (g_spin_rate_max)
#endif
//#define SPIN_PRIORITY_DESAT			// scale translation, not spin, when a wheel saturates
/* Dial spin in every left-switch position, so the robot can fire while it
 * spins (turned on 4 Dec 2026). On for the robot build only: USE_HAL_DRIVER
 * comes from the CubeIDE project, so the host tests in tests/ still build the
 * STANDBY-only default and switch this on with -D where they test it. */
#if defined(USE_HAL_DRIVER) && !defined(SPIN_DIAL_ANY_SWITCH)
#define SPIN_DIAL_ANY_SWITCH
#endif
//#define SPIN_VARIABLE_ENABLE			// random spin rate between SPIN_VAR_MIN and SPIN_VAR_MAX
#ifndef SPIN_VAR_MIN
#define SPIN_VAR_MIN			0.6f	// lowest rate multiplier in variable mode
#endif
#ifndef SPIN_VAR_MAX
#define SPIN_VAR_MAX			1.0f	// highest rate multiplier in variable mode
#endif
#ifndef SPIN_VAR_T_MIN_MS
#define SPIN_VAR_T_MIN_MS		400		// shortest time between new multipliers, ms
#endif
#ifndef SPIN_VAR_T_MAX_MS
#define SPIN_VAR_T_MAX_MS		1200	// longest time between new multipliers, ms
#endif
//#define SPIN_POWER_AWARE				// lower the spin cap as the referee buffer energy drops
#ifndef SPIN_PWR_Z_MIN
#define SPIN_PWR_Z_MIN			20.0f	// buffer energy (J) at or below which the cap is at the floor. Set by: power test
#endif
#ifndef SPIN_PWR_Z_FULL
#define SPIN_PWR_Z_FULL			45.0f	// buffer energy (J) at or above which the cap is full. Set by: power test
#endif
#ifndef SPIN_PWR_FLOOR
#define SPIN_PWR_FLOOR			0.3f	// lowest cap multiplier. Set by: power test
#endif
#ifndef SPIN_PWR_STALE_MS
#define SPIN_PWR_STALE_MS		500		// no 0x0202 frame for longer than this -> use the floor
#endif
//#define SPIN_AUTO_ON_HIT				// spin for SPIN_HIT_MS after a projectile hit
#ifndef SPIN_HIT_MS
#define SPIN_HIT_MS				3000	// spin time after a hit, ms
#endif
//#define SPIN_EXIT_NEAREST_FACE		// after spin, follow to the nearest pi/2 instead of 0. Needs mech sign-off

#endif /* ROBOT_CONFIG_DARKNUS_2026_SPIN_H_ */
