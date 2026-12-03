/*
 * darknus_2026_wheels.h
 *
 * WHEEL MIXING TABLES for DarkNUS Standard (todo 8).
 *
 * Kept apart from darknus_2026_config.h (which picks the layout and then
 * includes this file) so the host tests in tests/ can include it with the
 * PC's gcc. Only plain #defines go here, as in darknus_2026_spin.h.
 *
 * chassis_motion_control() mixes, per wheel:
 *     wheel = forward * VY_MULT + horizontal * VX_MULT + yaw * YAW_MULT
 * in normalised units (1.0 = CHASSIS_MAX_RPM), then scales all four down
 * together if any is above 1.0.
 */

#ifndef ROBOT_CONFIG_DARKNUS_2026_WHEELS_H_
#define ROBOT_CONFIG_DARKNUS_2026_WHEELS_H_

#ifdef WHEELS_OMNI
/* 45 degree X mount, axles pointing at the chassis centre, four omni wheels,
 * on the same modules the 45 degree mecanum wheels used (motor inboard, wheel
 * outboard, all four mounted rotationally identical). The real robot since
 * 12 Nov 2026.
 *
 * Frame: wheel i sits at angle t_i (FR 45, FL 135, BL 225, BR 315 degrees,
 * counter-clockwise from the chassis's right) at distance R from the centre.
 * An omni wheel only drives along its tangent (-sin t_i, cos t_i); the
 * rollers let it slide freely along the axle. The rim speed it needs is
 *     u_i = forward * cos t_i + left * sin t_i + W R
 * W = chassis rotation, counter-clockwise from above.
 *
 * Signs, from the code and the 30 Oct bench (MOTOR_CONVERSION.md):
 *   - positive rpm turns every wheel clockwise seen from outside (B4), which
 *     rolls it counter-clockwise around the chassis, so YAW is +K on all four
 *     (same as the MECANUM_45 tables);
 *   - the VX column is fed rel_horizontal, which is +LEFT
 *     (movement_control_task.c: D and stick-right give -1 at zero gimbal
 *     angle, and the gimbal-angle rotation there is a CCW rotation of a
 *     (forward, left) vector). So VX = +sin t_i / sqrt 2 and VY = cos t_i /
 *     sqrt 2. The table this replaced had the VX column the other way round
 *     (it would strafe left on D).
 * Still confirm on the floor (B9): spin, forward, right. If a motion is clean
 * but backwards, negate that whole column for all four wheels. There is no
 * hand to choose with omni wheels: a diagonal or wobbly motion means a wheel
 * on the wrong corner or a single wrong sign, not a column to negate.
 *
 * Scale: translation multipliers are 1/sqrt 2, not 1, so a unit command is a
 * unit chassis speed and MAX_SPEED keeps its m/s meaning (pure forward needs
 * u = v / sqrt 2 on each wheel, and all four wheels drive). YAW is
 * K = R / WHEEL_CIRC, so one unit of yaw is W = u_max / WHEEL_CIRC
 * ~= 7.25 rad/s (DM3519) as in the other layouts, and spin rates and the
 * chassis-follow gains keep their meaning. The wheels saturate at
 * W = u_max / R ~= 16.1 rad/s. */
#define OMNI_WHEEL_DIA		15.4f	// cm, measured 12 Nov 2026 (154 mm)
#define WHEEL_CIRC			(3.14159265f * OMNI_WHEEL_DIA)	// in CM, 48.38
#ifndef OMNI_R
// cm, chassis centre to the middle of a wheel (between its two roller rows).
// Measured 12 Nov 2026. CAD had the mecanum hubs at 25.33 cm; re-tape if spin
// rates look off.
#define OMNI_R				21.8f
#endif
#define OMNI_T				0.70710678f		// 1/sqrt(2)
#define OMNI_K				(OMNI_R / WHEEL_CIRC)	// ~0.451

#define FR_VX_MULT			OMNI_T		// sin 45
#define FR_VY_MULT			OMNI_T		// cos 45
#define FR_YAW_MULT			OMNI_K

#define FL_VX_MULT			OMNI_T		// sin 135
#define FL_VY_MULT			(-OMNI_T)	// cos 135
#define FL_YAW_MULT			OMNI_K

#define BL_VX_MULT			(-OMNI_T)	// sin 225
#define BL_VY_MULT			(-OMNI_T)	// cos 225
#define BL_YAW_MULT			OMNI_K

#define BR_VX_MULT			(-OMNI_T)	// sin 315
#define BR_VY_MULT			OMNI_T		// cos 315
#define BR_YAW_MULT			OMNI_K
#endif

#ifdef WHEELS_MECANUM_45
/* 45 degree X mount, axles pointing at the chassis centre, four mecanum
 * wheels of the SAME hand, modules mounted rotationally identical (motor
 * inboard, wheel outboard).
 *
 * Chassis frame: x right, y forward, W counter-clockwise from above. Wheel i
 * sits at angle t_i from +x (FR 45, FL 135, BL 225, BR 315 degrees) at
 * distance R from the centre, and s = +1 (hand A) or -1 (hand B). The rim
 * speed it needs for a chassis motion (vx, vy, W) is
 *     u_i = (-vx sin t_i + vy cos t_i) + s (vx cos t_i + vy sin t_i) + W R
 * which gives the two tables below (T = sqrt(2), K = R / WHEEL_CIRC).
 *
 * Hand B is a different table, not a sign flip: the non-zero entries move
 * between the VX and VY columns. Hand-B wheels on the hand-A table drive
 * sideways when asked to go forward. In a 45 degree mecanum X only two wheels
 * drive each pure translation (the other two freewheel on their rollers).
 *
 * Telling the hands apart: stand next to a wheel so its axle runs left-right
 * in front of you and look down at the rollers on top: "\" = hand A, "/" =
 * hand B. All four must match. On the ground (MOTOR_CONVERSION.md step B9):
 * if a motion is clean but backwards, negate that whole column for all four
 * wheels; if forward goes sideways, switch the hand - don't touch signs.
 *
 * Translation multipliers are T, not 1, so MAX_SPEED keeps its m/s meaning
 * (pure forward needs u = sqrt(2) v). K makes one unit of yaw the same
 * chassis rotation rate as in WHEELS_MECANUM_RECT (W = top rim speed /
 * WHEEL_CIRC), so spin rates and chassis-follow gains keep their meaning.
 *
 * R only scales the YAW_MULT column; the translation multipliers (+/-T) and
 * the wheel directions don't depend on it. With R = 25.33 cm one yaw unit is
 * W = u_max / WHEEL_CIRC ~= 7.25 rad/s (DM3519, 3.46 m/s), and the wheels
 * saturate at u_max / R ~= 13.7 rad/s. (With the old 30.4 cm placeholder the
 * real spin would have been ~1.20x faster than commanded.)
 */
#define MECANUM_45_HAND_A	1	// top rollers "\" (axle left-right in front of you, looking down)
#define MECANUM_45_HAND_B	2	// top rollers "/"
#ifndef MECANUM_45_HAND
#define MECANUM_45_HAND		MECANUM_45_HAND_A	// confirm on the ground (MOTOR_CONVERSION.md step B9)
#endif
#define WHEEL_CIRC			47.75f	// in CM, 152 mm wheel, same as RECT
#ifndef MECANUM_45_R
// cm, chassis centre to the middle of a wheel's contact patch.
// From CAD (Assembly Final): wheel hubs at radius 253.3 mm. Not yet tape-measured:
// check that the distance between opposite wheel centre planes is 2R = 506.6 mm.
#define MECANUM_45_R		25.33f
#endif
#define MECANUM_45_T		1.41421356f		// sqrt(2): u = sqrt(2) v for pure translation
#define MECANUM_45_K		(MECANUM_45_R / WHEEL_CIRC)

#if MECANUM_45_HAND == MECANUM_45_HAND_A
#define FR_VX_MULT			0
#define FR_VY_MULT			MECANUM_45_T
#define FR_YAW_MULT			MECANUM_45_K

#define FL_VX_MULT			(-MECANUM_45_T)
#define FL_VY_MULT			0
#define FL_YAW_MULT			MECANUM_45_K

#define BL_VX_MULT			0
#define BL_VY_MULT			(-MECANUM_45_T)
#define BL_YAW_MULT			MECANUM_45_K

#define BR_VX_MULT			MECANUM_45_T
#define BR_VY_MULT			0
#define BR_YAW_MULT			MECANUM_45_K
#elif MECANUM_45_HAND == MECANUM_45_HAND_B
#define FR_VX_MULT			(-MECANUM_45_T)
#define FR_VY_MULT			0
#define FR_YAW_MULT			MECANUM_45_K

#define FL_VX_MULT			0
#define FL_VY_MULT			(-MECANUM_45_T)
#define FL_YAW_MULT			MECANUM_45_K

#define BL_VX_MULT			MECANUM_45_T
#define BL_VY_MULT			0
#define BL_YAW_MULT			MECANUM_45_K

#define BR_VX_MULT			0
#define BR_VY_MULT			MECANUM_45_T
#define BR_YAW_MULT			MECANUM_45_K
#else
#error "MECANUM_45_HAND must be MECANUM_45_HAND_A or MECANUM_45_HAND_B"
#endif
#endif

#ifdef WHEELS_MECANUM_RECT
// Circumference of the 152 mm RoboMaster mecanum wheel (pi * 15.2 cm).
// Only used to calculate MECANUM_RECT_K below.
#define WHEEL_CIRC			47.75	//in CM

// Half track width (left-right) and half wheelbase (front-back), in CM,
// measured from the chassis centre to the middle of each wheel.
#define LX_HALF				22.5
#define LY_HALF				20.5
// Yaw mixing factor. Divided by WHEEL_CIRC so that one unit of yaw combines
// with the unit VX/VY multipliers on the same scale.
#define MECANUM_RECT_K		((LX_HALF + LY_HALF) / WHEEL_CIRC)

/* Wheel direction multipliers, found on this robot by testing each motion.
 * The left and right motors are mounted mirrored, so these don't look like a
 * textbook mecanum table, but the motion they produce is the standard X layout:
 *     FR: vy + vx - w      FL: vy - vx + w
 *     BL: vy + vx + w      BR: vy - vx - w
 * (FR and BL rollers run front-left to back-right; FL and BR run front-right
 * to back-left.)
 *
 * To re-check after changing motors or wiring, with the gimbal pointing
 * straight ahead (otherwise the drive directions are rotated to follow it):
 *   1. forward only  -> fix the VY_MULTs  (all four wheels push forward)
 *   2. sideways only -> fix the VX_MULTs  (diagonal pairs: FR with BL, FL with BR)
 *   3. spin only     -> fix the YAW_MULTs (left side opposite to right side)
 * If a motion is clean but goes the wrong way, negate all four of that set
 * together - flipping a single wheel breaks the pattern. */
#define FR_VX_MULT			1
#define FR_VY_MULT			-1
#define FR_YAW_MULT			(-MECANUM_RECT_K)

#define FL_VX_MULT			1
#define FL_VY_MULT			1
#define FL_YAW_MULT			(-MECANUM_RECT_K)

#define BL_VX_MULT			-1
#define BL_VY_MULT			1
#define BL_YAW_MULT			(-MECANUM_RECT_K)

#define BR_VX_MULT			-1
#define BR_VY_MULT			-1
#define BR_YAW_MULT			(-MECANUM_RECT_K)
#endif

#endif /* ROBOT_CONFIG_DARKNUS_2026_WHEELS_H_ */
