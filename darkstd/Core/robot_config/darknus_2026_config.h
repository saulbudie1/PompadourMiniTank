/*
 * darknus_2026_config.h
 *
 *  Created on: Aug 28, 2026
 *      Author: Tanush
 *
 * Every robot-specific setting for DarkNUS Standard (darkstd) lives here:
 * motor IDs and CAN buses, PID gains, speeds, wheel layout and gimbal centres.
 *
 * Where to find things:
 *   PID gains ............ this file (search for _KP / _KI / _KD)
 *   PID code ............. Core/utils/Src/motor_control.c (speed_pid, angle_pid)
 *   Motor IDs and CAN .... "MOTOR ID AND CAN CONFIGURATION" near the bottom
 *   Gimbal centres ....... "GIMBAL CONFIGURATION"
 *   General settings ..... Core/robot_config/robot_config.h
 *
 * PID GAINS ARE NOT TUNED. Every gain below is only a starting value.
 */

#ifndef ROBOT_CONFIG_DARKNUS_2026_CONFIG_H_
#define ROBOT_CONFIG_DARKNUS_2026_CONFIG_H_

#include "darknus_2026_hud.h"
#include "motor_config.h"

#define BULLET_17
/********************* DEV C IMU CONFIGURATION ***********/
//#define BOARD_DOWN
//0 for SWDIO port to be roll, 1 for SWDIO port to be pitch, 2 for vertical mount SWDIO port to the right
#define IMU_ORIENTATION 	1

/* Direction of the IMU's yaw reading. This sign is inside the yaw feedback
 * loop (YAW_INVERT further down only flips the stick direction).
 * If the sign is wrong, the gimbal spins away in one direction as soon as it
 * is enabled instead of holding its heading - flip this if that happens. */
#define IMU_YAW_INVERT		-1
#define IMU_PITCH_INVERT	1
//nothing uses roll.....yet
#define IMU_ROLL_INVERT		1
/* IMU GYRO CORRECTION (imu_processing_task.c, still-check in gimbal_control_task.c)
 * Added 4 Dec 2026: the power-on calibration (G_OFFSET_CALI) stores whole-LSB
 * offsets, and the leftover fraction plus warm-up left ~0.6 deg/min of yaw
 * drift, which chassis-follow then followed. This learns the rest.
 *  - Gyro bias: learned whenever the robot is still and subtracted, on top of
 *    the power-on offsets. "Still" = no chassis wheel turning or being driven,
 *    gimbal motors at 0 rpm, right stick centred, and gyro + accelerometer
 *    agreeing nothing moves. The bias is averaged over IMU_BIAS_WINDOW_S
 *    windows: the first sets it, later ones blend in with time constant
 *    IMU_BIAS_TAU_S (follows warm-up). While yaw holds, the gimbal turns slowly
 *    to follow any drift, so the true yaw rate comes from the yaw encoder;
 *    IMU_YAW_ENC_DIR is +1 because the encoder angle rises with
 *    imu_heading.yaw on this robot (measured 21 Nov 2026).
 *  - Accelerometer trust (multiplies AHRSKp): 1 when still,
 *    IMU_ACC_MOVING_WEIGHT while driving, 0 when |accel| is more than
 *    IMU_ACC_REJECT_TOL off 1 g (hard acceleration/braking) or the IMU turns
 *    faster than IMU_ACC_REJECT_RATE, so driving and braking do not tilt the
 *    pitch estimate. Boosted to IMU_STARTUP_ACC_WEIGHT for the first
 *    IMU_STARTUP_S so pitch settles fast after power-on.
 * Comment out IMU_GYRO_CORRECTION to get the old behaviour back.
 * Watch gyro_corr in Live Expressions: bias, still, accel_weight, windows. */
#define IMU_GYRO_CORRECTION
#define IMU_GRAVITY				9.81f	// m/s^2
#define IMU_STILL_RATE			0.02f	// rad/s, fastest turn that still counts as still
#define IMU_STILL_RATE_UNCAL	0.06f	// rad/s, same, before the first window
#define IMU_STILL_ACC_TOL		0.03f	// fraction of 1 g
#define IMU_STILL_LPF_S			0.05f	// s, smoothing for the stillness test
#define IMU_STILL_WHEEL_RPM		10		// chassis wheel rotor rpm that counts as moving
#define IMU_STILL_STICK			10		// right-stick deflection that counts as aiming
#define IMU_BIAS_WINDOW_S		1.0f	// s
#define IMU_BIAS_TAU_S			30.0f	// s
#define IMU_YAW_ENC_DIR			1
#define IMU_ACC_MOVING_WEIGHT	0.1f
#define IMU_ACC_REJECT_TOL		0.08f	// fraction of 1 g
#define IMU_ACC_REJECT_RATE		1.0f	// rad/s
#define IMU_STARTUP_S			2.0f	// s
#define IMU_STARTUP_ACC_WEIGHT	20.0f

/* Referee power-buffer current limiting (currently off).
 * When on, update_power_limiter() scales chassis current down as the referee's
 * buffer_energy drops, to a floor of CHASSIS_MAX_CURRENT * BUFFER_MIN. The
 * buffer is ignored until it has read non-zero once since boot: an offline
 * MC02 reports buffer_energy 0 for good (bench 29 Oct), which used to hold the
 * chassis at that floor so it looked like it "won't move". Turn on for matches
 * once the referee link is working. */
//#define REF_POWER_LIM
/* Measure the gyro offsets at power-on (bsp_imu.c gyro_offset_cali()). The
 * robot must be still for ~1 s after power-on; status in g_gyro_cal_status.
 * For fixed offsets instead, remove this and define G_X/Y/Z_OFFSET (raw LSB). */
#define G_OFFSET_CALI
#define ZERO_ROLL

/********************* CONTROL SENSITIVITIES ***********/
/* Stick gimbal speeds, in rad per DR16 frame: remote_gimbal_input()
 * (control_remote.c) adds stick / 660 * REMOTE_*_SPEED to the target once
 * per remote frame. control_input_task() waits in ulTaskNotifyTake() for
 * dbus_remote_ISR() (bsp_dbus_input.c, from the DBUS DMA-complete callback),
 * and the DR16 sends a frame every ~14 ms, so full-stick rate is about
 * value * 70 rad/s. The CONTROL_DELAY (5 ms) vTaskDelayUntil() only sets
 * the fastest the task could run, not the rate (it is not * 1000 /
 * CONTROL_DELAY). 14 Nov: yaw 0.043 = 3.0 rad/s, pitch 0.020 = 1.4 rad/s.
 * Pitch is positive: stick up raises the target and imu_heading.pit is
 * nose-up positive, so stick up = barrel up. */
#define REMOTE_YAW_SPEED 	 	0.043			//Speed of gimbal yaw turning: 3.0 rad/s at full stick
#define REMOTE_PITCH_SPEED 	 	0.020			//Speed of gimbal pitch turning: 1.4 rad/s at full stick, stick up = barrel up
/* Stick deadband in DR16 counts (sticks read +/-660): remote_deadband()
 * (remote_logic.c), on right_x/right_y for the gimbal and left_x/left_y for
 * the chassis in control_remote.c. Inside it the stick reads 0; outside it
 * starts from 0 and is rescaled to the full range, so full stick still gives
 * 660 (and the full-stick rates above). */
#define REMOTE_DEADBAND			10

/* Mouse sensitivities, kept as multiples of REMOTE_*_SPEED. Yaw is unchanged
 * by the 14 Nov stick change: 700 * 0.043 = 30, as before. Pitch is
 * 750 * 0.020 = +15; it was -15, so the mouse pitch direction flipped with
 * the REMOTE_PITCH_SPEED sign. Mouse sign not checked on the robot yet
 * (bench GUI T4). */
#define MOUSE_X_SENSITIVITY		(700 * REMOTE_YAW_SPEED)	//Speed of yaw turning with mouse, dependent on above speed
#define MOUSE_Y_SENSITIVITY 	(750 * REMOTE_PITCH_SPEED)	//Speed of pitch turning with mouse,  dependent on above speed

/*********************** MANUAL CONTROL CONFIGURATION *******************/
//Inverts for both keyboard and mouse controls
#define YAW_INVERT  			-1				// 1 to invert control -1 to disable
#define PITCH_INVERT  			1				// 1 to invert control -1 to disable

#define MOUSE_X_INVERT			1				// Set to -1 if it needs to be inverted
#define	MOUSE_Y_INVERT			-1				// Set to -1 if it needs to be inverted

#define KEYBD_MAX_SPD 			1				// % of max speed

#define GIMBAL_MODE 			1				// 1 for IMU control, 0 for absolute angle based control

/*********************** REFEREE SYSTEM CONFIGURATION *******************/

/*********************** LAUNCHER CONFIGURATION ***********************/
/* The feeder only turns while firing AND once both flywheels are within
 * LAUNCHER_MARGIN rpm of their target (PROJECTILE_SPEED * PROJECTILE_SPEED_RATIO)
 * and within LAUNCHER_DIFF_MARGIN rpm of each other. So any flywheel problem
 * also stops the feeder. */
#define FEEDER_SPEED			1200
#define	PROJECTILE_SPEED		20.5

#define PROJECTILE_SPEED_RATIO	310		//rpm per m/s of the friction wheels
#define FEEDER_SPEED_RATIO		8								//projectiles per round of the feeder

// prevents pilots from overheating when firing
#define OVERHEAT_PROTECTION
#define OVERHEAT_MARGIN 	2
#define OVERHEAT_EXCESS 	2
#define OVERHEAT_OFFSET		20

#define FEEDER_MOTOR_TYPE	TYPE_M2006
// FEEDER PID VALUES (speed loop: target feeder RPM -> C610 current)
#define FEEDER_KP 			5
#define FEEDER_KI  			20
#define FEEDER_KD  			0
/* Integral-term limit in output units (C610 current), matching the old
 * STM32/darkstd speed_pid(), which also applies KI before clamping. */
#define FEEDER_MAX_INT		10000
// FEEDER_ANGLE PID VALUES
#define FEEDER_ANGLE_KP 		1000
#define FEEDER_ANGLE_KD  		0
#define FEEDER_ANGLE_KI  		0
#define FEEDER_ANGLE_INT_MAX  	0
#define FEEDER_MAX_RPM			100

#define FEEDER_JAM_TORQUE  		9800		// only the ANGLE_FEEDER paths use this; the speed feeder goes by rpm and time (below)
#define FEEDER_JAM_RPM			100			// motor rpm; firing but below this for FEEDER_JAM_CONFIRM_TIME = jammed (firing speed is 5400)
#define FEEDER_UNJAM_SPD  		-40		// feeder output rpm while backing off a jam (slow reverse; firing is FEEDER_SPEED / FEEDER_SPEED_RATIO = 150)
#define FEEDER_UNJAM_TIME		250		// ms of backing off, then normal feeding resumes (~1/6 turn at -40 rpm)
#define FEEDER_JAM_CONFIRM_TIME	100			// ms the feeder must stay stopped while firing before it counts as a jam
#define FEEDER_MAX_CURRENT		10000
/* Feeder direction. 6 Nov 2026: the feeder spun the wrong way on the robot,
 * so this is flipped from 1 to -1. It flips the firing speed AND the reverse
 * unjam speed together (launcher_control in launcher_control_task.c); the
 * jam check uses abs() on torque and rpm, so it works either way. */
#define FEEDER_INVERT			1

// FRICTION WHEELS PID VALUES (speed loop: target flywheel RPM -> C620 current)
#define FRICTION_SB_SPIN		0.5 // ratio of max flywheel speed
#define FRICTION_KP  			5
#define FRICTION_KI  			0
#define FRICTION_KD  			0
#define FRICTION_MAX_CURRENT 	16384
#define FRICTION_MAX_INT		10000
#define FRICTION_INVERT			-1
#define LAUNCHER_MARGIN			300
#define LAUNCHER_DIFF_MARGIN	300
#define FRICTION_OFFSET			0

#define CLEAR_DELAY				1000

/*********************** CHASSIS CONFIGURATION ***********************/
/* CHASSIS WHEEL MOTOR (todo 8). TYPE_DM3519_DJI_MODE = DM-S3519 on DM3520
 * drivers flashed with Damiao's 1-to-4 firmware V6641: the robot's wheels.
 * TYPE_M3508 (M3508 on C620s) only keeps the C620 code path compiling in CI;
 * there is no M3508 chassis any more. It uses the same IDs and wheel layout.
 * CI overrides this with -D. */
#ifndef CHASSIS_MOTOR_TYPE
#define CHASSIS_MOTOR_TYPE		TYPE_DM3519_DJI_MODE
#endif
/* DM3519 wire format. Naming: our drivers run Damiao's 1-to-4 firmware
 * (V6641, FW REV 6.6.4.1), but on our bus that firmware speaks the C620
 * format, so in code it is DM3519_PROTO_3508_CLONE. DM3519_PROTO_1TO4 is the
 * vendor note's description of 1-to-4 (0x3FE / 0x301, output rpm * 100),
 * which these drivers do NOT use.
 * Feedback format proven on 2026-10-27 (0x200 + ID, big-endian, rotor rpm,
 * scale 1.0, from the DM tool CAN tab and hand-turn logs). The 0x200 command
 * frame is still to be bench-confirmed (MOTOR_CONVERSION.md step B3). */
#ifndef DM3519_PROTOCOL
#define DM3519_PROTOCOL			DM3519_PROTO_3508_CLONE
#endif
/* Raw DM3519 speed field * this = rotor-equivalent rpm. */
#ifndef DM3519_FB_RPM_SCALE
#if DM3519_PROTOCOL == DM3519_PROTO_1TO4
#define DM3519_FB_RPM_SCALE		((3591.0f / 187.0f) / 100.0f)	// output rpm * 100, vendor note
#else
// rotor rpm, like a C620. Proven: integrated speed field = encoder turns
// within 0.4 %.
#define DM3519_FB_RPM_SCALE		1.0f
#endif
#endif

#if CHASSIS_MOTOR_TYPE == TYPE_M3508
#define CHASSIS_MAX_OUTPUT		M3508_MAX_OUTPUT
#define CHASSIS_MAX_RPM			M3508_MAX_RPM
#define CHASSIS_GEARBOX			M3508_GEARBOX_RATIO
#define CHASSIS_FB_BASE_ID		CAN_3508_ALL_ID
#elif CHASSIS_MOTOR_TYPE == TYPE_DM3519_DJI_MODE
#define CHASSIS_MAX_OUTPUT		DM3519_MAX_OUTPUT
#define CHASSIS_MAX_RPM			DM3519_MAX_RPM
#define CHASSIS_GEARBOX			DM3519_GEARBOX_RATIO
#if DM3519_PROTOCOL == DM3519_PROTO_1TO4
#define CHASSIS_FB_BASE_ID		CAN_DM_ALL_ID
#elif DM3519_PROTOCOL == DM3519_PROTO_3508_CLONE
#define CHASSIS_FB_BASE_ID		CAN_3508_ALL_ID
#else
#error "DM3519_PROTOCOL must be DM3519_PROTO_1TO4 or DM3519_PROTO_3508_CLONE"
#endif
/* Feedback gate: if any wheel has not reported for CHASSIS_FB_TIMEOUT_US, all
 * four outputs go to 0 and the PIDs reset, as when the chassis is disabled.
 * Off for the M3508 build, which is only there to keep the C620 path
 * compiling. */
#define CHASSIS_FEEDBACK_GATE
#else
#error "CHASSIS_MOTOR_TYPE must be TYPE_M3508 or TYPE_DM3519_DJI_MODE"
#endif
#define CHASSIS_FB_TIMEOUT_US	50000	// 10 chassis cycles

/* BENCH LIMITS for commissioning new wheel motors. Robot on blocks, wheels off
 * the ground. Scales all four wheel targets together so none exceeds
 * CHASSIS_BENCH_RPM (rotor-equivalent; 600 ~= 31 output rpm), caps wheel
 * current at CHASSIS_BENCH_MAX_CURRENT, and turns on g_chassis_raw_cmd[] in
 * movement_control_task.c (bench step 4). Never leave it on for driving. */
//#define CHASSIS_BENCH_LIMITS
#define CHASSIS_BENCH_RPM			600
#define CHASSIS_BENCH_MAX_CURRENT	1500

// CHASSIS WHEELS PID VALUES (speed loop: target wheel RPM -> ESC current
// counts, C620 or DM3520 in 1-to-4). KI 1 and KD 0 are JiaHe's 14 Nov bench
// values (were KI 0, KD 0.2), so the wheels run as PI. speed_pid's I is per
// second (ki * e * dt), capped by CHASSIS_INT_MAX.
#define CHASSIS_KP  		8.0
#define CHASSIS_KI  		40
#define CHASSIS_KD  		0
/* All *_INT_MAX / *_MAX_INT values limit the integral TERM (KI already
 * applied), in the same units as the loop's output / max_out. */
#define CHASSIS_INT_MAX  	3000
/* Low-pass on the wheel D term, time constant in seconds (0 = off). With
 * CHASSIS_KD 0 the D term is zero and this does nothing; it matters again only
 * if KD goes back up. Raw wheel rpm is an integer and noisy; at a 5 ms loop the
 * old KD 0.2 gave KD/dt = 0.2/0.005 = 40 current units per rpm of
 * cycle-to-cycle jitter unfiltered. 0.02 s ~ 4 loop cycles. */
#define CHASSIS_D_LPF_TAU	0.02f
/* Wheel current cap in command counts (+/-16384 = +/-20 A, C620 scale, B8):
 * 4000 = 4.88 A per wheel, ~1.86 N.m at the wheel (DM-S3519 Kt 3.5/9.2 =
 * 0.38 N.m/A, output side). */
#define CHASSIS_MAX_CURRENT 4000
#ifdef CHASSIS_BENCH_LIMITS
#define CHASSIS_CURRENT_LIMIT	CHASSIS_BENCH_MAX_CURRENT
#else
#define CHASSIS_CURRENT_LIMIT	CHASSIS_MAX_CURRENT
#endif
#define CHASSIS_MIN_CURRENT 0
#define BUFFER_MIN			0.25	// power buffer minimum, at zero buffer left, motors will draw CHASSIS_MAX_CURRENT * BUFFER_MIN
									// tune this by seeing if pilot likes the speed
#define BUFFER_FULL			45		// buffer energy in J above which the chassis is unrestricted
#define CHASSIS_CAN_SPINSPIN
#define CHASSIS_SPINSPIN_MAX 1

/* SPEED AND ACCELERATION SCALE - these values are NORMALISED, where
 * 1.0 == CHASSIS_MAX_RPM rotor (or rotor-equivalent) RPM. Both motors have a
 * 19.2:1 gearbox (3591/187); on a WHEEL_CIRC = 47.75 cm wheel:
 *
 *     M3508:   1.0  ==  9000 rotor rpm  ==  469 output rpm  ==  3.73 m/s
 *     DM3519:  1.0  ==  8353 rotor rpm  ==  435 output rpm  ==  3.46 m/s
 *
 * MAX_SPEED is the top speed as a fraction of that. CHASSIS_SPEED_BOOST is
 * added on top whenever spinspin is off:
 *                     M3508       DM3519
 *     0.34            1.27 m/s    1.18 m/s
 *     0.34 + 0.15     1.83 m/s    1.70 m/s   (normal driving)
 * These m/s figures assume unit translation gain, which OMNI_T and
 * MECANUM_45_T provide in the 45 degree mount; the physical top speed there
 * is 3.46 / sqrt(2) = 2.45 m/s with mecanum (DM3519).
 *
 * WHEELS_OMNI (the real robot since 12 Nov) has 154 mm wheels, WHEEL_CIRC
 * 48.38 cm, so on DM3519 1.0 == 3.51 m/s: 0.34 -> 1.19 m/s, 0.49 -> 1.72 m/s.
 * Pure forward only uses 1/sqrt(2) of each wheel's speed there, so a
 * full-scale command (1.0) never saturates a wheel going straight.
 *
 * MAX_ACCEL is in normalised units PER SECOND (spin_ramp() adds
 * MAX_ACCEL * dt each 5 ms cycle), so 0.8 -> 3.0 m/s^2 = 0.3 g on M3508
 * (2.8 m/s^2 on DM3519).
 * Rollers grip at roughly 0.4-0.6 g; ask for more and the wheels slip.
 * If the robot skids when starting, lower MAX_ACCEL; when stopping, lower
 * CHASSIS_BRAKE. Lowering MAX_SPEED only makes it slower.
 */
#define MAX_SPEED 		    0.34
#define MAX_ACCEL			0.8
/* How fast translation may slow down, same units as MAX_ACCEL. Releasing the
 * stick used to stop the wheels in one step; now it brakes at this rate.
 * Starts equal to MAX_ACCEL; raise it if stopping feels slow, lower it if the
 * wheels skid when stopping. Not tuned. */
#define CHASSIS_BRAKE		MAX_ACCEL

/* Top chassis rotation rate for chassis-follow, normalised the same way.
 * Lower it if the chassis skids in place while turning. Spinspin has its own
 * cap, SPIN_RATE_MAX in darknus_2026_spin.h. */
#define CHASSIS_YAW_MAX_RPM		0.55

/* CHASSIS-FOLLOW PID. chassis_center_yaw() in control_input_task.c turns the
 * chassis to line up behind the gimbal, using the yaw motor's angle away from
 * YAW_CENTER as the error. It runs whenever the chassis is on and spinspin is
 * not active. To switch it off while testing something else, set
 * CHASSIS_YAW_KP, KI and KD to 0.
 *
 * The gains are set once, in chassis_yaw_pid_init(), so a live write to
 * yaw_pid_data.kp / .ki / .kd (debugger, bench GUI Tune) stays until reboot.
 * (Except with LVL_TUNING, which sets them from the robot level every cycle.)
 *
 * Verified on this in-line mecanum robot on 3 Dec 2026 via live tuning:
 * positive KP turned the chassis away from the gimbal; negative KP follows
 * correctly. KP -0.175, KI/KD 0 followed small left/right turns and stopped
 * when aligned, with CHASSIS_BENCH_LIMITS enabled. Retest if limits change.
 * Direction correction is local to follow; keep wheel/spinspin signs. */
#define CHASSIS_YAW_KP 			-0.175f
#define CHASSIS_YAW_KI			0
#define CHASSIS_YAW_KD 			0
/* Low-pass time constant (s) on the chassis-follow D term. The error is the
 * yaw encoder angle, so the raw derivative is mostly encoder noise:
 * one 8192-count step (0.77 mrad) in a 5 ms cycle reads as 0.15 rad/s.
 * 0.02 s ~ 4 control cycles, same as CHASSIS_D_LPF_TAU. */
#define CHASSIS_YAW_D_LPF_TAU	0.02f
/* The old yaw_pid_data.int_max was never initialized and stayed zero.
 * Keep integral disabled to preserve that behavior with the old KI value. */
#define CHASSIS_YAW_INT_MAX		0.0f

// Deadband: a follow output smaller than this is set to 0, so the chassis does
// not keep hunting back and forth near centre.
#define CHASSIS_YAW_MIN			0.02
/* How fast the chassis rotation rate may change, in the same units as
 * MAX_ACCEL. This limits how quickly chassis-follow responds more than
 * CHASSIS_YAW_KP does. Too high and the wheels skid. */
#define SPIN_ACCELERATION		1.2

// Added to MAX_SPEED when spinspin is off - see the scale note at MAX_SPEED.
#define CHASSIS_SPEED_BOOST		0.15

/*********************** WHEEL CONFIGURATION ***********************/
/* Exactly ONE of the three. The default is the real robot; another layout
 * can be picked with -D (CI does), or by defining it here.
 *
 * WHEELS_OMNI / WHEELS_MECANUM_45: wheels mounted in a 45 degree X
 * arrangement, axes pointing at the chassis centre. OMNI is the real robot
 * (OMNI_WHEEL_DIA and OMNI_R in darknus_2026_wheels.h). For MECANUM_45 a 2+2
 * set is lopsided or singular here depending on where the pairs go; use
 * four of one hand and set MECANUM_45_HAND (darknus_2026_wheels.h).
 *
 * WHEELS_MECANUM_RECT: wheels mounted normally on a rectangular chassis,
 * axles left-right, all facing the front - the layout most mecanum kits
 * ship for. Needs LX_HALF (half track width) and LY_HALF (half wheelbase)
 * measured from the chassis centre, not a single diagonal DIST.
 *
 * In every case, the signs below assume a motor orientation. Flip the sign
 * of any wheel that turns the wrong way for the motors as they are actually
 * mounted: drive pure forward and correct the VY_MULTs, then pure sideways
 * for the VX_MULTs, then spin for the YAW_MULTs.
 */
#define WHEELS_MECANUM_RECT
#if !defined(WHEELS_OMNI) && !defined(WHEELS_MECANUM_45) && !defined(WHEELS_MECANUM_RECT)
#define WHEELS_OMNI			// real robot (12 Nov 2026): 45 degree X mount, omni wheels
#endif
#if (defined(WHEELS_OMNI) + defined(WHEELS_MECANUM_45) + defined(WHEELS_MECANUM_RECT)) != 1
#error "define exactly one of WHEELS_OMNI, WHEELS_MECANUM_45, WHEELS_MECANUM_RECT"
#endif

/* The tables (VX/VY/YAW_MULT per wheel, WHEEL_CIRC, OMNI_R, MECANUM_45_HAND,
 * MECANUM_45_R) live in darknus_2026_wheels.h (plain #defines only, so the
 * host tests can include it). */
#include "darknus_2026_wheels.h"

/*********************** SPINSPIN CONFIGURATION ***********************/
/* Spin signs, dial deadband, rates, feedforward and the Phase 3 feature flags
 * live in darknus_2026_spin.h (plain #defines only, so the host tests can
 * include it). See docs/SPINSPIN_SPEC.md. */
#include "darknus_2026_spin.h"

/*********************** GIMBAL CONFIGURATION ***********************/
/* GIMBAL CENTRES (PITCH_CENTER, YAW_CENTER): the raw motor encoder value
 * (0-8191) when the gimbal points straight ahead and level.
 * To measure: power the motors with the right switch UP (shutdown) so nothing
 * is driven, push the gimbal to straight-ahead by hand, and read
 * yaw_motor.raw_data.angle[0] (or pitch_motor.raw_data.angle[0]) in Live
 * Expressions. YAW_CENTER is what chassis-follow lines the chassis up with,
 * so a wrong value makes the chassis turn by itself.
 */
#define PITCH_SINGLE_PID_LOOP	// define to enable single PID loop instead of cascade PID for pitch
#define PITCH_MOTOR_TYPE		TYPE_GM6020
/* Measured 14 Nov: positive GM6020 voltage moves the barrel DOWN (encoder vs
 * IMU r = -1.0). The controller works in barrel-up-positive (PID, gravity
 * FF, gyro brake); this maps it to motor voltage. calculate_direct_pitch()
 * (IMU path, imu_mode 1) multiplies its final, clamped output by it; the
 * encoder path (gimbal_angle_control(), imu_mode 0) does not use it. */
#define PITCH_MOTOR_DIR			-1

#ifndef PITCH_SINGLE_PID_LOOP
#define PITCH_ANGLE_KP	  		80
#define PITCH_ANGLE_KI  		0
#define PITCH_ANGLE_KD  		3
#define PITCH_ANGLE_INT_MAX		0
#endif
#define PITCH_MAX_RPM			60
/* PITCH GAINS. PITCH_SINGLE_PID_LOOP is defined, so calculate_direct_pitch()
 * in gimbal_control_task.c calls
 *     speed_pid(target pitch, IMU pitch, &pitch_motor.rpm_pid)
 * The error is an ANGLE IN RADIANS (not RPM) and the output is GM6020 voltage,
 * limited to PITCH_MAX_CURRENT. Pitch travel is -0.35..+0.686 rad, so the
 * error never goes past about 1 rad - KP has to be in the thousands to have
 * any real strength. Gravity is held by the gravity feedforward below, so KI
 * only trims what the fit misses.
 * Tuned 14 Nov live in the bench GUI (Tune -> Pitch, confirmed 14:48), with
 * the gravity FF and PITCH_GYRO_KD below: single flicks 0-10 % overshoot,
 * settle 0.02-0.25 s. */
#define PITCHRPM_KP				100000
#define PITCHRPM_KI				60000
#define PITCHRPM_KD				0
#define PITCHRPM_INT_MAX		18000
#define PITCH_MAX_CURRENT		20000

#define PITCH_CENTER			5250
#define PITCH_MAX_ANG			0.50
#define PITCH_MIN_ANG			-0.18
/* Pitch encoder limits (PITCH_SINGLE_PID_LOOP only). PITCH_MIN_ANG/MAX_ANG
 * are IMU (world) angles, so on a tilted chassis they can drive the barrel
 * into a stop. With PITCH_ENC_LIMITS defined, calculate_direct_pitch() also
 * keeps pitch_motor.angle_data.adj_ang (barrel against the chassis) inside
 * PITCH_ENC_MIN..PITCH_ENC_MAX: each cycle it clamps the target into
 *   imu_pit + (PITCH_ENC_MIN - adj_ang) / PITCH_ENC_SIGN ..
 *   imu_pit + (PITCH_ENC_MAX - adj_ang) / PITCH_ENC_SIGN
 * (ends swapped for sign -1), intersected with PITCH_MIN_ANG..PITCH_MAX_ANG;
 * if those don't overlap, the encoder range alone (pitch_logic.c).
 * PITCH_ENC_MIN < PITCH_ENC_MAX are raw adj_ang (rad) whatever the sign.
 * PITCH_ENC_SIGN: +1 if adj_ang rises when imu_heading.pit rises, else -1.
 * The clamp assumes the barrel turns 1:1 with the GM6020 (direct drive): one
 * rad of adj_ang is one rad of pitch. Before enabling it, check
 *   r = (enc_top - enc_bottom) / (imu_top - imu_bottom)
 * from bench GUI v3 T6 step a (it shows r): |r| must be about 1, within 5%.
 * If not, the ratio has to go into the clamp first.
 * 14 Nov: r = -1.005 after the Dev Board C remount, so direct drive holds.
 * Off by default: PITCH_ENC_MIN/MAX below are placeholders. */
//#define PITCH_ENC_LIMITS
#define PITCH_ENC_MIN			-0.50	// placeholder: re-measure with the new PITCH_CENTER (bench GUI v3 T6 step a)
#define PITCH_ENC_MAX			0.50	// placeholder: re-measure with the new PITCH_CENTER (bench GUI v3 T6 step a)
#define PITCH_ENC_SIGN			-1		// measured r = -1.005, 14 Nov (bench GUI v3 T6 step a)
#define PITCH_CONST 			0
/* Pitch gravity feedforward (GM6020 voltage counts, 25000 = 24 V). Added to
 * the pitch output in calculate_direct_pitch() as
 *     PITCH_GRAVITY_FF_COS * cos(imu_heading.pit)
 *         + PITCH_GRAVITY_FF_SIN * sin(imu_heading.pit)
 * (pitch_gravity_ff(), pitch_logic.c), in the controller frame: before
 * PITCH_MOTOR_DIR, where a positive output lifts the barrel and
 * imu_heading.pit is nose-up positive. Two terms because the barrel's centre
 * of mass need not sit on the line the IMU calls level: the holding torque
 * is then A cos(pit) + B sin(pit), which cos alone can't fit. Over the
 * travel (-0.35..+0.686 rad) these values push up everywhere, hardest with
 * the barrel down.
 * Fit 14 Nov from 40 rest holds (rms 290) after the Dev Board C remount;
 * re-fit if the board, the counterweight or the barrel changes (bench GUI
 * Tune -> Pitch, rest holds). Both 0 disables. */
#define PITCH_GRAVITY_FF_COS	0
#define PITCH_GRAVITY_FF_SIN	0
/* Pitch gyro-rate damping (PITCH_SINGLE_PID_LOOP only). calculate_direct_pitch()
 * outputs
 *     pid_out + PITCH_CONST + gravity_ff - pitch_gyro_kd * gyro
 * (pitch_damped_output(), pitch_logic.c), inside the same +/-20000 clamp,
 * where gyro is imu_heading.gyro_raw_pitch, low-passed by PITCH_GYRO_LPF_TAU.
 * gyro_raw_pitch is rad/s with the same sign as d(imu_heading.pit)/dt, so a
 * positive gain brakes the barrel whichever way it moves, without the noise
 * of a D term on the angle. Units: GM6020 voltage counts per rad/s.
 * pitch_gyro_kd (gimbal_control_task.c) starts at this value and is never
 * rewritten by the firmware, so it can be tuned live from the debugger. 0 =
 * no damping. 3500 tuned live 14 Nov with the pitch gains above. */
#define PITCH_GYRO_KD			3000
/* Low-pass time constant (s) on the gyro the pitch brake uses: gyro_lpf_step()
 * (gimbal_logic.c, lpf1_step() with the measured loop dt). Flywheel spin-up
 * shakes the turret and the brake answers the shake. pitch_gyro_lpf_tau
 * (gimbal_control_task.c) starts at this value and is never rewritten, so it
 * can be tuned live. 0 = off = today's output exactly. Not tuned: keep it
 * short, since a long tau makes the brake lag the barrel. */
#define PITCH_GYRO_LPF_TAU		0
/* Pitch target feedforward (PITCH_SINGLE_PID_LOOP only). calculate_direct_pitch()
 * adds
 *     pitch_vel_ff * w + pitch_friction_ff * s(w)
 * to gravity_ff (gimbal_target_ff(), gimbal_logic.c), so it is inside the
 * +/-20000 clamp and before PITCH_MOTOR_DIR. s(w) = w / PITCH_FRICTION_W0
 * clamped to +/-1, a sign that is smoothed near rest. w is the operator's
 * target rate in rad/s, barrel-up positive (see GIMBAL_TGT_RATE_TAU). It is
 * 0 while the target sits on a pitch limit with w pointing into it.
 * Why: a gyro brake also resists commanded motion. At a steady target rate w
 * the gyro reads w as well, so the brake takes Kg * w and the motor's own
 * damping c * w. The P term has to make that up by holding an error
 *     e ~ (c + Kg) * w / KP
 * so sweeps lag (yaw: ~0.6 rad at Kg 2200, 3 rad/s, KP 15000). The velocity
 * FF cancels it: with VEL_FF = c + Kg, e ~ 0 at a steady rate.
 * Units: PITCH_VEL_FF GM6020 voltage counts per rad/s, PITCH_FRICTION_FF
 * counts, PITCH_FRICTION_W0 rad/s. pitch_vel_ff and pitch_friction_ff
 * (gimbal_control_task.c) start at these values and are never rewritten, so
 * they can be tuned live (bench GUI Tune -> Pitch). Both 0 = today's output
 * exactly.
 * Tuning: pitch_friction_ff 0 -> 3000 in steps of 500 (breakaway measured
 * 2500-3500 on 14 Nov), then pitch_vel_ff until sweeps stop lagging. Start
 * near pitch_gyro_kd (3500); the pitch natural damping isn't measured. */
#define PITCH_VEL_FF			0
#define PITCH_FRICTION_FF		0
#define PITCH_FRICTION_W0		0.05f

#define YAW_SINGLE_PID_LOOP		// define to enable single PID loop instead of cascade PID for yaw
#define YAW_MOTOR_TYPE 			TYPE_GM6020

#ifndef YAW_SINGLE_PID_LOOP
#define YAW_ANGLE_KP			400
#define YAW_ANGLE_KI			0.00	// 0.0001 Should be very small, just to correct run-off or oscillation errors
#define YAW_ANGLE_KD			2975
#define YAW_ANGLE_INT_MAX		0.1
#define YAW_MAX_RPM				132
#endif

/* YAW GAINS. YAW_SINGLE_PID_LOOP is defined, so yaw_control() in
 * gimbal_control_task.c calls
 *     speed_pid(gimbal_ctrl_data.delta_yaw, 0, &yaw_motor.rpm_pid)
 * Despite "RPM" in the names, the error is the heading error in RADIANS and
 * the output is GM6020 voltage. delta_yaw is limited to +/-PI, so the biggest
 * P output is YAWRPM_KP * PI, against YAW_MAX_CURRENT of 20000:
 *     KP =  1000 -> at most  3141 (the motor barely moves)
 *     KP =  6366 -> reaches 20000 only at a full PI of error
 * Gains depend on this turret's weight and shape: measure them on this robot
 * rather than copying numbers from another robot.
 *
 * KD matters here. Because this loop controls an angle, the D term (how much
 * the error changed since the last cycle) is proportional to how fast the
 * turret is turning, and it is the only thing that slows the turret down. With
 * KD = 0 the gimbal oscillates at any KP.
 * A starting point: with KD = 0, time one oscillation period Tu in seconds,
 * then set KD ~= KP * 111 * Tu (damping ratio about 0.7 at the 2 ms
 * GIMBAL_DELAY). Raise KP and KD together in that ratio until the gimbal holds
 * firmly without buzzing.
 * KD 1500 with the D term low-passed by YAW_D_LPF_TAU, tuned 14 Nov live in
 * the bench GUI (Tune -> Yaw, confirmed 15:18).
 * KP 10000 (saturates above 2.0 rad of error) is JiaHe's 14 Nov bench value,
 * tuned on the old yaw equation (his branch predates PRs #51-#54). It is a
 * compromise between the gimbal alone and the gimbal with the chassis
 * turning. Was 15000 from the 15:18 live tune (saturates above 1.33 rad). */
#define YAWRPM_KP				60000
#define YAWRPM_KI				200000
#define YAWRPM_KD				0
#define YAWRPM_INT_MAX			4000
#define YAW_MAX_CURRENT			20000
/* Low-pass time constant (s) on the yaw D term, set in yaw_init()
 * (gimbal_control_task.c). Interim: plain kd above ~1500 buzzes at 500 Hz
 * (the 2 ms GIMBAL_DELAY loop); the yaw gyro brake (YAW_GYRO_KD below)
 * replaces it once tuned. 0.02 s = 10 gimbal cycles. 0 = off. */
#define YAW_D_LPF_TAU			0.02f
/* Yaw gyro brake (YAW_SINGLE_PID_LOOP manual path only, not the SBC branch).
 * yaw_control() outputs
 *     rpm_pid.output - yaw_gyro_kd * omega_g,  clamped to +/-YAW_MAX_CURRENT
 * (gimbal_gyro_brake(), gimbal_logic.c), then yaw_chassis_rate_ff() adds its
 * term. omega_g is the gimbal's world-vertical yaw rate, rad/s, with the same
 * sign as d(imu_heading.yaw)/dt, and a positive output raises yaw, so a
 * positive gain brakes the turret whichever way it turns, with no D-term
 * noise. Units: GM6020 voltage counts per rad/s. yaw_gyro_kd
 * (gimbal_control_task.c) starts at this value and is never rewritten, so it
 * can be tuned live (bench GUI Tune -> Yaw). 0 = today's output exactly.
 * Tuning recipe: yaw kd -> 0, then yaw_gyro_kd from 0 in steps of 300 until
 * full-stick sweeps stop bouncing, then kp towards 20-25k. Target: sweep
 * overshoot < 5 %, no buzz felt on the turret. */
#define YAW_GYRO_KD				6000
/* Low-pass time constant (s) on omega_g for the yaw brake only (the
 * feedforward keeps the raw rate), same filter as PITCH_GYRO_LPF_TAU.
 * yaw_gyro_lpf_tau is live-writable. 0 = off = today's output exactly. */
#define YAW_GYRO_LPF_TAU		0
/* Yaw target-velocity feedforward (YAW_SINGLE_PID_LOOP manual path only,
 * like the brake). yaw_control() outputs
 *     rpm_pid.output + yaw_vel_ff * w - yaw_gyro_kd * omega_g
 * clamped to +/-YAW_MAX_CURRENT, then yaw_chassis_rate_ff() adds its term.
 * w is the operator's target rate in rad/s, in the delta_yaw direction (a
 * positive output raises yaw; see GIMBAL_TGT_RATE_TAU).
 * Why: the brake also resists commanded turns. At a steady target rate w the
 * P term has to hold e ~ (c + Kg) * w / KP, where c is the yaw natural
 * damping (960 counts per rad/s, measured 14 Nov) and Kg is yaw_gyro_kd:
 * ~0.6 rad at Kg 2200, 3 rad/s, KP 15000. YAW_VEL_FF = c + Kg cancels it.
 * Start point: yaw_vel_ff ~ yaw_gyro_kd + 960. Tune it after the brake
 * (YAW_GYRO_KD): raise it until full-stick sweeps stop lagging. Units:
 * GM6020 voltage counts per rad/s. yaw_vel_ff is live-writable (bench GUI
 * Tune -> Yaw). 0 = today's output exactly. */
#define YAW_VEL_FF				0
/* Target-rate estimate for PITCH_VEL_FF, PITCH_FRICTION_FF and YAW_VEL_FF
 * (tgt_rate_update(), gimbal_logic.c). Each gimbal_turn_ang() call (once per
 * DR16 frame, ~14 ms) gives increment / measured time since the last call,
 * low-passed with this time constant (s). The rate is exactly 0 after 50 ms
 * without a nonzero increment, so on stick release it decays with this tau
 * and is 0 at most 50 ms later. In SBC mode (gimbal_set_ang()) it is 0. */
#define GIMBAL_TGT_RATE_TAU		0.03f

#define YAW_SPINSPIN_CONSTANT	5000
/* 14 Nov: front = the flat side opposite the old one; with 2690 the robot
 * drove reversed relative to the barrel. Corner IDs unchanged. Must be a
 * flat side, not a corner (omni table). */
#define YAW_CENTER 				2648
#define YAW_MAX_ANG				0 // unused
#define YAW_MIN_ANG				0 // unused

/*********************** MOTOR ID AND CAN CONFIGURATION *******************/
/* 1. WHICH CAN BUS IS A MOTOR ON?
 *    Follow its CAN cable back to the Dev Board C:
 *      CAN1 = the 2-pin CAN ports (STM32 pins PD0/PD1)  -> &hcan1
 *      CAN2 = the 4-pin CAN port  (STM32 pins PB5/PB6)  -> &hcan2
 *    An ESC Center Board connects all of its CAN ports together, so every ESC
 *    or motor plugged into a center board is on the same bus as that board's
 *    link to the Dev C. Wire colours differ between cable types - trace the
 *    cable instead of going by colour.
 *    On this robot: both flywheels, the feeder and the pitch motor are on
 *    CAN1; the four chassis wheels and the yaw motor are on CAN2, through the
 *    chassis ESC Center Board. Check this against your own robot.
 *    A motor whose bus is set wrongly gets no commands and never reports back,
 *    so its g_motor_fault bit (step 5) stays set.
 *
 * 2. WHAT ID IS A MOTOR SET TO?
 *    C620 (M3508) and C610 (M2006): the ID belongs to the ESC, not the motor.
 *      Range 1-8, set with the SET button on the ESC. At rest the ESC's LED
 *      blinks green N times per second = ID N.
 *    GM6020: set with the DIP switch on the motor. The first three switches
 *      (bits 0-2) are the ID in binary - 000 is invalid, so IDs are 1-7. The
 *      fourth switch turns on the motor's 120 ohm CAN terminal resistor. The
 *      LED blinks green N times = ID N.
 *    DM3520 (chassis): ESC_ID, set and read back in the DM tool, one driver
 *      at a time. Each driver is labelled #N = CAN ID N.
 *    Count the blinks on the robot - trust the hardware over this file.
 *
 * 3. WHICH CAN FRAMES DOES THAT ID USE? (from the DJI user guides)
 *                          command frame    feedback frame
 *    C620 / C610  ID 1-4   0x200            0x200 + ID  (0x201-0x204)
 *                 ID 5-8   0x1FF            0x200 + ID  (0x205-0x208)
 *    GM6020       ID 1-4   0x1FF            0x204 + ID  (0x205-0x208)
 *                 ID 5-7   0x2FF            0x204 + ID  (0x209-0x20B)
 *    DM 1-to-4    ID 1-4   0x3FE            0x300 + ID  (0x301-0x304)
 *      (vendor    ID 5-8   0x4FE            0x300 + ID  (0x305-0x308)
 *       note, NOT what V6641 does on our drivers)
 *    DM3520 + V6641         0x200            0x200 + ID  (0x201-0x204)
 *      (our chassis) ID 1-4  same as C620; feedback proven, command to be
 *                            bench-confirmed (MOTOR_CONVERSION.md step B3)
 *    Each command frame carries four motors, two bytes each, in ID order.
 *    The chassis DM drivers (IDs 1-4) don't clash with the yaw GM6020
 *    (0x1FF / 0x205) in either DM3519_PROTOCOL: 1-to-4 uses 0x3FE / 0x301-0x304,
 *    the 3508-clone format uses 0x200 / 0x201-0x204 like the C620s.
 *    Rules for motors on the same bus:
 *      - C620s and C610s share one set of IDs: no two ESCs may have the same
 *        ID (their LEDs blink orange twice when they do).
 *      - No two GM6020s may have the same ID.
 *      - An ESC set to 5-8 clashes with a GM6020 set to 1-4 (same frames).
 *        On a bus with GM6020s, keep ESC IDs at 1-4, as this robot does.
 *
 * 4. FILLING IN THE DEFINES BELOW
 *    *_MOTOR_CAN: &hcan1 or &hcan2, from step 1.
 *    Launcher, feeder, pitch and yaw *_MOTOR_ID: the ID itself, from step 2.
 *    Chassis FR/FL/BL/BR_MOTOR_ID: the ID MINUS ONE (they are array indices).
 *
 * 5. CHECKING A MOTOR IS TALKING
 *    g_motor_fault (error_handler_task.c) has one bit per motor, set when no
 *    feedback has arrived from it for over a second:
 *      bit 0 FR, 1 FL, 2 BL, 3 BR, 4 left flywheel, 5 right flywheel,
 *      6 feeder, 7 pitch, 8 yaw
 *    e.g. g_motor_fault = 272 means bits 8 and 4: yaw and left flywheel.
 *    MOTOR_ONLINE_CHECK in robot_config.h controls whether faults are beeped
 *    on the buzzer - set it to 1 for matches.
 */
#define LAUNCHER_MOTOR_CAN	&hcan1
#define LFRICTION_MOTOR_ID	1
#define RFRICTION_MOTOR_ID	3

// Must be the same bus as LAUNCHER_MOTOR_CAN: the feeder is sent in the same
// CAN frame as the flywheels.
#define FEEDER_MOTOR_CAN	&hcan1
#define FEEDER_MOTOR_ID		2

#define PITCH_MOTOR_CAN		&hcan1
#define PITCH_MOTOR_ID 		6

#define YAW_MOTOR_CAN		&hcan2
#define YAW_MOTOR_ID 		1

// Array indices (CAN ID - 1). DM3520 drivers labelled #1-#4 = CAN ID 1-4:
// BR=1, FR=2, FL=3, BL=4, confirmed on the robot 12 Nov 2026 after the omni
// wheel change (was FL=1, BL=2, BR=3, FR=4 at the 30 Oct bench).
#define CHASSIS_MOTOR_CAN	&hcan2
#define FR_MOTOR_ID			1	// #2
#define FL_MOTOR_ID			3	// #4
#define BL_MOTOR_ID			0	// #1
#define BR_MOTOR_ID			2	// #3
#if FR_MOTOR_ID < 0 || FR_MOTOR_ID > 3 || FL_MOTOR_ID < 0 || FL_MOTOR_ID > 3 \
	|| BL_MOTOR_ID < 0 || BL_MOTOR_ID > 3 || BR_MOTOR_ID < 0 || BR_MOTOR_ID > 3
#error "chassis *_MOTOR_IDs are array indices: 0-3"
#elif ((1 << FR_MOTOR_ID) | (1 << FL_MOTOR_ID) | (1 << BL_MOTOR_ID) \
	| (1 << BR_MOTOR_ID)) != 0xF
#error "chassis *_MOTOR_IDs must be 0, 1, 2 and 3, each used once"
#endif

/* CAN_UNCLAIMED_SNIFF: frames that no motor claims are recorded in
 * g_can_unclaimed[] (can_msg_processor.c), to see which IDs are on a bus.
 * For bench step 2 in MOTOR_CONVERSION.md. */
//#define CAN_UNCLAIMED_SNIFF

/*********************** OTHERS ***********************/
#define CONTROL_DELAY 		5
#define GIMBAL_DELAY		2
#define CHASSIS_DELAY 		5
#define LAUNCHER_DELAY		5

//microsecond timer used for PIDs
#define TIMER_FREQ			1000000 //Cannot be too high if not the ISRs overload the CPU

#endif /* ROBOT_CONFIG_DARKNUS_2026_CONFIG_H_ */
