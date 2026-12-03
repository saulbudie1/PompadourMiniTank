#ifndef TASKS_INC_ROBOT_CONFIG_H_
#define TASKS_INC_ROBOT_CONFIG_H_

#include "darknus_2026_config.h"

// COMMON CONFIGURATION

/* Spin-compensation (override in robot config if needed) */
#ifndef CHASSIS_GIMBAL_ANGLE_OFFSET
#define CHASSIS_GIMBAL_ANGLE_OFFSET  0.0f
#endif
#ifndef SPIN_ANGLE_LEAD
#define SPIN_ANGLE_LEAD              0.0f
#endif
#ifndef SPIN_DRIFT_COMPENSATION
#define SPIN_DRIFT_COMPENSATION      0.0f
#endif
/* Yaw motor turns per gimbal turn, for omega_rel from the motor rpm.
 * Direct drive unless YAW_BELT is defined. */
#ifndef YAW_REL_GEAR
#ifdef YAW_BELT
#define YAW_REL_GEAR                 ((float) YAW_BELT_GEAR_RATIO)
#else
#define YAW_REL_GEAR                 1.0f
#endif
#endif

/* PID defaults (override in robot config if needed) */
#ifndef CHASSIS_D_LPF_TAU
#define CHASSIS_D_LPF_TAU            0.0f	// wheel D-term low-pass, s (0 = off)
#endif
#ifndef CHASSIS_YAW_INT_MAX
#define CHASSIS_YAW_INT_MAX          0.0f	// chassis-follow integral-term limit
#endif
#ifndef CHASSIS_YAW_D_LPF_TAU
#define CHASSIS_YAW_D_LPF_TAU        0.0f	// chassis-follow D-term low-pass, s (0 = off)
#endif
#ifndef YAW_D_LPF_TAU
#define YAW_D_LPF_TAU                0.0f	// gimbal yaw D-term low-pass, s (0 = off)
#endif

// 1 for annoying beep sound, 0 for some error beeps every 3s, -1 for absolute peace and tranquility
#define MOTOR_ONLINE_CHECK 	-1	// set back to 1 once all motors are wired for a match

// BENCH_NO_MOTORS (darknus_2026_spin.h) fakes the yaw motor as online; never
// allow it in a match build.
#if defined(BENCH_NO_MOTORS) && (MOTOR_ONLINE_CHECK == 1)
#error "BENCH_NO_MOTORS is for the bench only: undefine it before setting MOTOR_ONLINE_CHECK to 1"
#endif

// set to allow flywheels to spin during standby: 0 (disable feature), 1(spin when in comp), 2(always spin)
#define FRICTION_SB_SPIN_ON	2

// if no overrides in the respective configs
#ifndef CONTROL_DEFAULT
//#define CONTROL_DEFAULT 		KEYBOARD_CTRL_MODE
#define CONTROL_DEFAULT			REMOTE_CTRL_MODE
//#define CONTROL_DEFAULT		SBC_CTRL_MODE
#endif

/*********************** OTHERS ***********************/
#define MOTOR_TIMEOUT_MAX	1000000	// time above which a motor is considered to be disconnected
#define RC_LIMITS			660 	// limits for remote controller
#define HITEMP_WARNING  	70		// temp above which the motor starts to beep
#define TIMER_FREQ			1000000 // microsecond timer used for PIDs; Cannot be too high if not the ISRs overload the CPU

#define KEY_OFFSET_W        ((uint16_t)0x01<<0)
#define KEY_OFFSET_S        ((uint16_t)0x01<<1)
#define KEY_OFFSET_A 		((uint16_t)0x01<<2)
#define KEY_OFFSET_D        ((uint16_t)0x01<<3)
#define KEY_OFFSET_SHIFT    ((uint16_t)0x01<<4)
#define KEY_OFFSET_CTRL     ((uint16_t)0x01<<5)
#define KEY_OFFSET_Q        ((uint16_t)0x01<<6)
#define KEY_OFFSET_E        ((uint16_t)0x01<<7)
#define KEY_OFFSET_R        ((uint16_t)0x01<<8)
#define KEY_OFFSET_F        ((uint16_t)0x01<<9)
#define KEY_OFFSET_G        ((uint16_t)0x01<<10)
#define KEY_OFFSET_Z        ((uint16_t)0x01<<11)
#define KEY_OFFSET_X        ((uint16_t)0x01<<12)
#define KEY_OFFSET_C        ((uint16_t)0x01<<13)
#define KEY_OFFSET_V        ((uint16_t)0x01<<14)
#define KEY_OFFSET_B        ((uint16_t)0x01<<15)

#endif /* TASKS_INC_ROBOT_CONFIG_H_ */

