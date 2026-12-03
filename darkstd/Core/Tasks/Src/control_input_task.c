/*
 * control_input_task.c
 *
 *  Created on: 4 Jul 2021
 *      Author: wx
 */
#include "board_lib.h"
#include "control_input_task.h"

#include "movement_control_task.h"
#include "gimbal_control_task.h"

#include "control_keyboard.h"
#include "control_remote.h"
#include "control_sbc.h"

#include "motor_config.h"
#include "motor_control.h"
#include "master_task.h"
#include "imu_processing_task.h"
#include "spin_logic.h"
#include "gimbal_logic.h"
#include "rng.h"

/* Target-rate estimate for the gimbal feedforward (gimbal_logic.h): time
 * constant (s), the DR16 frame period used when the measured dt is out of
 * range (s), and how long without a nonzero increment until the rate is 0
 * (us). */
#ifndef GIMBAL_TGT_RATE_TAU
#define GIMBAL_TGT_RATE_TAU			0.03f
#endif
#define GIMBAL_TGT_RATE_NOMINAL_DT	0.014f
#define GIMBAL_TGT_RATE_TIMEOUT_US	50000u

extern ref_robot_dmg_t ref_dmg_data;
extern uint32_t ref_dmg_data_txno;
extern ref_game_robot_data_t ref_robot_data;
extern uint16_t g_motor_fault;
extern ref_robot_power_data_t ref_power_data;
extern uint32_t ref_power_data_txno;
extern volatile float g_spin_rate_max;	// live spin cap, movement_control_task.c

pid_data_t yaw_pid_data;
#ifdef ROBOT_CONFIG_SENTRY_2026_CONFIG_H_
static motor_data_t chassis_center_motor;  /* cascaded PID: sentry only */
#endif
uint8_t aimbot_mode;

chassis_control_t chassis_ctrl_data;
gun_control_t launcher_ctrl_data;
gimbal_control_t gimbal_ctrl_data;

uint8_t control_mode = CONTROL_DEFAULT;

/* Spinspin latches (arming, Q/E), shared by the remote and keyboard paths. */
static spin_state_t spin_state;

/* Chassis-follow target, relative to the gimbal, rad. 0 = chassis nose
 * behind the gimbal. SPIN_EXIT_NEAREST_FACE sets it to the face nearest the
 * gimbal when a spin ends, so the chassis stops there instead of turning
 * back to the front. */
static float follow_face;

/* Target rate per gimbal axis, rad/s, from the gimbal_turn_ang() increments.
 * Written by control_input_task, read by gimbal_control_task through
 * gimbal_target_rate_pitch()/_yaw(). Each is only touched while holding the
 * matching gimbal_ctrl_data semaphore, like the target it describes. */
static tgt_rate_t pitch_tgt_rate;	// gimbal_ctrl_data.pitch_semaphore
static tgt_rate_t yaw_tgt_rate;		// gimbal_ctrl_data.yaw_semaphore

/* spin_logic.c can't include typedefs.h or robot_config.h, so it keeps its
 * own copies of these. Fail the build if they drift apart. */
_Static_assert(SPIN_LSW_STANDBY == ge_LSW_STANDBY, "SPIN_LSW_STANDBY");
_Static_assert(SPIN_RSW_ALL_ON == ge_RSW_ALL_ON, "SPIN_RSW_ALL_ON");
_Static_assert(SPIN_KEY_Q == KEY_OFFSET_Q, "SPIN_KEY_Q");
_Static_assert(SPIN_KEY_E == KEY_OFFSET_E, "SPIN_KEY_E");
_Static_assert(SPIN_KEY_SHIFT == KEY_OFFSET_SHIFT, "SPIN_KEY_SHIFT");
_Static_assert(SPIN_KEY_CTRL == KEY_OFFSET_CTRL, "SPIN_KEY_CTRL");
_Static_assert(SPIN_KEY_C == KEY_OFFSET_C, "SPIN_KEY_C");
_Static_assert(SPIN_DIAL_RANGE == RC_LIMITS, "SPIN_DIAL_RANGE");

/* Age of a HAL_GetTick() stamp, in ms. The stamp is read first, then the
 * clock, so the stamp can never be newer than "now" (the DBUS receive ISR
 * stamps g_remote_cmd.last_time asynchronously). Do not swap the two lines. */
static inline uint32_t stamp_age_ms(const volatile uint32_t *last) {
	uint32_t l = *last;
	return HAL_GetTick() - l;
}

uint32_t reset_debounce_time = 0;
uint32_t reset_start_time = 0;

void control_input_task(void *argument) {
	TickType_t start_time;
	control_reset();
	chassis_yaw_pid_init();
	gimbal_ctrl_data.imu_mode = GIMBAL_MODE;
	remote_uart_start();
	vTaskDelay(100);
	uint8_t rc_check;

	// ensures that remote is giving zero values initially
	// reset uart in case packet isn't aligned properly
	while (fabs(g_remote_cmd.left_x) > 50 || fabs(g_remote_cmd.right_x) > 50 || fabs(g_remote_cmd.left_y) > 50 || fabs(g_remote_cmd.right_y) > 50){
		uint8_t temp_msg;
		temp_msg = not_ok;
		xQueueSendToBack(g_buzzing_task_msg, &temp_msg, 0);
		rc_check = ulTaskNotifyTake(pdTRUE, 200);
		HAL_UART_DMAStop(&REMOTE_UART);
		remote_uart_start();
		if (rc_check){
			vTaskDelay(200);
		}
	}

	// remote uart packets should be aligned properly at this point
	while (1) {
		rc_check = ulTaskNotifyTake(pdTRUE, 200); // wait for notification from remote_ISR()
		if (rc_check) {
			status_led(1, on_led);
			start_time = xTaskGetTickCount();

			// if switch is at the left
			if (g_remote_cmd.right_switch == ge_RSW_SHUTDOWN) {

				// if SHIFT and CTRL keys are pressed and held, reset MCU
				if (g_remote_cmd.keyboard_keys & KEY_OFFSET_SHIFT){
					if (g_remote_cmd.keyboard_keys & KEY_OFFSET_CTRL){
						if (HAL_GetTick() - reset_debounce_time > 100){
							reset_start_time = HAL_GetTick();
						}
						reset_debounce_time = HAL_GetTick();
						if (HAL_GetTick() - reset_start_time > 5000) {
							NVIC_SystemReset();
						}
					}
				}

				control_mode_change(g_remote_cmd.side_dial);
				control_reset(); // resets control data to 0

			} else {

				switch (control_mode) {
				case KEYBOARD_CTRL_MODE:
					keyboard_control_input();
					break;
				case REMOTE_CTRL_MODE:
					remote_control_input();
					break;
#ifdef HAS_SBC
				case SBC_CTRL_MODE:
					sbc_control_input();
					break;
#endif
				default:
					break;

				}
				status_led(1, off_led);
			}
		} else {
			// rc_check has timed out; restart remote uart
			if (stamp_age_ms(&g_remote_cmd.last_time) > 100) {
				HAL_UART_DMAStop(&REMOTE_UART);
				remote_uart_start();
				g_remote_cmd.last_time = HAL_GetTick();
			}
			control_reset();
		}
		vTaskDelayUntil(&start_time, CONTROL_DELAY);
	}
	osThreadTerminate(NULL);
}

/* Run the spinspin decision for this DR16 frame (spin_logic.c) and apply its
 * side effects: g_spinspin_mode, and a chassis-follow PID reset whenever spin
 * starts or stops. Call every frame from the chassis input path, in every
 * right-switch position. keyboard_mode: 1 = Q/E keys, 0 = side dial. */
spin_cmd_t chassis_spin_command(uint8_t keyboard_mode) {
	spin_cmd_t cmd = { 0 };
#ifdef CHASSIS_CAN_SPINSPIN
	spin_inputs_t in = {
		.side_dial = g_remote_cmd.side_dial,
		.keys = g_remote_cmd.keyboard_keys,
		.left_switch = g_remote_cmd.left_switch,
		.right_switch = g_remote_cmd.right_switch,
		.keyboard_mode = keyboard_mode,
		.rate_max = g_spin_rate_max,
	};
#ifdef SPIN_VARIABLE_ENABLE
	// hardware RNG (initialised in main.c); fall back to a tick hash
	if (HAL_RNG_GenerateRandomNumber(&hrng, &in.rand_u32) != HAL_OK) {
		in.rand_u32 = HAL_GetTick() * 2654435761u;
	}
#endif
#ifdef SPIN_POWER_AWARE
	in.buffer_energy = ref_power_data.buffer_energy;
	in.power_txno = ref_power_data_txno;
#endif
#ifdef SPIN_AUTO_ON_HIT
	in.dmg_txno = ref_dmg_data_txno;
	in.dmg_type = ref_dmg_data.dmg_type;
#endif
	/* Interlocks (spec 2.4). The gimbal input runs before the chassis input
	 * in both control paths, so gimbal_ctrl_data.enabled is this frame's. */
	spin_interlocks_t lock = {
		.gimbal_enabled = gimbal_ctrl_data.enabled,
		.gimbal_imu_mode = (gimbal_ctrl_data.imu_mode == 1),
#ifdef BENCH_NO_MOTORS
		.yaw_motor_online = 1,	// bench: no yaw motor wired
#else
		.yaw_motor_online = !(g_motor_fault & (1 << 8)),	// bit 8 = yaw
#endif
	};
	cmd = spin_command(&spin_state, &in, &lock, HAL_GetTick());
#else
	(void) keyboard_mode;
#endif
#ifdef SPIN_EXIT_NEAREST_FACE
	if (cmd.exited) {
#ifdef BENCH_NO_MOTORS
		follow_face = 0.0f;
#else
		follow_face = spin_nearest_face(yaw_motor.angle_data.adj_ang);
#endif
	}
#endif
	if (cmd.entered || cmd.exited) {
		pid_reset(&yaw_pid_data);
	}
	chassis_ctrl_data.g_spinspin_mode = cmd.active;
	spin_dbg.spin_active = cmd.active;
	spin_dbg.interlock_bits = cmd.lock_bits;
	return cmd;
}

float chassis_center_yaw() {
	chassis_centering_config(); // set chassis centering pid based on level

#ifdef ROBOT_CONFIG_SENTRY_2026_CONFIG_H_
	/* Sentry: cascaded (angle outer + speed inner) like gimbal yaw */
	imu_angle_pid(0, yaw_motor.angle_data.adj_ang, &chassis_center_motor, imu_heading.gyro_raw_yaw, 0);
	if (fabs(chassis_center_motor.rpm_pid.output) < CHASSIS_YAW_MIN) {
		return 0;
	}
	return chassis_center_motor.rpm_pid.output;
#else
	/* adj_ang is negated because the yaw GM6020 is mounted upside down, which
	 * reverses its encoder direction relative to the chassis. Without the minus
	 * sign the chassis turns away from the gimbal instead of following it.
	 * Fix follow-direction problems here, not in the *_YAW_MULT defines: those
	 * are shared with spinspin, which already turns the right way. */
	/* Follow error from follow_face (0 unless SPIN_EXIT_NEAREST_FACE moved it),
	 * wrapped so the chassis takes the short way round. */
	float follow_ang = spin_wrap_pi(yaw_motor.angle_data.adj_ang - follow_face);
	speed_pid(0, -follow_ang, &yaw_pid_data);
	if (fabs(yaw_pid_data.output) < CHASSIS_YAW_MIN) {
		return 0;
	}
	return yaw_pid_data.output;
#endif
}

void chassis_centering_config() {
#ifdef ROBOT_CONFIG_SENTRY_2026_CONFIG_H_
	/* Sentry: cascaded PID params */
	chassis_center_motor.angle_pid.kp = CHASSIS_YAW_ANGLE_KP;
	chassis_center_motor.angle_pid.ki = CHASSIS_YAW_ANGLE_KI;
	chassis_center_motor.angle_pid.kd = CHASSIS_YAW_ANGLE_KD;
	chassis_center_motor.angle_pid.int_max = CHASSIS_YAW_ANGLE_INT_MAX;
	chassis_center_motor.angle_pid.max_out = CHASSIS_YAW_ANGLE_MAX_OUT;
	chassis_center_motor.rpm_pid.kp = CHASSIS_YAW_RPM_KP;
	chassis_center_motor.rpm_pid.ki = CHASSIS_YAW_RPM_KI;
	chassis_center_motor.rpm_pid.kd = CHASSIS_YAW_RPM_KD;
	chassis_center_motor.rpm_pid.int_max = CHASSIS_YAW_RPM_INT_MAX;
	chassis_center_motor.rpm_pid.max_out = CHASSIS_YAW_RPM_MAX_OUT;
	return;
#endif
#ifdef LVL_TUNING
	//	static uint8_t prev_robot_level = -1;
	//
	//	// Hopefully with this, we can adjust pid values without it being overwritten all the time
	//	if (prev_robot_level == ref_robot_data.robot_level) return;
	//	prev_robot_level = ref_robot_data.robot_level;

	uint8_t curr_level = ref_robot_data.robot_level;

	switch (curr_level) {
	case 1:
		yaw_pid_data.kp = LV1_CHASSIS_YAW_KP;
		yaw_pid_data.ki = LV1_CHASSIS_YAW_KI;
		yaw_pid_data.kd = LV1_CHASSIS_YAW_KD;
		yaw_pid_data.max_out = LV1_CHASSIS_YAW_MAX_RPM;
		break;

	case 2:
		yaw_pid_data.kp = LV2_CHASSIS_YAW_KP;
		yaw_pid_data.ki = LV2_CHASSIS_YAW_KI;
		yaw_pid_data.kd = LV2_CHASSIS_YAW_KD;
		yaw_pid_data.max_out = LV2_CHASSIS_YAW_MAX_RPM;
		break;

	case 3:
		yaw_pid_data.kp = LV3_CHASSIS_YAW_KP;
		yaw_pid_data.ki = LV3_CHASSIS_YAW_KI;
		yaw_pid_data.kd = LV3_CHASSIS_YAW_KD;
		yaw_pid_data.max_out = LV3_CHASSIS_YAW_MAX_RPM;
		break;

	case 4:
		yaw_pid_data.kp = LV4_CHASSIS_YAW_KP;
		yaw_pid_data.ki = LV4_CHASSIS_YAW_KI;
		yaw_pid_data.kd = LV4_CHASSIS_YAW_KD;
		yaw_pid_data.max_out = LV4_CHASSIS_YAW_MAX_RPM;
		break;

	case 5:
		yaw_pid_data.kp = LV5_CHASSIS_YAW_KP;
		yaw_pid_data.ki = LV5_CHASSIS_YAW_KI;
		yaw_pid_data.kd = LV5_CHASSIS_YAW_KD;
		yaw_pid_data.max_out = LV5_CHASSIS_YAW_MAX_RPM;
		break;

	case 6:
		yaw_pid_data.kp = LV6_CHASSIS_YAW_KP;
		yaw_pid_data.ki = LV6_CHASSIS_YAW_KI;
		yaw_pid_data.kd = LV6_CHASSIS_YAW_KD;
		yaw_pid_data.max_out = LV6_CHASSIS_YAW_MAX_RPM;
		break;

	case 7:
		yaw_pid_data.kp = LV7_CHASSIS_YAW_KP;
		yaw_pid_data.ki = LV7_CHASSIS_YAW_KI;
		yaw_pid_data.kd = LV7_CHASSIS_YAW_KD;
		yaw_pid_data.max_out = LV7_CHASSIS_YAW_MAX_RPM;
		break;

	case 8:
		yaw_pid_data.kp = LV8_CHASSIS_YAW_KP;
		yaw_pid_data.ki = LV8_CHASSIS_YAW_KI;
		yaw_pid_data.kd = LV8_CHASSIS_YAW_KD;
		yaw_pid_data.max_out = LV8_CHASSIS_YAW_MAX_RPM;
		break;

	case 9:
		yaw_pid_data.kp = LV9_CHASSIS_YAW_KP;
		yaw_pid_data.ki = LV9_CHASSIS_YAW_KI;
		yaw_pid_data.kd = LV9_CHASSIS_YAW_KD;
		yaw_pid_data.max_out = LV9_CHASSIS_YAW_MAX_RPM;
		break;

	case 10:
	case 11:
	case 12:
	case 13:
	case 14:
		yaw_pid_data.kp = LV10_CHASSIS_YAW_KP;
		yaw_pid_data.ki = LV10_CHASSIS_YAW_KI;
		yaw_pid_data.kd = LV10_CHASSIS_YAW_KD;
		yaw_pid_data.max_out = LV10_CHASSIS_YAW_MAX_RPM;
		break;

	default:
		yaw_pid_data.kp = LV1_CHASSIS_YAW_KP;
		yaw_pid_data.ki = LV1_CHASSIS_YAW_KI;
		yaw_pid_data.kd = LV1_CHASSIS_YAW_KD;
		yaw_pid_data.max_out = LV1_CHASSIS_YAW_MAX_RPM;
	}
#else
	/* Nothing per cycle: the gains are set once in chassis_yaw_pid_init(),
	 * so a live write to yaw_pid_data.kp / .ki / .kd stays. */
#endif
}

void chassis_set_ctrl(float forward, float horizontal, float yaw) {
	chassis_ctrl_data.enabled = 1;
	chassis_ctrl_data.horizontal = horizontal;
	chassis_ctrl_data.forward = forward;
	chassis_ctrl_data.yaw = yaw;
}

void control_reset() {
	chassis_ctrl_data.forward = 0;
	chassis_ctrl_data.horizontal = 0;
	chassis_ctrl_data.yaw = 0;
	chassis_ctrl_data.enabled = 0;
	chassis_ctrl_data.g_spinspin_mode = 0;
	spin_state = (spin_state_t) { 0 };	// re-arm the dial, drop the Q latch
	follow_face = 0.0f;	// after a shutdown the chassis follows to the front again
	pid_reset(&yaw_pid_data);	// chassis-follow starts fresh after a shutdown

	gimbal_ctrl_data.pitch = 0;
	gimbal_ctrl_data.yaw = imu_heading.yaw;
	gimbal_ctrl_data.delta_yaw = 0;
	gimbal_ctrl_data.enabled = 0;
	// target at rest after a shutdown or remote timeout
	xSemaphoreTake(gimbal_ctrl_data.yaw_semaphore, portMAX_DELAY);
	tgt_rate_reset(&yaw_tgt_rate);
	xSemaphoreGive(gimbal_ctrl_data.yaw_semaphore);
	xSemaphoreTake(gimbal_ctrl_data.pitch_semaphore, portMAX_DELAY);
	tgt_rate_reset(&pitch_tgt_rate);
	xSemaphoreGive(gimbal_ctrl_data.pitch_semaphore);

	launcher_ctrl_data.firing = 0;
	launcher_ctrl_data.projectile_speed = 0;
	launcher_ctrl_data.enabled = 0;
	// Remote mode sets override for "flywheels only"; keyboard mode never
	// writes it, so clear it here or it carries over and keeps the wheels at
	// full speed in keyboard mode.
	launcher_ctrl_data.override = 0;
	remote_launcher_reset();	// disarm firing until the left switch leaves "up"
	aimbot_mode = 0;
}

void control_mode_change(int16_t left_dial_input) {
//assume already in shutdown mode here
	static uint32_t last_trig_time;
	uint8_t temp_msg;
	if (g_remote_cmd.left_switch == ge_LSW_CONFIG) {
		if (left_dial_input > 330 || left_dial_input < -330) {
			if (HAL_GetTick() - last_trig_time > 1000) {
				switch (control_mode) {
				case KEYBOARD_CTRL_MODE:
				case REMOTE_CTRL_MODE:
					control_mode = SBC_CTRL_MODE;
					temp_msg = control_sbc;
					xQueueSendToBack(g_buzzing_task_msg, &temp_msg, 0);
					break;
				default:
					last_trig_time = HAL_GetTick();
					break;
				}
			}
		} else {
			last_trig_time = HAL_GetTick();
		}

	} else {
		switch (control_mode) {
		case KEYBOARD_CTRL_MODE:
			if (left_dial_input < -330) {
				if (HAL_GetTick() - last_trig_time > 1000) {
					control_mode = REMOTE_CTRL_MODE;
					temp_msg = control_control;
					xQueueSendToBack(g_buzzing_task_msg, &temp_msg, 0);
				}
			} else {
				last_trig_time = HAL_GetTick();
			}
			break;
		case REMOTE_CTRL_MODE:
			if (left_dial_input > 330) {
				if (HAL_GetTick() - last_trig_time > 1000) {
					control_mode = KEYBOARD_CTRL_MODE;
					temp_msg = control_keyboard;
					xQueueSendToBack(g_buzzing_task_msg, &temp_msg, 0);
				}
			} else {
				last_trig_time = HAL_GetTick();
			}
			break;
		case SBC_CTRL_MODE:
			if (left_dial_input < -330) {
				if (HAL_GetTick() - last_trig_time > 1000) {
					control_mode = REMOTE_CTRL_MODE;
					temp_msg = control_control;
					xQueueSendToBack(g_buzzing_task_msg, &temp_msg, 0);
				}
			} else if (left_dial_input > 330) {
				if (HAL_GetTick() - last_trig_time > 1000) {
					control_mode = KEYBOARD_CTRL_MODE;
					temp_msg = control_keyboard;
					xQueueSendToBack(g_buzzing_task_msg, &temp_msg, 0);
				}
			} else {
				last_trig_time = HAL_GetTick();
			}
			break;
		default:
			break;
		}
	}
}

//ADDs angle to gimbal ctrl
void gimbal_turn_ang(float pit_radians, float yaw_radians) {
	while (yaw_radians > PI) {
		yaw_radians -= 2 * PI;
	}
	while (yaw_radians < -PI) {
		yaw_radians += 2 * PI;
	}
	xSemaphoreTake(gimbal_ctrl_data.yaw_semaphore, portMAX_DELAY);
	gimbal_ctrl_data.delta_yaw += yaw_radians;
	tgt_rate_update(&yaw_tgt_rate, yaw_radians, get_microseconds(),
			GIMBAL_TGT_RATE_NOMINAL_DT, GIMBAL_TGT_RATE_TAU,
			GIMBAL_TGT_RATE_TIMEOUT_US);
	xSemaphoreGive(gimbal_ctrl_data.yaw_semaphore);
	xSemaphoreTake(gimbal_ctrl_data.pitch_semaphore, portMAX_DELAY);
	gimbal_ctrl_data.pitch += pit_radians;
	tgt_rate_update(&pitch_tgt_rate, pit_radians, get_microseconds(),
			GIMBAL_TGT_RATE_NOMINAL_DT, GIMBAL_TGT_RATE_TAU,
			GIMBAL_TGT_RATE_TIMEOUT_US);
	xSemaphoreGive(gimbal_ctrl_data.pitch_semaphore);
}

/* Target rates for the feedforward, rad/s, same sign as the target
 * increments (pitch: barrel-up positive; yaw: the delta_yaw direction). 0
 * when the operator hasn't moved that axis for GIMBAL_TGT_RATE_TIMEOUT_US
 * (also in SBC mode, which sets the target with gimbal_set_ang()). Take the
 * axis semaphore, so don't call them while holding it. */
float gimbal_target_rate_pitch(void) {
	xSemaphoreTake(gimbal_ctrl_data.pitch_semaphore, portMAX_DELAY);
	float w = tgt_rate_get(&pitch_tgt_rate, get_microseconds(),
			GIMBAL_TGT_RATE_TIMEOUT_US);
	xSemaphoreGive(gimbal_ctrl_data.pitch_semaphore);
	return w;
}

float gimbal_target_rate_yaw(void) {
	xSemaphoreTake(gimbal_ctrl_data.yaw_semaphore, portMAX_DELAY);
	float w = tgt_rate_get(&yaw_tgt_rate, get_microseconds(),
			GIMBAL_TGT_RATE_TIMEOUT_US);
	xSemaphoreGive(gimbal_ctrl_data.yaw_semaphore);
	return w;
}

//SETs angle to gimbal ctrl; for aimbot
void gimbal_set_ang(float pit_radians, float yaw_radians) {
	while (yaw_radians > PI) {
		yaw_radians -= 2 * PI;
	}
	while (yaw_radians < -PI) {
		yaw_radians += 2 * PI;
	}

	gimbal_ctrl_data.pitch = pit_radians;
	gimbal_ctrl_data.delta_yaw = yaw_radians;
}

void chassis_yaw_pid_init() {
#ifdef ROBOT_CONFIG_SENTRY_2026_CONFIG_H_
	memset(&chassis_center_motor, 0, sizeof(chassis_center_motor));
	chassis_centering_config();
	return;
#endif
#ifdef LVL_TUNING
	yaw_pid_data.kp = LV1_CHASSIS_YAW_KP;
	yaw_pid_data.ki = LV1_CHASSIS_YAW_KI;
	yaw_pid_data.kd = LV1_CHASSIS_YAW_KD;
	yaw_pid_data.max_out = LV1_CHASSIS_YAW_MAX_RPM;
#else
	yaw_pid_data.kp = CHASSIS_YAW_KP;
	yaw_pid_data.ki = CHASSIS_YAW_KI;
	yaw_pid_data.kd = CHASSIS_YAW_KD;
	yaw_pid_data.max_out = CHASSIS_YAW_MAX_RPM;
#endif
	// was never set, so it stayed 0 and held the integral at 0 (KI had no effect)
	yaw_pid_data.int_max = CHASSIS_YAW_INT_MAX;
	// D on the encoder angle is mostly noise without this (darknus_2026_config.h)
	yaw_pid_data.d_lpf_tau = CHASSIS_YAW_D_LPF_TAU;
}
