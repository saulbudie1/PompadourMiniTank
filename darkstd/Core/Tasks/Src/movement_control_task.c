/*
 * movement_control_task.c
 *
 *  Created on: Jan 19, 2021
 *      Author: Hans Kurnia
 */

/* Private includes ----------------------------------------------------------*/
#include "board_lib.h"
#include "movement_control_task.h"
#include "motor_control.h"
#include "referee_processing_task.h"
#include "spin_logic.h"
#include "chassis_motor_logic.h"

/* Private typedef -----------------------------------------------------------*/

/* Private define ------------------------------------------------------------*/

/* Private macro -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

// For chassis kinematics calculations
float motor_yaw_mult[4];
static float lvl_max_speed;
static float lvl_max_accel;
static float lvl_max_spin;
static float spin_accel = SPIN_ACCELERATION;
float act_forward = 0.0f;
float act_horizontal = 0.0f;
float act_yaw = 0.0f;

// omega_rel low-passed for the drift lead (SPIN_LEAD_TAU), and loop timing
static float lead_omega_rel_filt;
static uint32_t chassis_last_us;
static uint8_t chassis_timing_started;

motor_data_t chassis_wheel[4];

// Spinspin debug values, watched in Live Expressions (see spin_logic.h)
volatile spin_dbg_t spin_dbg;

// Live spin cap, normalised. Starts at SPIN_RATE_MAX; write it from the
// debugger or the bench GUI to change the cap while running (lost on reset).
// Read through spin_rate_cap(): NaN or <= 0 = no spin, at most
// SPIN_RATE_HARD_MAX. control_input_task.c passes it to spin_command().
volatile float g_spin_rate_max = SPIN_RATE_MAX;

// Watched in Live Expressions: times the wheel feedback gate tripped
// (CHASSIS_FEEDBACK_GATE), and chassis frames the CAN mailboxes refused
volatile uint32_t g_chassis_fb_stale;
volatile uint32_t g_chassis_tx_errors;
#ifdef CHASSIS_FEEDBACK_GATE
static uint8_t chassis_fb_was_fresh;
#endif

#ifdef CHASSIS_BENCH_LIMITS
/* Bench step 4 (MOTOR_CONVERSION.md): set from Live Expressions, indexed like
 * chassis_wheel[] (ESC ID - 1). While any is non-zero these are sent instead
 * of the PID outputs, clamped to +/-CHASSIS_BENCH_MAX_CURRENT. They ignore the
 * feedback gate and are still sent as 0 in shutdown. */
volatile int16_t g_chassis_raw_cmd[4];
#endif

/* From other tasks (extern) */
// input variables
extern chassis_control_t chassis_ctrl_data;
extern remote_cmd_t g_remote_cmd;
// yaw motor data
extern motor_data_t yaw_motor;
// referee system data
extern ref_game_robot_data_t ref_robot_data;
extern uint32_t ref_power_data_txno;

/* Private function prototypes -----------------------------------------------*/
void chassis_init();
void send_chassis_current_to_motor();
void chassis_motion_control();
void level_config(float *lvl_max_speed, float *lvl_max_accel,
		float *lvl_max_spin);
static float chassis_loop_dt(void);
static float chassis_rel_angle(float dt);

/* Private user code ---------------------------------------------------------*/

#ifdef CHASSIS_FEEDBACK_GATE
/* 1 if all four wheels have reported within CHASSIS_FB_TIMEOUT_US.
 * The timestamps are copied BEFORE now is read: a CAN interrupt between the
 * two then can only leave a copied timestamp older than now, not newer. */
static uint8_t chassis_feedback_ok(void) {
	uint32_t last[4];
	for (size_t i = 0; i < 4; i++) {
		last[i] = chassis_wheel[i].last_time[0];
	}
	return chassis_feedback_fresh(last, get_microseconds(),
			CHASSIS_FB_TIMEOUT_US);
}
#endif

/* Time since the last chassis_motion_control() call, s. CHASSIS_DELAY on the
 * first call after the chassis is enabled, or after a stall. */
static float chassis_loop_dt(void) {
	uint32_t now = get_microseconds();
	float dt = CHASSIS_DELAY * 1e-3f;
	if (chassis_timing_started) {
		float measured = (float) (now - chassis_last_us) * 1e-6f;
		if (measured > 0.0f && measured < 0.1f) {
			dt = measured;
		}
	}
	chassis_last_us = now;
	chassis_timing_started = 1;
	return dt;
}

/* Angle used to turn the drive command from the gimbal frame into the chassis
 * frame (spec 2.2): theta plus the drift lead omega_rel * SPIN_ANGLE_LEAD,
 * so the translation is aimed where the gimbal will be when the wheels
 * respond. SPIN_ANGLE_LEAD 0 gives plain theta. */
static float chassis_rel_angle(float dt) {
#ifdef BENCH_NO_MOTORS
	float theta = 0.0f;
	float omega_rel = 0.0f;
#else
	float theta = yaw_motor.angle_data.adj_ang;
	float omega_rel = spin_omega_rel(yaw_motor.raw_data.rpm, YAW_REL_GEAR);
#endif
	float omega_rel_filt = lpf1_step(&lead_omega_rel_filt, omega_rel, dt,
			SPIN_LEAD_TAU);
	spin_dbg.lead = omega_rel_filt * SPIN_ANGLE_LEAD;
	return spin_lead_angle(theta, omega_rel_filt, SPIN_ANGLE_LEAD);
}

void movement_control_task(void *argument) {
	TickType_t start_time;
	chassis_init();

	while (1) {
//		chassis_data_update();

		status_led(3, on_led);
		start_time = xTaskGetTickCount();
		uint8_t chassis_on = chassis_ctrl_data.enabled;
#ifdef CHASSIS_FEEDBACK_GATE
		// stale wheel feedback: treated exactly like a disabled chassis
		uint8_t fb_fresh = chassis_feedback_ok();
		if (!fb_fresh && chassis_fb_was_fresh) {
			g_chassis_fb_stale++;
		}
		chassis_fb_was_fresh = fb_fresh;
		chassis_on = chassis_on && fb_fresh;
#endif
		if (chassis_on) {
			chassis_motion_control(&chassis_wheel[FR_MOTOR_ID],
					&chassis_wheel[FL_MOTOR_ID], &chassis_wheel[BL_MOTOR_ID],
					&chassis_wheel[BR_MOTOR_ID]);
		} else {
			chassis_wheel[FR_MOTOR_ID].output = 0;
			chassis_wheel[FL_MOTOR_ID].output = 0;
			chassis_wheel[BL_MOTOR_ID].output = 0;
			chassis_wheel[BR_MOTOR_ID].output = 0;
			// clear PID state so re-enabling starts fresh (no stale dt/integral)
			for (size_t i = 0; i < 4; i++) {
				pid_reset(&chassis_wheel[i].rpm_pid);
			}
			lead_omega_rel_filt = 0.0f;
			chassis_timing_started = 0;
			// wheels are off, so the ramps restart from rest, not from a
			// stale speed
			act_forward = 0.0f;
			act_horizontal = 0.0f;
			act_yaw = 0.0f;
			spin_dbg.cmd_yaw = 0.0f;
			spin_dbg.act_yaw = 0.0f;
		}

		status_led(3, off_led);

		send_chassis_current_to_motor();

		vTaskDelayUntil(&start_time, CHASSIS_DELAY);
	}
	osThreadTerminate(NULL);
}

void chassis_init() {
	// 1--0
	// 2--3

	/* Indexed POSITIONALLY (0=FR, 1=FL, 2=BL, 3=BR) to match translation_rpm[]
	 * in chassis_motion_control(), NOT by *_MOTOR_ID. The two arrays are summed
	 * element-by-element there, so they must share one index convention.
	 * chassis_wheel[] is the array that is indexed by *_MOTOR_ID; these two are
	 * not the same ordering (FL_MOTOR_ID is 0, FR_MOTOR_ID is 3), so mixing
	 * them silently gives FR the BR yaw multiplier and vice versa. */
	motor_yaw_mult[0] = FR_YAW_MULT;
	motor_yaw_mult[1] = FL_YAW_MULT;
	motor_yaw_mult[2] = BL_YAW_MULT;
	motor_yaw_mult[3] = BR_YAW_MULT;

	for (size_t i = 0; i < sizeof(chassis_wheel) / sizeof(chassis_wheel[0]);
			i++) {
		// CHASSIS_MOTOR_TYPE and the CHASSIS_* limits: robot config (todo 8)
		chassis_wheel[i].motor_type = CHASSIS_MOTOR_TYPE;
//		chassis_wheel[i].id = CAN_3508_ALL_ID + i;
		chassis_wheel[i].can = CHASSIS_MOTOR_CAN;

		chassis_wheel[i].rpm_pid.kp = CHASSIS_KP;
		chassis_wheel[i].rpm_pid.ki = CHASSIS_KI;
		chassis_wheel[i].rpm_pid.kd = CHASSIS_KD;
		chassis_wheel[i].rpm_pid.int_max = CHASSIS_INT_MAX;
		chassis_wheel[i].rpm_pid.max_out = CHASSIS_CURRENT_LIMIT;
		chassis_wheel[i].rpm_pid.physical_max = CHASSIS_MAX_OUTPUT;
		chassis_wheel[i].rpm_pid.d_lpf_tau = CHASSIS_D_LPF_TAU;

		chassis_wheel[i].angle_pid.kp = 0;
		chassis_wheel[i].angle_pid.ki = 0;
		chassis_wheel[i].angle_pid.kd = 0;
		chassis_wheel[i].angle_pid.int_max = 0;
		chassis_wheel[i].angle_pid.max_out = 0;
		chassis_wheel[i].angle_pid.physical_max = CHASSIS_MAX_RPM;

		chassis_wheel[i].angle_data.gearbox_ratio = CHASSIS_GEARBOX;
		chassis_wheel[i].angle_data.min_ticks = -4096 * CHASSIS_GEARBOX;
		chassis_wheel[i].angle_data.max_ticks = 4096 * CHASSIS_GEARBOX;
		chassis_wheel[i].angle_data.tick_range =
				chassis_wheel[i].angle_data.max_ticks
						- chassis_wheel[i].angle_data.min_ticks;
		chassis_wheel[i].angle_data.min_ang = -PI;
		chassis_wheel[i].angle_data.max_ang = PI;
		chassis_wheel[i].angle_data.max_raw_ticks = 4096;
		chassis_wheel[i].angle_data.min_raw_ticks = -4096;
		chassis_wheel[i].angle_data.raw_ticks_range =
				chassis_wheel[i].angle_data.max_raw_ticks
						- chassis_wheel[i].angle_data.min_raw_ticks;
		chassis_wheel[i].angle_data.ang_range =
				chassis_wheel[i].angle_data.max_ang
						- chassis_wheel[i].angle_data.min_ang;
	}
}

#ifdef CHASSIS_BENCH_LIMITS
static int16_t bench_raw_cmd(int16_t cmd) {
	if (cmd > CHASSIS_BENCH_MAX_CURRENT) return CHASSIS_BENCH_MAX_CURRENT;
	if (cmd < -CHASSIS_BENCH_MAX_CURRENT) return -CHASSIS_BENCH_MAX_CURRENT;
	return cmd;
}
#endif

void send_chassis_current_to_motor() {
	CAN_TxHeaderTypeDef CAN_tx_message;
	uint8_t CAN_send_data[8];
	uint32_t send_mail_box[3];
	uint8_t shutdown = (g_remote_cmd.right_switch == ge_RSW_SHUTDOWN);
	uint8_t bad_type = 0;

	memset(CAN_send_data, 0, 8);

#ifdef CHASSIS_BENCH_LIMITS
	uint8_t use_raw = 0;
	for (size_t i = 0; i < 4; i++) {
		if (g_chassis_raw_cmd[i] != 0) {
			use_raw = 1;
		}
	}
#endif

	/* Always built through CAN_set_motor_output(), with 0 in shutdown, so the
	 * stop frame goes to the right ID for every motor type (0x200 for C620s and
	 * for DM3520s on V6641, 0x3FE for the vendor-note 1-to-4 format). */
	for (size_t i = 0; i < sizeof(chassis_wheel) / sizeof(chassis_wheel[0]);
			i++) {
		int16_t output = chassis_wheel[i].output;
#ifdef CHASSIS_BENCH_LIMITS
		if (use_raw) {
			output = bench_raw_cmd(g_chassis_raw_cmd[i]);
		}
#endif
		if (shutdown) {
			output = 0;
		}
		CAN_set_motor_output(&CAN_tx_message, CAN_send_data, i + 1,
				chassis_wheel[i].motor_type, output);
		if (CAN_tx_message.StdId == 0) {
			bad_type = 1;
		}
	}

	// unknown motor type: there is no right frame to send
	if (bad_type) {
		return;
	}

	if (HAL_CAN_AddTxMessage(CHASSIS_MOTOR_CAN, &CAN_tx_message, CAN_send_data,
			send_mail_box) != HAL_OK) {
		g_chassis_tx_errors++;
	}
}

void chassis_motion_control(motor_data_t *motorfr, motor_data_t *motorfl,
		motor_data_t *motorbl, motor_data_t *motorbr) {
	float dt = chassis_loop_dt();
	//get the angle between the gun and the chassis
	//so that movement is relative to gun, not chassis
	float rel_angle = chassis_rel_angle(dt);
	float translation_rpm[4] = { 0, };
	float yaw_rpm[4] = { 0, };

	// Setting translational and rotational speed and acceleration base on robot level
	level_config(&lvl_max_speed, &lvl_max_accel, &lvl_max_spin);

	// Sets maximum wheel RPM (used to cap output)
	float max_rpm = CHASSIS_MAX_RPM;

	// Scale motor current by remaining referee power buffer. clamp_unit()
	// keeps a bad limiter value (NaN, <0, >1) from reaching the PID limit.
	float chassis_current = CHASSIS_CURRENT_LIMIT
			* clamp_unit(g_referee_limiters.wheel_buffer_limit);
	motorfr->rpm_pid.max_out = chassis_current;
	motorfl->rpm_pid.max_out = chassis_current;
	motorbl->rpm_pid.max_out = chassis_current;
	motorbr->rpm_pid.max_out = chassis_current;

	//rotate angle of the movement :)
	//MA1513/MA1508E is useful!!
	float speed_limit = lvl_max_speed;
	// Spin has its own live cap (g_spin_rate_max); lvl_max_spin
	// (CHASSIS_YAW_MAX_RPM) is for follow.
	float spin_limit = chassis_ctrl_data.g_spinspin_mode ?
			spin_rate_cap(g_spin_rate_max) : lvl_max_spin;

	// Increase speed when spinspin mode is deactivated
	if (chassis_ctrl_data.g_spinspin_mode == 0) {
		speed_limit += CHASSIS_SPEED_BOOST;
	}

	//Clamp the values between -limit to limit
	float limit_forward = fmaxf(-speed_limit,
			fminf(chassis_ctrl_data.forward, speed_limit));
	float limit_horizontal = fmaxf(-speed_limit,
			fminf(chassis_ctrl_data.horizontal, speed_limit));
	float limit_yaw = fmaxf(-spin_limit,
			fminf(chassis_ctrl_data.yaw, spin_limit));

	// Smooths speed changes over time using acceleration constraints
	// translation speeds up at MAX_ACCEL and brakes at CHASSIS_BRAKE, never
	// stopping dead
	act_forward = spin_ramp(limit_forward, act_forward, lvl_max_accel,
			CHASSIS_BRAKE, dt);
	act_horizontal = spin_ramp(limit_horizontal, act_horizontal, lvl_max_accel,
			CHASSIS_BRAKE, dt);
	// yaw brakes at CHASSIS_YAW_BRAKE instead of stopping dead (spec 2.3)
	act_yaw = spin_ramp(limit_yaw, act_yaw, spin_accel, CHASSIS_YAW_BRAKE, dt);
	spin_dbg.cmd_yaw = limit_yaw;
	spin_dbg.act_yaw = act_yaw;

	// translation and rotation speed of chassis for chassis yaw angle relative to gimbal
	float rel_forward = ((-act_horizontal * sin(-rel_angle))
			+ (act_forward * cos(-rel_angle)));
	float rel_horizontal = ((-act_horizontal * cos(-rel_angle))
			+ (act_forward * -sin(-rel_angle)));
	float rel_yaw = act_yaw;

	// calculate theoretical wheel rpm for chassis translation
	translation_rpm[0] = ((rel_forward * FR_VY_MULT)
			+ (rel_horizontal * FR_VX_MULT));
	translation_rpm[1] = ((rel_forward * FL_VY_MULT)
			+ (rel_horizontal * FL_VX_MULT));
	translation_rpm[2] = ((rel_forward * BL_VY_MULT)
			+ (rel_horizontal * BL_VX_MULT));
	translation_rpm[3] = ((rel_forward * BR_VY_MULT)
			+ (rel_horizontal * BR_VX_MULT));

	// positional index, same convention as translation_rpm[] above
	yaw_rpm[0] = rel_yaw * motor_yaw_mult[0];	// FR
	yaw_rpm[1] = rel_yaw * motor_yaw_mult[1];	// FL
	yaw_rpm[2] = rel_yaw * motor_yaw_mult[2];	// BL
	yaw_rpm[3] = rel_yaw * motor_yaw_mult[3];	// BR

#ifdef SPIN_PRIORITY_DESAT
	/* When a wheel would pass full speed, slow only the translation so the
	 * spin keeps its rate; the scaling below then has nothing left to do. */
	wheel_desaturate_spin_priority(translation_rpm, yaw_rpm, 1.0f);
#endif

	float rpm_mult = 1;
	float rpm_sum = 0;
	for (uint8_t i = 0; i < 4; i++) {
		float temp_add = fabs(yaw_rpm[i] + translation_rpm[i]);
		rpm_sum = rpm_sum + temp_add; // total combined magnitude of all wheels' RPMs
		if (temp_add > rpm_mult) {	   // the maximum RPM among the four wheels
			rpm_mult = temp_add;
		}
	}

	// ensures that individual rpm will not be more than max_rpm
	for (uint8_t j = 0; j < 4; j++) {
		translation_rpm[j] = (translation_rpm[j]// sum theoretical wheel rpm for translation and yaw
		+ yaw_rpm[j]) * max_rpm / rpm_mult;	// for no spinning modulate wheel rpm by dividing by highest rpm
	}

	// Both caps scale all four wheels together, so the drive direction is kept
#ifdef CHASSIS_BENCH_LIMITS
	chassis_scale_to_limit(translation_rpm, CHASSIS_BENCH_RPM);
#endif
#if CHASSIS_MOTOR_TYPE == TYPE_DM3519_DJI_MODE && DM3519_PROTOCOL == DM3519_PROTO_1TO4
	// stay below the possible int16 wrap of the 1-to-4 speed field (see
	// DM3519_FB_RPM_SAFE_MAX); this limits fast spinspin until PR 2 removes it
	chassis_scale_to_limit(translation_rpm, DM3519_FB_RPM_SAFE_MAX);
#endif

	speed_pid(translation_rpm[0], motorfr->raw_data.rpm, &motorfr->rpm_pid);
	speed_pid(translation_rpm[1], motorfl->raw_data.rpm, &motorfl->rpm_pid);
	speed_pid(translation_rpm[2], motorbl->raw_data.rpm, &motorbl->rpm_pid);
	speed_pid(translation_rpm[3], motorbr->raw_data.rpm, &motorbr->rpm_pid);

	motorfr->output = motorfr->rpm_pid.output;
	motorfl->output = motorfl->rpm_pid.output;
	motorbl->output = motorbl->rpm_pid.output;
	motorbr->output = motorbr->rpm_pid.output;
}

void level_config(float *lvl_max_speed, float *lvl_max_accel,
		float *lvl_max_spin) {
#ifdef LVL_TUNING
	//	static uint8_t prev_robot_level = -1;

	//	// Hopefully with this, we can adjust pid values without it being overwritten all the time
	//	if (prev_robot_level == ref_robot_data.robot_level) return;
	//	prev_robot_level = ref_robot_data.robot_level;
	uint8_t curr_level = ref_robot_data.robot_level;

	switch (curr_level) {
	case 1:
		*lvl_max_speed = LV1_MAX_SPEED;
		*lvl_max_accel = LV1_MAX_ACCEL;
		*lvl_max_spin = LV1_CHASSIS_YAW_MAX_RPM;
		break;

	case 2:
		*lvl_max_speed = LV2_MAX_SPEED;
		*lvl_max_accel = LV2_MAX_ACCEL;
		*lvl_max_spin = LV2_CHASSIS_YAW_MAX_RPM;
		break;

	case 3:
		*lvl_max_speed = LV3_MAX_SPEED;
		*lvl_max_accel = LV3_MAX_ACCEL;
		*lvl_max_spin = LV3_CHASSIS_YAW_MAX_RPM;
		break;

	case 4:
		*lvl_max_speed = LV4_MAX_SPEED;
		*lvl_max_accel = LV4_MAX_ACCEL;
		*lvl_max_spin = LV4_CHASSIS_YAW_MAX_RPM;
		break;

	case 5:
		*lvl_max_speed = LV5_MAX_SPEED;
		*lvl_max_accel = LV5_MAX_ACCEL;
		*lvl_max_spin = LV5_CHASSIS_YAW_MAX_RPM;
		break;

	case 6:
		*lvl_max_speed = LV6_MAX_SPEED;
		*lvl_max_accel = LV6_MAX_ACCEL;
		*lvl_max_spin = LV6_CHASSIS_YAW_MAX_RPM;
		break;

	case 7:
		*lvl_max_speed = LV7_MAX_SPEED;
		*lvl_max_accel = LV7_MAX_ACCEL;
		*lvl_max_spin = LV7_CHASSIS_YAW_MAX_RPM;
		break;

	case 8:
		*lvl_max_speed = LV8_MAX_SPEED;
		*lvl_max_accel = LV8_MAX_ACCEL;
		*lvl_max_spin = LV8_CHASSIS_YAW_MAX_RPM;
		break;

	case 9:
		*lvl_max_speed = LV9_MAX_SPEED;
		*lvl_max_accel = LV9_MAX_ACCEL;
		*lvl_max_spin = LV9_CHASSIS_YAW_MAX_RPM;
		break;

	case 10:
		*lvl_max_speed = LV10_MAX_SPEED;
		*lvl_max_accel = LV10_MAX_ACCEL;
		*lvl_max_spin = LV10_CHASSIS_YAW_MAX_RPM;
		break;

	case 11:
		*lvl_max_speed = LV11_MAX_SPEED;
		*lvl_max_accel = LV10_MAX_ACCEL;
		*lvl_max_spin = LV10_CHASSIS_YAW_MAX_RPM;
		break;

	case 12:
		*lvl_max_speed = LV12_MAX_SPEED;
		*lvl_max_accel = LV10_MAX_ACCEL;
		*lvl_max_spin = LV10_CHASSIS_YAW_MAX_RPM;
		break;

	case 13:
		*lvl_max_speed = LV13_MAX_SPEED;
		*lvl_max_accel = LV10_MAX_ACCEL;
		*lvl_max_spin = LV10_CHASSIS_YAW_MAX_RPM;
		break;

	case 14:
		*lvl_max_speed = LV14_MAX_SPEED;
		*lvl_max_accel = LV10_MAX_ACCEL;
		*lvl_max_spin = LV10_CHASSIS_YAW_MAX_RPM;
		break;

	case 15:
		*lvl_max_speed = LV15_MAX_SPEED;
		*lvl_max_accel = LV10_MAX_ACCEL;
		*lvl_max_spin = LV10_CHASSIS_YAW_MAX_RPM;
		break;

	case 16:
		*lvl_max_speed = LV16_MAX_SPEED;
		*lvl_max_accel = LV10_MAX_ACCEL;
		*lvl_max_spin = LV10_CHASSIS_YAW_MAX_RPM;
		break;

	case 17:
		*lvl_max_speed = LV17_MAX_SPEED;
		*lvl_max_accel = LV10_MAX_ACCEL;
		*lvl_max_spin = LV10_CHASSIS_YAW_MAX_RPM;
		break;

	case 18:
		*lvl_max_speed = LV18_MAX_SPEED;
		*lvl_max_accel = LV10_MAX_ACCEL;
		*lvl_max_spin = LV10_CHASSIS_YAW_MAX_RPM;
		break;

	case 19:
		*lvl_max_speed = LV19_MAX_SPEED;
		*lvl_max_accel = LV10_MAX_ACCEL;
		*lvl_max_spin = LV10_CHASSIS_YAW_MAX_RPM;
		break;

	case 20:
		*lvl_max_speed = LV20_MAX_SPEED;
		*lvl_max_accel = LV10_MAX_ACCEL;
		*lvl_max_spin = LV10_CHASSIS_YAW_MAX_RPM;
		break;

	default:
		*lvl_max_speed = LV1_MAX_SPEED;
		*lvl_max_accel = LV1_MAX_ACCEL;
		*lvl_max_spin = LV1_CHASSIS_YAW_MAX_RPM;
	}
#else

	*lvl_max_speed = MAX_SPEED;
	*lvl_max_accel = MAX_ACCEL;
	*lvl_max_spin  = CHASSIS_YAW_MAX_RPM;

#endif
	*lvl_max_speed = (*lvl_max_speed < 0) ? 0 : *lvl_max_speed; //Make sure is within 0 - 1 since it is a percentage
	*lvl_max_speed = (*lvl_max_speed > 1) ? 1 : *lvl_max_speed; // Cap the max speed of motor
}

