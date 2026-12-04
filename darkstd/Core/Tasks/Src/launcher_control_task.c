/*
 * launcher_control_task.c
 *
 *  Created on: Jul 26, 2021
 *      Author: wx
 */

/* Private includes ----------------------------------------------------------*/
#include "board_lib.h"
#include "launcher_control_task.h"
#include "control_input_task.h"
#include "motor_control.h"
#include "motor_config.h"
#include "launcher_logic.h"

/* Private define ------------------------------------------------------------*/
#define BULLET_17_HEAT 10
#define BULLET_42_HEAT 100

/* Private variables ---------------------------------------------------------*/
static enum launcher_state_e flywheel_state;

/* External variables --------------------------------------------------------*/
motor_data_t flywheel_motor[8]; // indexed by (flashed CAN id - 1)
motor_data_t feeder_motor;
enum feeder_state_e feeder_state;

/* Exported variables -------------------------------------------------------*/
extern uint8_t projectile_loaded;
// referee system data
extern ref_game_state_t ref_game_state;
extern ref_game_robot_data_t ref_robot_data;
extern ref_robot_power_data_t ref_power_data;

extern uint32_t ref_power_data_txno;
static uint32_t prev_power_data_no = 0;
static int32_t dummy_value;

/* Private function prototypes -----------------------------------------------*/
static void launcher_init();
static void send_launcher_current_to_motor();
static uint16_t check_overheat();

static void flywheel_control(motor_data_t *l_flywheel, motor_data_t *r_flywheel);
static void launcher_control(motor_data_t *l_flywheel, motor_data_t *r_flywheel,motor_data_t *feeder);
static void launcher_angle_control(motor_data_t *l_flywheel, motor_data_t *r_flywheel,motor_data_t *feeder);
//static void send_motor_torque(motor_data_t *motor_data,int16_t output) ;

static void guidance_flywheel(motor_data_t *l_flywheel, motor_data_t *r_flywheel, motor_data_t *b_flywheel);
static void guidance_feeder(motor_data_t *l_flywheel, motor_data_t *r_flywheel, motor_data_t *b_flywheel,
		motor_data_t *g_flywheel, motor_data_t *feeder);

/* Private user code ---------------------------------------------------------*/
void launcher_control_task(void *argument) {
	TickType_t launcher_ctrl_time;
	launcher_init();

	while (1) {

#if FEEDER_MOTOR_TYPE == TYPE_LK_4005
		lk_read_status2(&feeder_motor);
#endif
		status_led(4, on_led);
		launcher_ctrl_time = xTaskGetTickCount();

		if (launcher_ctrl_data.enabled) {
			// Flywheel control
#ifdef ACTIVE_GUIDANCE
			guidance_flywheel(&flywheel_motor[LFRICTION_MOTOR_ID - 1],
					&flywheel_motor[RFRICTION_MOTOR_ID - 1],
					&flywheel_motor[BFRICTION_MOTOR_ID - 1]);
#else
			flywheel_control(&flywheel_motor[LFRICTION_MOTOR_ID - 1],
					&flywheel_motor[RFRICTION_MOTOR_ID - 1]);
#endif

			// Feeder control
#ifdef ACTIVE_GUIDANCE
			guidance_feeder(&flywheel_motor[LFRICTION_MOTOR_ID - 1],
					&flywheel_motor[RFRICTION_MOTOR_ID - 1],
					&flywheel_motor[BFRICTION_MOTOR_ID - 1],
					&flywheel_motor[GFRICTION_MOTOR_ID - 1],
					&feeder_motor);
#elif defined(ANGLE_FEEDER)
			launcher_angle_control(&flywheel_motor[LFRICTION_MOTOR_ID - 1],
					&flywheel_motor[RFRICTION_MOTOR_ID - 1],
					&feeder_motor);

#else
			launcher_control(&flywheel_motor[LFRICTION_MOTOR_ID - 1],
					&flywheel_motor[RFRICTION_MOTOR_ID - 1],
					&feeder_motor);
#endif

		} else {
			flywheel_motor[LFRICTION_MOTOR_ID - 1].output = 0;
			flywheel_motor[RFRICTION_MOTOR_ID - 1].output = 0;
			feeder_motor.output = 0;
#ifdef ACTIVE_GUIDANCE
			flywheel_motor[BFRICTION_MOTOR_ID - 1].output = 0;
			flywheel_motor[GFRICTION_MOTOR_ID - 1].output = 0;
#endif
		}
		status_led(4, off_led);

		send_launcher_current_to_motor();

		vTaskDelayUntil(&launcher_ctrl_time, LAUNCHER_DELAY);
	}

}

void launcher_init() {
#ifdef ANGLE_FEEDER
	feeder_motor.motor_type = TYPE_M3508_ANGLE;
#else
	feeder_motor.motor_type = FEEDER_MOTOR_TYPE;
#endif
	feeder_motor.can = LAUNCHER_MOTOR_CAN;
	feeder_motor.id = FEEDER_MOTOR_ID;

	feeder_motor.rpm_pid.kp = FEEDER_KP;
	feeder_motor.rpm_pid.ki = FEEDER_KI;
	feeder_motor.rpm_pid.kd = FEEDER_KD;
	feeder_motor.rpm_pid.int_max = FEEDER_MAX_INT;
	feeder_motor.rpm_pid.max_out = FEEDER_MAX_CURRENT;

	feeder_motor.angle_pid.kp = FEEDER_ANGLE_KP;
	feeder_motor.angle_pid.ki = FEEDER_ANGLE_KI;
	feeder_motor.angle_pid.kd = FEEDER_ANGLE_KD;
	feeder_motor.angle_pid.int_max = FEEDER_ANGLE_INT_MAX;
	feeder_motor.angle_pid.max_out = FEEDER_MAX_RPM;

	feeder_motor.angle_data.wheel_circ = 0;
	set_motor_config(&feeder_motor);

#ifdef ACTIVE_GUIDANCE
	microswitch_int();
	static const uint8_t friction_ids[] = { LFRICTION_MOTOR_ID,
			RFRICTION_MOTOR_ID, BFRICTION_MOTOR_ID, GFRICTION_MOTOR_ID };
#else
	static const uint8_t friction_ids[] = { LFRICTION_MOTOR_ID,
			RFRICTION_MOTOR_ID };
#endif

	for (size_t i = 0; i < sizeof(friction_ids) / sizeof(friction_ids[0]);
			i++) {
			motor_data_t *m = &flywheel_motor[friction_ids[i] - 1];
			m->motor_type = TYPE_M3508_NGEARBOX;
			m->can = LAUNCHER_MOTOR_CAN;

			m->rpm_pid.kp = FRICTION_KP;
			m->rpm_pid.ki = FRICTION_KI;
			m->rpm_pid.kd = FRICTION_KD;
			m->rpm_pid.int_max = FRICTION_MAX_INT;
			m->rpm_pid.max_out = FRICTION_MAX_CURRENT;
			m->rpm_pid.physical_max = M3508_MAX_OUTPUT;

			m->angle_pid.kp = 0;
			m->angle_pid.ki = 0;
			m->angle_pid.kd = 0;
			m->angle_pid.int_max = 0;
			m->angle_pid.max_out = 0;

			set_motor_config(m);
	}
}


/* The feeder (C610, ID 2) and both flywheels (C620, IDs 1 and 3) have IDs 1-4,
 * so all three are commanded by the same CAN frame, 0x200. They are packed into
 * one 8-byte message and sent together: sending them as separate messages
 * would make each one overwrite the others' bytes.
 * Pitch and yaw (GM6020, IDs 1-4) use frame 0x1FF, which is sent from
 * gimbal_control_task.c. Don't set these ESCs to IDs 5-8: those also use
 * 0x1FF and would clash with the gimbal motors. */
static void send_launcher_current_to_motor() {
	CAN_TxHeaderTypeDef CAN_tx_message;
	uint8_t CAN_send_data[8];
	uint32_t send_mail_box[3];

#ifdef ACTIVE_GUIDANCE
	microswitch_int();
	static const uint8_t friction_ids[] = { LFRICTION_MOTOR_ID,
			RFRICTION_MOTOR_ID, BFRICTION_MOTOR_ID, GFRICTION_MOTOR_ID };
#else
	static const uint8_t friction_ids[] = { LFRICTION_MOTOR_ID,
			RFRICTION_MOTOR_ID };
#endif

	// Clear entire packet first
	memset(CAN_send_data, 0, 8);

	// fill data packets with flywheel data
	for (size_t i = 0; i < sizeof(friction_ids) / sizeof(friction_ids[0]);
			i++) {
		uint8_t id = friction_ids[i];
		CAN_set_motor_output(&CAN_tx_message, CAN_send_data, id,
				flywheel_motor[id - 1].motor_type,
				flywheel_motor[id - 1].output);
	}

#if FEEDER_MOTOR_TYPE == TYPE_LK_4005
	send_motor_torque(&feeder_motor, feeder_motor.output);
#else
	// fill data packet with feeder data - shares the flywheels' frame above
	CAN_set_motor_output(&CAN_tx_message, CAN_send_data, FEEDER_MOTOR_ID,
			feeder_motor.motor_type, feeder_motor.output);
#endif

	HAL_CAN_AddTxMessage(LAUNCHER_MOTOR_CAN, &CAN_tx_message, CAN_send_data,
			send_mail_box);
}

uint16_t check_overheat() {

#ifdef OVERHEAT_PROTECTION
	int32_t ammo_remaining;
	if (ref_robot_data.robot_id == 0) {
		//referee system not connected
		return 10;
	}

#ifdef BULLET_17
	static uint32_t last_time;

	ammo_remaining = (((ref_robot_data.shooter_barrel_heat_limit
			- ref_power_data.shooter_17mm_1_barrel_heat - OVERHEAT_OFFSET)) / BULLET_17_HEAT);
	dummy_value = ammo_remaining;

	if (prev_power_data_no != ref_power_data_txno) {
		prev_power_data_no = ref_power_data_txno;
		last_time = get_microseconds();
		if (ammo_remaining < OVERHEAT_MARGIN) {
			return 0;
		} else {
			return ammo_remaining;
		}
	} else {
		//no updated heat information, guessing ammo remaining;
		//assumes continuous firing at FEEDER_SPEED (projectiles / minute)
		ammo_remaining = launcher_ammo_estimate(ammo_remaining, get_microseconds() - last_time,
				ref_robot_data.shooter_barrel_cooling_value, BULLET_17_HEAT, FEEDER_SPEED);
		if (ammo_remaining < OVERHEAT_MARGIN) {
			return 0;
		} else {
			return ammo_remaining;
		}
	}
#endif

#ifdef BULLET_42
	ammo_remaining = (ref_robot_data.shooter_barrel_heat_limit
			- ref_power_data.shooter_42mm_barrel_heat - OVERHEAT_OFFSET) / BULLET_42_HEAT;
					//ammo_remaining = 100;
	dummy_value = ammo_remaining;
	if (ammo_remaining < OVERHEAT_MARGIN) {
		return 0;
	} else {
		return ammo_remaining;
	}
#endif

	return ammo_remaining;

#else
	return 100; // no overheat protection enabled
#endif

}

void flywheel_control(motor_data_t *l_flywheel, motor_data_t *r_flywheel) {

	int16_t friction_wheel_speed = PROJECTILE_SPEED * PROJECTILE_SPEED_RATIO;
	static uint32_t clear_time = 0;

	/**
	 * Finite state machine for flywheel
	 */
	switch (flywheel_state) {
	case WHEEL_STANDBY:
		if (launcher_ctrl_data.override == 1
				|| launcher_ctrl_data.firing != 0) {
			flywheel_state = WHEEL_FIRING;
		}
		break;

	case WHEEL_FIRING:
		if (launcher_ctrl_data.firing == 0
				&& launcher_ctrl_data.override == 0) {
			flywheel_state = WHEEL_CLEARING;
			clear_time = HAL_GetTick();
		}
		break;

	case WHEEL_CLEARING:
		if (launcher_ctrl_data.firing != 0 ) {
			flywheel_state = WHEEL_FIRING;
		} else if (HAL_GetTick() - clear_time > CLEAR_DELAY && feeder_state == FEEDER_STANDBY) {
			flywheel_state = WHEEL_STANDBY;
		}
		break;

	default:
		flywheel_state = WHEEL_STANDBY;
	}

	switch (flywheel_state) {
	case WHEEL_CLEARING:
	case WHEEL_STANDBY:
		if (FRICTION_SB_SPIN_ON == 2 || (FRICTION_SB_SPIN_ON == 1 && ref_game_state.game_progress == 4)){
			speed_pid(friction_wheel_speed * FRICTION_SB_SPIN * FRICTION_INVERT,
					l_flywheel->raw_data.rpm, &l_flywheel->rpm_pid);
			speed_pid(-friction_wheel_speed * FRICTION_SB_SPIN * FRICTION_INVERT,
					r_flywheel->raw_data.rpm, &r_flywheel->rpm_pid);
			l_flywheel->output = l_flywheel->rpm_pid.output + FRICTION_OFFSET * FRICTION_INVERT;
			r_flywheel->output = r_flywheel->rpm_pid.output - FRICTION_OFFSET * FRICTION_INVERT;
		} else {
			l_flywheel->output = 0;
			r_flywheel->output = 0;
		}
		break;

	case WHEEL_FIRING:
		speed_pid(friction_wheel_speed * FRICTION_INVERT,
				l_flywheel->raw_data.rpm, &l_flywheel->rpm_pid);
		speed_pid(-friction_wheel_speed * FRICTION_INVERT,
				r_flywheel->raw_data.rpm, &r_flywheel->rpm_pid);
		l_flywheel->output = l_flywheel->rpm_pid.output;
		r_flywheel->output = r_flywheel->rpm_pid.output;
		break;

	default:
		l_flywheel->output = 0;
		r_flywheel->output = 0;
	}
}

#ifndef FEEDER_JAM_CONFIRM_TIME
#define FEEDER_JAM_CONFIRM_TIME	0	// configs without a jam hold time: jam on the first stalled cycle
#endif

#ifndef ANGLE_FEEDER

void launcher_control(motor_data_t *l_flywheel, motor_data_t *r_flywheel,
		motor_data_t *feeder) {

	static uint32_t jam_start_time = 0;
	static uint32_t stall_start_time = 0;	// when the feeder first looked stalled
	static uint8_t stalled = 0;				// 1 while it looks stalled, not yet called a jam

	int16_t feeder_speed = launcher_ctrl_data.firing
			* FEEDER_SPEED * FEEDER_INVERT
			/ FEEDER_SPEED_RATIO;
	int16_t friction_wheel_speed = PROJECTILE_SPEED * PROJECTILE_SPEED_RATIO;

	int16_t rpm_diff = abs(l_flywheel->raw_data.rpm + r_flywheel->raw_data.rpm);
	int16_t avg_rpm = abs(l_flywheel->raw_data.rpm - r_flywheel->raw_data.rpm)
			/ 2;

	/**
	 * Finite state machine for feeder
	 */
	switch (feeder_state) {
	case FEEDER_STANDBY:
		if (launcher_ctrl_data.firing != 0) {
			feeder_state = FEEDER_SPINUP;
		}
		break;
	case FEEDER_SPINUP:
		if (abs(avg_rpm - friction_wheel_speed) < LAUNCHER_MARGIN) {
			if (rpm_diff < LAUNCHER_DIFF_MARGIN) {
				feeder_state = FEEDER_FIRING;
			}
		}
		break;

	case FEEDER_FIRING:
		//check for feeder jam first, prioritise unjamming
		/* A jam is the feeder told to turn but not turning (below
		 * FEEDER_JAM_RPM) for FEEDER_JAM_CONFIRM_TIME ms. The hold time keeps
		 * the first few ms from standstill from counting. Overheat is its own
		 * state, so a feeder stopped for heat never gets here. */
		if (feeder_speed != 0 && (abs(feeder->raw_data.rpm) < FEEDER_JAM_RPM)) {
			if (!stalled) {
				stalled = 1;
				stall_start_time = HAL_GetTick();
			} else if ((HAL_GetTick() - stall_start_time) >= FEEDER_JAM_CONFIRM_TIME) {
				stalled = 0;
				jam_start_time = HAL_GetTick();
				feeder->rpm_pid.integral = 0;
				feeder_state = FEEDER_JAM;
				break;
			}
		} else {
			stalled = 0;
		}

		if (launcher_ctrl_data.firing == 0) {
			feeder_state = FEEDER_STANDBY;
			break;
		}

		if (check_overheat() <= 0) {
			feeder_state = FEEDER_OVERHEAT;
			break;
		}
		//one side will always be negative

		if (abs(avg_rpm - friction_wheel_speed) > LAUNCHER_MARGIN) {
			if (rpm_diff > LAUNCHER_DIFF_MARGIN) {
				feeder_state = FEEDER_SPINUP;
				break;
			}
		}
		//else stay firing
		break;

	case FEEDER_JAM:
		//check if either after unjam time
		//FEEDER_UNJAM_TIME is in ms, like the other two feeder paths
		/* Backs off at FEEDER_UNJAM_SPD (slow) for FEEDER_UNJAM_TIME, then
		 * goes back through SPINUP to normal feeding. */
		if ((HAL_GetTick() - jam_start_time) > FEEDER_UNJAM_TIME) {
			feeder->rpm_pid.integral = 0;	// drop what built up while reversing
			feeder_state = FEEDER_SPINUP;
		}
		break;

	case FEEDER_OVERHEAT:
		if (check_overheat() > OVERHEAT_EXCESS) {
			if (launcher_ctrl_data.firing != 0) {
				feeder_state = FEEDER_SPINUP;
			} else {
				feeder_state = FEEDER_STANDBY;
			}
		}
		break;

	default:
		feeder_state = FEEDER_STANDBY;
	}
	if (feeder_state != FEEDER_FIRING) {
		stalled = 0;	// a stall only counts while firing
	}

	switch (feeder_state) {
	case FEEDER_STANDBY:
	case FEEDER_SPINUP:
	case FEEDER_OVERHEAT:
		speed_pid(0, feeder->raw_data.rpm, &feeder->rpm_pid);
		feeder->output = feeder->rpm_pid.output;
//		feeder->output = 0;
		break;
	case FEEDER_FIRING:
		speed_pid(feeder_speed * feeder->angle_data.gearbox_ratio,
				feeder->raw_data.rpm, &feeder->rpm_pid);
		feeder->output = feeder->rpm_pid.output;
		break;

	case FEEDER_JAM:
		speed_pid(
				FEEDER_UNJAM_SPD * feeder->angle_data.gearbox_ratio
						* FEEDER_INVERT, feeder->raw_data.rpm,
				&feeder->rpm_pid);
		feeder->output = feeder->rpm_pid.output;
		break;

	default:
		feeder->output = 0;
	}

}
#else

static void launcher_angle_control(motor_data_t *l_flywheel, motor_data_t *r_flywheel,
		motor_data_t *feeder) {
	static uint32_t jam_start_time = 0;
	int16_t friction_wheel_speed = PROJECTILE_SPEED * PROJECTILE_SPEED_RATIO;
	static uint32_t last_fire;
	static float target_ang = 0;

	int16_t rpm_diff = abs(l_flywheel->raw_data.rpm + r_flywheel->raw_data.rpm);
	int16_t avg_rpm = abs(l_flywheel->raw_data.rpm - r_flywheel->raw_data.rpm)
			/ 2;
	uint32_t curr_time = HAL_GetTick();
	float ang_diff;
	static uint8_t fired = 0;
	ang_diff = target_ang - feeder->angle_data.adj_ang;
	/**
	 * Finite state machine for feeder
	 */
	switch (feeder_state) {
	case FEEDER_STANDBY:
		if (launcher_ctrl_data.firing != 0) {
			if (check_overheat() == 0) {
				feeder_state = FEEDER_OVERHEAT;
				break;
			}

			if (curr_time - last_fire < ANGLE_FEEDER_DELAY) {
				last_fire = curr_time;
				break;
			}
			last_fire = curr_time;
			feeder_state = FEEDER_SPINUP;
		}
		break;
	case FEEDER_SPINUP:
		if (abs(avg_rpm - friction_wheel_speed) < LAUNCHER_MARGIN) {
			if (rpm_diff < LAUNCHER_DIFF_MARGIN) {
				if (fired == 0){
					target_ang = feeder->angle_data.adj_ang
							+ ((2 * PI / FEEDER_SPEED_RATIO) * FEEDER_INVERT);
					if (target_ang > PI) {
						target_ang -= 2 * PI;
					} else if (target_ang < -PI) {
						target_ang += 2 * PI;
					}
					fired = 1;
				}
				feeder_state = FEEDER_STEP;
			}
		}
		break;

	case FEEDER_STEP:
		//check for feeder jam first, prioritise unjamming
		if (fabs(feeder->raw_data.torque) > fabs(FEEDER_JAM_TORQUE * FEEDER_INVERT)) {
			jam_start_time = HAL_GetTick();
			feeder->angle_pid.integral = 0;
			feeder->rpm_pid.integral = 0;
			feeder_state = FEEDER_JAM;
			break;
		}
		ang_diff = target_ang - feeder->angle_data.adj_ang;
		if (ang_diff > PI) {
			ang_diff -= 2 * PI;
		} else if (ang_diff < -PI) {
			ang_diff += 2 * PI;
		}

		// no more balls
		if (((fabs(ang_diff) < ANGLE_FEEDER_MARGIN
				&& fabs(feeder->raw_data.rpm / feeder->angle_data.gearbox_ratio)
						< ANGLE_FEEDER_SPD_MARGIN))
				|| (curr_time - last_fire) > ANGLE_FEEDER_TIMEOUT) {
			fired = 0;
			feeder->angle_pid.integral = 0;
			feeder->rpm_pid.integral = 0;
			feeder_state = FEEDER_STANDBY;
			last_fire = curr_time;
			break;
		}

		//don't need to check for flywheel, it'll just mess it up
//			if (abs(avg_rpm - friction_wheel_speed) > LAUNCHER_MARGIN) {
//				if (rpm_diff > LAUNCHER_DIFF_MARGIN) {
//					feeder_state = FEEDER_SPINUP;
//					break;
//				}
//			}
		//else stay firing
		break;

	case FEEDER_JAM:
		//check if either after unjam time
		if ((HAL_GetTick() - jam_start_time) > FEEDER_UNJAM_TIME) {
			feeder_state = FEEDER_STANDBY;
		}

		if ((feeder->raw_data.torque * FEEDER_INVERT)
				< -(FEEDER_JAM_TORQUE * FEEDER_INVERT)) {
			feeder_state = FEEDER_STANDBY;
		}
		break;

	case FEEDER_OVERHEAT:
		if (check_overheat() >= OVERHEAT_EXCESS) {
			feeder->angle_pid.integral = 0;
			feeder->rpm_pid.integral = 0;
			feeder_state = FEEDER_STANDBY;
		}

		break;

	default:
		feeder->angle_pid.integral = 0;
		feeder->rpm_pid.integral = 0;
		feeder_state = FEEDER_STANDBY;
		break;
	}


	ang_diff = target_ang - feeder->angle_data.adj_ang;
	if (ang_diff > PI) {
		ang_diff -= 2 * PI;
	} else if (ang_diff < -PI) {
		ang_diff += 2 * PI;
	}

	switch (feeder_state) {
	case FEEDER_STANDBY:
	case FEEDER_SPINUP:
	case FEEDER_OVERHEAT:

				speed_pid(0, feeder->raw_data.rpm, &feeder->rpm_pid);
				feeder->raw_data.rpm = 0;
				feeder->output = feeder->rpm_pid.output;
//		speed_pid(ang_diff, 0, &feeder->angle_pid);
//		speed_pid(feeder->angle_pid.output * feeder->angle_data.gearbox_ratio,
//				feeder->raw_data.rpm, &feeder->rpm_pid);
//		feeder->output = feeder->rpm_pid.output;
//		feeder->output = 0;
		break;

	case FEEDER_STEP:
		speed_pid(ang_diff, 0, &feeder->angle_pid);
		speed_pid(feeder->angle_pid.output * feeder->angle_data.gearbox_ratio * 2,
				feeder->raw_data.rpm, &feeder->rpm_pid);
		feeder->output = feeder->rpm_pid.output;
		break;

	case FEEDER_JAM:
		speed_pid(FEEDER_UNJAM_SPD * feeder->angle_data.gearbox_ratio,
				feeder->raw_data.rpm, &feeder->rpm_pid);
		feeder->output = feeder->rpm_pid.output;
		break;

	default:
		feeder->output = 0;
	}
}
#endif

void guidance_flywheel(motor_data_t *l_flywheel, motor_data_t *r_flywheel, motor_data_t *b_flywheel) {
	int16_t friction_wheel_speed = PROJECTILE_SPEED * PROJECTILE_SPEED_RATIO;
	static uint32_t clear_time = 0;

	/**
	 * Finite state machine for flywheel
	 */
	switch (flywheel_state) {
	case WHEEL_STANDBY:
		if (launcher_ctrl_data.override == 1
				|| launcher_ctrl_data.firing != 0) {
			flywheel_state = WHEEL_FIRING;
		}
		break;

	case WHEEL_FIRING:
		if (launcher_ctrl_data.firing == 0
				&& launcher_ctrl_data.override == 0) {
			flywheel_state = WHEEL_CLEARING;
			clear_time = HAL_GetTick();
		}
		break;

	case WHEEL_CLEARING:
		if (launcher_ctrl_data.firing != 0 ) {
			flywheel_state = WHEEL_FIRING;
		} else if (HAL_GetTick() - clear_time > CLEAR_DELAY) {
			flywheel_state = WHEEL_STANDBY;
		}
		break;

	default:
		flywheel_state = WHEEL_STANDBY;
	}

	switch (flywheel_state) {
	case WHEEL_STANDBY:
		if (FRICTION_SB_SPIN_ON == 2 || (FRICTION_SB_SPIN_ON == 1 && ref_game_state.game_progress == 4)){
			speed_pid(friction_wheel_speed * FRICTION_SB_SPIN * FRICTION_INVERT,
					l_flywheel->raw_data.rpm, &l_flywheel->rpm_pid);
			speed_pid(-friction_wheel_speed * FRICTION_SB_SPIN * FRICTION_INVERT,
					r_flywheel->raw_data.rpm, &r_flywheel->rpm_pid);
			speed_pid(-friction_wheel_speed * FRICTION_SB_SPIN * FRICTION_INVERT,
					b_flywheel->raw_data.rpm, &b_flywheel->rpm_pid);
			l_flywheel->output = l_flywheel->rpm_pid.output + FRICTION_OFFSET * FRICTION_INVERT;
			r_flywheel->output = r_flywheel->rpm_pid.output - FRICTION_OFFSET * FRICTION_INVERT;
			b_flywheel->output = b_flywheel->rpm_pid.output - FRICTION_OFFSET * FRICTION_INVERT;
		} else {
			l_flywheel->output = 0;
			r_flywheel->output = 0;
			b_flywheel->output = 0;

		}
		break;

	case WHEEL_CLEARING:
	case WHEEL_FIRING:
		speed_pid(friction_wheel_speed * FRICTION_INVERT,
				l_flywheel->raw_data.rpm, &l_flywheel->rpm_pid);
		speed_pid(-friction_wheel_speed * FRICTION_INVERT,
				r_flywheel->raw_data.rpm, &r_flywheel->rpm_pid);
		speed_pid(-friction_wheel_speed * FRICTION_INVERT,
				b_flywheel->raw_data.rpm, &b_flywheel->rpm_pid);
		l_flywheel->output = l_flywheel->rpm_pid.output;
		r_flywheel->output = r_flywheel->rpm_pid.output;
		b_flywheel->output = b_flywheel->rpm_pid.output;
		break;

	default:
		l_flywheel->output = 0;
		r_flywheel->output = 0;
		b_flywheel->output = 0;
		break;
	}

}

void guidance_feeder(motor_data_t *l_flywheel, motor_data_t *r_flywheel, motor_data_t *b_flywheel,
		motor_data_t *g_flywheel, motor_data_t *feeder) {

	static uint32_t jam_start_time = 0;

	int16_t feeder_speed = FEEDER_SPEED * FEEDER_INVERT
			/ FEEDER_SPEED_RATIO;
	int16_t friction_wheel_speed = PROJECTILE_SPEED * PROJECTILE_SPEED_RATIO;

	int16_t firing_flywheel[3] = {abs(l_flywheel->raw_data.rpm), abs(r_flywheel->raw_data.rpm), abs(b_flywheel->raw_data.rpm)};

	int16_t max_rpm = firing_flywheel[0];
	int16_t min_rpm = firing_flywheel[0];
	int16_t sum_rpm = firing_flywheel[0];

	for (int i = 1; i < 3; i++) {
		max_rpm = (max_rpm < firing_flywheel[i]) ? firing_flywheel[i] : max_rpm;
		min_rpm = (min_rpm > firing_flywheel[i]) ? firing_flywheel[i] : min_rpm;
		sum_rpm += firing_flywheel[i];
	}

	int16_t rpm_diff = max_rpm - min_rpm;
	int16_t avg_rpm = sum_rpm / 3;

	/**
	 * Finite state machine for feeder & guidance flywheel
	 */
	switch (feeder_state) {
	// Spin the feeder if microswitch is not triggered
	case FEEDER_STANDBY:
		if (launcher_ctrl_data.firing) {
			feeder_state = FEEDER_SPINUP;
			break;
		}

		if (launcher_ctrl_data.firing != 0 && projectile_loaded) {
			feeder_state = FEEDER_LOADED;
			break;
		}
		break;
	// Keep spinning the feeder while microswitch is not triggered
	case FEEDER_SPINUP:
		if (!launcher_ctrl_data.firing) {
			feeder_state = FEEDER_STANDBY;
			break;
		}
		if ((feeder->raw_data.torque)
				> (FEEDER_JAM_TORQUE * FEEDER_INVERT) && (abs(feeder->raw_data.rpm) < FEEDER_JAM_RPM)) {
			jam_start_time = HAL_GetTick();
			feeder->rpm_pid.integral = 0;
			feeder_state = FEEDER_JAM;
			break;
		}
		break;
	case FEEDER_LOADED:
		// Only allow active guidance flywheel to fire if no overheat and firing
		if (check_overheat() == 0) {
			feeder_state = FEEDER_OVERHEAT;
			break;
		}
		if (launcher_ctrl_data.firing != 0) {
			if (abs(avg_rpm - friction_wheel_speed) < LAUNCHER_MARGIN && rpm_diff < LAUNCHER_DIFF_MARGIN)
			feeder_state = FEEDER_FIRING;
			break;
		} else {
			feeder_state = FEEDER_STANDBY;
			break;
		}
		break;
	case FEEDER_FIRING:
		if (!projectile_loaded) {
			feeder_state =  FEEDER_FIRING_2; //FEEDER_SPINUP
			break;
		}
		if (abs(avg_rpm - friction_wheel_speed) > LAUNCHER_MARGIN) {
			if (rpm_diff > LAUNCHER_DIFF_MARGIN) {
				feeder_state = FEEDER_LOADED;
				break;
			}
		}
		break;
	case FEEDER_FIRING_2:
		if (projectile_loaded) {
			feeder_state = FEEDER_FIRING_3;
			break;
		}
		if ((feeder->raw_data.torque)
				> (FEEDER_JAM_TORQUE * FEEDER_INVERT) && (abs(feeder->raw_data.rpm) < FEEDER_JAM_RPM)) {
			jam_start_time = HAL_GetTick();
			feeder->rpm_pid.integral = 0;
			feeder_state = FEEDER_JAM;
			break;
		}
		break;
	case FEEDER_FIRING_3:
//		if (projectile_loaded) {
//			feeder_state = FEEDER_LOADED;
//			break;
//		} else {
			feeder_state = FEEDER_STANDBY;
//		}
		break;
	case FEEDER_JAM:
		//check if either after unjam time
		if ((HAL_GetTick() - jam_start_time) > FEEDER_UNJAM_TIME) {
			feeder_state = FEEDER_SPINUP;
		}

		if ((feeder->raw_data.torque * FEEDER_INVERT)
				< -(FEEDER_JAM_TORQUE * FEEDER_INVERT)) {
			feeder_state = FEEDER_SPINUP;
		}
		break;
	case FEEDER_OVERHEAT:
		if (check_overheat() > OVERHEAT_EXCESS) {
			feeder_state = FEEDER_LOADED;
		}
		break;

	default:
		feeder_state = FEEDER_STANDBY;
	}

	// The feeder only turns during spinup and jam
	// Actual firing is left to the active flywheel
	switch (feeder_state) {
	case FEEDER_STANDBY:
	case FEEDER_OVERHEAT:
	case FEEDER_LOADED:
		speed_pid(0, feeder->raw_data.rpm, &feeder->rpm_pid);
		feeder->output = feeder->rpm_pid.output;
		break;

	case FEEDER_SPINUP:
		speed_pid(feeder_speed * feeder->angle_data.gearbox_ratio,
				feeder->raw_data.rpm, &feeder->rpm_pid);
		feeder->output = feeder->rpm_pid.output;
		break;

	case FEEDER_FIRING:
		// spins feeder forward until projectile not loaded
		// then move on to FEEDER_FIRING_2
		speed_pid(feeder_speed * feeder->angle_data.gearbox_ratio,
				feeder->raw_data.rpm, &feeder->rpm_pid);
		feeder->output = feeder->rpm_pid.output;
		break;

	case FEEDER_FIRING_2:
		// spins feeder forward until 2nd projectile loaded
		// then move on to FEEDER_FIRING_2

		speed_pid(feeder_speed * feeder->angle_data.gearbox_ratio,
				feeder->raw_data.rpm, &feeder->rpm_pid);
		feeder->output = feeder->rpm_pid.output;
		break;

	case FEEDER_FIRING_3:
		// actually fires the 1st projectile
		speed_pid(0, feeder->raw_data.rpm, &feeder->rpm_pid); // stops feeder
		feeder->output = feeder->rpm_pid.output;
		break;


	case FEEDER_JAM:
		speed_pid(FEEDER_UNJAM_SPD * feeder->angle_data.gearbox_ratio * FEEDER_INVERT,
				feeder->raw_data.rpm, &feeder->rpm_pid);
		feeder->output = feeder->rpm_pid.output;
		break;

	default:
		feeder->output = 0;
	}
}
