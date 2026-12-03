/*
 * can_msg_processor.c
 *
 *  Created on: Jan 19, 2021
 *      Author: Hans Kurnia
 */

/* Private includes ----------------------------------------------------------*/
#include "board_lib.h"
#include "can_msg_processor.h"
#include "movement_control_task.h"
#include "launcher_control_task.h"
#include "gimbal_control_task.h"
#include "motor_config.h"
#include "control_input_task.h"
#include "chassis_motor_logic.h"

/* Private define ------------------------------------------------------------*/
// low-pass-filters: between 0(no filtering) and 1(frozen value)
#define SPEED_LPF 0

#ifdef CAN_UNCLAIMED_SNIFF
/* Frames no motor claimed, for finding which IDs are on a bus (bench step 2 in
 * MOTOR_CONVERSION.md). One slot per bus + ID, first come first served; once
 * all slots are used, new IDs are ignored. Watch in Live Expressions. */
#define CAN_SNIFF_SLOTS 8
typedef struct {
	uint8_t bus;		// 1 = CAN1, 2 = CAN2, 0 = slot unused
	uint32_t std_id;
	uint8_t data[8];	// latest frame
	uint32_t count;
} can_sniff_t;
volatile can_sniff_t g_can_unclaimed[CAN_SNIFF_SLOTS];

static void can_sniff_record(uint32_t std_id, const uint8_t *RxData,
		CAN_HandleTypeDef *hcan);
#endif

/* Private function prototypes -----------------------------------------------*/
uint8_t parse_can_message(uint32_t std_id, const uint8_t  *RxData, CAN_HandleTypeDef *hcan);
void convert_raw_can_data(motor_data_t * can_motor_data, uint16_t motor_id, const uint8_t* rx_buffer);
void angle_offset(raw_data_t *motor_data, angle_data_t *angle_data);
void motor_calc_odometry(raw_data_t *motor_data, angle_data_t *angle_data, uint32_t feedback_times[]);

/**
 * CAN ISR function, triggered upon RX_FIFO0_MSG_PENDING or RxFifo1MsgPendingCallback
 * converts the raw can data to the motor_data struct form as well
 */
void can_ISR(CAN_HandleTypeDef *hcan) {
	CAN_RxHeaderTypeDef RxHeader;
	uint8_t RxData[CAN_BUFFER_SIZE];
	// check which CAN bus received it
	// required because the 2 can buses use seperate FIFOs for receive
	// CAN1: FIFO0; CAN2: FIFO1

	if (hcan->Instance == CAN1) {
		if (can1_get_msg(&RxHeader, RxData) != HAL_OK) {
			return;
		}
	} else if (hcan->Instance == CAN2) {
		if (can2_get_msg(&RxHeader, RxData) != HAL_OK) {
			return;
		}
	} else {
		return;
	}

	// every frame we decode is a standard-ID data frame with 8 bytes; a
	// remote, extended or short frame must never be read as motor data
	if (RxHeader.IDE != CAN_ID_STD || RxHeader.RTR != CAN_RTR_DATA
			|| RxHeader.DLC != 8) {
		return;
	}

#ifdef CAN_UNCLAIMED_SNIFF
	if (!parse_can_message(RxHeader.StdId, RxData, hcan)) {
		can_sniff_record(RxHeader.StdId, RxData, hcan);
	}
#else
	parse_can_message(RxHeader.StdId, RxData, hcan);
#endif
}

#ifdef CAN_UNCLAIMED_SNIFF
static void can_sniff_record(uint32_t std_id, const uint8_t *RxData,
		CAN_HandleTypeDef *hcan) {
	uint8_t bus = (hcan->Instance == CAN1) ? 1 : 2;
	for (size_t i = 0; i < CAN_SNIFF_SLOTS; i++) {
		volatile can_sniff_t *slot = &g_can_unclaimed[i];
		if (slot->bus == 0) {
			slot->bus = bus;
			slot->std_id = std_id;
		} else if (slot->bus != bus || slot->std_id != std_id) {
			continue;
		}
		for (size_t j = 0; j < 8; j++) {
			slot->data[j] = RxData[j];
		}
		slot->count++;
		return;
	}
}
#endif

/* Returns 1 if a motor claimed the frame, 0 if nothing did. */
uint8_t parse_can_message(uint32_t std_id,
                       const uint8_t  *RxData,
                       CAN_HandleTypeDef *hcan) {

	// Checked with one if-statement per bus instead of a single switch: motors
	// on different buses can have the same feedback id (e.g. 0x201 on both
	// CAN1 and CAN2), which one switch cannot tell apart.

	// chassis motors - chassis_wheel[] is indexed by (ESC ID - 1), which is
	// why FR/FL/BL/BR_MOTOR_ID in the config are array indices.
	// CHASSIS_FB_BASE_ID (config) is 0x201 for M3508 and the DM3519 3508-clone
	// format, 0x301 for DM3519 in 1-to-4.
	if (hcan == CHASSIS_MOTOR_CAN
			&& (std_id == CHASSIS_FB_BASE_ID + FR_MOTOR_ID
					|| std_id == CHASSIS_FB_BASE_ID + FL_MOTOR_ID
					|| std_id == CHASSIS_FB_BASE_ID + BL_MOTOR_ID
					|| std_id == CHASSIS_FB_BASE_ID + BR_MOTOR_ID)) {
		convert_raw_can_data(&chassis_wheel[std_id - CHASSIS_FB_BASE_ID], std_id,
				RxData);
		return 1;
	}

	// feeder motor
	if (hcan == FEEDER_MOTOR_CAN) {
#if FEEDER_MOTOR_TYPE == TYPE_LK_4005
		if (std_id == FEEDER_MOTOR_ID) {
			process_lk_motor(RxData, &feeder_motor);
			return 1;
		}
#else
		if (std_id == CAN_3508_ALL_ID + FEEDER_MOTOR_ID - 1) {
			convert_raw_can_data(&feeder_motor, std_id, RxData);
			return 1;
		}
#endif
	}

	// pitch motor
	if (hcan == PITCH_MOTOR_CAN) {
#if PITCH_MOTOR_TYPE == TYPE_DM4310_MIT
		if (std_id == DM_PITCH_MOTOR_ID) {
			dm4310_fbdata(&dm_pitch_motor, &RxData[0]);
			return 1;
		}
#elif PITCH_MOTOR_TYPE == TYPE_DM4310_DJI_MODE
		if (std_id == CAN_DM_ALL_ID + PITCH_MOTOR_ID - 1) {
			convert_raw_can_data(&pitch_motor, std_id, RxData);
			return 1;
		}
#else
		if (std_id == CAN_6020_ALL_ID + PITCH_MOTOR_ID - 1) {
			convert_raw_can_data(&pitch_motor, std_id, RxData);
			return 1;
		}
#endif
	}

	// yaw motor
	if (hcan == YAW_MOTOR_CAN) {
#if YAW_MOTOR_TYPE == TYPE_DM4310_MIT
		if (std_id == DM_YAW_MOTOR_ID) {
			dm4310_fbdata(&dm_yaw_motor, &RxData[0]);
			return 1;
		}
#elif YAW_MOTOR_TYPE == TYPE_DM4310_DJI_MODE
		if (std_id == CAN_DM_ALL_ID + YAW_MOTOR_ID - 1) {
			convert_raw_can_data(&yaw_motor, std_id, RxData);
			return 1;
		}
#else
		if (std_id == CAN_6020_ALL_ID + YAW_MOTOR_ID - 1) {
			convert_raw_can_data(&yaw_motor, std_id, RxData);
			return 1;
		}
#endif
	}

	// launcher motors (flywheels)
	if (hcan == LAUNCHER_MOTOR_CAN
			&& (std_id == CAN_3508_ALL_ID + LFRICTION_MOTOR_ID - 1
					|| std_id == CAN_3508_ALL_ID + RFRICTION_MOTOR_ID - 1
#ifdef ACTIVE_GUIDANCE
					|| std_id == CAN_3508_ALL_ID + BFRICTION_MOTOR_ID - 1
					|| std_id == CAN_3508_ALL_ID + GFRICTION_MOTOR_ID - 1
#endif
			)) {
		convert_raw_can_data(&flywheel_motor[std_id - CAN_3508_ALL_ID], std_id,
				RxData);
		return 1;
	}

	return 0;
}


/*
 * For DJI motors
 * Converts raw CAN data over to the motor_data_t struct
 * 7 bytes of CAN data is sent from the motors:
 * 	High byte for motor angle data
 * 	Low byte for motor angle data
 * 	High byte for RPM
 * 	Low byte for RPM
 * 	High byte for Torque
 * 	Low byte for Torque
 * 	1 byte for temperature
 *
 * This function combines the respective high and low bytes into 1 single 16bit integer, then stores them
 * in the struct for the motor.
 *
 * For GM6020 motors, it recenters the motor angle data and converts it to radians.
 *
 * TYPE_DM3519_DJI_MODE (DM3520 driver, V6641 firmware): the speed field is
 * converted to rotor-equivalent rpm with DM3519_FB_RPM_SCALE; temperature is
 * from D6; D7 is unused (a constant 0x0D on V6641).
 */
void convert_raw_can_data(motor_data_t *can_motor_data, uint16_t motor_id,
		const uint8_t *rx_buffer) {

	motor_data_t *curr_motor = can_motor_data;
	//convert the raw data back into the respective values
	curr_motor->id = motor_id;
	curr_motor->raw_data.angle[1] = curr_motor->raw_data.angle[0];
	curr_motor->raw_data.angle[0] = (rx_buffer[0] << 8) | rx_buffer[1];
	int16_t temp_rpm = (rx_buffer[2] << 8) | rx_buffer[3];
	if (curr_motor->motor_type == TYPE_DM3519_DJI_MODE) {
		temp_rpm = dm3519_rotor_rpm(temp_rpm, DM3519_FB_RPM_SCALE);
	}
	curr_motor->raw_data.rpm = curr_motor->raw_data.rpm * SPEED_LPF
			+ temp_rpm * (1 - SPEED_LPF);
	curr_motor->raw_data.torque = (rx_buffer[4] << 8) | rx_buffer[5];
	curr_motor->raw_data.temp = (rx_buffer[6]);
	curr_motor->last_time[1] = curr_motor->last_time[0];
	curr_motor->last_time[0] = get_microseconds();

	float rds_passed = (float) (curr_motor->raw_data.angle[0]
			- curr_motor->raw_data.angle[1]) / 8192;
	float time_diff = (float) (curr_motor->last_time[0]
			- curr_motor->last_time[1]) / (float) (TIMER_FREQ * 60);
	curr_motor->angle_data.hires_rpm = curr_motor->angle_data.hires_rpm * 0.95
			+ (rds_passed * time_diff * 0.05);
	//process the angle data differently depending on the motor type to get radians in the
	//adj_angle value

	if (curr_motor->motor_type > 0) {
		switch (curr_motor->motor_type) {
		case TYPE_DM4310_DJI_MODE: // added DM motor case statement
		case TYPE_GM6020:
			motor_calc_odometry(&curr_motor->raw_data, &curr_motor->angle_data,
					curr_motor->last_time);
			angle_offset(&curr_motor->raw_data, &curr_motor->angle_data);
			break;
		case TYPE_M2006:
		case TYPE_M3508:
		case TYPE_DM3519_DJI_MODE:	// chassis wheel, no odometry
			break;
		case TYPE_M2006_STEPS:
		case TYPE_M3508_STEPS:
//			motor_calc_odometry(&curr_motor->raw_data, &curr_motor->angle_data,
//					curr_motor->last_time);
			break;
		case TYPE_M2006_ANGLE:
		case TYPE_M3508_ANGLE:
		case TYPE_GM6020_720:
			motor_calc_odometry(&curr_motor->raw_data, &curr_motor->angle_data,
					curr_motor->last_time);
			angle_offset(&curr_motor->raw_data, &curr_motor->angle_data);
			break;
		default:
			break;
		}
	}
}

/**
 * Centers the raw motor angle to between -Pi to +Pi
 */
void angle_offset(raw_data_t *motor_data, angle_data_t *angle_data) {
	int32_t temp_ang = 0;

	//if there's a gearbox, use the ticks after the gearbox.
	//make sure center angle is properly set with respect to the zero-ing angle
	//YOUR ROBOT MUST HAVE A WAY TO ZERO THIS ANGLE AND IMPLEMENT A ZEROING FUNCTION AT STARTUP
	//IF NOT IT WON'T WORK 							-wx
	temp_ang = angle_data->ticks - angle_data->center_ang;
	if (temp_ang > angle_data->max_ticks) {
		temp_ang -= angle_data->tick_range;
	} else if (temp_ang < angle_data->min_ticks) {
		temp_ang += angle_data->tick_range;
	}
//	angle_data->ticks = temp_ang;
	angle_data->adj_ang = (float) temp_ang * angle_data->ang_range
			/ angle_data->tick_range;
}

void motor_calc_odometry(raw_data_t *motor_data, angle_data_t *angle_data,
		uint32_t feedback_times[]) {
	int16_t abs_angle_diff;
	if (angle_data->init == 0) {
		angle_data->ticks = motor_data->angle[0];
		if (angle_data->ticks > angle_data->max_ticks) {
			angle_data->ticks -= angle_data->tick_range;
		}
		if (angle_data->ticks < angle_data->min_ticks) {
			angle_data->ticks += angle_data->tick_range;
		}
		motor_data->angle[1] = motor_data->angle[0];
		angle_data->init = 1;
		return;
	}
	abs_angle_diff = motor_data->angle[0] - motor_data->angle[1];
	//generally the motor won't exceed half a turn between each feedback
	if (abs_angle_diff > angle_data->max_raw_ticks) {
		abs_angle_diff -= angle_data->raw_ticks_range;
	} else if (abs_angle_diff < angle_data->min_raw_ticks) {
		abs_angle_diff += angle_data->raw_ticks_range;
	}

	uint16_t gear_ticks = angle_data->raw_ticks_range
			* angle_data->gearbox_ratio;
	angle_data->ticks += abs_angle_diff;
	while (angle_data->ticks > angle_data->max_ticks) {
		angle_data->ticks -= angle_data->tick_range;
	}
	while (angle_data->ticks < angle_data->min_ticks) {
		angle_data->ticks += angle_data->tick_range;
	}

	angle_data->dist = angle_data->ticks * angle_data->wheel_circ / gear_ticks;
	motor_data->angle[1] = motor_data->angle[0];
}

