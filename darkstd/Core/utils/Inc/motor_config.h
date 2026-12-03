/*
 * motor_config.h
 *
 *  Created on: 21 Dec 2021
 *      Author: wx
 */


#ifndef UTILS_INC_MOTOR_CONFIG_H_
#define UTILS_INC_MOTOR_CONFIG_H_

#define GM6020_MAX_OUTPUT 	20000
#define GM6020_MAX_RPM		400

#define M2006_MAX_RPM		15000
#define M2006_MAX_OUTPUT 	16384
#define M2006_GEARBOX_RATIO	36

/* todo 8 (done): chassis wheels are DM-S3519 on DM3520 drivers (V6641
 * firmware), see CHASSIS_MOTOR_TYPE in the robot config and
 * MOTOR_CONVERSION.md. Flywheels stay M3508. */
#define M3508_MAX_OUTPUT 	16384
#define M3508_MAX_RPM		9000
#define M3508_GEARBOX_RATIO	(3591.0f / 187.0f)

/* DM-S3519-1EC on a DM3520 driver flashed with Damiao's 1-to-4 (DM -> DJI)
 * firmware V6641. Speeds are ROTOR-EQUIVALENT rpm (output rpm * gearbox), the
 * same unit as M3508_MAX_RPM, so the chassis speed scale and gains keep their
 * meaning. Feedback format proven on the bench; the command frame and the
 * limits below are not yet: see MOTOR_CONVERSION.md. */
#define DM3519_GEARBOX_RATIO	(3591.0f / 187.0f)	// S3519 manual, same as M3508; driver param Gr = 19.2032
#define DM3519_MAX_RPM			8353	// 435 rpm no-load output at 24 V * 3591/187; bench-check
/* +/-16384 = +/-20 A full scale (C620 scale): 1 count = 1.22 mA, 819.2 counts
 * per A (B8, from Tanush 16 Nov 2026). The DM-S3519 is rated 9.2 A, peak
 * 20.5 A. Driver params also show OC_Value 0.8, TMAX 10 (MIT-mode fields, may
 * not apply). */
#define DM3519_MAX_OUTPUT		16384
/* 1-to-4 only: if the speed field really is output rpm * 100 in an int16, it
 * wraps above 327.7 output rpm (6292 rotor-equivalent) and a fast wheel reads
 * back with the wrong sign. Wheel targets are capped below that. This also
 * limits fast spinspin until PR 2 removes it after the bench wrap check. */
#define DM3519_FB_RPM_SAFE_MAX	6200

/* DM3519_PROTOCOL values (set in the robot config) */
#define DM3519_PROTO_3508_CLONE	1	// command 0x200, feedback 0x201-0x204, rotor rpm (V6641 on our drivers)
#define DM3519_PROTO_1TO4		2	// command 0x3FE, feedback 0x301-0x304, output rpm * 100 (vendor note)

#define LK_MG5010E_MAX_RPM 		3200
#define DM_4340_MAX_SPEED_RADS 	5.44f

#define DM8009_MAX_RPM		168
#define DM8009_MAX_TORQUE	40
#define DM4310_MAX_RPM		200
#define DM4310_MAX_TORQUE	7

#define DM_TO_DJI_MAX_OUTPUT	16384
#define DM_TO_DJI_MAX_RPM		120

#define	TYPE_GM6020 				1
#define	TYPE_M2006 					2
#define	TYPE_M3508 					3
#define	TYPE_M3508_NGEARBOX 		4	// M3508 without gearbox
#define	TYPE_M3508_STEPS 			5
#define	TYPE_M2006_STEPS 			6
#define	TYPE_M2006_ANGLE 			7	// M2006 but the motor angle data is recentered and converted to radians
#define	TYPE_M3508_ANGLE 			8	// M3508 but the motor angle data is recentered and converted to radians
#define	TYPE_GM6020_720				9	// GM6020 that keep tracks of 2 rounds of rotation (need change firmware to do so)
#define	TYPE_LK_MG5010E_SPD			10
#define	TYPE_LK_MG5010E_ANG			11
#define	TYPE_LK_MG5010E_MULTI_ANG	12
#define TYPE_DM8009_MIT         	13	// DM8009 controlled in MIT mode
#define TYPE_DM4310_MIT				14	// DM motors controlled in MIT mode
#define TYPE_DM4310_DJI_MODE		15	// DM motors converted to DJI mode
#define TYPE_LK_4005        		16
#define TYPE_DM3519_DJI_MODE		17	// DM3520 driver, Damiao 1-to-4 firmware V6641 (behaves as a C620/M3508 clone)

/* CAN DJI 3508 motor */
#define CAN_3508_ALL_ID		0x201 // receive CAN data from motors
#define CAN_3508_1_TO_4_ID	0x200 // send CAN data to motors
#define CAN_3508_5_TO_8_ID	0x1FF

/* CAN DJI 6020 motor */
#define CAN_6020_ALL_ID		0x205
#define CAN_6020_1_TO_4_ID	0x1FF
#define CAN_6020_5_TO_8_ID	0x2FF

/* CAN DJI 2006 motor */
#define CAN_2006_ALL_ID 	0x201
#define CAN_2006_1_TO_4_ID 	0x200
#define CAN_2006_5_TO_8_ID	0x1FF

/* CAN Damiao motor in DJI 1-to-4 formate */
#define CAN_DM_ALL_ID 		0x301
#define CAN_DM_1_TO_4_ID 	0x3FE
#define CAN_DM_5_TO_8_ID	0x4FE

void set_motor_config(motor_data_t *motor);
void CAN_set_motor_output(CAN_TxHeaderTypeDef *CAN_tx_message, uint8_t *data, uint8_t motor_id, uint8_t motor_type, int16_t output);

#endif /* UTILS_INC_MOTOR_CONFIG_H_ */
