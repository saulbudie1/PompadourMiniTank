/*
 * movement_control_task.h
 *
 *  Created on: 19 Jan 2021
 *      Author: Hans Kurnia
 */

#ifndef TASKS_INC_MOVEMENT_CONTROL_TASK_H_
#define TASKS_INC_MOVEMENT_CONTROL_TASK_H_

/* Includes ------------------------------------------------------------------*/

extern motor_data_t chassis_wheel[4];

void movement_control_task(void *argument);

#endif /* TASKS_INC_MOVEMENT_CONTROL_TASK_H_ */
