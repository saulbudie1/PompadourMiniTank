/*
 * referee_processing_task.c
 *
 * RTOS task responsible for:
 * - Receiving raw referee system data via UART/DMA
 * - Decoding protocol frames using state machine
 * - Storing decoded data in global structures
 * - Managing UART error recovery
 *
 *  Created on: Jun 18, 2021
 *      Author: wx
 */

/* Private includes ----------------------------------------------------------*/
#include "board_lib.h"
#include "referee_processing_task.h"
#include "motor_control.h"
#include "referee_msgs.h"
#include "robot_config.h"
#include "usb_task.h"
#include "ref_link.h"
#include "power_limit_logic.h"

/* Private variables ---------------------------------------------------------*/
static ref_msg_t g_ref_msg_buffer; /* Static message buffer for protocol decoding */

/* External variables --------------------------------------------------------*/
queue_t referee_uart_q; /* Queue for raw UART data from referee system */

ref_game_state_t ref_game_state;
uint32_t ref_game_state_txno = 0;

ref_game_robot_HP_t ref_robot_hp;
uint32_t ref_robot_hp_txno = 0;

ref_game_robot_data_t ref_robot_data;
uint32_t ref_robot_data_txno = 0;

ref_robot_power_data_t ref_power_data;
uint32_t ref_power_data_txno = 0;

referee_limit_t g_referee_limiters = { .wheel_power_limit = 1, .wheel_buffer_limit = 1 };

ref_game_robot_pos_t ref_robot_pos;
uint32_t ref_robot_pos_txno = 0;

ref_buff_data_t ref_buff_data;
uint32_t ref_buff_data_txno = 0;

ref_robot_dmg_t ref_dmg_data;
uint32_t ref_dmg_data_txno = 0;

ref_shoot_data_t ref_shoot_data;
uint32_t ref_shoot_data_txno = 0;

ref_magazine_data_t ref_mag_data;
uint32_t ref_mag_data_txno = 0;
uint8_t g_ref_tx_seq = 0;

/* Bytes queued from the referee UART since boot (bsp_usart.c). */
extern volatile uint32_t g_ref_rx_bytes;

/* Full UART + parser reset policy (utils/ref_link.c): stuck parser or silent
 * line. Counts the resets done, for Live Expressions. */
static ref_link_t s_ref_link;
volatile uint32_t g_ref_link_resets = 0;

/* Private user code ---------------------------------------------------------*/

/**
 * @brief  Referee System Processing Task
 * @note   Initializes referee UART and enters infinite
 * 		   processing loop. Triggered by task
 * 		   notifications from UART idle line interrupt.
 * @param  argument: Task argument (unused)
 */
void referee_processing_task(void *argument) {
	ref_processing_status_t proc_status;

	status_led(7, on_led);
	status_led(8, off_led);
	ref_robot_data.robot_id = 0;

	memset(&ref_robot_data, 0, sizeof(ref_robot_data));

    /* Initialize referee UART with DMA and IDLE detection */
	ref_usart_start(&REFEREE_UART, &referee_uart_q);

	while (1) {

		ulTaskNotifyTake(pdTRUE, 1000);	/* Wait for task notification from UART RxEventCallback */

		status_led(5, on_led);
		uint8_t frame_ok = 0;

        /* Process all available frames in the queue
         * Keep processing until insufficient data remains */
		while (1) {
            /* Decode next frame from raw UART data */
			proc_status = ref_process_data(&referee_uart_q, &g_ref_msg_buffer);

			if (proc_status == PROCESS_SUCCESS) {
                /* Complete frame received and decoded successfully */
				frame_ok = 1;
				switch (g_ref_msg_buffer.cmd_id) {
				case REF_ROBOT_SHOOT_DATA_CMD_ID:
					memcpy(&ref_shoot_data, &g_ref_msg_buffer.data,
							sizeof(ref_shoot_data_t));
					ref_shoot_data_txno++;
					break;
				case REF_GAME_STATE_CMD_ID:
					memcpy(&ref_game_state, &g_ref_msg_buffer.data,
							sizeof(ref_game_state_t));
					ref_game_state_txno++;
					break;
				case REF_ROBOT_DATA_CMD_ID:
					memcpy(&ref_robot_data, &g_ref_msg_buffer.data,
							sizeof(ref_game_robot_data_t));
					ref_robot_data_txno++;
					break;
				case REF_ROBOT_POS_DATA_CMD_ID:
					memcpy(&ref_robot_pos, &g_ref_msg_buffer.data,
							sizeof(ref_game_robot_pos_t));
					ref_robot_pos_txno++;
					break;
				case REF_ROBOT_BUFF_DATA_CMD_ID:
					memcpy(&ref_buff_data, &g_ref_msg_buffer.data,
							sizeof(ref_buff_data_t));
					ref_buff_data_txno++;
					break;
				case REF_ROBOT_DMG_DATA_CMD_ID:
					memcpy(&ref_dmg_data, &g_ref_msg_buffer.data,
							sizeof(ref_robot_dmg_t));
					ref_dmg_data_txno++;
					break;
				case REF_ROBOT_HP_CMD_ID:
					memcpy(&ref_robot_hp, &g_ref_msg_buffer.data,
							sizeof(ref_game_robot_HP_t));
					ref_robot_hp_txno++;
					break;
				case REF_ROBOT_MAGAZINE_DATA_CMD_ID:
					memcpy(&ref_mag_data, &g_ref_msg_buffer.data,
							sizeof(ref_magazine_data_t));
					ref_mag_data_txno++;
					// add in the memcpys here
					break;
				/* 0x0202 = buffer energy + barrel heat, 10 Hz */
				case REF_ROBOT_POWER_DATA_CMD_ID:
					memcpy(&ref_power_data, &g_ref_msg_buffer.data,
							sizeof(ref_robot_power_data_t));
					ref_power_data_txno++;
					update_power_limiter();
					break;
				default:
					break;
				}

				 /* No complete frame available in queue
				  * Exit processing loop and wait for more data */

			} else if (proc_status == INSUFFICIENT_DATA) {
				/* Normal end of every wake (the queue is drained, often
				 * mid-frame), so it is not counted as a failure */
				break; // Not enough data for a complete frame
			}
		}

		/* Stuck parser or silent line: full UART + parser reset */
		if (ref_link_step(&s_ref_link, HAL_GetTick(), g_ref_rx_bytes, frame_ok)
				== REF_LINK_RESET) {
			ref_parser_reset();
			ref_usart_full_reset(&referee_uart_q);
			g_ref_link_resets++;
		}
	}
}

/* Scales chassis motor current from remaining referee power buffer. Above
 * BUFFER_FULL the chassis runs unrestricted; below it the multiplier falls
 * linearly to BUFFER_MIN so the buffer is not driven to zero. Until the
 * buffer has read non-zero once since boot it is ignored (limit 1): offline
 * the MC02 sends 0 for good (power_limit_logic.h).
 */
void update_power_limiter() {
#ifdef REF_POWER_LIM
	static power_buffer_gate_t gate;	// zeroed: no frame yet (txno 0)
	float buffer_limit = 1;
	if (power_buffer_gate_step(&gate, ref_power_data_txno,
			ref_power_data.buffer_energy)
			&& ref_power_data.buffer_energy < BUFFER_FULL) {
		buffer_limit = ((float) ref_power_data.buffer_energy / BUFFER_FULL)
				* (1 - BUFFER_MIN) + BUFFER_MIN;
	}
	float_minmax(&buffer_limit, 1, BUFFER_MIN);
	g_referee_limiters.wheel_buffer_limit = buffer_limit;
	/* chassis_power is NOT available from 0x0202 as of referee protocol
	 * V1.7.0 - that field is reserved now (see referee_msgs.h). Left at its
	 * initialiser; nothing reads it. buffer_energy is still real. */
	g_referee_limiters.last_update_time = HAL_GetTick();
#else
	g_referee_limiters.wheel_buffer_limit = 1;
#endif
}
