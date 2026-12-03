/**
 * bsp_usart.c
 * Board Support Package - USART Communication
 *
 * Handles UART/DMA initialization and interrupt callbacks for:
 * - Remote controller receiver (SBUS protocol)
 * - DJI RoboMaster referee system communication
 *
 * Created on: Mar 2 2020
 *     Author: wx
 */
/* Private includes ----------------------------------------------------------*/
#include <stdbool.h>
#include "board_lib.h"
#include "master_task.h"
#include "ring_span.h"

/* External variables --------------------------------------------------------*/
uint8_t ref_dma_buf[REF_DMA_BUF_SIZE];

/* Exported variables -------------------------------------------------------*/
extern uint8_t remote_raw_data[REMOTE_DATA_SIZE];
extern queue_t *ref_UART_queue;
extern queue_t referee_uart_q; /* Queue for raw UART data from referee system */

/* Private user code ---------------------------------------------------------*/

/**
 * @brief  UART receive complete callback (legacy, non-IDLE mode)
 * @note   This function is called by the HAL library when a UART receive
 *         operation (via DMA or interrupt) has completed.
 *         Currently used only for remote controller UART.
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart == &REMOTE_UART) {
    	dbus_remote_ISR(huart->hdmarx);  // REMOTE UART ISR handler
    }
}

/* Referee RX consumer position in ref_dma_buf (0..REF_DMA_BUF_SIZE-1). Set to 0
 * before every DMA (re)start in ref_usart_start() / ref_usart_full_reset(). */
static uint16_t ref_rx_last = 0;
/* Bytes queued since the referee task was last notified. */
static uint16_t ref_rx_unnotified = 0;
/* Notify anyway once this many bytes wait, so a burst with no IDLE gap can't
 * fill the 256-byte queue (TQUEUE_SIZE). */
#define REF_RX_NOTIFY_BYTES	128
/* Bytes queued from the referee UART since boot (Live Expressions aid). */
volatile uint32_t g_ref_rx_bytes = 0;

/**
 * @brief  UART receive event callback with IDLE line detection
 * @note   Called on the USART6 IDLE event and on the DMA half-transfer (HT)
 *         and transfer-complete (TC) events. USART6 RX is circular DMA, so
 *         the DMA never stops:
 *         queue only the bytes written since the last call, read from the
 *         DMA counter (see ring_span.h)
 * @param  huart: UART handle
 * @param  size: DMA buffer position (unused, see below)
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size) {
	if (huart == &REFEREE_UART) {
		// size is REF_DMA_BUF_SIZE for a TC and for the IDLE right after it
		// (REF_DMA_BUF_SIZE / 2 for an HT and the IDLE after that), so it
		// can't tell new data from none
		(void) size;

		// No lock on ref_rx_last: this runs from USART6_IRQn (IDLE) and
		// DMA2_Stream1_IRQn (HT, TC), both preemption priority 5 in darkstd.ioc, so
		// neither interrupts the other. If either priority changes, put the
		// read-modify-write of ref_rx_last in a critical section.
		uint16_t pos = (uint16_t) (REF_DMA_BUF_SIZE - __HAL_DMA_GET_COUNTER(&HDMA_REFEREE_RX));
		if (pos >= REF_DMA_BUF_SIZE) {
			pos = 0;
		}
		ring_span_t s = ring_span_new(ref_rx_last, pos, REF_DMA_BUF_SIZE);

		for (uint16_t i = 0; i < s.len1; i++) {
			queue_append_byte(ref_UART_queue, ref_dma_buf[s.start + i]);
		}
		for (uint16_t i = 0; i < s.len2; i++) {
			queue_append_byte(ref_UART_queue, ref_dma_buf[i]);
		}
		ref_rx_last = s.new_last;
		g_ref_rx_bytes += s.len1 + s.len2;
		ref_rx_unnotified += s.len1 + s.len2;

		// Notify referee processing task at the end of a burst (IDLE), when its
		// frames are complete. HT and TC usually land mid-frame, so they only
		// queue the bytes, which saves wakes (a mid-frame wake is harmless:
		// resets are decided by time in utils/ref_link.c).
		if (ref_rx_unnotified > 0
				&& (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_IDLE
						|| ref_rx_unnotified >= REF_RX_NOTIFY_BYTES)) {
			ref_rx_unnotified = 0;
			BaseType_t xHigherPriorityTaskWoken = pdFALSE;
			vTaskNotifyGiveFromISR(referee_processing_task_handle,
					&xHigherPriorityTaskWoken);
			portYIELD_FROM_ISR(xHigherPriorityTaskWoken); /* Force context switch if needed */
		}

		// No re-arm: circular DMA keeps running, and HAL_UARTEx_ReceiveToIdle_DMA()
		// only ever returned HAL_BUSY here (RxState stays busy in circular mode)
	}
}

/**
 * @brief  Initialize and start remote controller UART with circular DMA
 * @note   Configures DMA to continuously receive SBUS data frames
 *         Remote controller operates at 100Hz with 25-byte frames
 * @retval HAL status: HAL_OK on success, HAL_BUSY if UART not ready,
 *                     HAL_ERROR if DMA start fails
 */
HAL_StatusTypeDef remote_uart_start(void)
{
    /* Clear remote data buffer for initial state */
	memset(remote_raw_data, 0, REMOTE_DATA_SIZE);
    UART_HandleTypeDef *huart = &REMOTE_UART;

    /* Verify UART peripheral is ready for operation */
    if (huart->RxState != HAL_UART_STATE_READY)
        return HAL_BUSY;

    /* Start circular DMA reception */
    if (HAL_UART_Receive_DMA(huart, remote_raw_data, REMOTE_DATA_SIZE) != HAL_OK)
        return HAL_ERROR;

    return HAL_OK;
}

/**
 * @brief  Initialize and start referee system UART with IDLE line DMA
 * @note   Starts the circular RX DMA with IDLE detection for variable-length
 *         frames. It keeps running; the RxEventCallback reads the new bytes
 * @param  huart: UART handle for referee communication
 * @param  size: Maximum reception size
 * @param  uart_queue: Queue for storing raw bytes for protocol decoder
 * @retval HAL status: HAL_OK on success, HAL_ERROR if DMA start fails
 */
HAL_StatusTypeDef ref_usart_start(UART_HandleTypeDef *huart, queue_t *uart_queue) {
    /* Store queue reference for ISR callback and initialize */
    ref_UART_queue = uart_queue;
    queue_init(ref_UART_queue);

    /* Clear DMA buffer */
    memset(ref_dma_buf, 0, REF_DMA_BUF_SIZE);

    if (huart->RxState != HAL_UART_STATE_READY) {
        HAL_UART_AbortReceive(huart);
    }

    /* Start DMA reception with IDLE line detection; the DMA starts at index 0 */
    ref_rx_last = 0;
    ref_rx_unnotified = 0;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&REFEREE_UART, ref_dma_buf, REF_DMA_BUF_SIZE) != HAL_OK) {
        return HAL_ERROR;
    }

    // Half-transfer interrupt stays on: with TC alone, a burst of 64+ bytes and
    // no IDLE gap gives two callbacks one lap apart that see no new data, and
    // 64 bytes are lost (tests/test_ring_span.c). HT halves the gap.

    return HAL_OK;
}

/**
 * @brief  Full reset of referee UART for recovery from sync loss
 * @note   Aborts DMA, clears buffers, re-inits queue, re-arms DMA
 * @param  uart_queue: Queue to clear and re-init
 * @retval HAL status
 */
HAL_StatusTypeDef ref_usart_full_reset(queue_t *uart_queue) {
    /* Abort any ongoing receive - blocks until complete */
    HAL_UART_AbortReceive(&REFEREE_UART);
    /* Clear DMA buffer */
    memset(ref_dma_buf, 0, REF_DMA_BUF_SIZE);
    /* Re-init queue */
    if (uart_queue != NULL) {
        queue_init(uart_queue);
    }
    /* Re-arm DMA; it restarts at index 0 */
    ref_rx_last = 0;
    ref_rx_unnotified = 0;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&REFEREE_UART, ref_dma_buf, REF_DMA_BUF_SIZE) != HAL_OK) {
        return HAL_ERROR;
    }
    // Half-transfer interrupt stays on, see ref_usart_start()
    return HAL_OK;
}

/**
 * @brief  UART Abort Complete Callback
 * @note   Called when HAL_UART_AbortReceive completes
 *         Handles error recovery and reinitialization of UART peripherals
 * @param  huart: UART handle that triggered the callback
 */
void HAL_UART_AbortCpltCallback(UART_HandleTypeDef *huart) {
	if (huart == &REMOTE_UART) {
		HAL_UART_DMAStop(&REMOTE_UART);
		remote_uart_start();
	} else if (huart == &REFEREE_UART) {
		__HAL_DMA_DISABLE(&HDMA_REFEREE_RX);
		ref_usart_start(&REFEREE_UART, &referee_uart_q);
	}
}

