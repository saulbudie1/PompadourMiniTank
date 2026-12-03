/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "can.h"
#include "stdint.h"
#include "master_task.h"
#include "bsp_led.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
//FreeRTOS definitions
#define ISR_SEMAPHORE_COUNT 1
#define QUEUE_SIZE 1

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
TaskHandle_t master_task_handle;

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void configureTimerForRunTimeStats(void);
unsigned long getRunTimeCounterValue(void);
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);

/* USER CODE BEGIN 1 */
/* Functions needed when configGENERATE_RUN_TIME_STATS is on */
__weak void configureTimerForRunTimeStats(void)
{

}

__weak unsigned long getRunTimeCounterValue(void)
{
return 0;
}
/* USER CODE END 1 */

/* USER CODE BEGIN 4 */
/* Name of the task whose stack overflowed, for the debugger. */
volatile char g_stack_overflow_task[configMAX_TASK_NAME_LEN];

/* Every motor command ID CAN_set_motor_output() can pick (motor_config.h):
 * DJI 0x200 / 0x1FF / 0x2FF, DM 0x3FE / 0x4FE. No feedback IDs. */
static const uint32_t overflow_cmd_ids[] = { 0x200, 0x1FF, 0x2FF, 0x3FE, 0x4FE };

/* All-zero frame on id. Waits up to max_cycles for a free mailbox (bus off
 * or no ACK: they never free) and skips the frame if none frees. */
static void overflow_send_zero(CAN_HandleTypeDef *hcan, uint32_t id,
		uint32_t max_cycles)
{
	uint8_t zero[8] = { 0 };
	CAN_TxHeaderTypeDef header = { 0 };
	uint32_t mailbox;
	uint32_t start = DWT->CYCCNT;

	while (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0) {
		if ((uint32_t) (DWT->CYCCNT - start) >= max_cycles) {
			return;
		}
	}
	header.StdId = id;
	header.IDE = CAN_ID_STD;
	header.RTR = CAN_RTR_DATA;
	header.DLC = 8;
	header.TransmitGlobalTime = DISABLE;
	HAL_CAN_AddTxMessage(hcan, &header, zero, &mailbox);
}

/* A stack overflow was caught: stop for good. Nothing that task wrote can be
 * trusted, so zeroed motors and a visible fault are better than running on a
 * corrupted stack. configCHECK_FOR_STACK_OVERFLOW is 1, which only checks the
 * stack pointer when a task is switched out, so detection is best-effort: an
 * overflow can do damage before it is caught, or not be caught at all.
 * Interrupts stay off and no FreeRTOS call is made from here on. The HAL tick
 * stops with interrupts off, so timing uses the DWT cycle counter.
 * Power-cycle to recover. Shows: the red LED (LED_RED_CCR, bsp_led.h)
 * blinking at 2 Hz, the other two off, and a steady buzzer tone. */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
	(void) xTask;
	taskDISABLE_INTERRUPTS();

	uint32_t i = 0;
	if (pcTaskName != NULL) {
		for (; i + 1 < configMAX_TASK_NAME_LEN && pcTaskName[i] != '\0'; i++) {
			g_stack_overflow_task[i] = (char) pcTaskName[i];
		}
	}
	g_stack_overflow_task[i] = '\0';

	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	const uint32_t ms = SystemCoreClock / 1000u;	// DWT cycles per ms

	/* Drop frames still queued with the old outputs. */
	HAL_CAN_AbortTxRequest(&hcan1, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
	HAL_CAN_AbortTxRequest(&hcan2, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);

	/* LEDs: blue and green off, red flashing; inverted duty and channel
	 * colours as in bsp_led.h. Buzzer: TIM4 CH3, ARR 999 at 84 MHz, so PSC 41
	 * is about 2 kHz (bsp_buzzer.c). Both timers were started in
	 * system_init(). */
	LED_BLUE_CCR = LED_CCR_OFF;
	LED_GREEN_CCR = LED_CCR_OFF;
	TIM4->PSC = 41;
	TIM4->CCR3 = 500;

	for (uint32_t n = 0;; n++) {
		uint32_t start = DWT->CYCCNT;	// 10 ms period, including the sends
		for (uint32_t k = 0; k < sizeof overflow_cmd_ids / sizeof overflow_cmd_ids[0]; k++) {
			overflow_send_zero(&hcan1, overflow_cmd_ids[k], ms);
			overflow_send_zero(&hcan2, overflow_cmd_ids[k], ms);
		}
		LED_RED_CCR = (n / 25u) % 2u ? LED_CCR_OFF : LED_CCR_ON;	// 25 x 10 ms on, 25 off

		while ((uint32_t) (DWT->CYCCNT - start) < 10u * ms) {
		}
	}
}
/* USER CODE END 4 */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
//  telemetry_setup_wrapper();
  xTaskCreate(master_task, "master_task", configMINIMAL_STACK_SIZE,
		  (void*) 1, (UBaseType_t) 12, &master_task_handle);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartDefaultTask */
  // Terminate task immediately
  osThreadId_t currTask = osThreadGetId();
  osThreadTerminate(currTask);
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

