/*
 * bsp_led.h
 *
 *  Created on: Jan 19, 2020
 *      Author: Kai Yang
 */

#ifndef INC_BSP_LED_H_
#define INC_BSP_LED_H_

#include "stm32f4xx_hal.h"

/* The RGB LED is TIM5 CH1-3 (PH10, PH11, PH12), PWM1 with polarity LOW and
 * ARR 255 (tim.c, from darkstd.ioc), so the duty is inverted: CCR 0 is fully
 * on, and a CCR above ARR holds the pin low, fully dark (255 is 1/256 on).
 * Channel colours measured on the bench (29 Oct, CPU halted, CCRs written
 * directly): CCR1 blue, CCR2 green, CCR3 red. Use these for every write,
 * including the stack-overflow hook in freertos.c. */
#define LED_CCR_ON		0u
#define LED_CCR_OFF		256u	// TIM5 ARR (255) + 1; must stay above the tim.c Period
#define LED_BLUE_CCR	(TIM5->CCR1)
#define LED_GREEN_CCR	(TIM5->CCR2)
#define LED_RED_CCR		(TIM5->CCR3)

enum LED_STATE
{
	on_led = 0,
	off_led = 1,
	toggle_led = 2
};

/*
 * Controls green led. ON | OFF | Toggle
 */
void led_green_on(void);
void led_green_off(void);
void led_green_toggle(void);

/*
 * Controls red led. ON | OFF | Toggle
 */
void led_red_on(void);
void led_red_off(void);
void led_red_toggle(void);

/*
 * Controls both led. BOTH ON | BOTH OFF | TOGGLE TOGETHER
 */
void led_off(void);
void led_on(void);
void led_toggle(void);
void status_led(uint16_t led_no, uint8_t led_state);

#endif /* INC_BSP_LED_H_ */
