/*
 * bsp_led.c
 *
 *  Created on: Jan 19, 2020
 *      Author: Kai Yang
 */

#include "bsp_led.h"
#include "tim.h"


/* Per the Dev Board C manual, IO high == on, but TIM5 CH1-3 are PWM1 with
 * polarity LOW (tim.c), so a larger CCR means a darker LED: write
 * LED_CCR_ON / LED_CCR_OFF, never 0 / 255 (bsp_led.h). Measured on the bench
 * 29 Oct with the CPU halted: CCR1 = blue, CCR2 = green, CCR3 = red. */
void led_green_off(void){
	LED_GREEN_CCR = LED_CCR_OFF;
}

void led_green_on(void){
	LED_GREEN_CCR = LED_CCR_ON;

}

void led_green_toggle(void){
	if (LED_GREEN_CCR == LED_CCR_ON)
	{
		LED_GREEN_CCR = LED_CCR_OFF;
	}
	else
	{
		LED_GREEN_CCR = LED_CCR_ON;
	}
}

void led_red_off(void){
	LED_RED_CCR = LED_CCR_OFF;
}

void led_red_on(void){
	LED_RED_CCR = LED_CCR_ON;
}

void led_red_toggle(void){
	if (LED_RED_CCR == LED_CCR_ON)
	{
		LED_RED_CCR = LED_CCR_OFF;
	}
	else
	{
		LED_RED_CCR = LED_CCR_ON;
	}
}

void led_off(void){
	LED_RED_CCR = LED_CCR_OFF;
	LED_GREEN_CCR = LED_CCR_OFF;
	LED_BLUE_CCR = LED_CCR_OFF;
}

void led_on(void){
	HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_3);
	LED_RED_CCR = LED_CCR_ON;
	LED_GREEN_CCR = LED_CCR_ON;
	LED_BLUE_CCR = LED_CCR_ON;
}
void led_toggle(void){
}

/* Sets all three colours at once (1 = on). */
static void led_rgb(uint8_t red, uint8_t green, uint8_t blue)
{
	LED_RED_CCR = red ? LED_CCR_ON : LED_CCR_OFF;
	LED_GREEN_CCR = green ? LED_CCR_ON : LED_CCR_OFF;
	LED_BLUE_CCR = blue ? LED_CCR_ON : LED_CCR_OFF;
}

void status_led(uint16_t led_no, uint8_t led_state)
{
	assert_param(IS_GPIO_ALL_PERIPH(GPIOG));
	if (led_state != on_led)
	{
		/* off_led (and any other state) simply turns the LED dark */
		led_rgb(0, 0, 0);
		return;
	}
	{
		switch(led_no)
		{
		case 1:
			led_rgb(0, 1, 0);	// green
			break;
		case 2:
			led_rgb(1, 0, 0);	// red
			break;
		case 3:
			led_rgb(0, 0, 1);	// blue
			break;
		case 4:
			led_rgb(0, 1, 1);	// green + blue (cyan)
			break;
		case 5:
		case 6:
		case 7:
		case 8:
		case 9:
			led_rgb(0, 0, 0);	// dark
			break;

		default:
			break;
		}
	}

}
