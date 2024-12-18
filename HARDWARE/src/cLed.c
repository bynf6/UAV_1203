/**
 * @file cLed.c
 * @author cwhforever (cwhyuhang@163.com)
 * @brief LED驱动初始化
 * @version 0.1
 * @date 2024-11-29
 *
 * @copyright Copyright (c) 2024
 *
 */
#include "cLed.h"

/**
 * @brief LED IO口初始化
 *
 */
void vLED_Init(void)
{
	GPIO_InitTypeDef GPIO_LED_Init;
	RCC_APB2PeriphClockCmd(G_TIM_CH1_LED_GPIO_CLK | RCC_APB2Periph_AFIO, ENABLE);
	RCC_APB2PeriphClockCmd(G_TIM_CH2_LED_GPIO_CLK, ENABLE);
	RCC_APB2PeriphClockCmd(G_TIM_CH3_LED_GPIO_CLK, ENABLE);
	RCC_APB2PeriphClockCmd(G_TIM_CH4_LED_GPIO_CLK, ENABLE);
	GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
	// 配置GPIO端口
	//  PWM通道1LED GPIO 初始化
	GPIO_LED_Init.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_LED_Init.GPIO_Pin = G_TIM_CH1_LED_PIN;
	GPIO_LED_Init.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(G_TIM_CH1_LED_PORT, &GPIO_LED_Init);

	// PWM通道2LED GPIO 初始化
	GPIO_LED_Init.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_LED_Init.GPIO_Pin = G_TIM_CH2_LED_PIN;
	GPIO_LED_Init.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(G_TIM_CH2_LED_PORT, &GPIO_LED_Init);

	// PWM通道3LED GPIO 初始化
	GPIO_LED_Init.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_LED_Init.GPIO_Pin = G_TIM_CH3_LED_PIN;
	GPIO_LED_Init.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(G_TIM_CH3_LED_PORT, &GPIO_LED_Init);

	// PWM通道4LED GPIO 初始化
	GPIO_LED_Init.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_LED_Init.GPIO_Pin = G_TIM_CH4_LED_PIN;
	GPIO_LED_Init.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(G_TIM_CH4_LED_PORT, &GPIO_LED_Init);

	// 熄灭指示灯
	LED_OFF();
}

/**************************************************************************
 * LED全亮
 **************************************************************************/
void LED_ON(void)
{
	LED1_ON();
	LED2_ON();
	LED3_ON();
	LED4_ON();
}

/**************************************************************************
 * LED流水灯1
 **************************************************************************/
void LED_LOOP1(void)
{
	LED1_ON();
	LED2_ON();
	LED3_OFF();
	LED4_OFF();
	vTaskDelay(200);
	LED_TOGGLE();
	vTaskDelay(200);
	LED_TOGGLE();
	vTaskDelay(200);
	LED_TOGGLE();
	vTaskDelay(200);
}

/**************************************************************************
 * LED流水灯2
 **************************************************************************/
void LED_LOOP2(void)
{
	LED_OFF();
	vTaskDelay(200);
	LED_TOGGLE();
	vTaskDelay(200);
	LED_TOGGLE();
	vTaskDelay(200);
	LED_TOGGLE();
	vTaskDelay(200);
}

/**************************************************************************
 * LED自锁流水灯3
 **************************************************************************/
void LED_LOOP3(void)
{
	LED1_ON();
	vTaskDelay(100);
	LED1_OFF();
	LED2_ON();
	vTaskDelay(100);
	LED2_OFF();
	LED3_ON();
	vTaskDelay(100);
	LED3_OFF();
	LED4_ON();
	vTaskDelay(100);
	LED4_OFF();
}

/**************************************************************************
 * LED全灭
 **************************************************************************/
void LED_OFF(void)
{
	LED1_OFF();
	LED2_OFF();
	LED3_OFF();
	LED4_OFF();
}

/**************************************************************************
 * LED灯反转
 **************************************************************************/
void LED_TOGGLE(void)
{
	LED1_Toggle();
	LED2_Toggle();
	LED3_Toggle();
	LED4_Toggle();
}
