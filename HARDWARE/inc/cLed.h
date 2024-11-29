#ifndef __CLED_H__
#define __CLED_H__

#include "stm32f10x.h" 
#include "stm32f10x_conf.h"
// FreeRTOS相关头文件
#include "FreeRTOSConfig.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "timers.h"
#include "semphr.h"
// M2指示灯
#define G_TIM_CH2_LED_GPIO_CLK RCC_APB2Periph_GPIOB
#define G_TIM_CH2_LED_PORT GPIOB
#define G_TIM_CH2_LED_PIN GPIO_Pin_1

// M1指示灯
#define G_TIM_CH1_LED_GPIO_CLK RCC_APB2Periph_GPIOB
#define G_TIM_CH1_LED_PORT GPIOB
#define G_TIM_CH1_LED_PIN GPIO_Pin_9

// M3指示灯
#define G_TIM_CH3_LED_GPIO_CLK RCC_APB2Periph_GPIOB
#define G_TIM_CH3_LED_PORT GPIOB
#define G_TIM_CH3_LED_PIN GPIO_Pin_3

// M4指示灯
#define G_TIM_CH4_LED_GPIO_CLK RCC_APB2Periph_GPIOB
#define G_TIM_CH4_LED_PORT GPIOB
#define G_TIM_CH4_LED_PIN GPIO_Pin_8

void vLED_Init(void);
void LED_ON(void);
void LED_OFF(void);
void LED_TOGGLE(void);
void LED_LOOP1(void);
void LED_LOOP2(void);
void LED_LOOP3(void);


// LED灯反转
#define LED1_Toggle() G_TIM_CH1_LED_PORT->ODR ^= G_TIM_CH1_LED_PIN
#define LED2_Toggle() G_TIM_CH2_LED_PORT->ODR ^= G_TIM_CH2_LED_PIN
#define LED3_Toggle() G_TIM_CH3_LED_PORT->ODR ^= G_TIM_CH3_LED_PIN
#define LED4_Toggle() G_TIM_CH4_LED_PORT->ODR ^= G_TIM_CH4_LED_PIN

// 库函数点亮LED
#define LED1_ON() GPIO_ResetBits(G_TIM_CH1_LED_PORT, G_TIM_CH1_LED_PIN);
#define LED2_ON() GPIO_ResetBits(G_TIM_CH2_LED_PORT, G_TIM_CH2_LED_PIN);
#define LED3_ON() GPIO_ResetBits(G_TIM_CH3_LED_PORT, G_TIM_CH3_LED_PIN);
#define LED4_ON() GPIO_ResetBits(G_TIM_CH4_LED_PORT, G_TIM_CH4_LED_PIN);

// 库函数关LED
#define LED1_OFF() GPIO_SetBits(G_TIM_CH1_LED_PORT, G_TIM_CH1_LED_PIN);
#define LED2_OFF() GPIO_SetBits(G_TIM_CH2_LED_PORT, G_TIM_CH2_LED_PIN);
#define LED3_OFF() GPIO_SetBits(G_TIM_CH3_LED_PORT, G_TIM_CH3_LED_PIN);
#define LED4_OFF() GPIO_SetBits(G_TIM_CH4_LED_PORT, G_TIM_CH4_LED_PIN);

#endif /* __CLED_H__ */
