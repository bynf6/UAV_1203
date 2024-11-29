#ifndef __EXTI_H
#define __EXTI_H

#include "stm32f10x.h"
#include "wSysTick_Delay.h"
#include "wSystem.h"
// HC-SR04模块的Echo引脚接GPIOB11
#define HC_SR04_Echo_GPIO_PORT GPIOB
#define HC_SR04_Echo_GPIO_CLK (RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO)
#define HC_SR04_Echo_GPIO_PIN GPIO_Pin_11
#define HC_SR04_Echo_EXTI_PORTSOURCE GPIO_PortSourceGPIOB
#define HC_SR04_Echo_EXTI_PINSOURCE GPIO_PinSource11
#define HC_SR04_Echo_EXTI_LINE EXTI_Line11
#define HC_SR04_Echo_EXTI_IRQ EXTI15_10_IRQn

#define HC_SR04_Echo_IRQHandler EXTI15_10_IRQHandler

// HC-SR04模块的Trig引脚接GPIOB10
#define HC_SR04_Trig_GPIO_PORT GPIOB
#define HC_SR04_Trig_GPIO_CLK (RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO)
#define HC_SR04_Trig_GPIO_PIN GPIO_Pin_10
void HC_SR04_Init(void);

// 获取测距数据
float fRead_SR04_Dis(void);

// 获取信号量
static void svGet_Semaphore(void);
#endif /* __EXTI_H */
