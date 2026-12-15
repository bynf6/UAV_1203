#ifndef __WROCKER_H
#define __WROCKER_H

#include "stm32f10x.h"

/*
 * 遥控器输入模块配置
 *
 * 当前功能：
 * 1. ADC1连续采集4路模拟量；
 * 2. DMA1_Channel1循环搬运ADC结果；
 * 3. PB3~PB8读取6个实体按键；
 * 4. 按键防抖逻辑在 wRocker.c 中实现。
 *
 * 注意：
 * ADC采集引脚不要与其他外设复用，否则可能影响模拟量采样结果。
 */


/* ======================== ADC基础配置 ======================== */

#define ADC_APBxClock_FUN         RCC_APB2PeriphClockCmd
#define ADC_CLK                   RCC_APB2Periph_ADC1

#define ADC_GPIO_APBxClock_FUN    RCC_APB2PeriphClockCmd

/*
 * 当前4路ADC全部使用GPIOA。
 * 原工程曾使用过GPIOC的配置已经废弃，因此这里只保留当前实际配置。
 */
#define ADC_GPIO_CLK              RCC_APB2Periph_GPIOA
#define ADC_PORT                  GPIOA


/* ======================== 按键配置 ======================== */

/*
 * 6个按键全部连接到GPIOB。
 * 硬件具有外部上拉：
 *   低电平 -> 按下
 *   高电平 -> 松开
 */
#define KEY_GPIO_PORT             GPIOB
#define KEY_GPIO_CLK              RCC_APB2Periph_GPIOB

/* S1：左按键 */
#define KEY_LEFT_PIN              GPIO_Pin_8

/* S2：右按键 */
#define KEY_RIGHT_PIN             GPIO_Pin_7

/* S3：右微调 */
#define KEY_RIGHT_TRIM_PIN        GPIO_Pin_6

/* S4：后微调 */
#define KEY_BACK_TRIM_PIN         GPIO_Pin_5

/* S5：左微调 */
#define KEY_LEFT_TRIM_PIN         GPIO_Pin_4

/* S6：前微调 */
#define KEY_FRONT_TRIM_PIN        GPIO_Pin_3


/* ======================== ADC通道配置 ======================== */

/*
 * ADC转换通道数量。
 *
 * NOFCHANEL 是原工程历史命名，虽然拼写不规范，
 * 但 wRocker.c 和其他代码已经使用它，本阶段不改名，
 * 避免扩大修改范围。
 */
#define NOFCHANEL                 4

/*
 * 当前4路ADC输入：
 *   PA0 -> ADC_Channel_0
 *   PA1 -> ADC_Channel_1
 *   PA2 -> ADC_Channel_2
 *   PA3 -> ADC_Channel_3
 */
#define ADC_PIN1                  GPIO_Pin_0
#define ADC_CHANNEL1              ADC_Channel_0

#define ADC_PIN2                  GPIO_Pin_1
#define ADC_CHANNEL2              ADC_Channel_1

#define ADC_PIN3                  GPIO_Pin_2
#define ADC_CHANNEL3              ADC_Channel_2

#define ADC_PIN4                  GPIO_Pin_3
#define ADC_CHANNEL4              ADC_Channel_3


/* ======================== ADC DMA配置 ======================== */

/*
 * STM32F103中ADC1使用DMA1_Channel1。
 * DMA循环模式会持续更新 ADC_ConvertedValue[]。
 */
#define ADC_x                     ADC1
#define ADC_DMA_CHANNEL           DMA1_Channel1
#define ADC_DMA_CLK               RCC_AHBPeriph_DMA1


/* ======================== 对外接口 ======================== */

/**
 * @brief 初始化遥控器输入模块
 *
 * 包括：
 * - 4路ADC GPIO
 * - ADC1
 * - DMA1_Channel1
 * - 6个按键GPIO
 */
void vROCKER_Init(void);

/**
 * @brief 读取经过非阻塞软件防抖后的6个按键状态
 *
 * 返回位定义：
 *   bit0：左按键
 *   bit1：右按键
 *   bit2：右微调
 *   bit3：后微调
 *   bit4：左微调
 *   bit5：前微调
 *
 * bit=1：按下
 * bit=0：松开
 */
uint8_t uROCKER_ReadKeys(void);

#endif /* __WROCKER_H */
