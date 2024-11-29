#ifndef __WMOTOR_H__
#define __WMOTOR_H__

#include "stm32f10x.h"
#include "wsystem.h"
/*
***********************************************************************************
		定时器TIM3产生4路PWM
		PWM频率 = ( 72M / ( PSC设置值+1 ) )/( ARR设置值+1 )
		ARR ——————> TIM_TimeBaseStructure.TIM_Period
		PSC ——————> TIM_TimeBaseStructure.TIM_Prescaler
		占空比值/100 = 设置值/(ARR设置值 + 1)
		设置值 = (占空比值/100) * (ARR设置值 + 1)
		占空比P = CRR/(ARR + 1)
		本项目配置:计数频率为24M，PWM频率为240K
***********************************************************************************
*/
#define MOTOR_PWM_MIN 0 // 0%油门=1ms高电平
#define MOTOR_PWM_MAX 1000 // 100%油门=2ms高电平

#define MOTOR_PWM_LIM G_TIM_Period // 和G_TIM_Period保持一致,由ARR决定

#define G_TIMx TIM2
#define G_TIMy TIM3

#define G_TIM_CLK RCC_APB1Periph_TIM3
#define G_TIM_Period (1000 - 1)
#define G_TIM_Prescaler (4 - 1)

// TIM2 输出比较通道1 M1
#define G_TIM_CH1_GPIO_CLK RCC_APB2Periph_GPIOA
#define G_TIM_CH1_PORT GPIOA
#define G_TIM_CH1_PIN GPIO_Pin_0

// TIM2 输出比较通道2 M2
#define G_TIM_CH2_GPIO_CLK RCC_APB2Periph_GPIOA
#define G_TIM_CH2_PORT GPIOA
#define G_TIM_CH2_PIN GPIO_Pin_1

// TIM3 输出比较通道1 M3
#define G_TIM_CH3_GPIO_CLK RCC_APB2Periph_GPIOB
#define G_TIM_CH3_PORT GPIOB
#define G_TIM_CH3_PIN GPIO_Pin_4

// TIM3 输出比较通道2 M4
#define G_TIM_CH4_GPIO_CLK RCC_APB2Periph_GPIOB
#define G_TIM_CH4_PORT GPIOB
#define G_TIM_CH4_PIN GPIO_Pin_5
// 通道 1 M1

#define MOROTR1_Set(uPwm) TIM_SetCompare1(G_TIMx, uPwm)
#define MOROTR2_Set(uPwm) TIM_SetCompare2(G_TIMx, uPwm)
#define MOROTR3_Set(uPwm) TIM_SetCompare1(G_TIMy, uPwm)
#define MOROTR4_Set(uPwm) TIM_SetCompare2(G_TIMy, uPwm)

/**************************函数声明********************************/
void vTsM_PWM_Init(void);
/**
 * @brief PWM信号配置输出,范围:0-1000
 *
 * @param uPwm 写入
 */
void vPWM_Set(s16 uPwm[]);

void vM_test(void);
/**
 * @brief 校准电机，首先对电机上电，听到电机发出滴滴的响声后证明上电成功，电机进入待机状态，
 *        随后给主控板上电
 *
 */
void vMotor_Calibration(void);
#endif /* __MOTOR_H__ */
