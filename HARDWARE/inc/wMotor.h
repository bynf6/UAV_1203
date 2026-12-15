#ifndef __WMOTOR_H__
#define __WMOTOR_H__

#include "stm32f10x.h"
#include "stm32f10x_conf.h"

/* Keep all motor output disabled during RC integration bench tests. */
#define RC_INTEGRATION_BENCH 0
/* Dedicated propeller-free, one-shot motor check; never enables flight output. */
#define MOTOR_SINGLE_BENCH 0
#define MOTOR_SINGLE_BENCH_INDEX 0U /* logical index 0 = PCB M4 */
/* Temporary propeller-free four-motor bench: throttle-controlled, 20% maximum. */
#define FOUR_MOTOR_BENCH 0
#define FOUR_MOTOR_BENCH_MAX 200U /* 20% duty */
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
#define Motor_PWM_Range (MOTOR_PWM_MAX - MOTOR_PWM_MIN) // 100%油门=2ms高电平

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

#define Set_Motor1_PWM(uPwm) TIM_SetCompare1(G_TIMx, uPwm)
#define Set_Motor2_PWM(uPwm) TIM_SetCompare2(G_TIMx, uPwm)
#define Set_Motor3_PWM(uPwm) TIM_SetCompare1(G_TIMy, uPwm)
#define Set_Motor4_PWM(uPwm) TIM_SetCompare2(G_TIMy, uPwm)

/**************************函数声明********************************/
void vMotor_Init(void);
void vSet_PWM(u16 uPwm[]);
void vMotor_Bench_Set(u8 motor_index, u16 pwm);
void vMotor_Four_Bench_Set(u16 pwm);

static void TIM2_PWM_Config(void);
static void TIM3_PWM_Config(void);

#endif /* __MOTOR_H__ */
