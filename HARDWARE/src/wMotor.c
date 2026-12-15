/**************************************************************************
    @file    wMotor.c
    @version V1.0
    @date    2022.09.14
**************************************************************************/
#include "wMotor.h"

static void TIM2_PWM_Config(void)
{
    GPIO_InitTypeDef GPIO_Init_Struct;
    TIM_OCInitTypeDef TIM_OC_Init_Struct;
    TIM_TimeBaseInitTypeDef TIM_Time_Base_Struct;

    // 配置GPIO端口
    //  PWM通道1 GPIO 初始化
    RCC_APB2PeriphClockCmd(G_TIM_CH1_GPIO_CLK, ENABLE);
    GPIO_Init_Struct.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init_Struct.GPIO_Pin = G_TIM_CH1_PIN;
    GPIO_Init_Struct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(G_TIM_CH1_PORT, &GPIO_Init_Struct);

    // PWM通道2 GPIO 初始化
    RCC_APB2PeriphClockCmd(G_TIM_CH2_GPIO_CLK, ENABLE);
    GPIO_Init_Struct.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init_Struct.GPIO_Pin = G_TIM_CH2_PIN;
    GPIO_Init_Struct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(G_TIM_CH2_PORT, &GPIO_Init_Struct);

    // 配置定时器
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    TIM_DeInit(G_TIMx);                                        // 默认重置
    TIM_Time_Base_Struct.TIM_Period = G_TIM_Period;            // 周期
    TIM_Time_Base_Struct.TIM_Prescaler = G_TIM_Prescaler;      // 分频
    TIM_Time_Base_Struct.TIM_ClockDivision = TIM_CKD_DIV1;     // 时钟分配因子，死区时间会用到
    TIM_Time_Base_Struct.TIM_CounterMode = TIM_CounterMode_Up; // 向上计数模式

    TIM_TimeBaseInit(G_TIMx, &TIM_Time_Base_Struct);

    TIM_OCStructInit(&TIM_OC_Init_Struct);                   // 配置默认参数
    TIM_OC_Init_Struct.TIM_OCMode = TIM_OCMode_PWM1;         // 配置为PWM模式1
    TIM_OC_Init_Struct.TIM_OputState = TIM_OputState_Enable; // 输出使能
    TIM_OC_Init_Struct.TIM_Pulse = 0;                        // 4路占空比配置为0
    TIM_OC_Init_Struct.TIM_OCPolarity = TIM_OCPolarity_High; // 输出通道电平极性配置

    // 通道 1
    TIM_OC1Init(G_TIMx, &TIM_OC_Init_Struct);
    TIM_OC1PreloadConfig(G_TIMx, TIM_OCPreload_Enable);
    // 通道 2
    TIM_OC2Init(G_TIMx, &TIM_OC_Init_Struct);
    TIM_OC2PreloadConfig(G_TIMx, TIM_OCPreload_Enable);

    TIM_ARRPreloadConfig(G_TIMx, ENABLE); // 使能TIM2重载寄存器ARR
    TIM_Cmd(G_TIMx, ENABLE);
}

static void TIM3_PWM_Config(void)
{
    GPIO_InitTypeDef GPIO_Init_Struct;
    TIM_OCInitTypeDef TIM_OC_Init_Struct;
    TIM_TimeBaseInitTypeDef TIM_Time_Base_Struct;

    // PWM通道3 GPIO 初始化
    RCC_APB2PeriphClockCmd(G_TIM_CH3_GPIO_CLK, ENABLE);
    GPIO_Init_Struct.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init_Struct.GPIO_Pin = G_TIM_CH3_PIN;
    GPIO_Init_Struct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(G_TIM_CH3_PORT, &GPIO_Init_Struct);

    // PWM通道4 GPIO 初始化
    RCC_APB2PeriphClockCmd(G_TIM_CH4_GPIO_CLK, ENABLE);
    GPIO_Init_Struct.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init_Struct.GPIO_Pin = G_TIM_CH4_PIN;
    GPIO_Init_Struct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(G_TIM_CH4_PORT, &GPIO_Init_Struct);

    // 配置定时器
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_NoJTRST, ENABLE);
    TIM_DeInit(G_TIMy); // 默认重置

    TIM_Time_Base_Struct.TIM_Period = G_TIM_Period;            // 周期
    TIM_Time_Base_Struct.TIM_Prescaler = G_TIM_Prescaler;      // 分频
    TIM_Time_Base_Struct.TIM_ClockDivision = TIM_CKD_DIV1;     // 时钟分配因子，死区时间会用到,设置时钟分频系数：不分频
    TIM_Time_Base_Struct.TIM_CounterMode = TIM_CounterMode_Up; // 向上计数模式

    TIM_TimeBaseInit(G_TIMy, &TIM_Time_Base_Struct);

    TIM_OCStructInit(&TIM_OC_Init_Struct);                   // 配置默认参数
    TIM_OC_Init_Struct.TIM_OCMode = TIM_OCMode_PWM1;         // 配置为PWM模式1
    TIM_OC_Init_Struct.TIM_OputState = TIM_OputState_Enable; // 输出使能
    TIM_OC_Init_Struct.TIM_Pulse = 0;                        // 4路占空比配置为0
    TIM_OC_Init_Struct.TIM_OCPolarity = TIM_OCPolarity_High; // 输出通道电平极性配置

    // 通道 3
    TIM_OC1Init(G_TIMy, &TIM_OC_Init_Struct);
    TIM_OC1PreloadConfig(G_TIMy, TIM_OCPreload_Enable);
    // 通道 4
    TIM_OC2Init(G_TIMy, &TIM_OC_Init_Struct);
    TIM_OC2PreloadConfig(G_TIMy, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(G_TIMy, ENABLE);
    TIM_Cmd(G_TIMy, ENABLE);
}

/**
 * @brief 电机驱动初始化
 * 
 */
void vMotor_Init(void)
{
    TIM2_PWM_Config(); // 2路PWM初始化
    TIM3_PWM_Config(); // 2路PWM初始化
}

/**
 * @brief 将PWM数值分配到4个电机上
 *
 * @param uPwm 电机数值
 */
void vSet_PWM(u16 uPwm[])
{
#if RC_INTEGRATION_BENCH
    (void)uPwm;
    Set_Motor1_PWM(0);
    Set_Motor2_PWM(0);
    Set_Motor3_PWM(0);
    Set_Motor4_PWM(0);
#else
    // 电机1-4
    Set_Motor1_PWM(*uPwm);
    Set_Motor2_PWM(*(uPwm + 1));
    Set_Motor3_PWM(*(uPwm + 2));
    Set_Motor4_PWM(*(uPwm + 3));
#endif
}

void vMotor_Bench_Set(u8 motor_index, u16 pwm)
{
#if RC_INTEGRATION_BENCH && MOTOR_SINGLE_BENCH
    /* This dedicated bench entry point can energize only the selected channel. */
    if (motor_index != MOTOR_SINGLE_BENCH_INDEX || pwm > MOTOR_SINGLE_BENCH_PWM)
        pwm = 0U;
    Set_Motor1_PWM(motor_index == 0U ? pwm : 0U);
    Set_Motor2_PWM(motor_index == 1U ? pwm : 0U);
    Set_Motor3_PWM(motor_index == 2U ? pwm : 0U);
    Set_Motor4_PWM(motor_index == 3U ? pwm : 0U);
#else
    (void)motor_index;
    (void)pwm;
#endif
}

// Temporary four-motor propeller-free bench output
void vMotor_Four_Bench_Set(u16 pwm)
{
#if RC_INTEGRATION_BENCH && FOUR_MOTOR_BENCH
    if (pwm > FOUR_MOTOR_BENCH_MAX)
        pwm = FOUR_MOTOR_BENCH_MAX;

    Set_Motor1_PWM(pwm);
    Set_Motor2_PWM(pwm);
    Set_Motor3_PWM(pwm);
    Set_Motor4_PWM(pwm);
#else
    (void)pwm;
#endif
}
