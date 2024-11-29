/**************************************************************************
    @file    wMotor.c
    @version V1.0
    @date    2022.09.14
**************************************************************************/
#include "wMotor.h"
#include "wSystem.h"
static void TIM2_PWM_Config(void);
static void TIM3_PWM_Config(void);

static void TIM2_PWM_Config(void)
{
    GPIO_InitTypeDef GPIO_Init_S;
    TIM_OCInitTypeDef TIM_OC_Init_S;
    TIM_TimeBaseInitTypeDef TIM_Time_Base_S;

    // 配置GPIO端口
    //  PWM通道1 GPIO 初始化
    RCC_APB2PeriphClockCmd(G_TIM_CH1_GPIO_CLK, ENABLE);
    GPIO_Init_S.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init_S.GPIO_Pin = G_TIM_CH1_PIN;
    GPIO_Init_S.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(G_TIM_CH1_PORT, &GPIO_Init_S);

    // PWM通道2 GPIO 初始化
    RCC_APB2PeriphClockCmd(G_TIM_CH2_GPIO_CLK, ENABLE);
    GPIO_Init_S.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init_S.GPIO_Pin = G_TIM_CH2_PIN;
    GPIO_Init_S.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(G_TIM_CH2_PORT, &GPIO_Init_S);

    // 配置定时器
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    TIM_DeInit(G_TIMx);                                   // 默认重置
    TIM_Time_Base_S.TIM_Period = G_TIM_Period;            // 周期
    TIM_Time_Base_S.TIM_Prescaler = G_TIM_Prescaler;      // 分频
    TIM_Time_Base_S.TIM_ClockDivision = TIM_CKD_DIV1;     // 时钟分配因子，死区时间会用到
    TIM_Time_Base_S.TIM_CounterMode = TIM_CounterMode_Up; // 向上计数模式

    TIM_TimeBaseInit(G_TIMx, &TIM_Time_Base_S);

    TIM_OCStructInit(&TIM_OC_Init_S);                   // 配置默认参数
    TIM_OC_Init_S.TIM_OCMode = TIM_OCMode_PWM1;         // 配置为PWM模式1
    TIM_OC_Init_S.TIM_OputState = TIM_OputState_Enable; // 输出使能
    TIM_OC_Init_S.TIM_Pulse = 0;                        // 4路占空比配置为0
    TIM_OC_Init_S.TIM_OCPolarity = TIM_OCPolarity_High; // 输出通道电平极性配置

    // 通道 1
    TIM_OC1Init(G_TIMx, &TIM_OC_Init_S);
    TIM_OC1PreloadConfig(G_TIMx, TIM_OCPreload_Enable);
    // 通道 2
    TIM_OC2Init(G_TIMx, &TIM_OC_Init_S);
    TIM_OC2PreloadConfig(G_TIMx, TIM_OCPreload_Enable);

    TIM_ARRPreloadConfig(G_TIMx, ENABLE); // 使能TIM2重载寄存器ARR
    TIM_Cmd(G_TIMx, ENABLE);
}

static void TIM3_PWM_Config(void)
{
    GPIO_InitTypeDef GPIO_Init_S;
    TIM_OCInitTypeDef TIM_OC_Init_S;
    TIM_TimeBaseInitTypeDef TIM_Time_Base_S;

    // PWM通道3 GPIO 初始化
    RCC_APB2PeriphClockCmd(G_TIM_CH3_GPIO_CLK, ENABLE);
    GPIO_Init_S.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init_S.GPIO_Pin = G_TIM_CH3_PIN;
    GPIO_Init_S.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(G_TIM_CH3_PORT, &GPIO_Init_S);

    // PWM通道4 GPIO 初始化
    RCC_APB2PeriphClockCmd(G_TIM_CH4_GPIO_CLK, ENABLE);
    GPIO_Init_S.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init_S.GPIO_Pin = G_TIM_CH4_PIN;
    GPIO_Init_S.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(G_TIM_CH4_PORT, &GPIO_Init_S);

    // 配置定时器
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_NoJTRST, ENABLE);
    TIM_DeInit(G_TIMy); // 默认重置

    TIM_Time_Base_S.TIM_Period = G_TIM_Period;            // 周期
    TIM_Time_Base_S.TIM_Prescaler = G_TIM_Prescaler;      // 分频
    TIM_Time_Base_S.TIM_ClockDivision = TIM_CKD_DIV1;     // 时钟分配因子，死区时间会用到,设置时钟分频系数：不分频
    TIM_Time_Base_S.TIM_CounterMode = TIM_CounterMode_Up; // 向上计数模式

    TIM_TimeBaseInit(G_TIMy, &TIM_Time_Base_S);

    TIM_OCStructInit(&TIM_OC_Init_S);                   // 配置默认参数
    TIM_OC_Init_S.TIM_OCMode = TIM_OCMode_PWM1;         // 配置为PWM模式1
    TIM_OC_Init_S.TIM_OputState = TIM_OputState_Enable; // 输出使能
    TIM_OC_Init_S.TIM_Pulse = 0;                        // 4路占空比配置为0
    TIM_OC_Init_S.TIM_OCPolarity = TIM_OCPolarity_High; // 输出通道电平极性配置

    // 通道 3
    TIM_OC1Init(G_TIMy, &TIM_OC_Init_S);
    TIM_OC1PreloadConfig(G_TIMy, TIM_OCPreload_Enable);
    // 通道 4
    TIM_OC2Init(G_TIMy, &TIM_OC_Init_S);
    TIM_OC2PreloadConfig(G_TIMy, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(G_TIMy, ENABLE);
    TIM_Cmd(G_TIMy, ENABLE);
}

/**************************************************************************
 * @brief  初始化4个电机
 * @param  None
 * @retval None
 ***************************************************************************/
void vTsM_PWM_Init(void)
{
    TIM2_PWM_Config(); // 2路PWM初始化
    TIM3_PWM_Config(); // 2路PWM初始化
}

/************************************************************************************
    PWM信号配置输出,占空比最大值为999
************************************************************************************/
void vPWM_Set(s16 uPwm[])
{
    uPwm[0] = LIMIT(uPwm[0], 0, MOTOR_PWM_LIM);
    uPwm[1] = LIMIT(uPwm[1], 0, MOTOR_PWM_LIM);
    uPwm[2] = LIMIT(uPwm[2], 0, MOTOR_PWM_LIM);
    uPwm[3] = LIMIT(uPwm[3], 0, MOTOR_PWM_LIM);
    // 电机1-4
    MOROTR1_Set(*uPwm);
    MOROTR2_Set(*(uPwm + 1));
    MOROTR3_Set(*(uPwm + 2));
    MOROTR4_Set(*(uPwm + 3));
}
/************************************************************************************
 * vM_test
 * 测试电机是否正常，指示灯和电机顺次点亮和旋转
 ************************************************************************************/
void vM_test(void)
{
#define Settime 100
    s16 uPWM1[4] = {MOTOR_PWM_MIN + Settime, MOTOR_PWM_MIN, MOTOR_PWM_MIN, MOTOR_PWM_MIN};
    s16 uPWM2[4] = {MOTOR_PWM_MIN, MOTOR_PWM_MIN + Settime, MOTOR_PWM_MIN, MOTOR_PWM_MIN};
    s16 uPWM3[4] = {MOTOR_PWM_MIN, MOTOR_PWM_MIN, MOTOR_PWM_MIN + Settime, MOTOR_PWM_MIN};
    s16 uPWM4[4] = {MOTOR_PWM_MIN, MOTOR_PWM_MIN, MOTOR_PWM_MIN, MOTOR_PWM_MIN + Settime};
    s16 uPWM5[4] = {MOTOR_PWM_MIN, MOTOR_PWM_MIN, MOTOR_PWM_MIN, MOTOR_PWM_MIN};
    vPWM_Set(uPWM5);
    vDelay_ms(1500);
    LED1_ON();
    vPWM_Set(uPWM1);
    vDelay_ms(Settime);

    LED2_ON();
    vPWM_Set(uPWM2);
    vDelay_ms(Settime);

    LED3_ON();
    vPWM_Set(uPWM3);
    vDelay_ms(Settime);

    LED4_ON();
    vPWM_Set(uPWM4);
    vDelay_ms(Settime);
    LED1_OFF();
    LED2_OFF();
    LED3_OFF();
    LED4_OFF();
    vPWM_Set(uPWM5);
}

/**
 * @brief 校准电机，首先对电机上电，听到电机发出滴滴的响声后证明上电成功，电机进入待机状态，
 *        随后给主控板上电
 *
 */
void vMotor_Calibration(void)
{
    LED_ON();
    // 模拟油门，校准
    s16 uPWM1[4] = {MOTOR_PWM_MAX, MOTOR_PWM_MAX, MOTOR_PWM_MAX, MOTOR_PWM_MAX};
    vPWM_Set(uPWM1);
    vDelay_ms(2000);
    s16 uPWM2[4] = {MOTOR_PWM_MIN, MOTOR_PWM_MIN, MOTOR_PWM_MIN, MOTOR_PWM_MIN};
    vPWM_Set(uPWM2);
    LED_TOGGLE();
}
