#include "cTimer.h"

// uint32_t time = 0; // ms 计时变量
/* 用于统计运行时间 */
volatile uint32_t time = 0UL;

// 中断优先级配置
static void svCOUNTER_TIM_NVIC_Config(void)
{
    NVIC_InitTypeDef NVIC_InitStructure; 
		// 设置中断来源
    NVIC_InitStructure.NVIC_IRQChannel = COUNTER_TIM_IRQ ;	
		// 设置主优先级为6
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 6;	 
	  // 设置抢占优先级为0
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;	
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

///*
// * 注意：TIM_TimeBaseInitTypeDef结构体里面有5个成员，TIM6和TIM7的寄存器里面只有
// * TIM_Prescaler和TIM_Period，所以使用TIM6和TIM7的时候只需初始化这两个成员即可，
// * 另外三个成员是通用定时器和高级定时器才有.
// *-----------------------------------------------------------------------------
// *typedef struct
// *{ TIM_Prescaler            都有
// *	TIM_CounterMode			     TIMx,x[6,7]没有，其他都有
// *  TIM_Period               都有
// *  TIM_ClockDivision        TIMx,x[6,7]没有，其他都有
// *  TIM_RepetitionCounter    TIMx,x[1,8,15,16,17]才有
// *}TIM_TimeBaseInitTypeDef; 
// *-----------------------------------------------------------------------------
// */

static void svCOUNTER_TIM_Mode_Config(void)
{
	TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;		
		// 开启定时器时钟,即内部时钟CK_INT=72M
    COUNTER_TIM_APBxClock_FUN(COUNTER_TIM_CLK, ENABLE);	
		// 自动重装载寄存器的值，累计TIM_Period+1个频率后产生一个更新或者中断
    TIM_TimeBaseStructure.TIM_Period=COUNTER_TIM_Period;
	  // 时钟预分频数
    TIM_TimeBaseStructure.TIM_Prescaler= COUNTER_TIM_Prescaler;	
		// 时钟分频因子 ，没用到不用管
    TIM_TimeBaseStructure.TIM_ClockDivision=TIM_CKD_DIV1;		
		// 计数器计数模式，设置为向上计数
    TIM_TimeBaseStructure.TIM_CounterMode=TIM_CounterMode_Up; 		
		// 重复计数器的值，没用到不用管
		TIM_TimeBaseStructure.TIM_RepetitionCounter=0;	
	  // 初始化定时器
    TIM_TimeBaseInit(COUNTER_TIM, &TIM_TimeBaseStructure);
	
		// 清除计数器中断标志位
    TIM_ClearFlag(COUNTER_TIM, TIM_FLAG_Update);
	  
		// 开启计数器中断
    TIM_ITConfig(COUNTER_TIM,TIM_IT_Update,ENABLE);
		
		// 使能计数器
    TIM_Cmd(COUNTER_TIM, ENABLE);
}

void vCOUNTER_TIM_Init(void)
{
	svCOUNTER_TIM_NVIC_Config();
	svCOUNTER_TIM_Mode_Config();		
}
/**
 * @brief  This function handles TIM2 interrupt request.
 * @param  None
 * @retval None
 */
void COUNTER_TIM_IRQHandler(void)
{
  if (TIM_GetITStatus(COUNTER_TIM, TIM_IT_Update) != RESET)
  {
    time++;
    TIM_ClearITPendingBit(COUNTER_TIM, TIM_FLAG_Update);
  }
}

/*********************************************END OF FILE**********************/
