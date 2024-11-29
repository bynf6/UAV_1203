#ifndef __CTIMER_H__
#define __CTIMER_H__

#include "wSystem.h"

// 72M/10/72 = 100Khz

#define COUNTER_TIM TIM1
#define COUNTER_TIM_APBxClock_FUN RCC_APB2PeriphClockCmd
#define COUNTER_TIM_CLK RCC_APB2Periph_TIM1
#define COUNTER_TIM_Period 10 - 1
#define COUNTER_TIM_Prescaler 72 - 1
#define COUNTER_TIM_IRQ TIM1_UP_IRQn
#define COUNTER_TIM_IRQHandler TIM1_UP_IRQHandler
#define COUNTER_TIM_Hz 1e5

/**********************************************************/

extern volatile uint32_t time;

static void svCOUNTER_TIM_NVIC_Config(void);
static void svCOUNTER_TIM_Mode_Config(void);

void vCOUNTER_TIM_Init(void);

#endif /* __CTIMER_H__ */
