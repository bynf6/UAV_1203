/*
*************************************************************************
  @file    wSysTick_Delay.c
  @version V1.0
  @date    2022.01.22
*************************************************************************
*/

#include "wSysTick_Delay.h"
#include "core_cm3.h"
#include "misc.h"
#include "FreeRTOS.h"
#include "task.h"

static uint32_t uSysTickCnt; //用于统计任务未运行时中断执行次数，默认1ms产生一次中断
extern void xPortSysTickHandler(void);

/***********************************************************************************
	* vDelay_Init : 初始化系统定时器SysTick，1ms产生一次中断。
	* uTicks: 1us的节拍数
	* f : 时钟频率 72000000
	* t = uTicks * 1/f = (72000000/1000) * (1/72000000) = 1ms
	注意：在FreeRTOS中系统节拍时钟也是基于SysTick，开启任务调度器时也会初始化
	 系统定时器，默认定时是1ms。具体由FreeRTOSConfig.h中的
	 configTICK_CLOCK_HZ/configTICK_RATE_HZ决定。默认值为72MHZ/1000
************************************************************************************/
void vSysTick_Init()
{
	uint32_t uTicks = SystemCoreClock / configTICK_RATE_HZ; //每ms钟的计数次数，为uTicks
	SysTick_Config(uTicks);									//配置SysTick时钟，让它一直工作,默认1ms产生一次中断
}

/**************************************************************************
	实现us的定时，通过比对总的节拍数uTicks来实现
**************************************************************************/
void vDelay_us(uint32_t uN_us)
{
	uint32_t uTicks;
	uint8_t uTicks_us = SystemCoreClock / 1000000; //每us的计数次数
	uint32_t uOld, uNow, uCnt = 0;				   //临时变量
	uint32_t uReload = SysTick->LOAD;			   //重载值
	uTicks = uN_us * uTicks_us;					   //定时需要的总节拍数
	uOld = SysTick->VAL;						   //计数器的当前值
	while (1)
	{
		uNow = SysTick->VAL; //读取当前的计数
		if (uNow != uOld)
		{
			if (uNow < uOld)
				uCnt += uOld - uNow; // SysTick为递减计数器
			else
				uCnt += uReload - uNow + uOld;
			uOld = uNow;
			if (uCnt >= uTicks)
				break; //如果累计节拍超过设定的节拍退出
		}
	};
}

/**************************************************************************
	实现ms的定时，通过比对总的节拍数uTicks来实现
**************************************************************************/
void vDelay_ms(uint32_t uN_ms)
{
	uint16_t uT_ms = 1000 / configTICK_RATE_HZ;				   // FreeRTOS的节拍周期
	if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) //系统正运行
	{
		if (uN_ms >= uT_ms) //延时的时间大于FreeRTOS的节拍周期
		{
			vTaskDelay(uN_ms / uT_ms); // FreeRTOS延时
		}
		uN_ms %= uT_ms; //小于节拍周期采用普通方式延时实现
	}
	vDelay_us((uint32_t)(uN_ms * 1000)); // Normal mode delay	//普通方式延时
}

/**************************************************************************
	SysTick中断服务子程序
**************************************************************************/
void SysTick_Handler(void)
{
	if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) //系统已经运行
	{
		xPortSysTickHandler();
	}
	else
	{
		uSysTickCnt++; //调度开启之前计数
	}
}
/**************************************************************************
	获取上次执行函数的时间
**************************************************************************/
uint32_t uGetSysTickCnt(void)
{
	if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) //系统已经运行
		return xTaskGetTickCount();
	else
		return uSysTickCnt;
}
