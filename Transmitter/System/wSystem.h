#ifndef __WSYSTEM_H__
#define __WSYSTEM_H__

//FreeRTOS相关头文件 
#include "FreeRTOSConfig.h"
#include "FreeRTOS.h"
#include "stm32f10x.h"
#include "task.h"
#include "queue.h"
#include "timers.h"
#include "semphr.h"

//stm32相关头文件 
#include "stm32f10x.h"
#include "stm32f10x_conf.h"


//C库函数的相关头文件
#include <stdio.h> 
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "stdarg.h"


#include "wSysTick_Delay.h"
#include "bsp_TiMbase.h"

//硬件相关头文件
#include "wRocker.h"
#include "wNRF24l01.h"

#include "ANO_DT.h"

//物理参数
#define CONSTANT_G      9.80665f

//开机求传感器偏差
#define CONTROL_DELAY   500

//任务周期切换控制
#define RATE_1_HZ		1
#define RATE_5_HZ		5
#define RATE_10_HZ		10
#define RATE_20_HZ		20
#define RATE_25_HZ		25
#define RATE_50_HZ		50
#define RATE_100_HZ		100
#define RATE_200_HZ 	200
#define RATE_250_HZ 	250
#define RATE_500_HZ 	500
#define RATE_1000_HZ 	1000


//任务优先级及栈长度
#define ALTITUDE_TASK_PRIO		  3		//姿态任务
#define ALTITUDE_STK_SIZE 		  512 



//四轴无人机的类型mini型，小、中、大型  
typedef enum
{ 
    W_MINI_FLY = 1,
    W_S_FLY,
    W_M_FLY,
    W_L_FLY
}E_QUAV_TYPE;

//四轴无人机控制方式：遥控、wifi、ps手柄、蓝牙
typedef enum
{ 
    W_Remote_CONTROL=1,
    W_WIFI_CONTROL,
    W_PS_CONTROL,
    W_BL_CONTROL
}E_QUAV_CON_TYPE;



void vSystem_Init(void);	//系统初始化
#endif  /* __WSYSTEM_H__ */
