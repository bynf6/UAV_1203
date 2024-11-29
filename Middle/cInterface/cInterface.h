#ifndef __CINTERFACE_H__
#define __CINTERFACE_H__
#include "wSystem.h"

// FreeRTOS相关头文件
#include "FreeRTOSConfig.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "timers.h"
#include "semphr.h"

// stm32相关头文件
#include "stm32f10x.h"
#include "stm32f10x_conf.h"

// C库函数的相关头文件
#include <stdarg.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "stdarg.h"
#include "stdbool.h"

// 系统时钟头文件
#include "wSysTick_Delay.h"
#include "cTimer.h"

// 底层驱动驱动头文件
#include "wComUART.h"
#include "cLed.h"
#include "cPowerADC.h"
#include "cNRF24l01.h"
#include "cSPL06.h"
#include "wMotor.h"
#include "wMPU6050.h"
#include "wQmc5883l.h"

// 总线头文件
#include "cSPI.h"
#include "cUART.h"
#include "wI2C.h"

// 模块头文件
#include "cNrf_mode.h"
#include "cUWBUsart.h"

// #include "cHC-SR04.h"
// #include "wOpticFlow.h"
// #include "cOpitcFlow.h"

// 中间层
#include "cTransmission.h"


void vUSART_DMA_Send(u8 *uTbuf, u16 uLen);
void vUSART_Send(u8 *uTbuf, u16 uLen);
void PRINT_INFO(char *format, ...);

#endif /* __CINTERFACE_H__ */
