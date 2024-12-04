#ifndef __CBSP_H__
#define __CBSP_H__

// stm32相关头文件
#include "stm32f10x.h"
#include "stm32f10x_conf.h"

#include "FreeRTOS.h"
#include "task.h"

// C库函数的相关头文件
#include <stdarg.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "stdarg.h"
#include "stdbool.h"

// 底层驱动驱动头文件
#include "wComUART.h"
#include "cLed.h"
#include "cVoltage.h"
#include "cNRF24l01.h"
#include "cSPL06.h"
#include "wMotor.h"
#include "wMPU6050.h"
#include "wQmc5883l.h"
#include "cFlash.h"

// 总线头文件
#include "cSPI.h"
#include "cUART.h"
#include "wI2C.h"

// // 模块头文件
// #include "cNrf_mode.h"
// #include "cUWBUsart.h"

// #include "cHC-SR04.h"
// #include "wOpticFlow.h"
// #include "cOpitcFlow.h"

bool xBPS_Init(void);
void vM_test(void);

#endif /* __CBSP_H__ */
