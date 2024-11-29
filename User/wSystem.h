#ifndef __WSYSTEM_H
#define __WSYSTEM_H

#include "stm32f10x.h"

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

// 算法头文件
#include "wCommonAlg.h"
#include "wEuler.h"
#include "cMatrix.h"
#include "cKalman.h"
#include "cPath_planning.h"

// 应用头文件
#include "cSensor.h"
#include "wEstimation.h"
#include "wCommunication.h"
#include "cRemote.h"
#include "cUWB.h"
#include "cFlash.h"


// 飞行头文件
#include "cPID.h"
#include "cPower_control.h"
#include "wMode_control.h"

// 总线头文件
#include "cSPI.h"
#include "cUART.h"
#include "wI2C.h"

// 模块头文件
#include "cNrf_mode.h"
#include "cUWBUsart.h"

#include "cHC-SR04.h"
// #include "wOpticFlow.h"
// #include "cOpitcFlow.h"


// 物理参数
#define CONSTANT_G 9.80665f

#define UWB_FLAG
// #define SR04

// 任务周期切换控制
#define RATE_1_HZ 1
#define RATE_5_HZ 5
#define RATE_10_HZ 10
#define RATE_20_HZ 20
#define RATE_25_HZ 25
#define RATE_50_HZ 50
#define RATE_100_HZ 100
#define RATE_200_HZ 200
#define RATE_250_HZ 250
#define RATE_500_HZ 500
#define RATE_1000_HZ 1000

// 四轴无人机的类型mini型，小、中、大型
typedef enum
{
    MINI_FLY = 1,
    S_FLY,
    M_FLY,
    L_FLY
} E_QUAV_TYPE;

// 四轴无人机控制方式：遥控、wifi、ps手柄、蓝牙
typedef enum
{
    Remote_CONTROL = 1,
    WIFI_CONTROL,
    PS_CONTROL,
    BL_CONTROL
} CTRL_TYPE;

// 光流输出数据结构体
typedef struct
{
    u8 uQuality; // 质量

    float fDt;

    float fX_Data; // x轴积分原始值
    float fY_Data; // y轴积分原始值
    float fZ_Data;

    float fX_Data_LPF; // x轴低通滤波后的值
    float fY_Data_LPF; // y轴低通滤波后的值
    float fZ_Data_LPF; // Z轴低通滤波后的值

    float fX_Int; // 累计积分位移像素
    float fY_Int;

    float fX_Ang; // x轴倾角补偿像素
    float fY_Ang; // y轴倾角补偿像素

    float fOF_coeFF; /*1m高度下 1个像素对应的位移，单位cm*/

    float fX_Out; // 光流互补融合输出实际X轴位移cm
    float fY_Out; // 光流互补融合输出实际Y轴位移cm

    float fX_Last_Out; // 上一时刻x轴互补融合输出实际位移cm
    float fY_Last_Out; // 上一时刻y轴互补融合输出实际位移cm

    float fOF_deltaPosX; // 2帧之间位移变化量，单位cm
    float fOF_deltaPosY;

    float fOF_PosX; // 光流输出实际X轴位移cm
    float fOF_PosY; // 光流输出实际Y轴位移cm

    float fOF_PosZ; // 光流输出实际Z轴位移cm

    float fOF_VelX; // 光流输出实际X轴速度cm/s?
    float fOF_VelY; // 光流输出实际Y轴速度cm/s?

    float fOF_VelX_LPF; // X轴低通滤波后速度cm/s?
    float fOF_VelY_LPF; // Y轴低通滤波后速度cm/s?

    float fOF_Vel_avg[2];
} _Pixel_Flow_;

extern _Pixel_Flow_ Pixel_OF;

int xSystem_Init(void); // 系统初始化

void vLoop_200Hz_Task(void *parameter);
void vLoop_100Hz_Task(void *parameter);
void vLoop_50Hz_Task(void *parameter);
void vLoop_25Hz_Task(void *parameter);
void vLoop_10Hz_Task(void *parameter);
void vLoop_1Hz_Task(void *parameter);
void vLoop_Path_Task(void *parameter);

void vRemote_Anl_Task(void *parameter);

/**
 * @brief 打印剩下堆空间
 *
 */
void vShow_HeapSize(void);

#endif
