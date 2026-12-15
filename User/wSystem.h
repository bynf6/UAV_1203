/*******************************************************************************
 * @file    wSystem.h
 * @brief   DIY270 飞控全局编译期功能开关、头文件汇总与系统任务声明
 ******************************************************************************/
#ifndef __WSYSTEM_H
#define __WSYSTEM_H

#include "stm32f10x.h"

/* ======================== 五层稳定飞行架构编译期总开关 ======================== */
/* 层3 输入净化：开机静止门控（陀螺波动 < 4.0 deg/s 且加速度波动 < 0.80 m/s^2） */
#define CFG_STRICT_IMU_BOOT_CAL     1

/* 层2 电压解耦：200Hz 慢滤波 1S 电压前馈（飞行中单向向下跟踪，防 VDDA 跌落虚高误砍推力） */
#define CFG_VBAT_FEEDFORWARD        1
#define CFG_VBAT_REF_V              3.70f /* 对齐 480 基础推力与正常带载 1S 电压基准 */
#define CFG_VBAT_K_MIN              0.96f /* 满电/虚高时最多轻度下调 4%，杜绝起飞推力不足 */
#define CFG_VBAT_K_MAX              1.18f

/* 层4 高度闭环：低延迟激光主导定高 + 起飞平滑斜坡 + FLYING 速度环慢积分 */
#define CFG_SMOOTH_TOF_ALTITUDE     1

/* 层5 光流外环：阶段 3 同时开启速度阻尼与松杆定点保持（均支持单行置 0 回退） */
#define CFG_OPTIC_FLOW_XY_CTRL      1
#define CFG_OPTIC_FLOW_POS_HOLD     1

/* 遥控横滚通道：CH9(左摇杆左右 PA2) 1000~2000 -> Remote.fRoll；YG1 左推 ADC 减小需置 1 反相 */
#define CFG_RC_ROLL_ENABLE          1
#define CFG_RC_ROLL_INVERT          1

/* 自主控制模式框架：一键起飞(1.2m) / 一键降落 / CH8 触发 1m 往返（单行置 0 可回退） */
#define CFG_CTRL_MODE_FRAMEWORK     1
#define CFG_TAKEOFF_HEIGHT_CM       120.0f /* 一键起飞固定悬停高度 (cm) */
#define CFG_MISSION_FWD_DIST_CM     100.0f /* 往返模式前飞距离 (cm) */

/* ============================ 系统与模块头文件汇总 ============================ */
#include "FreeRTOSConfig.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "timers.h"
#include "semphr.h"

#include "stm32f10x_conf.h"

/* 时钟与延时 */
#include "wSysTick_Delay.h"
#include "cTimer.h"

/* 中间层 */
#include "BSP.h"
#include "cInterface.h"
#include "cTransmission.h"

/* 算法层 */
#include "wCommonAlg.h"
#include "wEuler.h"
#include "cMatrix.h"
#include "cKalman.h"
#include "cPath_planning.h"

/* 应用层 */
#include "cSensor.h"
#include "wEstimation.h"
#include "wCommunication.h"
#include "cRemote.h"
#include "cUWB.h"
#include "cFlash_Cal.h"

/* 飞行控制层 */
#include "cPID.h"
#include "cPower_control.h"
#include "wMode_control.h"

/* 总线驱动 */
#include "cSPI.h"
#include "cUART.h"
#include "wI2C.h"

/* 外设模块 */
#include "cNrf_mode.h"
#include "cUWBUsart.h" /* 保留 UWB 串口驱动源码供后续扩展 */
#include "cHC-SR04.h"
#include "wOpticFlow.h"

/* ================================ 物理与频率常量 ================================ */
#define CONSTANT_G   9.80665f

#define RATE_1_HZ    1
#define RATE_5_HZ    5
#define RATE_10_HZ   10
#define RATE_20_HZ   20
#define RATE_25_HZ   25
#define RATE_50_HZ   50
#define RATE_100_HZ  100
#define RATE_200_HZ  200
#define RATE_250_HZ  250
#define RATE_500_HZ  500
#define RATE_1000_HZ 1000

/* ================================ 全局类型定义 ================================ */
typedef enum
{
    MINI_FLY = 1,
    S_FLY,
    M_FLY,
    L_FLY
} E_QUAV_TYPE;

typedef enum
{
    Remote_CONTROL = 1,
    WIFI_CONTROL,
    PS_CONTROL,
    BL_CONTROL
} CTRL_TYPE;

/* 兼容原工程的光流状态结构体 */
typedef struct
{
    u8 uQuality;       /* 光流质量 */
    float fDt;         /* 采样间隔 */

    float fX_Data;     /* X/Y/Z 轴原始积分数据 */
    float fY_Data;
    float fZ_Data;

    float fX_Data_LPF; /* 低通滤波后数据 */
    float fY_Data_LPF;
    float fZ_Data_LPF;

    float fX_Int;      /* 累计积分位移像素 */
    float fY_Int;

    float fX_Ang;      /* 倾角补偿像素 */
    float fY_Ang;

    float fOF_coeFF;   /* 1m 高度下单像素对应位移 (cm) */

    float fX_Out;      /* 互补融合输出位移 (cm) */
    float fY_Out;
    float fX_Last_Out;
    float fY_Last_Out;

    float fOF_deltaPosX; /* 帧间位移变化量 (cm) */
    float fOF_deltaPosY;

    float fOF_PosX;    /* 光流位置输出 (cm) */
    float fOF_PosY;
    float fOF_PosZ;

    float fOF_VelX;    /* 光流速度输出 (cm/s) */
    float fOF_VelY;
    float fOF_VelX_LPF;
    float fOF_VelY_LPF;

    float fOF_Vel_avg[2];
} _Pixel_Flow_;

/* ================================ 全局变量与任务声明 ================================ */
extern _Pixel_Flow_ Pixel_OF;
extern SPI_TypeDef *Self_NRF_SPIx;

int xSystem_Init(void);

void vLoop_200Hz_Task(void *parameter);
void vLoop_100Hz_Task(void *parameter);
void vLoop_50Hz_Task(void *parameter);
void vLoop_25Hz_Task(void *parameter);
void vLoop_10Hz_Task(void *parameter);
void vLoop_1Hz_Task(void *parameter);
void vLoop_Path_Task(void *parameter);

void vRemote_Anl_Task(void *parameter);
void vRx_Task(void *parameter);
void vOF_Task(void *parameter);

void vShow_HeapSize(void);

#endif /* __WSYSTEM_H */
