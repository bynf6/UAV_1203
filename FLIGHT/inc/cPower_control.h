/**************************************************************************
    @file    cPower.h
    @version V1.0
    @date    2023.11.04
**************************************************************************/

#ifndef __CPOWER_CONTROL_H__
#define __CPOWER_CONTROL_H__

#include <stdbool.h>
#include <math.h>
#include "stm32f10x.h"
#define RPY_LIMIT 150
// 无人机飞控动力学参数
typedef struct
{
    u16 Cnt;
    s16 sM_PWM[4]; // 电机pwm

    s16 fBase_Thrust; // 基础油门值
    s16 fThrust;      // 输出油门值
    int flag;
    float fRemote_Roll;  // 遥控横滚角值-25~25
    float fRemote_Pitch; // 遥控俯仰角值-25~25
    float fRemote_Yaw;   // 遥控偏航角值-25~25
    float fRemote_Thr;   // 遥控油门值0~800

    u16 AUX1;
    u16 AUX2;
    u16 AUX3;
    u16 AUX4;
    u16 AUX5;
    u16 AUX6;

    float fRemote_VelZ; // 遥控Z轴速度
    float fRemote_PosZ; // 遥控Z轴位置
} QUAV_POWER_P;

extern QUAV_POWER_P Q_PW;

void vInit_Power_Param(void);
/**************************************************************************
 * vMotor_Power
 * 电机控制输出PWM
 **************************************************************************/
void vMotor_Power(void);

/**************************************************************************
 * vMotor_PWM_SET
 * 设置电机参数
 **************************************************************************/
void vMotor_PWM_SET(float thrust, float fRoll, float fPitch, float fYaw);

/**************************************************************************
 * vReset_Power
 * 电机油门值清零
 **************************************************************************/
void vReset_Power(void);

/**************************************************************************
 * vSet_Thr
 * 设置油门，限幅0~800
 **************************************************************************/
void vSet_Thr(float fThr);

/**************************************************************************
 * vUpdate_BaseThrust
 * 基础油门更新
 **************************************************************************/
void vUpdate_BaseThrust(u16 uHz);

#endif /*__CPOWER_CONTROL_H__*/
