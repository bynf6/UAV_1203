/**************************************************************************
    @file    cPower.h
    @version V1.0
    @date    2023.11.04
**************************************************************************/

#ifndef __CPOWER_CONTROL_H__
#define __CPOWER_CONTROL_H__

#include <stdbool.h>
#include <math.h>

#include "wMode_control.h"
#include "cPID.h"

#define RPY_LIMIT 150

// 无人机飞控动力参数
typedef struct
{
    u16 uPWM[4]; // 电机PWM值

    u16 uBase_Thrust; // 基础油门值
    u16 uThrust;      // 输出油门值

} Power_Ctl_Struct;

extern Power_Ctl_Struct Power_Ctl;

void vInit_Power_Param(void);
void vMotor_Power(void);
void vUpdate_BaseThrust(u16 uHz);
void vSet_Thrust(float fThrust);

static void svSet_Motor_PWM(float thrust, float fRoll, float fPitch, float fYaw);
static void svReset_Power(void);

#endif /*__CPOWER_CONTROL_H__*/
