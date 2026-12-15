/*******************************************************************************
 * @file    cPower_control.h
 * @brief   动力混控参数、电池电压前馈接口与 Flash 黑匣子输出接口
 ******************************************************************************/
#ifndef __CPOWER_CONTROL_H__
#define __CPOWER_CONTROL_H__

#include <stdbool.h>
#include <math.h>

#include "wMode_control.h"
#include "cPID.h"

#define RPY_LIMIT             220    /* Roll/Pitch 混控差动限幅 */
#define YAW_MIX_LIMIT         160    /* Yaw 混控差动限幅（由优先级退饱和保证不抢占 R/P 与推力裕度） */
#define MOTOR_IDLE_PWM        100    /* 电机怠速下限 PWM */
#define MOTOR_TILT_THRUST_MAX 850.0f /* 倾角升力补偿后的总推力上限 */

/* 飞控动力与四路 PWM 输出参数 */
typedef struct
{
    u16 uPWM[4];      /* 四路电机 PWM：[0]M4(右后) [1]M2(右前) [2]M1(左前) [3]M3(左后) */
    u16 uBase_Thrust; /* 基础悬停油门 */
    u16 uThrust;      /* 高度环输出总推力 */
} Power_Ctl_Struct;

extern Power_Ctl_Struct Power_Ctl;

void  vInit_Power_Param(void);
void  vMotor_Power(void);
void  vUpdate_BaseThrust(u16 uHz);
void  vSet_Thrust(float fThrust);

bool  xMotor_IsRPSaturated(void);
bool  xMotor_IsYawSaturated(void);
bool  xMotor_IntegratorsEnabled(void);

float fPower_ComputeVbatScale(float vbat_raw, float *lpf_state, bool in_flight);
float fPower_GetVbatScale(void);
void  vBlackbox_PrintOnBoot(void);

static void svSet_Motor_PWM(float thrust, float fRoll, float fPitch, float fYaw);
static void svReset_Power(void);

#endif /* __CPOWER_CONTROL_H__ */
