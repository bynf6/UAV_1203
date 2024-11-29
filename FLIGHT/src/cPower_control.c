/*******************************************************************************
	@file    cPower.c
	@version V1.0
	@date    2023.11.19
*******************************************************************************/
#include <math.h>
#include "wSystem.h"

#include "cPower_control.h"
#include "wMode_control.h"
#include "cPID.h"

// 油门,电机PWM参数存储
QUAV_POWER_P Q_PW;

void vInit_Power_Param(void)
{
	Q_PW.fBase_Thrust = MOTOR_PWM_MIN + 570;
}

/**************************************************************************
 * vMotor_Power
 * 输出PWM控制电机
 **************************************************************************/
void vMotor_Power(void)
{
	if (xReadyToFly() && xGet_FLYState() != GROUND) // 若在可飞行状态，控制电机输出
		vMotor_PWM_SET(Q_PW.fThrust, Q_GRpid.fOut, Q_GPpid.fOut, Q_GYpid.fOut);
	else // 若自锁状态
	{
		// ResetAllPID();// 重置PID参数
		vSet_Attitude(0, 0, 0);
		vSet_Thr(MOTOR_PWM_MIN);
		vReset_Power(); // 重置电机值
		vPWM_Set(&Q_PW.sM_PWM[0]);
	}
}

/**************************************************************************
 * vMotor_PWM_SET
 * 设置电机参数，输入：油门，欧拉角
 * 将PWM数值分配到4个电机上
 **************************************************************************/
void vMotor_PWM_SET(float thrust, float fRoll, float fPitch, float fYaw)
{
	float fR, fP, fY;
	// 输出限幅
	fR = LIMIT(fRoll, -RPY_LIMIT, RPY_LIMIT);
	fP = LIMIT(fPitch, -RPY_LIMIT, RPY_LIMIT);
	fY = LIMIT(fYaw, -RPY_LIMIT * 2, 2 * RPY_LIMIT);

	thrust = LIMIT(thrust, MOTOR_PWM_MIN, MOTOR_PWM_MAX - LIMIT(fabs(fR) + fabs(fP) + fabs(fY), 0, MOTOR_PWM_MAX / 2.0f));
	Q_PW.sM_PWM[0] = (int16_t)(thrust - fR + fP - fY);
	Q_PW.sM_PWM[1] = (int16_t)(thrust - fR - fP + fY);
	Q_PW.sM_PWM[2] = (int16_t)(thrust + fR - fP - fY);
	Q_PW.sM_PWM[3] = (int16_t)(thrust + fR + fP + fY);

	vPWM_Set(&Q_PW.sM_PWM[0]); // 将PWM数值分配到4个电机上
}

/**************************************************************************
 * vReset_Power
 * 电机油门值清零
 **************************************************************************/
void vReset_Power(void)
{
	Q_PW.sM_PWM[0] = MOTOR_PWM_MIN;
	Q_PW.sM_PWM[1] = MOTOR_PWM_MIN;
	Q_PW.sM_PWM[2] = MOTOR_PWM_MIN;
	Q_PW.sM_PWM[3] = MOTOR_PWM_MIN;
}

/**************************************************************************
 * vSet_Thr
 * 设置油门，限幅0-800
 **************************************************************************/
void vSet_Thr(float fThr)
{
	Q_PW.fThrust = LIMIT(fThr, MOTOR_PWM_MIN, MOTOR_PWM_MAX - 200);
}

/**************************************************************************
 * vUpdate_BaseThrust
 * 基础油门更新
 **************************************************************************/
void vUpdate_BaseThrust(u16 uHz)
{
	// 若处于飞行模式
	if (xGet_FLYState() == FLYING)
		// 若Z轴速度小于10cm/s维持5秒,更新悬停基础油门
		if (fabs(xGet_Vel(Z)) < 10.0f)
		{
			Q_PW.Cnt++;
			if (Q_PW.Cnt == uHz * 5)
			{
				Q_PW.Cnt = 0;
				// 更新基础油门，重置Z轴速度环输出
				Q_PW.fBase_Thrust = Q_PW.fThrust;
				xPosZ_Pid.fE_Int = 0;
				xVelZ_Pid.fE_Int = 0;
			}
		}
		else
			Q_PW.Cnt = 0;
	else
		return;
}
