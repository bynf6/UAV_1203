/*******************************************************************************
	@file    cPower.c
	@version V1.0
	@date    2023.11.19
*******************************************************************************/
#include <math.h>
#include "cPower_control.h"

// 油门,电机PWM参数存储
UAV_Power_Struct UAV_Power;

void vInit_Power_Param(void)
{
	UAV_Power.uBase_Thrust = MOTOR_PWM_MIN + 570;
}

/**
 * @brief 控制电机输出
 *
 */
void vMotor_Power(void)
{
	// 若在可飞行状态，控制电机输出
	if (xReadyToFly() && xGet_FLYState() != GROUND)
		svSet_Motor_PWM(UAV_Power.uThrust, Q_GRpid.fOut, Q_GPpid.fOut, Q_GYpid.fOut);
	// 若自锁状态
	else
	{
		vSet_Attitude(0, 0, 0);
		vSet_Thrust(MOTOR_PWM_MIN);
		svReset_Power(); // 重置电机值
		vSet_PWM(&UAV_Power.uPWM[0]);
	}
}

/**
 * @brief 将PWM数值分配到4个电机上
 *
 * @param thrust 油门
 * @param fRoll 横滚轴输出PWM
 * @param fPitch 俯仰轴输出PWM
 * @param fYaw 偏航轴输出PWM
 */
static void svSet_Motor_PWM(float thrust, float fRoll, float fPitch, float fYaw)
{
	// 串级PID输出限幅
	fRoll = LIMIT(fRoll, -RPY_LIMIT, RPY_LIMIT);
	fPitch = LIMIT(fPitch, -RPY_LIMIT, RPY_LIMIT);
	fYaw = LIMIT(fYaw, -2 * RPY_LIMIT, 2 * RPY_LIMIT);

	thrust = LIMIT(thrust, MOTOR_PWM_MIN, MOTOR_PWM_MAX - LIMIT(fabs(fRoll) + fabs(fPitch) + fabs(fYaw), 0, Motor_PWM_Range / 2.0f + MOTOR_PWM_MIN));
	UAV_Power.uPWM[0] = LIMIT((int16_t)(thrust - fRoll + fPitch - fYaw), MOTOR_PWM_MIN, MOTOR_PWM_MAX);
	UAV_Power.uPWM[1] = LIMIT((int16_t)(thrust - fRoll - fPitch + fYaw), MOTOR_PWM_MIN, MOTOR_PWM_MAX);
	UAV_Power.uPWM[2] = LIMIT((int16_t)(thrust + fRoll - fPitch - fYaw), MOTOR_PWM_MIN, MOTOR_PWM_MAX);
	UAV_Power.uPWM[3] = LIMIT((int16_t)(thrust + fRoll + fPitch + fYaw), MOTOR_PWM_MIN, MOTOR_PWM_MAX);

	vSet_PWM(&UAV_Power.uPWM[0]); // 将PWM数值分配到4个电机上
}

/**
 * @brief 电机油门值置零
 *
 */
static void svReset_Power(void)
{
	UAV_Power.uPWM[0] = MOTOR_PWM_MIN;
	UAV_Power.uPWM[1] = MOTOR_PWM_MIN;
	UAV_Power.uPWM[2] = MOTOR_PWM_MIN;
	UAV_Power.uPWM[3] = MOTOR_PWM_MIN;

	vSet_PWM(&UAV_Power.uPWM[0]);
}

/**
 * @brief 油门限幅，最大只允许到80%
 *
 * @param fThr
 */
void vSet_Thrust(float fThrust)
{
	UAV_Power.uThrust = LIMIT(fThrust, MOTOR_PWM_MIN, 0.8 * Motor_PWM_Range + MOTOR_PWM_MIN);
}

/**
 * @brief 更新基础油门，重置Z轴串级PID数值累计数值
 *
 * @param uHz
 */
void vUpdate_BaseThrust(u16 uHz)
{
	static u16 uCnt;
	// 若处于飞行模式
	if (xGet_FLYState() == FLYING)
		// 若Z轴速度小于10cm/s维持5秒,更新悬停基础油门
		if (fabs(xGet_Vel(Z)) < 10.0f)
		{
			uCnt++;
			if (uCnt == uHz * 5)
			{
				uCnt = 0;
				// 更新基础油门，重置Z轴速度环输出
				UAV_Power.uBase_Thrust = UAV_Power.uThrust;
				xPosZ_Pid.fE_Int = 0;
				xVelZ_Pid.fE_Int = 0;
			}
		}
		else
			uCnt = 0;
	else
		return;
}
