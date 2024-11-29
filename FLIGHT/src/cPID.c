/*******************************************************************************
	@file    cStabilizingPID.c
	@version V1.0
	@date    2023.11.04
*******************************************************************************/
#include "cPID.h"

/*************************************************************
 * 串级PID角度环,速度环参数
 **************************************************************/
CTRL_PID_P Q_Rpid, Q_Ppid, Q_Ypid;
CTRL_PID_P Q_GRpid, Q_GPpid, Q_GYpid;

/*************************************************************
 * 世界坐标系下位置环,速度环参数
 **************************************************************/
CTRL_PID_P xPosX_Pid, xPosY_Pid, xPosZ_Pid;
CTRL_PID_P xVelX_Pid, xVelY_Pid, xVelZ_Pid;

/***********************************************************************************************
*						    M2	   机头     M1
							  \	    |     /
							   \	|    /
								\   |   /
								 \  |  /
								  \ | /
								   \|/
					----------------|--------------USB y轴+
								   /|\
								  /	| \
								 /	|  \
								/	|	\
							   /	|    \
							  /     |     \
							M3	     	   M0
								   x轴+
机头朝前时,从Z轴正方向看去,下方向为X轴正方向,右方向为Y轴正方向
从坐标轴正方向看去，逆时针为正，RPY
***********************************************************************************************/

/**************************************************************************
 * vAttitude_PID_Ctl
 * 无人机姿态环串级PID,角度环+速度环
 * 控制无人机自稳飞行
 **************************************************************************/
void vAttitude_PID_Ctl(void)
{
	// 获取无人机姿态期望值,roll,pitch控制角度,yaw控制角速度
	vGet_Attitude(&Q_Alt.fCtrl[0], &Q_Alt.fCtrl[1], &Q_Alt.fCtrl[2]);

	// 角度环(外环) 刷新率及幅值限制20*sin(2*pi*t) 周期2s
	vPID_Control(&Q_Rpid, LIMIT((Q_Alt.fCtrl[0] - Q_Alt.fEu[0]), -xEuler_Err_Limit, xEuler_Err_Limit)); // Roll角度环
	vPID_Control(&Q_Ppid, LIMIT((Q_Alt.fCtrl[1] - Q_Alt.fEu[1]), -xEuler_Err_Limit, xEuler_Err_Limit)); // Pitch角度环

	// 若控制角度大于1度,角度环控制,否则yaw自稳
	if (fabs(Q_Alt.fCtrl[2]) > 1)
	{
		Q_Alt.fEu_init[2] = Q_Alt.fEu[2];
		vPID_Control(&Q_Ypid, LIMIT(Q_Alt.fCtrl[2], -xEuler_Err_Limit, xEuler_Err_Limit)); // Yaw角度环
	}
	else
	{
		float fE = Q_Alt.fEu_init[2] - Q_Alt.fEu[2];
		// 限定yaw的Err范围
		fE = (fE) <= (-180) ? (fE + 360) : ((fE) >= (+180) ? (fE - 360) : (fE));
		vPID_Control(&Q_Ypid, LIMIT(fE, -xEuler_Err_Limit, xEuler_Err_Limit)); // Yaw角度环
	}

	// 角速度环(内环) 刷新率及幅值限制80*sin(2*pi*t) 周期0.5s
	vPID_Control(&Q_GRpid, LIMIT((Q_Rpid.fOut - Q_Alt.fGy[0]), -xOmega_Err_Limit, xOmega_Err_Limit)); // Roll角速度环
	vPID_Control(&Q_GPpid, LIMIT((Q_Ppid.fOut - Q_Alt.fGy[1]), -xOmega_Err_Limit, xOmega_Err_Limit)); // Pitch角速度环
	vPID_Control(&Q_GYpid, LIMIT((Q_Ypid.fOut - Q_Alt.fGy[2]), -xOmega_Err_Limit, xOmega_Err_Limit)); // Yaw角速度环
}

/**
 * @brief 获取无人机姿态环控制量,选择是否需要用无头(有头)模式
 *
 * @param fR roll横滚角控制量
 * @param fP pitch俯仰角控制量
 * @param fY yaw偏航角控制量
 */
void vGet_Attitude(float *fR, float *fP, float *fY)
{
	// 无头模式
	if (Q_Alt.Mode == NORMAL)
	{
		// 世界坐标系下的XY位置偏差分解到无人机Roll、Pitch轴
		float yawRad = (Q_Alt.fEu[2] - Q_Alt.fEu_init[2]) * ATR;
		float cosYaw = cosf(yawRad);
		float sinYaw = sinf(yawRad);
		*fR = (sinYaw * Q_Ppid.fRef + cosYaw * Q_Rpid.fRef);
		*fP = (cosYaw * Q_Ppid.fRef - sinYaw * Q_Rpid.fRef);
	}
	// 有头模式，直接控制无人机的俯仰角
	else
	{
		*fR = Q_Rpid.fRef;
		*fP = Q_Ppid.fRef;
	}
	// 偏航角速度
	*fY = Q_Ypid.fRef;
	// printf("%4.2f %4.2f %4.2f \r\n", Q_Rpid.fRef, Q_Ppid.fRef = 0.9 * Q_Ppid.fRef, Q_Ypid.fRef);
}

/**************************************************************************
 * vSet_Attitude
 * 设置无人机期望角度
 **************************************************************************/
void vSet_Attitude(float fRoll, float fPitch, float fYaw)
{
	Q_Rpid.fRef = 0.9 * Q_Rpid.fRef + 0.1 * -fRoll;
	Q_Ppid.fRef = 0.9 * Q_Ppid.fRef + 0.1 * +fPitch;
	Q_Ypid.fRef = 0.9 * Q_Ypid.fRef + 0.1 * +fYaw;
}

/**************************************************************************
 * ResetAllPID
 * 重置所有pid的数据
 **************************************************************************/
void ResetAllPID(void)
{
	// 重置参数
	vPid_Reset(&Q_Rpid);
	vPid_Reset(&Q_Ppid);
	vPid_Reset(&Q_Ypid);

	vPid_Reset(&Q_GRpid);
	vPid_Reset(&Q_GPpid);
	vPid_Reset(&Q_GYpid);

	vPid_Reset(&xPosZ_Pid);
	vPid_Reset(&xPosX_Pid);
	vPid_Reset(&xPosY_Pid);

	vPid_Reset(&xVelZ_Pid);
	vPid_Reset(&xVelX_Pid);
	vPid_Reset(&xVelY_Pid);
}

/**************************************************************************
 * vPid_Reset
 * 重置PID输出数据
 **************************************************************************/
void vPid_Reset(CTRL_PID_P *pid)
{
	pid->fEx = 0.0f;  // 期望值
	pid->fRef = 0.0f; // 反馈值
	pid->fErr = 0.0f;
	pid->fOut = 0.0f;	   // PID 计算输出
	pid->fErr_last = 0.0f; // 前一个误差
	pid->fD_err = 0.0f;
	pid->fE_Int = 0.0f; // 累计误差
	pid->fKP_Out = 0.0f;
	pid->fKI_Out = 0.0f;
	pid->fKD_Out = 0.0f;
}

/**************************************************************************
 * Set_PID_Param
 * 设置所有pid的数据
 **************************************************************************/
void Set_PID_Param(void)
{
	// 重置所有PID参数
	ResetAllPID();

	/*-------------------------姿态环串级PID参数--------------------------------*/
	// Roll角度环P
	Q_Rpid.fKp = 6.8f;
	Q_Rpid.fKi = 0.6f;
	Q_Rpid.fKd = 0.0f;
	Q_Rpid.fDt = 1.0f / (float)RATE_200_HZ;
	Q_Rpid.fInt_Lim = xInt_Limit;

	// Pit角度环P
	Q_Ppid.fKp = 6.8f;
	Q_Ppid.fKi = 0.6f;
	Q_Ppid.fKd = 0.0f;
	Q_Ppid.fDt = 1.0f / (float)RATE_200_HZ;
	Q_Ppid.fInt_Lim = xInt_Limit;

	// Yaw角度环P
	Q_Ypid.fKp = 8.0f;
	Q_Ypid.fKi = 1.8f;
	Q_Ypid.fKd = 0.0f;
	Q_Ypid.fDt = 1.0f / (float)RATE_200_HZ;
	Q_Ypid.fInt_Lim = xInt_Limit;

	// Roll速度环PID
	Q_GRpid.fKp = 1.08f;
	Q_GRpid.fKi = 0.02f;
	Q_GRpid.fKd = 0.06f;
	Q_GRpid.fDt = 1.0f / (float)RATE_200_HZ;
	Q_GRpid.fInt_Lim = xInt_Limit;

	// Pitch速度环PID
	Q_GPpid.fKp = 1.08f;
	Q_GPpid.fKi = 0.020f;
	Q_GPpid.fKd = 0.06f;
	Q_GPpid.fDt = 1.0f / (float)RATE_200_HZ;
	Q_GPpid.fInt_Lim = xInt_Limit;

	// Yaw速度环PID
	Q_GYpid.fKp = 9.0f;
	Q_GYpid.fKi = 0.1f;
	Q_GYpid.fKd = 0.08f;
	Q_GYpid.fDt = 1.0f / (float)RATE_200_HZ;
	Q_GYpid.fInt_Lim = xInt_Limit * 3;

	/*-------------------------XY轴定点PID参数--------------------------------*/
	// X轴位置环PI
	xPosX_Pid.fKp = 1.38f; // 0.03
	xPosX_Pid.fKi = 0.1f;
	xPosX_Pid.fKd = 0.0f; // 0.005
	xPosX_Pid.fDt = 1.02f / (float)RATE_200_HZ;
	xPosX_Pid.fInt_Lim = xInt_Limit;

	// Y轴位置环PI
	xPosY_Pid.fKp = 1.38f;
	xPosY_Pid.fKi = 0.1f;
	xPosY_Pid.fKd = 0.0f;
	xPosY_Pid.fDt = 1.0f / (float)RATE_200_HZ;
	xPosY_Pid.fInt_Lim = xInt_Limit;

	// X轴速度环PD
	xVelX_Pid.fKp = 0.05f; // 4.6
	xVelX_Pid.fKi = 0.005f;
	xVelX_Pid.fKd = 0.005f; // 0.2
	xVelX_Pid.fDt = 1.0f / (float)RATE_200_HZ;
	xVelX_Pid.fInt_Lim = xInt_Limit;

	// Y轴速度环PD
	xVelY_Pid.fKp = 0.05f; // 4.6
	xVelY_Pid.fKi = 0.005f;
	xVelY_Pid.fKd = 0.005f; // 0.2
	xVelY_Pid.fDt = 1.0f / (float)RATE_200_HZ;
	xVelY_Pid.fInt_Lim = xInt_Limit;

	/*-------------------------Z轴定高PID参数--------------------------------*/
	// Z轴位置环PD
	xPosZ_Pid.fKp = 1.43f;
	xPosZ_Pid.fKi = 0.25f;
	xPosZ_Pid.fKd = 0.0f;
	xPosZ_Pid.fDt = 1.0f / (float)RATE_200_HZ;
	xPosZ_Pid.fInt_Lim = xInt_Limit;

	// Z轴速度环PID
	xVelZ_Pid.fKp = 2.32f;
	xVelZ_Pid.fKi = 0.10f;
	xVelZ_Pid.fKd = 0.09f;
	xVelZ_Pid.fDt = 1.0f / (float)RATE_200_HZ;
	xVelZ_Pid.fInt_Lim = xInt_Limit;
}

// 将PID参数写入flash
void vWrite_PID_Param(void)
{
	float uPID_param_buf[] = {
		// Roll角度环P
		6.8f,
		0.6f,
		0.0f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,

		// Pit角度环P
		6.8f,
		0.6f,
		0.0f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,

		// Yaw角度环P
		8.0f,
		1.8f,
		0.0f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,

		// Roll速度环PID
		1.08f,
		0.02f,
		0.06f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,

		// Pitch速度环PID
		1.08f,
		0.020f,
		0.06f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,

		// Yaw速度环PID
		9.0f,
		0.1f,
		0.08f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit * 3,

		// X轴位置环PI
		1.38f,
		0.1f,
		0.0f,
		1.02f / (float)RATE_200_HZ,
		xInt_Limit,

		// Y轴位置环PI
		1.38f,
		0.1f,
		0.0f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,

		// X轴速度环PD
		0.32f,
		0.015f,
		0.02f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,

		// Y轴速度环PD
		0.32f,
		0.015f,
		0.02f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,

		/*-------------------------Z轴定高PID参数--------------------------------*/
		// Z轴位置环PD
		1.53f,
		0.25f,
		0.0f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,

		// Z轴速度环PID
		1.12f,
		0.10f,
		0.09f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,
	};
	xFlashWriteFloat(ADDR_FLASH_PAGE_63, &uPID_param_buf[0], PID_Param_number);
}

// 从flash读取PID参数
void vGet_PID_Param(void)
{
	float uPID_param_buf[] = {
		// Roll角度环P
		6.8f,
		0.6f,
		0.0f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,

		// Pit角度环P
		6.8f,
		0.6f,
		0.0f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,

		// Yaw角度环P
		8.0f,
		1.8f,
		0.0f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,

		// Roll速度环PID
		1.08f,
		0.02f,
		0.06f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,

		// Pitch速度环PID
		1.08f,
		0.020f,
		0.06f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,

		// Yaw速度环PID
		9.0f,
		0.1f,
		0.08f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit * 3,

		// X轴位置环PI
		1.38f,
		0.1f,
		0.0f,
		1.02f / (float)RATE_200_HZ,
		xInt_Limit,

		// Y轴位置环PI
		1.38f,
		0.1f,
		0.0f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,

		// X轴速度环PD
		0.32f,
		0.015f,
		0.02f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,

		// Y轴速度环PD
		0.32f,
		0.015f,
		0.02f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,

		/*-------------------------Z轴定高PID参数--------------------------------*/
		// Z轴位置环PD
		1.53f,
		0.25f,
		0.0f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,

		// Z轴速度环PID
		1.12f,
		0.10f,
		0.09f,
		1.0f / (float)RATE_200_HZ,
		xInt_Limit,
	};
	float fReadBuf[PID_Param_number] = {0};
	xFlashWriteFloat(ADDR_FLASH_PAGE_63, &uPID_param_buf[0], PID_Param_number);
	xFlashReadFloat(PID_Param_Addr, &fReadBuf[0], PID_Param_number);
	for (int i = 0; i < PID_Param_number; i++)
	{
		if (fReadBuf[0] != uPID_param_buf[0])
			printf("Err\n");
		else
			printf("%4.4f", fReadBuf[0]);
		((i + 1) % 5 == 0) ? printf("\n") : printf(" ");
	}
}
