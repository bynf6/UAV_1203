/*******************************************************************************
	@file    wControl.c
	@version V1.0
	@date    2022.03.04
*******************************************************************************/
#include <math.h>
#include "wMode_control.h"

// 参考信号大地坐标下的xyz位置设置
__PosCtrl__ Ctrl_Alt = {
	.Fly_State = GROUND,
};

/**************************************************************************
 * vMode_Controller
 * 无人机工作模式，不同工作模式实现不同控制效果
 **************************************************************************/
void vMode_Controller(void)
{
	// 高度控制流程
	vFly_State_Mode();
	// 当前无人机状态判断
	switch (Q_Alt.Mode)
	{

	// 遥控器定高定点模式
	case HEIGHT:
		vSet_Pos_Ctl(true);
		vPos_Controller();
		break;

	// 遥控器直接控制姿态角
	case NORMAL:
		vSet_Attitude(Q_PW.fRemote_Roll, Q_PW.fRemote_Pitch, Q_PW.fRemote_Yaw);
		break;
		// 路径跟踪模式
	case TRACKING:
		vSet_Pos_Ctl(true);
		break;

	default:
		Ctrl_Alt.fGround_Pos[X] = xGet_Pos(X), Ctrl_Alt.fGround_Pos[Y] = xGet_Pos(Y);

		break;
	}
}

/**************************************************************************
 * vPos_Controller
 * 遥控器进入位置控制模式
 * 遥控器控制无人机的位置，在当前位置作为(0,0)点，XY轴的限制范围内飞行
 **************************************************************************/
void vPos_Controller(void)
{
	// XY轴位置区间-120~120
	Ctrl_Alt.fEx_Pos[X] = Q_PW.fRemote_Pitch * 8;
	Ctrl_Alt.fEx_Pos[Y] = Q_PW.fRemote_Roll * 8;
	// 设置当前位置
	vSet_PosXY(Ctrl_Alt.fGround_Pos[X] + Ctrl_Alt.fEx_Pos[X], Ctrl_Alt.fGround_Pos[Y] + Ctrl_Alt.fEx_Pos[Y]);
}

/*********************************************************************************
 * vFly_State_Mode
 * 无人机飞行状态模式切换
 *********************************************************************************/
void vFly_State_Mode(void)
{

	switch (Ctrl_Alt.Fly_State)
	{
	// 地面状态
	case GROUND:
		vSet_Height(0);
		// 若左肩按下，一键起飞
		if (Q_PW.AUX1)
		{
			// 设置一键起飞高度
			Ctrl_Alt.fClick_High = Q_PW.fRemote_PosZ;
			Ctrl_Alt.Fly_State = TAKE_OFF;
			Q_PW.AUX1 = 0;
		}
		break;

	// 起飞状态下，速度环驱动无人机达到指定高度，进入定高模式
	case TAKE_OFF:
		vSet_Height_Ctl(false);
		Ctrl_Alt.fEx_Vel[Z] = MAX_Vel;
		// 若到达指定高度，进入飞行模式
		if (xGet_Pos(Z) > Ctrl_Alt.fClick_High - 20)
		{
			vSet_Height_Ctl(true);
			Ctrl_Alt.Fly_State = FLYING;
			vSet_Height(Q_PW.fRemote_PosZ);
		}

		break;

	// 飞行状态下，无人机进入定高模式
	case FLYING:
		// 若高度大于150cm,限高
		if (xGet_Pos(Z) > Remote_Limit_Height)
		{
			Ctrl_Alt.Fly_State = LANDING;
		}
		// 高度环控制100~150cm间
		else
		{
			vSet_Height(Q_PW.fRemote_PosZ);
		}

		// 若再次按下左肩按键，进入降落模式
		if (Q_PW.AUX1)
		{
			vSet_Height_Ctl(false);
			Ctrl_Alt.Fly_State = LANDING;
			Q_PW.AUX1 = 0;
		}
		break;

	// 降落状态
	case LANDING:
		Ctrl_Alt.fEx_Vel[Z] = xGet_Vel(Z) - 20;
		vSet_Height_Ctl(false);
		// 降落时,碰撞地面,加速度大于0代表落地,进入自锁模式(近地效应气压计值会突增)
		if ((fabs(xGet_Acc(Z)) > 300.0f && xGet_Pos(Z) < 30) || fabs(xGet_Acc(Z)) > 650.0f)
			vRemote_Lock();
		break;

	default:
		break;
	}
}

/*********************************************************************************
 * vHeight_PID_Ctl
 * 无人机Z轴串级PID控制，位置环+速度环
 *********************************************************************************/
void vHeight_PID_Ctl(void)
{
	/*-----------------------------------Z轴位置环---------------------------------------*/
	if (xGet_Height_Ctl_Mode())
	{
		vPID_Control(&xPosZ_Pid, xPosZ_Pid.fRef - xGet_Pos(Z)); // Z轴位置环定高
		xVelZ_Pid.fRef = xPosZ_Pid.fOut;						// 输出限幅
	}
	else
		xVelZ_Pid.fRef = Ctrl_Alt.fEx_Vel[Z];

	/*-----------------------------Z轴速度环,直接控制速度---------------------------------*/
	vPID_Control(&xVelZ_Pid, LIMIT(xVelZ_Pid.fRef - xGet_Vel(Z), -Vel_Err_Limit, +Vel_Err_Limit));

	/*---------------------------更新油门,基础油门 + PID值-------------------------------*/
	vSet_Thr(LIMIT(xVelZ_Pid.fOut, -300, 300) + Q_PW.fBase_Thrust);
}

/**************************************************************************
 * vPosXY_PID_Ctl
 * 无人机XY轴串级PID控制，位置环+速度环
 **************************************************************************/
void vPosXY_PID_Ctl(void)
{
	/*-----------------------------------XY轴位置环---------------------------------------*/
	// 若采用位置环控制
	if (xGet_Pos_Ctl_Mode())
	{
		// 位置环输出
		vPID_Control(&xPosX_Pid, xPosX_Pid.fRef - xGet_Pos(X));
		vPID_Control(&xPosY_Pid, xPosY_Pid.fRef - xGet_Pos(Y));

		xVelX_Pid.fRef = xPosX_Pid.fOut;
		xVelY_Pid.fRef = xPosY_Pid.fOut;
	}
	else
	{
		xVelX_Pid.fRef = Ctrl_Alt.fEx_Vel[X];
		xVelY_Pid.fRef = Ctrl_Alt.fEx_Vel[Y];
	}
	// xGet_Pos_Ctl_Mode() ? true : false;
	/*-----------------------------------XY轴速度环---------------------------------------*/
	vPID_Control(&xVelX_Pid, LIMIT(xVelX_Pid.fRef - xGet_Vel(X), -Vel_Err_Limit, Vel_Err_Limit));
	vPID_Control(&xVelY_Pid, LIMIT(xVelY_Pid.fRef - xGet_Vel(Y), -Vel_Err_Limit, Vel_Err_Limit));

	// 配置三轴分量
	vSet_Attitude(xVelY_Pid.fOut, xVelX_Pid.fOut, Q_PW.fRemote_Yaw);
}

/**************************************************************************
 * vSet_Height
 * 设置无人机Z轴高度
 **************************************************************************/
void vSet_Height(float fEx_Height)
{
	xPosZ_Pid.fRef = fEx_Height;
}

/**************************************************************************
 * vSet_PosXY
 * 设置无人机位置坐标
 **************************************************************************/
void vSet_PosXY(float fEx_PosX, float fEx_PosY)
{
	// 设置定点位置
	xPosX_Pid.fRef = fEx_PosX;
	xPosY_Pid.fRef = fEx_PosY;
}

/**************************************************************************
 * xGet_FLYState
 * 返回无人机的飞行状态
 * GROUND处于地面, TAKE_OFF上升状态,FLYING处于空中,LANDING降落
 **************************************************************************/
enum flyState xGet_FLYState(void)
{
	return Ctrl_Alt.Fly_State;
}

/**************************************************************************
 * xReadyToFly
 * 获取无人机当前状态
 * 返回值：0自锁状态，1正常可飞行状态
 **************************************************************************/
bool xReadyToFly(void)
{
	if (Q_Alt.Mode == LOCK)
		return false;
	else
		return true;
}

/**
 * @brief 获取当前坐标到目标坐标的偏航角误差
 *
 * @param fEx_PosX 目标x
 * @param fEx_PosY 目标y
 * @return float 偏航角误差
 */
float xGet_Angle(float fEx_PosX, float fEx_PosY)
{
	float delta_X = xGet_Pos(X) - fEx_PosX * 100;
	float delta_Y = xGet_Pos(Y) - fEx_PosY * 100;
	float Err_yaw = atan2f(delta_Y, delta_X) * RTA;
	return Err_yaw;
}
/**
 * @brief 设置为位置环控制
 *
 * @param Mode true位置环，false速度环
 */
void vSet_Height_Ctl(bool Mode)
{
	Ctrl_Alt.Height_FLAG = Mode;
}

/**
 * @brief 获取当前高度控制模式
 *
 * @return true 位置环
 * @return false 速度环
 */
bool xGet_Height_Ctl_Mode(void)
{
	return Ctrl_Alt.Height_FLAG;
}

/**
 * @brief 设置位置控制模式
 *
 * @param Mode true位置环，false速度环
 */
void vSet_Pos_Ctl(bool Mode)
{
	Ctrl_Alt.Pos_FLAG = Mode;
}

/**
 * @brief 获取当前位置控制模式
 *
 * @return true XY轴位置控制
 * @return false XY轴姿态控制
 */
bool xGet_Pos_Ctl_Mode(void)
{
	return Ctrl_Alt.Pos_FLAG;
}
