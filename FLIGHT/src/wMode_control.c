/*******************************************************************************
	@file    wControl.c
	@version V1.0
	@date    2022.03.04
*******************************************************************************/
#include "wMode_control.h"

// 无人机位置控制
__PosCtrl__ Ctrl_Alt;

/**
 * @brief 不同工作模式下控制无人机飞行
 *
 */
void vMode_Controller(void)
{
	// 高度控制状态机
	if (Q_Alt.Mode != LOCK)
		svFly_State_Mode();
	// 当前无人机状态判断
	switch (Q_Alt.Mode)
	{

	// 遥控器定高定点模式
	case HEIGHT:
		svSet_Pos_Ctl(true);
		svPos_Controller();
		break;

	// 遥控器直接控制姿态角
	case NORMAL:
		vSet_Attitude(Remote.fRoll, Remote.fPitch, Remote.fYaw);
		break;

	// 路径跟踪模式
	case TRACKING:
		svSet_Pos_Ctl(true);
		break;

	default:
		break;
	}
}

/**
 * @brief 位置控制模式
 *
 */
static void svPos_Controller(void)
{
	// XY轴位置区间
	Ctrl_Alt.fEx_Pos[X] = Remote.fPitch * 8;
	Ctrl_Alt.fEx_Pos[Y] = Remote.fRoll * 8;
	// 设置当前位置
	vSet_PosXY(Ctrl_Alt.fStay_Pos[X] + Ctrl_Alt.fEx_Pos[X], Ctrl_Alt.fStay_Pos[Y] + Ctrl_Alt.fEx_Pos[Y]);
	Ctrl_Alt.fEx_Vel[X] = Remote.fPitch * 8;
	Ctrl_Alt.fEx_Vel[Y] = Remote.fRoll * 8;
}

/**
 * @brief 无人机起飞状态控制，只控制Z轴高度
 *
 */
static void svFly_State_Mode(void)
{

	switch (Ctrl_Alt.Fly_State)
	{
	// 地面状态
	case GROUND:
		Ctrl_Alt.fEx_Pos[Z] = 0;
		Ctrl_Alt.fClick_Height = 100;											  // 设置一键起飞高度
		Ctrl_Alt.fStay_Pos[X] = xGet_Pos(X), Ctrl_Alt.fStay_Pos[Y] = xGet_Pos(Y); // 记录地面位置
		// 若左肩按下，一键起飞
		if (Remote.AUX1)
		{
			Ctrl_Alt.Fly_State = TAKE_OFF;
			Remote.AUX1 = 0;
		}
		break;

	// 起飞状态
	case TAKE_OFF:
		// 目标高度总是比当前高度高，位置环控制抬升
		svSet_Height_Ctl(true);
		Ctrl_Alt.fEx_Pos[Z] = xGet_Pos(Z) + 20;
		// 若到达指定高度，进入飞行模式
		if (xGet_Pos(Z) > Ctrl_Alt.fClick_Height - 20)
			Ctrl_Alt.Fly_State = FLYING;

		break;

	// 飞行状态下，无人机进入定高模式
	case FLYING:
		// 高度环控制无人机在100~150cm区间
		// 设置期望飞行高度
		Ctrl_Alt.fEx_Pos[Z] = Remote.fPosZ;
		// 若高度大于170cm,限高
		if (xGet_Pos(Z) > Remote_Limit_Height)
			Ctrl_Alt.Fly_State = LANDING;

		// 若再次按下左肩按键，进入降落模式
		if (Remote.AUX1)
		{
			Ctrl_Alt.Fly_State = LANDING;
			Remote.AUX1 = 0;
		}
		break;

	// 降落状态
	case LANDING:
		svSet_Height_Ctl(true);
		Ctrl_Alt.fEx_Pos[Z] = xGet_Pos(Z) - 30;
		// 降落时,碰撞地面,加速度大于0代表落地,进入自锁模式(近地效应气压计值会突增)
		if ((fabs(xGet_Acc(Z)) > 300.0f && xGet_Pos(Z) < 30) || fabs(xGet_Acc(Z)) > 550.0f)
			vUAV_Lock();
		break;

	default:
		vUAV_Lock();
		break;
	}
	// 设置当前期望高度
	svSet_Height(Ctrl_Alt.fEx_Pos[Z]);
}

/**
 * @brief 无人机Z轴双PID控制
 *
 */
void vHeight_PID_Ctl(void)
{
	/*-----------------------------------Z轴位置环---------------------------------------*/
	if (sxGet_Height_Ctl_Mode())
	{
		vPID_Control(&xPosZ_Pid, LIMIT(xPosZ_Pid.fRef - xGet_Pos(Z), -Pos_Err_Limit, +Pos_Err_Limit)); // Z轴位置环定高
		xVelZ_Pid.fRef = xPosZ_Pid.fOut;															   // 输出限幅
	}
	else
		xVelZ_Pid.fRef = Ctrl_Alt.fEx_Vel[Z];

	/*-----------------------------Z轴速度环,直接控制速度---------------------------------*/
	vPID_Control(&xVelZ_Pid, LIMIT(xVelZ_Pid.fRef - xGet_Vel(Z), -Vel_Err_Limit, +Vel_Err_Limit));

	/*---------------------------更新油门,基础油门 + PID值-------------------------------*/
	vSet_Thrust(LIMIT(xVelZ_Pid.fOut, -300, 300) + Power_Ctl.uBase_Thrust);
}

/**
 * @brief 无人机XY轴双PID控制
 *
 */
void vPosXY_PID_Ctl(void)
{
	/*-----------------------------------XY轴位置环---------------------------------------*/
	// 若采用位置环控制
	if (sxGet_Pos_Ctl_Mode())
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
	/*-----------------------------------XY轴速度环---------------------------------------*/
	vPID_Control(&xVelX_Pid, LIMIT(xVelX_Pid.fRef - xGet_Vel(X), -Vel_Err_Limit, Vel_Err_Limit));
	vPID_Control(&xVelY_Pid, LIMIT(xVelY_Pid.fRef - xGet_Vel(Y), -Vel_Err_Limit, Vel_Err_Limit));

	// 配置三轴分量
	vSet_Attitude(xVelY_Pid.fOut, xVelX_Pid.fOut, Remote.fYaw);
}

/**
 * @brief 无人机Z轴高度期望
 *
 * @param fEx_Height Z轴高度
 */
static void svSet_Height(float fEx_Height)
{
	xPosZ_Pid.fRef = fEx_Height;
}

/**
 * @brief 无人机期望位置坐标
 *
 * @param fEx_PosX
 * @param fEx_PosY
 */
void vSet_PosXY(float fEx_PosX, float fEx_PosY)
{
	xPosX_Pid.fRef = fEx_PosX;
	xPosY_Pid.fRef = fEx_PosY;
}

/**
 * @brief 获取当前无人机飞行状态
 *
 * @return enum flyState
 */
enum flyState xGet_FLYState(void)
{
	return Ctrl_Alt.Fly_State;
}

/**
 * @brief 锁定无人机
 *
 */
void vUAV_Lock(void)
{
	Q_Alt.Mode = LOCK;
	Ctrl_Alt.Fly_State = GROUND;
	Track_path.Cnt = 5;
}
/**
 * @brief 查询无人机是否准备飞行
 *
 * @return true
 * @return false
 */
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
static void svSet_Height_Ctl(bool Mode)
{
	Ctrl_Alt.Height_FLAG = Mode;
}

/**
 * @brief 获取当前高度控制模式
 *
 * @return true 位置环
 * @return false 速度环
 */
static bool sxGet_Height_Ctl_Mode(void)
{
	return Ctrl_Alt.Height_FLAG;
}

/**
 * @brief 设置位置控制模式
 *
 * @param Mode true位置环，false速度环
 */
static void svSet_Pos_Ctl(bool Mode)
{
	Ctrl_Alt.Pos_FLAG = Mode;
}

/**
 * @brief 获取当前位置控制模式
 *
 * @return true XY轴位置控制
 * @return false XY轴姿态控制
 */
static bool sxGet_Pos_Ctl_Mode(void)
{
	return Ctrl_Alt.Pos_FLAG;
}
