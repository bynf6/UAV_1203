#include "cRemote.h"
#include "cNRF24l01.h"

_Remote Remote; // 遥控通道值
static Remote_Machine Status = WAITING_1; // 遥控解锁状态机

/**
 * @brief 遥控数据解析，控制无人机
 *
 * @param uHz
 * @return int
 */
int xRC_Data_Anl(u16 uHz)
{
	static uint16_t uCnt = 0;

	// 遥控数据转化为控制数据
	svRemote_Data();

	//  无人机自锁模式
	if (Q_Alt.Mode == LOCK)
	{
		// 解锁数据解析
		vRemote_Unlock(&Status);
		uCnt = 0;
		return 0;
	}
	// 遥控解锁无人机
	else
	{
		if (!Q_PW.AUX2)
		{
			if (Q_Alt.sensor.OpticFlow)
				Q_Alt.Mode = HEIGHT;
			else
				Q_Alt.Mode = NORMAL;
		}

		else if (Q_PW.AUX2 > 0)
			// 右肩按下则进入轨迹跟踪，再按左肩返回正常模式
			Q_Alt.Mode = TRACKING;

		// 地面状态，10s未启动则重新进入自锁
		if (xGet_FLYState() == GROUND)
		{
			uCnt++;
			if (uCnt == uHz * 10)
			{
				uCnt = 0;
				vRemote_Lock();
			}
		}
		else
			uCnt = 0;

		// 双遥杆内八锁定飞机,自锁
		if (Remote.thr < 1000 && Remote.yaw > 3000 && Remote.roll > 3000 && Remote.pitch < 1000)
			vRemote_Lock();
	}
	return 1;
}

/**
 * @brief 遥控解锁无人机
 *
 * @param Status
 */
void vRemote_Unlock(Remote_Machine *Status)
{
	static uint16_t uCnt = 0;

	switch (*Status) // 解锁状态机
	{
		// 初始化为油门处于最低位
	case WAITING_1: // 等待解锁
	{
		if (Remote.thr < 500)
			*Status = WAITING_2;
		break;
	}
		// 油门拉高保持50ms
	case WAITING_2: // 解锁2
	{
		if (Remote.thr > 1800)
		{
			uCnt++;
			vTaskDelay(10);
			if (uCnt > 5) // 最高油门需保持50ms以上
			{
				uCnt = 0;
				*Status = WAITING_3;
			}
		}
		else
			uCnt = 0;
		break;
	}
		// 迅速将油门拉低
	case WAITING_3: // 解锁3
	{
		if (Remote.thr < 200) // 拉低油门解锁
			*Status = WORK;	  // 解锁标志位
		else
		{
			vTaskDelay(100);
			uCnt++;
			if (uCnt > 5)
			{
				uCnt = 0;
				*Status = WAITING_1;
			}
		}
		break;
	}

		// 遥控器进入工作状态
	case WORK:
	{
		vTaskDelay(100);
		Q_Alt.Mode = NORMAL;
		*Status = WAITING_1;
		vReset_State();
		break;
	}

	default:
		break;
	}
}

/**
 * @brief 锁定无人机
 *
 */
void vRemote_Lock(void)
{
	Q_Alt.Mode = LOCK;
	vReset_State();
}


/**
 * @brief 解析遥控器数据，转化为控制值
 *
 */
static void svRemote_Data(void)
{
	// 左肩按键跳变，第一次标志位
	static int xLast_AUX1 = 0;
	//  Yaw遥控值范围-15~+15
	Q_PW.fRemote_Yaw = xInt_To_Float(Remote.yaw, Q_Btof.uLim, Q_Btof.uBias, Q_Btof.uRange, Q_Btof.fB_EuS);

	// 油门范围0~1000
	Q_PW.fRemote_Thr = MOTOR_PWM_MIN + xInt_To_Float(Remote.thr, Q_Btof.uLim, 0, Q_Btof.uRange, Q_Btof.fB_PwS);
	//	s16 sPWM[4]={Q_PW.fRemote_Thr,Q_PW.fRemote_Thr,Q_PW.fRemote_Thr,Q_PW.fRemote_Thr};
	//  vPWM_Set(&sPWM[0]); // 将PWM数值分配到4个电机上
	// Roll,Pitch遥控值范围-15~+15
	Q_PW.fRemote_Roll = -xInt_To_Float(Remote.roll, Q_Btof.uLim, Q_Btof.uBias, Q_Btof.uRange, Q_Btof.fB_EuS);
	Q_PW.fRemote_Pitch = xInt_To_Float(Remote.pitch, Q_Btof.uLim, Q_Btof.uBias, Q_Btof.uRange, Q_Btof.fB_EuS);

	// 若左肩电压值发生改变
	if (xLast_AUX1 != Remote.AUX1)
	{
		Q_PW.AUX1++;
		// 记录上次左肩电位
		xLast_AUX1 = Remote.AUX1;
	}
	// 右肩直接赋值
	Q_PW.AUX2 = Remote.AUX2;

	// 速度区间-50~50cm/s,带死区
	float fVel = sxThr_to_Vel(Q_PW.fRemote_Thr);
	vBut_LPF_First(&fVel, 0.3, 1, &Q_PW.fRemote_VelZ);
	// 高度区间100~150cm
	Q_PW.fRemote_PosZ = Remote_Min_Height +
						((Q_PW.fRemote_Thr - MOTOR_PWM_MIN) *
						 (Remote_Max_Height - Remote_Min_Height) /
						 (MOTOR_PWM_MAX - MOTOR_PWM_MIN));
}

/**
 * @brief 初始化控制数据
 *
 */
void vReset_State(void)
{
	Status = WAITING_1;
	Ctrl_Alt.Fly_State = GROUND;
	Q_PW.AUX1 = 0;
}

/**
 * @brief 油门值转速度
 *
 * @param fThr
 * @return float
 */
static float sxThr_to_Vel(float fThr)
{
	// 0~1000转变为-100~100
	float fValue = 0.2 * (fThr - (MOTOR_PWM_MIN + MOTOR_PWM_MAX) / 2.0f);
	return fValue;
}
