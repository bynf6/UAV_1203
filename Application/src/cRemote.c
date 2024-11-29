#include "cRemote.h"

Remote_Struct Remote;			   // 遥控通道值
static Machine Status = WAITING_1; // 遥控解锁状态机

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
		svRemote_Unlock(&Status);
		uCnt = 0;
		return 0;
	}
	// 遥控解锁无人机
	else
	{
		if (!Remote.AUX2)
		{
			if (Q_Alt.sensor.OpticFlow)
				Q_Alt.Mode = HEIGHT;
			else
				Q_Alt.Mode = NORMAL;
		}

		else if (Remote.AUX2 > 0)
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
		if (NRF_Rx_Buf.thr < 1000 && NRF_Rx_Buf.yaw > 3000 && NRF_Rx_Buf.roll > 3000 && NRF_Rx_Buf.pitch < 1000)
			vRemote_Lock();
	}
	return 1;
}

/**
 * @brief 遥控解锁无人机
 *
 * @param Status
 */
static void svRemote_Unlock(Machine *Status)
{
	static uint16_t uCnt = 0;

	switch (*Status) // 解锁状态机
	{
		// 初始化为油门处于最低位
	case WAITING_1: // 等待解锁
	{
		if (NRF_Rx_Buf.thr < 500)
			*Status = WAITING_2;
		break;
	}
		// 油门拉高保持50ms
	case WAITING_2: // 解锁2
	{
		if (NRF_Rx_Buf.thr > 1800)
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
		if (NRF_Rx_Buf.thr < 200) // 拉低油门解锁
			*Status = WORK;		  // 解锁标志位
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
		svReset_State();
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
	svReset_State();
}

/**
 * @brief 初始化控制数据
 *
 */
static void svReset_State(void)
{
	Status = WAITING_1;
	Ctrl_Alt.Fly_State = GROUND;
	Remote.AUX1 = 0;
}

/**
 * @brief 解析遥控器数据，转化为控制值
 *
 */
static void svRemote_Data(void)
{
	//  Yaw遥控值范围-15~+15
	Remote.fYaw = sxUint_To_Float(NRF_Rx_Buf.yaw, Q_Btof.uLim, Q_Btof.uBias, Q_Btof.uRange, Q_Btof.fB_EuS);

	// 油门范围
	Remote.fThr = MOTOR_PWM_MIN + sxUint_To_Float(NRF_Rx_Buf.thr, Q_Btof.uLim, 0, Q_Btof.uRange, Q_Btof.fB_PwS);

	// Roll,Pitch遥控值范围-15~+15
	Remote.fRoll = -sxUint_To_Float(NRF_Rx_Buf.roll, Q_Btof.uLim, Q_Btof.uBias, Q_Btof.uRange, Q_Btof.fB_EuS);
	Remote.fPitch = sxUint_To_Float(NRF_Rx_Buf.pitch, Q_Btof.uLim, Q_Btof.uBias, Q_Btof.uRange, Q_Btof.fB_EuS);

	// 左肩按键跳变，第一次标志位
	static int xLast_AUX1 = 0;
	// 若左肩电压值发生改变
	if (xLast_AUX1 != NRF_Rx_Buf.AUX1)
	{
		Remote.AUX1++;
		// 记录上次左肩电位
		xLast_AUX1 = NRF_Rx_Buf.AUX1;
	}
	// 右肩直接赋值
	Remote.AUX2 = NRF_Rx_Buf.AUX2;

	// 速度区间-100~100cm/s,带死区
	float fVel = sxUint_To_Float(Remote.fThr, Motor_PWM_Range * 0.2, Motor_PWM_Range / 2.0 + MOTOR_PWM_MIN, Motor_PWM_Range, 200);
	vBut_LPF_First(&fVel, 0.3, 1, &Remote.fVelZ);
	// 高度区间100~150cm
	Remote.fPosZ = Remote_Min_Height + ((Remote.fThr - MOTOR_PWM_MIN) * (Remote_Max_Height - Remote_Min_Height) / (MOTOR_PWM_MAX - MOTOR_PWM_MIN));
}

/**
 * @brief uint16_t数据转成float
 *
 * @param uData 输入数据
 * @param uLim 限幅
 * @param uBias 偏置
 * @param uRange 范围
 * @param fScale 缩放比例
 * @return float 返回值
 */
static float sxUint_To_Float(u16 uData, u8 uLim, u16 uBias, u16 uRange, float fScale)
{
	if (abs(uData - uBias) < uLim)
		return 0;
	else
		return (float)(uData - uBias) / uRange * fScale;
}
