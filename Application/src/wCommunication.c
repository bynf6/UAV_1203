#include "wCommunication.h"

u8 Get_PID[4] = {0}; // 修改PID参数标志位，调试用，可以用信号量代替

static u8 suTxBuf[COM_TX_WIDTH];	 // 串口上传数组
static u8 suANO_Tx_PID_Flag = 0;	 // 发送标志位
static u8 guFHead[2] = {0xAA, 0xAA}; // 帧头飞控->上位机
static u8 guANO_Head_Len = 4;		 // 帧头2个加1个功能字加1位数据长度
u8 FHead[2] = {0xAA, 0xAF};			 // 帧头上位机->飞控

QUAV_BTOF_P Q_Btof = {
	.fB_PidS = 0.001, // pid变换因子
	.fB_EuS = 30,	  // 欧拉角变换因子
	.fB_PwS = 1000,	  // 动力变换因子
	.uLim = 100,	  // 整数型输入门限
	.uBias = 2048,	  // 整数型输入偏置
	.uRange = 4096,	  // 整数型输入范围
	.fB_QuatS = 1,	  // Quat变换因子

};

QUAV_FTOB_P Q_Ftob = {
	.fF_PidS = 1000, // FtoB Pid系数变换因子
	.fF_PwS = 100,	 // FtoB电压变换因子
	.fF_AcS = 1,	 // FtoB加速度变换因子
	.fF_GyS = 1,	 // FtoB角速度变换因子
	.fF_MaS = 1,	 // FtoB磁力计变换因子
	.fF_EuS = 100,	 // FtoB欧拉角变换因子
	.fF_PoS = 1,	 // FtoB位置变换因子
	.fF_VeS = 1,	 // FtoB绝对速度变换因子
	.fF_TeS = 1,	 // FtoB温度变换因子
	.fF_PrS = 100,	 // FtoB气压变换因子
	.fF_HeS = 1,	 // FtoB海拔m变换因子
	.fF_QuatS = 1,	 // 四元数变换因子

};

/*************************************************************
 * vANO_Communication
 * 与匿名上位机通信
 **************************************************************/
void vANO_Communication(void)
{
	// 接收匿名上位机数据判定（串口控制）
	sxANO_RX_Frame_Decode();

	// 向匿名上位机传无人机状态、传感及pid等数据
	// svANO_TX_Frame_Encode();
	svANO_TX_Frame_Encode_DMA();
}

/*************************************************************
 *vANO串口通信解码，默认接收到的有效数据为18字节
 **************************************************************/
static u8 sxANO_RX_Frame_Decode(void)
{
	u8 *uBuf;

	uBuf = pxANO_Rx_Frame();
	if (uBuf != NULL)
	{
		E_FUC_MODE eFuc_M = (E_FUC_MODE) * (uBuf + guANO_Head_Len - 2); // 取出功能字
		u8 uBias = guANO_Head_Len;										// 数据开始长度
		s16 sTem[9] = {0};
		u8 uLen = 9;
		switch (eFuc_M)
		{
		case FUC_PID1:
		{
			Get_PID[0] = 1;
			// Pid参数设置
			vBuf_BtoI(sTem, uBuf, uBias, uLen);
			Q_Rpid.fKp = sTem[0] * Q_Btof.fB_PidS;
			Q_Rpid.fKi = sTem[1] * Q_Btof.fB_PidS;
			Q_Rpid.fKd = sTem[2] * Q_Btof.fB_PidS;
			Q_Ppid.fKp = sTem[3] * Q_Btof.fB_PidS;
			Q_Ppid.fKi = sTem[4] * Q_Btof.fB_PidS;
			Q_Ppid.fKd = sTem[5] * Q_Btof.fB_PidS;
			Q_Ypid.fKp = sTem[6] * Q_Btof.fB_PidS;
			Q_Ypid.fKi = sTem[7] * Q_Btof.fB_PidS;
			Q_Ypid.fKd = sTem[8] * Q_Btof.fB_PidS;
			break;
		}
		case FUC_PID2:
		{
			Get_PID[1] = 1;
			// Pid参数设置
			vBuf_BtoI(sTem, uBuf, uBias, uLen);
			Q_GRpid.fKp = sTem[0] * Q_Btof.fB_PidS;
			Q_GRpid.fKi = sTem[1] * Q_Btof.fB_PidS;
			Q_GRpid.fKd = sTem[2] * Q_Btof.fB_PidS;
			Q_GPpid.fKp = sTem[3] * Q_Btof.fB_PidS;
			Q_GPpid.fKi = sTem[4] * Q_Btof.fB_PidS;
			Q_GPpid.fKd = sTem[5] * Q_Btof.fB_PidS;
			Q_GYpid.fKp = sTem[6] * Q_Btof.fB_PidS;
			Q_GYpid.fKi = sTem[7] * Q_Btof.fB_PidS;
			Q_GYpid.fKd = sTem[8] * Q_Btof.fB_PidS;
			break;
		}
		case FUC_PID3: // 上位机修改PID参数Height、X轴、Y轴位置环
		{
			Get_PID[2] = 1;
			// Pid参数设置
			vBuf_BtoI(sTem, uBuf, uBias, uLen);
			xPosZ_Pid.fKp = sTem[0] * Q_Btof.fB_PidS;
			xPosZ_Pid.fKi = sTem[1] * Q_Btof.fB_PidS;
			xPosZ_Pid.fKd = sTem[2] * Q_Btof.fB_PidS;
			xPosX_Pid.fKp = sTem[3] * Q_Btof.fB_PidS;
			xPosX_Pid.fKi = sTem[4] * Q_Btof.fB_PidS;
			xPosX_Pid.fKd = sTem[5] * Q_Btof.fB_PidS;
			xPosY_Pid.fKp = sTem[6] * Q_Btof.fB_PidS;
			xPosY_Pid.fKi = sTem[7] * Q_Btof.fB_PidS;
			xPosY_Pid.fKd = sTem[8] * Q_Btof.fB_PidS;
			break;
		}
		case FUC_PID4: // 上位机修改PID参数Height、X轴、Y轴速度环
		{
			Get_PID[3] = 1;
			// Pid参数设置
			vBuf_BtoI(sTem, uBuf, uBias, uLen);
			xVelZ_Pid.fKp = sTem[0] * Q_Btof.fB_PidS;
			xVelZ_Pid.fKi = sTem[1] * Q_Btof.fB_PidS;
			xVelZ_Pid.fKd = sTem[2] * Q_Btof.fB_PidS;
			xVelX_Pid.fKp = sTem[3] * Q_Btof.fB_PidS;
			xVelX_Pid.fKi = sTem[4] * Q_Btof.fB_PidS;
			xVelX_Pid.fKd = sTem[5] * Q_Btof.fB_PidS;
			xVelY_Pid.fKp = sTem[6] * Q_Btof.fB_PidS;
			xVelY_Pid.fKi = sTem[7] * Q_Btof.fB_PidS;
			xVelY_Pid.fKd = sTem[8] * Q_Btof.fB_PidS;
			break;
		}

		case FUC_STATUS:
		{

			break;
		}
		case 0x02: // 上位机请求读取PID参数
		{
			suANO_Tx_PID_Flag = 1;
			break;
		}
		default:
			// for (int i = 0; i < 10; i++)
			// {
			// 	printf("%x ", uBuf[i]);
			// }
			// // printf("\nfunc = %x\r\n", eFuc_M);
			// printf("err\r\n");
			break;
		}
		return 1;
	}
	else
		return 0;
}

/**
 * @brief 发送32位整数类型的帧
 *
 * @param uHead 帧头
 * @param uH_Len 帧头长度
 * @param uFuc 功能字
 * @param uFrameCheck 校验位
 * @param uData 发送地址
 * @param fData 数据
 * @param uLen 数据长度
 * @param fScale 变换因子子
 * @return u8 返回字节数目
 */
u8 uTx_FtoS32(u8 *uHead, u8 uH_Len, E_FUC_MODE uFuc, E_FCHECK_MODE uFrameCheck, u8 *uData, float *fData, u8 uLen, float fScale)
{
	u8 i;
	u8 uCnt;
	float fTem;
	for (i = 0; i < uH_Len; i++)
	{
		uData[i] = *(uHead + i);
	}
	uData[uH_Len] = uFuc;
	uData[uH_Len + 1] = 4 * uLen; // 发送字节长度
	uCnt = uH_Len + 2;
	for (i = 0; i < uLen; i++)
	{
		fTem = *(fData + i) * fScale;
		uData[4 * i + uCnt] = BYTE3(fTem);
		uData[4 * i + uCnt + 1] = BYTE2(fTem);
		uData[4 * i + uCnt + 2] = BYTE1(fTem);
		uData[4 * i + uCnt + 3] = BYTE0(fTem);
	}
	uCnt = uCnt + uData[uH_Len + 1];
	if (uFrameCheck == FCHECK_SUM)
	{
		u8 uSum = 0;
		for (i = 0; i < uCnt; i++)
			uSum += uData[i];
		uData[uCnt] = uSum;
		uCnt = uCnt + 1;
	}
	return uCnt;
}

/**
 * @brief 将fData数组改为符号16整数类型数据发送
 *
 * @param uHead 帧头
 * @param uH_Len 帧头长度
 * @param uFuc 功能字
 * @param uFrameCheck 校验位
 * @param uData 发送地址
 * @param fData 数据
 * @param uLen 数据长度
 * @param fScale 变换因子子
 * @return u8 返回字节数目
 */
u8 uTx_FtoS16(u8 *uHead, u8 uH_Len, E_FUC_MODE uFuc, E_FCHECK_MODE uFrameCheck, u8 *uData, float *fData, u8 uLen, float fScale)
{

	u8 i;
	u8 uCnt;
	vs16 fTem;
	for (i = 0; i < uH_Len; i++)
	{
		uData[i] = *(uHead + i);
	}
	uData[uH_Len] = uFuc;
	uData[uH_Len + 1] = 2 * uLen; // 发送字节长度
	uCnt = uH_Len + 2;
	for (i = 0; i < uLen; i++)
	{
		fTem = (s16)((*(fData + i)) * fScale);

		uData[2 * i + uCnt] = BYTE1(fTem);
		uData[2 * i + uCnt + 1] = BYTE0(fTem);
	}

	uCnt = uCnt + uData[uH_Len + 1];
	if (uFrameCheck == FCHECK_SUM)
	{
		u8 uSum = 0;
		for (i = 0; i < uCnt; i++)
			uSum += uData[i];
		uData[uCnt] = uSum;
		uCnt = uCnt + 1;
	}

	return uCnt;
}

/****************************************************************
 * 串口DMA传输DEBUG日志
 * 将DMA_Buf数组内的数据到串口缓存中，若传输速度小于更新速度，会覆盖上一次数据
 ****************************************************************/
static void svANO_TX_Frame_Encode_DMA(void)
{
	u16 Cnt_num = 0;
	// 不低于256
	static u8 DMA_Buf[256] = {0};

	// 发送欧拉角等状态，
	u8 uHlen = sizeof(guFHead) / sizeof(guFHead[0]);
	u8 uCnt;
	// R,P,Y,Height,
	float fEu_State[] = {Q_Alt.fEu[0], Q_Alt.fEu[1], Q_Alt.fEu[2], 0, 0, 0};
	u8 uLen = sizeof(fEu_State) / sizeof(fEu_State[0]);

	uCnt = uTx_FtoS16(guFHead, uHlen, FUC_STATUS, FCHECK_SUM, &DMA_Buf[Cnt_num], fEu_State, uLen, Q_Ftob.fF_EuS);
	Cnt_num += uCnt;

	// 发送电量、电流等数据
	float fPower[] = {Q_Alt.fVoltage, 0};
	uLen = sizeof(fPower) / sizeof(fPower[0]);
	uCnt = uTx_FtoS16(guFHead, uHlen, FUC_POWER, FCHECK_SUM, &DMA_Buf[Cnt_num], fPower, uLen, Q_Ftob.fF_PwS);
	Cnt_num += uCnt;

	// 发送加速度计、陀螺仪、磁力计数据
	float fAGM_State[] = {Q_Alt.fAc[0] * Q_Ftob.fF_AcS, Q_Alt.fAc[1] * Q_Ftob.fF_AcS, Q_Alt.fAc[2] * Q_Ftob.fF_AcS,
						  Q_Alt.fGy[0] * Q_Ftob.fF_GyS, Q_Alt.fGy[1] * Q_Ftob.fF_GyS, Q_Alt.fGy[2] * Q_Ftob.fF_GyS,
						  Q_Alt.fMa[0] * Q_Ftob.fF_MaS, Q_Alt.fMa[1] * Q_Ftob.fF_MaS, Q_Alt.fMa[2] * Q_Ftob.fF_MaS};

	uLen = sizeof(fAGM_State) / sizeof(fAGM_State[0]);
	uCnt = uTx_FtoS16(guFHead, uHlen, FUC_SENSOR, FCHECK_SUM, &DMA_Buf[Cnt_num], fAGM_State, uLen, 1);
	Cnt_num += uCnt;

	// 发送遥控器的控制数据
	float fRC_control[] = {NRF_Rx_Buf.yaw, NRF_Rx_Buf.thr, NRF_Rx_Buf.roll, NRF_Rx_Buf.pitch, NRF_Rx_Buf.AUX1, NRF_Rx_Buf.AUX2, Ctrl_Alt.Fly_State, Q_Alt.Mode, 0, 0};
	uLen = sizeof(fRC_control) / sizeof(fRC_control[0]);
	uCnt = uTx_FtoS16(guFHead, uHlen, FUC_RCDATA, FCHECK_SUM, &DMA_Buf[Cnt_num], fRC_control, uLen, Q_Ftob.fF_HeS);
	Cnt_num += uCnt;

	// 发送电机PWM值
	float fPWM[] = {Power_Ctl.uPWM[0], Power_Ctl.uPWM[1], Power_Ctl.uPWM[2], Power_Ctl.uPWM[3], 0, 0, 0, 0};
	uLen = sizeof(fPWM) / sizeof(fPWM[0]);
	uCnt = uTx_FtoS16(guFHead, uHlen, FUC_MOTO, FCHECK_SUM, &DMA_Buf[Cnt_num], fPWM, uLen, 1);
	Cnt_num += uCnt;

	// 发送气压计值
	{
		u8 _cnt = Cnt_num;
		DMA_Buf[Cnt_num++] = 0xAA;
		DMA_Buf[Cnt_num++] = 0xAA;
		DMA_Buf[Cnt_num++] = 0x07;
		DMA_Buf[Cnt_num++] = 6;

		vs32 _temp2 = SPL06.fSPL_Pos_Fus * 100;
		DMA_Buf[Cnt_num++] = BYTE3(_temp2);
		DMA_Buf[Cnt_num++] = BYTE2(_temp2);
		DMA_Buf[Cnt_num++] = BYTE1(_temp2);
		DMA_Buf[Cnt_num++] = BYTE0(_temp2);
		DMA_Buf[Cnt_num++] = 0;
		DMA_Buf[Cnt_num++] = 0;

		u8 sum = 0;
		for (u8 i = _cnt; i < Cnt_num; i++)
			sum += DMA_Buf[i];
		DMA_Buf[Cnt_num++] = sum;
	}

	if (suANO_Tx_PID_Flag)
	{
		suANO_Tx_PID_Flag = 0;

		// 将RPY角度环PID数据发送到上位机
		float fRPY_Eu_Pid[] = {Q_Rpid.fKp, Q_Rpid.fKi, Q_Rpid.fKd,
							   Q_Ppid.fKp, Q_Ppid.fKi, Q_Ppid.fKd,
							   Q_Ypid.fKp, Q_Ypid.fKi, Q_Ypid.fKd};

		uLen = sizeof(fRPY_Eu_Pid) / sizeof(fRPY_Eu_Pid[0]);
		uCnt = uTx_FtoS16(guFHead, uHlen, FUC_PID1, FCHECK_SUM, &DMA_Buf[Cnt_num], fRPY_Eu_Pid, uLen, Q_Ftob.fF_PidS);
		Cnt_num += uCnt;

		// 将RPY角速度环PID数据发送到上位机
		float fRPY_Gy_Pid[] = {Q_GRpid.fKp, Q_GRpid.fKi, Q_GRpid.fKd,
							   Q_GPpid.fKp, Q_GPpid.fKi, Q_GPpid.fKd,
							   Q_GYpid.fKp, Q_GYpid.fKi, Q_GYpid.fKd};
		uLen = sizeof(fRPY_Gy_Pid) / sizeof(fRPY_Gy_Pid[0]);
		uCnt = uTx_FtoS16(guFHead, uHlen, FUC_PID2, FCHECK_SUM, &DMA_Buf[Cnt_num], fRPY_Gy_Pid, uLen, Q_Ftob.fF_PidS);
		Cnt_num += uCnt;

		// 将位置环PID数据发送到上位机
		float fPos_Pid[] = {xPosZ_Pid.fKp, xPosZ_Pid.fKi, xPosZ_Pid.fKd,
							xPosX_Pid.fKp, xPosX_Pid.fKi, xPosX_Pid.fKd,
							xPosY_Pid.fKp, xPosY_Pid.fKi, xPosY_Pid.fKd};
		uLen = sizeof(fPos_Pid) / sizeof(fPos_Pid[0]);
		uCnt = uTx_FtoS16(guFHead, uHlen, FUC_PID3, FCHECK_SUM, &DMA_Buf[Cnt_num], fPos_Pid, uLen, Q_Ftob.fF_PidS);
		Cnt_num += uCnt;

		// 将速度PID发送到上位机
		float fVel_Pid[] = {xVelZ_Pid.fKp, xVelZ_Pid.fKi, xVelZ_Pid.fKd,
							xVelX_Pid.fKp, xVelX_Pid.fKi, xVelX_Pid.fKd,
							xVelY_Pid.fKp, xVelY_Pid.fKi, xVelY_Pid.fKd};

		uLen = sizeof(fVel_Pid) / sizeof(fVel_Pid[0]);
		uCnt = uTx_FtoS16(guFHead, uHlen, FUC_PID4, FCHECK_SUM, &DMA_Buf[Cnt_num], fVel_Pid, uLen, Q_Ftob.fF_PidS);
		Cnt_num += uCnt;
	}
	extern uint8_t testi;
	/*调试显示数据*/
	// 自定义数据发送8位float，最多8个值
	float fSelf_define[] = {

		// UWB_EKF.cnt,
		// // UWB_EKF.Input_Data.element[0][0],
		// // UWB_EKF.Input_Data.element[1][0],
		// // UWB_EKF.Input_Data.element[2][0],
		// // UWB_EKF.Input_Data.element[3][0],

		// xGet_Acc(X),
		// xGet_Acc(Y),
		// xGet_Acc(Z),

		// UWB定位
		// xPosX_Pid.fRef,
		// xPosY_Pid.fRef,
		// xGet_Pos(X),
		// xGet_Pos(Y),

		// xVelX_Pid.fRef,
		// xVelY_Pid.fRef,
		// xGet_Vel(X),
		// xGet_Vel(Y),
		// Q_Alt.fCtrl[0],
		// Q_Alt.fCtrl[1],

		xPosZ_Pid.fRef,
		xGet_Pos(Z),
		xVelZ_Pid.fRef,
		xGet_Vel(Z),
		xPosZ_Pid.fOut,
		xVelZ_Pid.fOut,
		Ctrl_Alt.Fly_State,
		xVelZ_Pid.fOut,
		// UWB_EKF.Xplus.element[0][0],
		// UWB_EKF.Xplus.element[1][0],
		UWB_EKF.Xplus.element[2][0],
		// UWB_EKF.Xplus.element[3][0],
		// UWB_EKF.Xplus.element[4][0],
		UWB_EKF.Xplus.element[5][0],

		// Remote.AUX1,
		// Ctrl_Alt.Fly_State,
		// Power_Ctl.uThrust,
		// Q_Alt.fEu_init[0],
		// Q_Alt.fEu_init[1],
		// Q_Alt.fEu_init[2],

		// // 轨迹规划测试
		// Track_path.Cnt,
		// testi,
		// xIs_Arrived(),
		// Ctrl_Alt.Fly_State,
		// xPosX_Pid.fRef,
		// xPosY_Pid.fRef,
		// xGet_Pos(X),
		// xGet_Pos(Y),
		// xGet_Pos(Z),
		// Q_Alt.Mode,

		// // 光流位置环测试
		// xPosX_Pid.fRef,
		// xGet_Pos(X),

		// xPosY_Pid.fRef,
		// xGet_Pos(Y),

		// // 光流速度环测试
		// xVelX_Pid.fRef,
		// xVelY_Pid.fRef,
		// xGet_Vel(X),
		// xGet_Vel(Y),

		// xVelX_Pid.fOut,
		// xVelY_Pid.fOut,

		// Q_Ppid.fRef,
		// Q_Rpid.fRef,
		// // Pixel_OF.fOF_coeFF,
		// xGet_Pos(Y),
		// xGet_Pos(Z),
		// Pixel_OF.fOF_VelX_LPF,
		// Pixel_OF.fOF_VelY_LPF,
		// Pixel_OF.fOF_PosZ,

		// xPosX_Pid.fRef,
		// xGet_Pos(X),
		// xPosX_Pid.fOut,

		// xPosY_Pid.fRef,
		// xGet_Pos(Y),
		// xPosY_Pid.fOut,
		// Q_Alt.Mode,

		// xGet_Pos(Z),
		// xVelZ_Pid.fRef,
		// xGet_Vel(Z),
		// xVelZ_Pid.fOut,
		// Ctrl_Alt.Fly_State,
		// xGet_Acc(Z),
	};

	uLen = sizeof(fSelf_define) / sizeof(fSelf_define[0]);
	uCnt = uTx_FtoS32(guFHead, uHlen, Self_Define1, FCHECK_SUM, &DMA_Buf[Cnt_num], fSelf_define, uLen, 1);
	Cnt_num += uCnt;

	vUSART_DMA_Send(&DMA_Buf[0], Cnt_num);
}

/****************************************************************
 * Data_Exchange函数,无人机向上位机发送各种数据
 ****************************************************************/
static void svANO_TX_Frame_Encode(void)
{
	// 发送欧拉角等状态，
	u8 uHlen = sizeof(guFHead) / sizeof(guFHead[0]);
	u8 uCnt;
	// R,P,Y,Height,
	float fEu_State[] = {Q_Alt.fEu[0], Q_Alt.fEu[1], Q_Alt.fEu[2], 0, 0, 0};
	u8 uLen = sizeof(fEu_State) / sizeof(fEu_State[0]);

	uCnt = uTx_FtoS16(guFHead, uHlen, FUC_STATUS, FCHECK_SUM, suTxBuf, fEu_State, uLen, Q_Ftob.fF_EuS);

	vUSART_Send(suTxBuf, uCnt);
	// vDelay_ms(10);
	// 发送电量、电流等数据
	float fPower[] = {Q_Alt.fVoltage, 0};
	uLen = sizeof(fPower) / sizeof(fPower[0]);
	uCnt = uTx_FtoS16(guFHead, uHlen, FUC_POWER, FCHECK_SUM, suTxBuf, fPower, uLen, Q_Ftob.fF_PwS);
	vUSART_Send(suTxBuf, uCnt);
	// vDelay_ms(10);
	// 发送加速度计、陀螺仪、磁力计数据
	float fAGM_State[] = {Q_Alt.fAc[0] * Q_Ftob.fF_AcS, Q_Alt.fAc[1] * Q_Ftob.fF_AcS, Q_Alt.fAc[2] * Q_Ftob.fF_AcS,
						  Q_Alt.fGy[0] * Q_Ftob.fF_GyS, Q_Alt.fGy[1] * Q_Ftob.fF_GyS, Q_Alt.fGy[2] * Q_Ftob.fF_GyS,
						  Q_Alt.fMa[0] * Q_Ftob.fF_MaS, Q_Alt.fMa[1] * Q_Ftob.fF_MaS, Q_Alt.fMa[2] * Q_Ftob.fF_MaS};

	uLen = sizeof(fAGM_State) / sizeof(fAGM_State[0]);
	uCnt = uTx_FtoS16(guFHead, uHlen, FUC_SENSOR, FCHECK_SUM, suTxBuf, fAGM_State, uLen, 1);
	vUSART_Send(suTxBuf, uCnt);

	// 发送遥控器的控制数据
	float fRC_control[] = {NRF_Rx_Buf.yaw, NRF_Rx_Buf.thr, NRF_Rx_Buf.roll, NRF_Rx_Buf.pitch, NRF_Rx_Buf.AUX1, NRF_Rx_Buf.AUX2, Ctrl_Alt.Fly_State, Q_Alt.Mode};
	uLen = sizeof(fRC_control) / sizeof(fRC_control[0]);
	uCnt = uTx_FtoS16(guFHead, uHlen, FUC_RCDATA, FCHECK_SUM, suTxBuf, fRC_control, uLen, Q_Ftob.fF_HeS);
	vUSART_Send(suTxBuf, uCnt);

	// 发送电机PWM值
	float fPWM[] = {Power_Ctl.uPWM[0], Power_Ctl.uPWM[1], Power_Ctl.uPWM[2], Power_Ctl.uPWM[3], 0, 0, 0, 0};
	uLen = sizeof(fPWM) / sizeof(fPWM[0]);
	uCnt = uTx_FtoS16(guFHead, uHlen, FUC_MOTO, FCHECK_SUM, suTxBuf, fPWM, uLen, 1);
	vUSART_Send(suTxBuf, uCnt);

	// 发送气压计值
	{
		u8 _cnt = 0;
		suTxBuf[_cnt++] = 0xAA;
		suTxBuf[_cnt++] = 0xAA;
		suTxBuf[_cnt++] = 0x07;
		suTxBuf[_cnt++] = 0;

		vs32 _temp2 = SPL06.fSPL_Pos_Fus * 100;
		suTxBuf[_cnt++] = BYTE3(_temp2);
		suTxBuf[_cnt++] = BYTE2(_temp2);
		suTxBuf[_cnt++] = BYTE1(_temp2);
		suTxBuf[_cnt++] = BYTE0(_temp2);
		suTxBuf[_cnt++] = 0;
		suTxBuf[_cnt++] = 0;

		suTxBuf[3] = _cnt - 4;

		u8 sum = 0;
		for (u8 i = 0; i < _cnt; i++)
			sum += suTxBuf[i];
		suTxBuf[_cnt++] = sum;
		vUSART_Send(suTxBuf, _cnt);
	}

	if (suANO_Tx_PID_Flag)
	{
		suANO_Tx_PID_Flag = 0;

		// 将RPY角度环PID数据发送到上位机
		float fRPY_Eu_Pid[] = {Q_Rpid.fKp, Q_Rpid.fKi, Q_Rpid.fKd,
							   Q_Ppid.fKp, Q_Ppid.fKi, Q_Ppid.fKd,
							   Q_Ypid.fKp, Q_Ypid.fKi, Q_Ypid.fKd};

		uLen = sizeof(fRPY_Eu_Pid) / sizeof(fRPY_Eu_Pid[0]);
		uCnt = uTx_FtoS16(guFHead, uHlen, FUC_PID1, FCHECK_SUM, suTxBuf, fRPY_Eu_Pid, uLen, Q_Ftob.fF_PidS);
		vUSART_Send(suTxBuf, uCnt);

		// 将RPY速度环PID发送到上位机
		float fRPY_GEu_Pid[] = {Q_GRpid.fKp, Q_GRpid.fKi, Q_GRpid.fKd,
								Q_GPpid.fKp, Q_GPpid.fKi, Q_GPpid.fKd,
								Q_GYpid.fKp, Q_GYpid.fKi, Q_GYpid.fKd};

		uLen = sizeof(fRPY_GEu_Pid) / sizeof(fRPY_GEu_Pid[0]);
		uCnt = uTx_FtoS16(guFHead, uHlen, FUC_PID2, FCHECK_SUM, suTxBuf, fRPY_GEu_Pid, uLen, Q_Ftob.fF_PidS);
		vUSART_Send(suTxBuf, uCnt);

		// 将位置环PID数据发送到上位机
		float fCPos_Pid[] = {xPosZ_Pid.fKp, xPosZ_Pid.fKi, xPosZ_Pid.fKd,
							 xPosX_Pid.fKp, xPosX_Pid.fKi, xPosX_Pid.fKd,
							 xPosY_Pid.fKp, xPosY_Pid.fKi, xPosY_Pid.fKd};

		uLen = sizeof(fCPos_Pid) / sizeof(fCPos_Pid[0]);
		uCnt = uTx_FtoS16(guFHead, uHlen, FUC_PID3, FCHECK_SUM, suTxBuf, fCPos_Pid, uLen, Q_Ftob.fF_PidS);
		vUSART_Send(suTxBuf, uCnt);

		// 将速度PID发送到上位机
		float fCVel_Pid[] = {xVelZ_Pid.fKp, xVelZ_Pid.fKi, xVelZ_Pid.fKd,
							 xVelX_Pid.fKp, xVelX_Pid.fKi, xVelX_Pid.fKd,
							 xVelY_Pid.fKp, xVelY_Pid.fKi, xVelY_Pid.fKd};

		uLen = sizeof(fCVel_Pid) / sizeof(fCVel_Pid[0]);
		uCnt = uTx_FtoS16(guFHead, uHlen, FUC_PID4, FCHECK_SUM, suTxBuf, fCVel_Pid, uLen, Q_Ftob.fF_PidS);
		vUSART_Send(suTxBuf, uCnt);
	}

	/*调试显示数据*/
	// 自定义数据发送8位float，最多8个值

	extern float dis;

	// extern u32 OF_Time, OF_Cnt;
	float fSelf_define[] = {
		Q_Alt.Mode,
		Remote.AUX1,
		Remote.AUX2,

	};

	uLen = sizeof(fSelf_define) / sizeof(fSelf_define[0]);
	uCnt = uTx_FtoS32(guFHead, uHlen, Self_Define1, FCHECK_SUM, suTxBuf, fSelf_define, uLen, 1);
	vUSART_Send(suTxBuf, uCnt);
}
