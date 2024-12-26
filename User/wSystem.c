/***********************************************
Project: Quadcopter
Version: V1.0
Update：2024-02-12
All rights reserved
***********************************************/
#include "wSystem.h"

static void svUAV_Param_Init(void);

uint16_t RC_Cnt;
SPI_TypeDef *Self_NRF_SPIx = NRF2_SPIx;

// 光流数据结构体
_Pixel_Flow_ Pixel_OF = {
	.fX_Data = 0, // x轴积分原始值
	.fY_Data = 0, // y轴积分原始值
	.fX_Ang = 0,
	.fY_Ang = 0,
	.fX_Int = 0,
	.fY_Int = 0,
	.fOF_PosX = 0, // x轴积分输出值
	.fOF_PosY = 0  // y轴积分输出值

};

// 初始化无人机参数
static void svUAV_Param_Init(void)
{
	vInit_Power_Param();
}

// 系统初始化
int xSystem_Init(void)
{
	// HARDWARE Driver Init
	while (!xBPS_Init())
		;

#ifdef UWB_FLAG
	Q_Alt.sensor.UWB = true;
	vUWB_Init();				  // UWB串口初始化
	vEKF_Init(4, 3, 1.0f / 10.f); // EKF滤波矩阵初始化
#endif
	/*参数初始化*/
	vALT_Init();		// 姿态解算低通滤波器初始化
	vSet_PID_Param();	// PID参数设置
	svUAV_Param_Init(); // 结构体初始化

	// vFlash_Test(); //Flash读写test

	// 测试电机和LED灯，从电机1到电机4
	vM_test();
	vIMU_Offset_Init(); // 初始化传感器求静态误差

	return 1;
}

// 传感器数据读取，高度融合，位置估计，模式控制器，PID定高自稳，电机输出
void vLoop_200Hz_Task(void *parameter)
{
	u32 uLastWakeTime = uGetSysTickCnt();
	while (1)
	{

		/*--------------9轴数据获取----------------------*/
		vGetSensorData(); // MPU6050获取9轴数据,计算欧拉角,四元数

		/*-------------气压计高度融合----------------------*/
		vSPL06_Fus(RATE_200_HZ);
		vEstimation_Task(); // 位置估计，UWB和IMU位置融合

		/*--------------模式控制器----------------------*/
		vMode_Controller();

		/*--------------PID控制----------------------*/
		// 当前飞行状态
		if (xGet_FLYState() != GROUND)
		{
			// 定点控制
			if (Q_Alt.Mode == HEIGHT || Q_Alt.Mode == TRACKING)
				vPosXY_PID_Ctl();

			vHeight_PID_Ctl();	 // 高度PID控制
			vAttitude_PID_Ctl(); // 姿态串级PID自稳

			// vUpdate_BaseThrust(RATE_200_HZ); //定高base油门更新
		}
		else
		{
			// 初始起飞偏航角，当前机头朝向为正方向
			Q_Alt.fEu_init[0] = Q_Alt.fEu[0];
			Q_Alt.fEu_init[1] = Q_Alt.fEu[1];
			EstData.fFly_Yaw = Q_Alt.fEu_init[2] = Q_Alt.fEu[2];
		}
		// 电机控制输出PWM
		vMotor_Power();

		//  此任务以200Hz的频率运行
		vTaskDelayUntil(&uLastWakeTime, F2T(RATE_200_HZ));
	}
}

void vLoop_50Hz_Task(void *parameter)
{
	u32 uLastWakeTime = uGetSysTickCnt();

	while (1)
	{
		// vTest();//轨迹规划debug
		// vPath_Loop2();
		// dis = fRead_SR04_Dis(); //超声波读取数据
		vOF_Track();
		// 此任务以50Hz的频率运行
		vTaskDelayUntil(&uLastWakeTime, F2T(RATE_50_HZ));
	}
}

void vLoop_25Hz_Task(void *parameter)
{
	u32 uLastWakeTime = uGetSysTickCnt();

	while (1)
	{
		vANO_Communication(); // 向上位机发送与接收数据

		//  此任务以25Hz的频率运行
		vTaskDelayUntil(&uLastWakeTime, F2T(RATE_25_HZ));
	}
}

void vLoop_10Hz_Task(void *parameter)
{
	u32 uLastWakeTime = uGetSysTickCnt();
	while (1)
	{

		// 失控保护,若角度过大则自锁保护
		if (fabs(Q_Alt.fEu[0]) > 60.0f || fabs(Q_Alt.fEu[1]) > 60.0f)
			vUAV_Lock();

		vLED_Task(); // 指示灯

		//  此任务以10Hz的频率运行
		vTaskDelayUntil(&uLastWakeTime, F2T(RATE_10_HZ));
	}
}

void vLoop_1Hz_Task(void *parameter)
{
	u32 uLastWakeTime = uGetSysTickCnt();

	while (1)
	{
		// 初始化气压计,气压计存在温漂
		vReset_SPL06();

		// 获取电源电压值
		vVoltage_Read(&Q_Alt.fVoltage);

		// 判断遥控器是否在线，防止失控
		if (RC_Cnt == 0)
			vUAV_Lock();

		RC_Cnt = 0;

		// vShow_HeapSize();

		//  此任务以1Hz的频率运行
		vTaskDelayUntil(&uLastWakeTime, F2T(RATE_1_HZ));
	}
}

// 解析遥控数据
void vRemote_Anl_Task(void *parameter)
{
	u32 uLastWakeTime = uGetSysTickCnt();
	vNRF_RX_Remote(50, Self_NRF_SPIx);
	while (1)
	{
		// 获取解析遥控器数据
		if (nNRF_RX_Frame_Decode(NULL, Self_NRF_SPIx))
		{
			RC_Cnt++;
			// 数据解析、模式解锁
			xRC_Data_Anl(RATE_100_HZ);
		}

		// 此任务以100Hz的频率运行
		vTaskDelayUntil(&uLastWakeTime, F2T(RATE_100_HZ));
	}
}

// 光流数据
void vOF_Task(void *parameter)
{
	u32 uLastWakeTime = uGetSysTickCnt();
	float sfVx_FIFO[10];
	float sfVy_FIFO[10];
	while (1)
	{
		if (Optflow_Prase() && Q_Alt.sensor.OpticFlow)
		{
			// 低通滤波原始数据，带滞后
			vBut_LPF_First(&Pixel_OF.fX_Data, 0.1, 2, &Pixel_OF.fX_Data_LPF);

			// 光流累计积分像素位移
			Pixel_OF.fX_Int += Pixel_OF.fX_Data_LPF;
			Pixel_OF.fY_Int += Pixel_OF.fY_Data_LPF;
			{

				// // 传感器倾角补偿像素，负方向
				// Pixel_OF.fX_Ang = 600.0f * tan(Q_Alt.fEu[0] * ATR);
				// Pixel_OF.fY_Ang = 600.0f * tan(Q_Alt.fEu[1] * ATR);

				// // 光流角度补偿
				// vBut_LPF_First(&Pixel_OF.fX_Ang, 0.1, 1, &Pixel_OF.fX_Ang_LPF);
				// vBut_LPF_First(&Pixel_OF.fY_Ang, 0.1, 1, &Pixel_OF.fY_Ang_LPF);
			}

			// 光流输出的实际高度cm(激光测距，2m内有效)
			Pixel_OF.fOF_PosZ = xGet_Pos(Z);

			/* 高度测量大于10cm */
			if (Pixel_OF.fOF_PosZ > 10)
				/* 1个像素对应的位移距离，单位cm */
				Pixel_OF.fOF_coeFF = Pixel_OF.fOF_PosZ * 0.01f * (0.2131946f);
			else
				Pixel_OF.fOF_coeFF = 0;

			// 光流数据与补偿角度融合输出实际位移像素(根据安装位置变换角度)
			Pixel_OF.fX_Out = (Pixel_OF.fX_Int);
			Pixel_OF.fY_Out = -(Pixel_OF.fY_Int);

			// 2帧之间位移变化量，单位cm
			Pixel_OF.fOF_deltaPosX = (Pixel_OF.fX_Out - Pixel_OF.fX_Last_Out) * Pixel_OF.fOF_coeFF;
			Pixel_OF.fOF_deltaPosY = (Pixel_OF.fY_Out - Pixel_OF.fY_Last_Out) * Pixel_OF.fOF_coeFF;

			// 光流输出实际位移cm
			Pixel_OF.fOF_PosX += Pixel_OF.fOF_deltaPosX;
			Pixel_OF.fOF_PosY += Pixel_OF.fOF_deltaPosY;

			Pixel_OF.fDt = 1.0f / RATE_50_HZ;
			// 获取光流速度cm/s
			Pixel_OF.fOF_VelX = Pixel_OF.fOF_deltaPosX / Pixel_OF.fDt;
			Pixel_OF.fOF_VelY = Pixel_OF.fOF_deltaPosY / Pixel_OF.fDt;

			// 获取上一时刻的光流位移像素
			Pixel_OF.fX_Last_Out = Pixel_OF.fX_Out;
			Pixel_OF.fY_Last_Out = Pixel_OF.fY_Out;

			/* 速度低通 cm/s */
			vBut_LPF_First(&Pixel_OF.fOF_VelX, 0.15, 2, &Pixel_OF.fOF_VelX_LPF);

			// 入栈用于求滑动平均值
			vFIFO_Queuf(sfVx_FIFO, Pixel_OF.fOF_VelX_LPF, VXYZ_BUF_SIZE);
			vFIFO_Queuf(sfVy_FIFO, Pixel_OF.fOF_VelY_LPF, VXYZ_BUF_SIZE);

			// 滑动平均求速度cm/s²
			EstData.Est_Vel[X] = 0.01 * xAve_Get(sfVx_FIFO, VXYZ_BUF_SIZE);
			EstData.Est_Vel[Y] = 0.01 * xAve_Get(sfVy_FIFO, VXYZ_BUF_SIZE);

			// 位移
			EstData.Est_Pos[X] = 0.01 * Pixel_OF.fOF_PosX;
			EstData.Est_Pos[Y] = 0.01 * Pixel_OF.fOF_PosY;
		}
		// 此任务以50Hz的频率运行
		vTaskDelayUntil(&uLastWakeTime, F2T(RATE_50_HZ));
	}
}
/**
 * @brief 打印剩下堆空间
 *
 */
void vShow_HeapSize(void)
{
	PRINT_INFO("HeapSize: %d Kb\r\n", xPortGetFreeHeapSize()); // 查询当前剩余堆内存大小
}
