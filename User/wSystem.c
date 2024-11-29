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
	vRemote_Lock();
	vInit_Power_Param();
}

// 系统初始化
int xSystem_Init(void)
{
	// 系统相关
	{
		NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4); // 中断优先级分组设置

		vSysTick_Init();	// 心跳时钟与延时函数初始化
		vDelay_ms(100);		// 延时等待系统初始化
		vCOUNTER_TIM_Init(); // 初始化定时器，1KHz计算代码运行时间
	}

	/*总线初始化*/
	vSoftI2C_Bus_Init();
	vUSARTx_Init();
	PRINT_INFO("UAV Start Init\r\n");

	/*驱动初始化*/
	Q_Alt.sensor.NRF24L01 = xNRF2_SPI_Init(); // 设置频率信道，则将NRF初始化为发送模式，信道50
	Q_Alt.sensor.MPU6050 = uMPU6050_Init();	  // MPU6050初始化,用于读取小车三轴姿态、三轴角速度、三轴加速度信息
	if (FLASH_SUCCESS == xFlash_Test())
		Q_Alt.sensor.QMC5883L = uQMC5883L_Init(false); // 磁力计初始化
	Q_Alt.sensor.SPL06 = uSPL06_Init();				   // SPL06初始化,用于读取温度和高度

	vMotor_Init();	 // 电机PWM配置
	vLED_Init();	 // LED初始化
	vVoltage_Driver_Init();	 // 电量检测ADC初始化

	/* 外接模块 */
	// HC_SR04_Init(); // 超声波初始化
	// Q_Alt.sensor.OpticFlow = xLC306_OF_Init(19200); // 配置光流串口并对其初始化

	if (!Q_Alt.sensor.MPU6050)
	{
		printf("IMU Init Failed\n");
		vDelay_ms(1000); // 延时
		return 0;
	}
	else
		printf("IMU Init SUCCEED\n");

#ifdef UWB_FLAG
	Q_Alt.sensor.UWB = true;
	vUWB_Init();				  // UWB串口初始化
	vEKF_Init(4, 3, 1.0f / 10.f); // EKF滤波矩阵初始化
#endif

	/*参数初始化*/
	vALT_Init();	   // 姿态解算低通滤波器初始化
	Set_PID_Param();   // PID参数设置
	svUAV_Param_Init(); // 结构体初始化

	// 测试电机和LED灯，从电机1到电机4
	//vM_test();
	vIMU_Offset_Init(); // 初始化传感器求静态误差

	return 1;
}

void vLoop_200Hz_Task(void *parameter)
{
	u32 uLastWakeTime = uGetSysTickCnt();
	while (1)
	{

		/*--------------9轴数据获取----------------------*/
		vGetSensorData(); // MPU6050获取6轴数据,磁力计，计算欧拉角,四元数42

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

			// 定高控制
			vHeight_PID_Ctl();
			vAttitude_PID_Ctl(); // 0.02ms 自稳串级PID

			// vUpdate_BaseThrust(RATE_200_HZ);
		}
		else
		{
			// 初始起飞偏航角，当前机头朝向为正方向
			Q_Alt.fEu_init[0] = Q_Alt.fEu[0];
			Q_Alt.fEu_init[1] = Q_Alt.fEu[1];
			Q_Alt.fEu_init[2] = Q_Alt.fEu[2];
		}
		// 电机控制输出PWM
		vMotor_Power();

		//  此任务以200Hz的频率运行
		vTaskDelayUntil(&uLastWakeTime, F2T(RATE_200_HZ));
	}
}

float dis;
void vLoop_50Hz_Task(void *parameter)
{
	u32 uLastWakeTime = uGetSysTickCnt();

	while (1)
	{
		// vTest();
		// dis = fRead_SR04_Dis();
		// 此任务以50Hz的频率运行
		vTaskDelayUntil(&uLastWakeTime, F2T(RATE_1_HZ));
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
			vRemote_Lock();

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
			vRemote_Lock();
		RC_Cnt = 0;

		vShow_HeapSize();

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

/**
 * @brief 打印剩下堆空间
 *
 */
void vShow_HeapSize(void)
{
	PRINT_INFO("HeapSize: %d Kb\r\n", xPortGetFreeHeapSize()); // 查询当前剩余堆内存大小
}
