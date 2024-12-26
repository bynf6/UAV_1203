#include "wQmc5883l.h"

Mag_Cal_Param Mag_cal = {
	.Mag_val[0] = 1,
	.Mag_val[1] = -1,
	.Mag_val[2] = -1,
};

/**
 * @brief 初始化磁力计
 *
 * @param flag 是否开启校验
 * @return uint8_t
 */
uint8_t uQMC5883L_Init(bool flag)
{
	uint8_t uData;
	vQMC5883L_Reset();
	uData = uxQMC5883L_ReadID();

	if (uData == 0xFF)
	{

		/****OSR=512,RNG=+/-2G,ODR=200Hz,MODE= continuous*******/
		uQMC5883L_WriteReg(QMC5883L_CONTROL_REG, (QMC5883L_CONTROL_OSR0 << 6) |
													 (QMC5883L_CONTROL_RNG1 << 4) |
													 (QMC5883L_CONTROL_ODR3 << 2) |
													 QMC5883L_CONTROL_MODE1);

		uQMC5883L_WriteReg(0x20, 0x40);
		uQMC5883L_WriteReg(0x21, 0x01);
		uQMC5883L_WriteReg(QMC5883L_RESET_REG, 0x01); // 设置清除时间寄存器
		PRINT_INFO("QMC5883L Init SUCCEED\r\n");

		if (flag)
		{
			PRINT_INFO("Mag calibration\r\n");
			vMag_Calibration();
		}
		else
		{
			PRINT_INFO("Get mag calibration value\r\n");
			vGet_Mag_Cal();
		}
		return 1;
	}
	else
	{
		PRINT_INFO("QMC5883L Init Error:0x%x\r\n", uData);
		return 0;
	}
}

/**
 * @brief 从Flash获取磁力计校验值
 *
 */
void vGet_Mag_Cal(void)
{
	// 磁力计校准值，椭圆拟合
	uint16_t uReadBuf[9];
	xFlashReadHalfWord(ADDR_FLASH, uReadBuf, 9);
	for (int i = 0; i < 9; i++)
	{
		Mag_cal.Mag_max[i] = (int16_t)uReadBuf[i];
	}
	// 磁力计增益
	Mag_cal.Mag_gain[0] = 1;
	Mag_cal.Mag_gain[1] = (float)(Mag_cal.Mag_max[0] - Mag_cal.Mag_min[0]) / (float)(Mag_cal.Mag_max[1] - Mag_cal.Mag_min[1]);
	Mag_cal.Mag_gain[2] = (float)(Mag_cal.Mag_max[0] - Mag_cal.Mag_min[0]) / (float)(Mag_cal.Mag_max[2] - Mag_cal.Mag_min[2]);

	PRINT_INFO("Mag(X):%d [%d , %d]\r\n", Mag_cal.Mag_val[0], Mag_cal.Mag_max[0], Mag_cal.Mag_min[0]);
	PRINT_INFO("Mag(Y):%d [%d , %d]\r\n", Mag_cal.Mag_val[1], Mag_cal.Mag_max[1], Mag_cal.Mag_min[1]);
	PRINT_INFO("Mag(Z):%d [%d , %d]\r\n", Mag_cal.Mag_val[2], Mag_cal.Mag_max[2], Mag_cal.Mag_min[2]);
	PRINT_INFO("gain: %.4f %.4f %.4f\r\n", Mag_cal.Mag_gain[0], Mag_cal.Mag_gain[1], Mag_cal.Mag_gain[2]);
}

/**
 * @brief 磁力计校验模式
 *
 */
void vMag_Calibration(void)
{

	taskENTER_CRITICAL(); // Enter the critical area //进入临界区
	uint8_t uData;
	int16_t sMag[3];						  // 陀螺仪值
	uint8_t cnt = 0, Mag_cnt = 0, Ac_cnt = 4; // 静置计数
	// 作为体验是否拿起飞机
	short Acc[3], lastAcc[3];
	// 获取加速度
	uMPU6050_Get_Acc(&lastAcc[0]);

	PRINT_INFO("Prepare for mag axis calibration\r\n");

	for (int i = 4; i > 0; i--)
	{
		vDelay_ms(1000);
		PRINT_INFO("%d S later start\r\n", i);
		uMPU6050_Get_Acc(&Acc[0]);
		if (abs(lastAcc[2] - Acc[2]) > 1000)
			break;
	}
	PRINT_INFO("Start cal mag axis ,please rotate UAV until data no change\r\n");
	PRINT_INFO("------------------------------------------------------------------\r\n");
	// 获取磁力计初始值
	uxQMC5883L_Get_Mag(&Mag_cal.Mag_max[0]);
	Mag_cal.Mag_max[0] = Mag_cal.Mag_min[0];
	Mag_cal.Mag_max[1] = Mag_cal.Mag_min[1];
	Mag_cal.Mag_max[2] = Mag_cal.Mag_min[2];
	vDelay_ms(1000);

	while (1)
	{
		vDelay_ms(10);
		uData = uQMC5883L_ReadData(QMC5883L_STATUS_REG, &uData, 1);
		if (uData)
		{
			if (Mag_cnt == 100)
			{
				Mag_cnt = 0;
				PRINT_INFO("Mag axis cal start:");
				for (int i = 0; i < 3; i++)
					PRINT_INFO("%d ", Mag_cal.Mag_max[i] - Mag_cal.Mag_min[i]);
				PRINT_INFO("\r\n");
			}
			else
				Mag_cnt++;
			// 获取磁力计测量值并校准
			uxQMC5883L_Get_Mag(sMag);
			vCalibrate(sMag, &Mag_cal);

			uMPU6050_Get_Acc(&Acc[0]);
			// 静置无人机结束校准
			if (abs(lastAcc[2] - Acc[2]) < 1000)
				cnt++;
			else
				cnt = 0;
			lastAcc[2] = Acc[2];
			if (cnt == 100)
			{
				cnt = 0;
				Ac_cnt--;
				PRINT_INFO("%d S later stop\r\n", Ac_cnt);
			}

			if (Ac_cnt == 0)
			{
				PRINT_INFO("Stop Cal\r\n");
				PRINT_INFO("Mag(X):%d [%d , %d]\r\n", Mag_cal.Mag_val[0], Mag_cal.Mag_max[0], Mag_cal.Mag_min[0]);
				PRINT_INFO("Mag(Y):%d [%d , %d]\r\n", Mag_cal.Mag_val[1], Mag_cal.Mag_max[1], Mag_cal.Mag_min[1]);
				PRINT_INFO("Mag(Z):%d [%d , %d]\r\n", Mag_cal.Mag_val[2], Mag_cal.Mag_max[2], Mag_cal.Mag_min[2]);
				// 磁力计增益
				Mag_cal.Mag_gain[0] = 1;
				Mag_cal.Mag_gain[1] = (float)(Mag_cal.Mag_max[0] - Mag_cal.Mag_min[0]) / (float)(Mag_cal.Mag_max[1] - Mag_cal.Mag_min[1]);
				Mag_cal.Mag_gain[2] = (float)(Mag_cal.Mag_max[0] - Mag_cal.Mag_min[0]) / (float)(Mag_cal.Mag_max[2] - Mag_cal.Mag_min[2]);

				PRINT_INFO("gain: %.4f %.4f %.4f\r\n", Mag_cal.Mag_gain[0], Mag_cal.Mag_gain[1], Mag_cal.Mag_gain[2]);
				uint16_t uTXBuf[9] = {
					(uint16_t)Mag_cal.Mag_max[0],
					(uint16_t)Mag_cal.Mag_max[1],
					(uint16_t)Mag_cal.Mag_max[2],
					(uint16_t)Mag_cal.Mag_min[0],
					(uint16_t)Mag_cal.Mag_min[1],
					(uint16_t)Mag_cal.Mag_min[2],
					(uint16_t)Mag_cal.Mag_val[0],
					(uint16_t)Mag_cal.Mag_val[1],
					(uint16_t)Mag_cal.Mag_val[2],
				};
				xFlashWriteHalfWord(ADDR_FLASH, &uTXBuf[0], 9);
				uint16_t ibuf[9];

				xFlashReadHalfWord(ADDR_FLASH, (uint16_t *)&ibuf[0], 9);
				for (int i = 0; i < 10; i++)
						PRINT_INFO("Err %d %d %d\n", i, ibuf[i], uTXBuf[i]);

				vDelay_ms(1000);
				while (1)
				{
					/* code */
				}
				
				break;
			}
		}
		else
			PRINT_INFO("DRDY = 0x%x\r\n", uData);
	}
	taskEXIT_CRITICAL(); // 退出临界区
}

/**
 * @brief 获取单轴的测量范围
 *
 * @param input 测量数据
 * @param param 结构体
 */
void vCalibrate(int16_t *input, Mag_Cal_Param *param)
{
	for (int i = 0; i < 3; i++)
	{

		if (input[i] > param->Mag_max[i])
		{
			param->Mag_max[i] = input[i];
		}
		else if (input[i] < param->Mag_min[i])
		{
			param->Mag_min[i] = input[i];
		}
	}
}

/**
 * @brief QMC5883L写数据
 *
 * @param uReg_Add 写入的数据地址
 * @param uReg_Data 数据
 * @return uint8_t 1:成功, 其他:错误代码
 */
uint8_t uQMC5883L_WriteReg(uint8_t uReg_Add, uint8_t uReg_Data)
{
	return uI2C_ByteWrite(uReg_Data, QMC5883L_ADDR, uReg_Add);
}

/**
 * @brief QMC5883L读数据
 *
 * @param uReg_Add 读取数据地址
 * @param uBuf 读取数据存放地址
 * @param uNum 读取长度
 * @return uint8_t 1:成功, 其他:错误代码
 */
uint8_t uQMC5883L_ReadData(uint8_t uReg_Add, uint8_t *uBuf, uint8_t uNum)
{
	return uI2C_BufferRead(uBuf, QMC5883L_ADDR, uReg_Add, uNum);
}

/**
 * @brief 重置磁力计
 *
 */
void vQMC5883L_Reset(void)
{
	uQMC5883L_WriteReg(0x0A, 0x80);
	vDelay_ms(100);
}

/**
 * @brief 读取QMC5883L ID
 *
 * @return uint8_t 返回读取值
 */

uint8_t uxQMC5883L_ReadID(void)
{
	uint8_t uData;
	uQMC5883L_ReadData(QMC5883L_CHIP_ID_REG, &uData, 1);
	return uData;
}

/**
 * @brief 获取磁力计测量的原始数据
 *
 * @param sM 原始测量数据
 * @return uint8_t  是否成功
 */
uint8_t uxQMC5883L_Get_Mag(short *sM)
{
	uint8_t uBuff[6], uRes;
	uRes = uQMC5883L_ReadData(QMC5883L_X_LSB_REG, uBuff, 6);
	if (uRes == 1)
	{
		sM[0] = (((int16_t)uBuff[1] << 8) | uBuff[0]);
		sM[1] = (((int16_t)uBuff[3] << 8) | uBuff[2]);
		sM[2] = (((int16_t)uBuff[5] << 8) | uBuff[4]);
	}

	return uRes;
}

/**************************************************************************
	修偏心，修半径
	X轴偏移计算：Xoffset= (x_max + x_min) / 2;
	Y轴偏移计算：Yoffset= (y_max + y_min) / 2;
	Z轴偏移计算：Zoffset= (z_max + z_min) / 2;
	X轴比例：1
	Y轴比例：(x_max – x_min) / (y_max – y_min);
	Z轴比例：(x_max – x_min) / (z_max – z_min);
**************************************************************************/
void vGet_Mag(short *sM, float *fM)
{
	static int FLAG = 1;
	static int16_t Xoffset, Yoffset, Zoffset;
	if (FLAG)
	{
		FLAG = 0;
		Xoffset = (Mag_cal.Mag_max[0] + Mag_cal.Mag_min[0]) / 2;
		Yoffset = (Mag_cal.Mag_max[1] + Mag_cal.Mag_min[1]) / 2;
		Zoffset = (Mag_cal.Mag_max[2] + Mag_cal.Mag_min[2]) / 2;
	}

	fM[0] = Mag_cal.Mag_val[0] * Mag_cal.Mag_gain[0] * (sM[0] - Xoffset);
	fM[1] = Mag_cal.Mag_val[1] * Mag_cal.Mag_gain[1] * (sM[1] - Yoffset);
	fM[2] = Mag_cal.Mag_val[2] * Mag_cal.Mag_gain[2] * (sM[2] - Zoffset);
}
