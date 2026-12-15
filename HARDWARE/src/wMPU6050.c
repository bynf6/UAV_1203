/**************************************************************************
	@file    wMPU6050.c
	@version V1.0
	@date    2022.01.22
**************************************************************************/
#include "wMPU6050.h"
#include "wSystem.h"

/**************************************************************************
	MPU6050初始化函数
	返回  值：1:成功, 其他:错误代码
**************************************************************************/
uint8_t uMPU6050_Init(void)
{
	uint8_t uData;
	uint8_t uConfigOK = 1;
	if (uI2C_CheckDevice(MPU6050_ADDR))
	{
		printf("MPU6050 Lost\r\n");
		return 0;
	}
	if (!uMPU6050_WriteReg(MPU6050_PWR_MGMT1_REG, 0X80))
		return 0; // Reset was not acknowledged.
	vDelay_ms(100);									// 延时100ms
	// 读取MPU6050的ID
	if (uMPU6050_ReadData(MPU6050_DEVICE_ID_REG, &uData, 1) != 1)
	{
		printf("MPU6050 ID read failed\r\n");
		return 0;
	}
	if (uData == MPU6050_ADDR >> 1) // 器件ID正确, 器件ID的正确取决于AD引脚
	{

		uConfigOK &= uMPU6050_WriteReg(MPU6050_PWR_MGMT1_REG, 0X01); // 唤醒MPUrobot_select_init.h

		uConfigOK &= uMPU6050_WriteReg(MPU6050_GYRO_CFG_REG, MPU6050_GYRO_RANGE << 3);	// 陀螺仪传感器分辨率
		uConfigOK &= uMPU6050_WriteReg(MPU6050_ACCEL_CFG_REG, MPU6050_ACCEL_RANGE << 3); // 加速度传感器分辨率
		uConfigOK &= uMPU6050_Set_Rate(MPU6050_SMP_RATE);								// 设置采样率

		uConfigOK &= uMPU6050_WriteReg(MPU6050_INT_EN_REG, 0X00);	// 关闭所有中断
		uConfigOK &= uMPU6050_WriteReg(MPU6050_USER_CTRL_REG, 0X00); // The I2C main mode is off //I2C主模式关闭
		uConfigOK &= uMPU6050_WriteReg(MPU6050_FIFO_EN_REG, 0X00);	// Close the FIFO //关闭FIFO
		// INT引脚低电平有效,开启bypass模式,可以直接读取磁力计
		uConfigOK &= uMPU6050_WriteReg(MPU6050_INTBP_CFG_REG, 0X80);

		uConfigOK &= uMPU6050_WriteReg(MPU6050_PWR_MGMT1_REG, 0X01); // 设置CLKSEL,PLL X轴为参考
		uConfigOK &= uMPU6050_WriteReg(MPU6050_PWR_MGMT2_REG, 0X00); // 加速度与陀螺仪都工作
		uConfigOK &= uMPU6050_Set_Rate(MPU6050_SMP_RATE);			// 设置采样率
		if (!uConfigOK)
		{
			printf("MPU6050 config failed\r\n");
			return 0;
		}
		printf("MPU6050 Init SUCCEED\r\n");
		return 1;
	}
	else
	{
		printf("MPU6050 Init FAILED %#x\r\n", uData>>1);
		return 0;
	}
}

/**************************************************************************
	MPU6050写数据函数
	返回  值：1:成功, 其他:错误代码
**************************************************************************/
uint8_t uMPU6050_WriteReg(uint8_t uReg_Add, uint8_t uReg_Data)
{
	return uI2C_ByteWrite(uReg_Data, MPU6050_ADDR, uReg_Add);
}

/**************************************************************************
	MPU6050读数据函数
	返回  值：1:成功, 其他:错误代码
**************************************************************************/
uint8_t uMPU6050_ReadData(uint8_t uReg_Add, uint8_t *uBuf, uint8_t uNum)
{
	return uI2C_BufferRead(uBuf, MPU6050_ADDR, uReg_Add, uNum);
}

/**************************************************************************
	MPU6050低通滤波器设置(0x1A)
	配置DLPF_CFG：0~6，对应不同的滤波器采样频率
	返回  值：1:成功, 其他:错误代码
**************************************************************************/
uint8_t uMPU6050_Set_LPF(uint16_t uLpf)
{
	uint8_t uData = 0;
	if (uLpf >= 188)
		uData = 1;
	else if (uLpf >= 98)
		uData = 2;
	else if (uLpf >= 42)
		uData = 3;
	else if (uLpf >= 20)
		uData = 4;
	else if (uLpf >= 10)
		uData = 5;
	else
		uData = 6;
	return uMPU6050_WriteReg(MPU6050_CFG_REG, uData); // 设置数字低通滤波器
}

/**************************************************************************
	MPU6050采样率设置(0x19)
	采样频率 = 陀螺仪输出频率 / (1 + SMPLRT_DIV寄存器的值)
	Sample Rate = Gyroscope Output Rate / (1 + SMPLRT_DIV)
	SMPLRT_DIV = Gyroscope Output Rate / Sample Rate - 1

	Gyroscope Output Rate 由uMPU6050_WriteReg(MPU6050_CFG_REG,uData)设置(1K or 8K)
	Sample Rate = uRate
	SMPLRT_DIV = uData
	uData = Gyroscope Output Rate/uRate - 1
	0 <= uData <= 7
	返回  值：1:成功, 其他:错误代码
**************************************************************************/
uint8_t uMPU6050_Set_Rate(uint16_t uRate)
{
	uint8_t uData;
	if (uRate > 1000)
		uRate = 1000;

	if (uRate < 4)
		uRate = 4;

	uData = 1000 / uRate - 1;

	if (!uMPU6050_WriteReg(MPU6050_SAMPLE_RATE_REG, uData))
		return 0; // 设置采样速率
	// 设置数字低通滤波器
	return uMPU6050_Set_LPF(42); // uRate / 2自动设置LPF为采样率的一半
}

/**************************************************************************
	Function: 获得陀螺仪值读取值为sGyro[3]
	返回  值：1:成功, 其他:错误代码
**************************************************************************/
/*uint8_t uMPU6050_Get_Gyro(short *sG)
{
	uint8_t uBuf[6], uRes;
	uRes = uMPU6050_ReadData(MPU6050_GYRO_XOUTH_REG, uBuf, 6);
	if (uRes == 1)
	{
		sG[0] = -(((uint16_t)uBuf[0] << 8) | uBuf[1]);
		sG[1] = -(((uint16_t)uBuf[2] << 8) | uBuf[3]);
		sG[2] = (((uint16_t)uBuf[4] << 8) | uBuf[5]);
	}
	return uRes;
}*/
uint8_t uMPU6050_Get_Gyro(short *sG)
{
    uint8_t uBuf[6], uRes;
    int32_t lGyroX, lGyroY, lGyroZ;

    uRes = uMPU6050_ReadData(MPU6050_GYRO_XOUTH_REG, uBuf, 6);

    if (uRes == 1)
    {
        // 拼接16位原始数据
        lGyroX = ((int32_t)uBuf[0] << 8) | uBuf[1];
        lGyroY = ((int32_t)uBuf[2] << 8) | uBuf[3];
        lGyroZ = ((int32_t)uBuf[4] << 8) | uBuf[5];

        // 转换为有符号16位数值
        if (lGyroX >= 32768) lGyroX -= 65536;
        if (lGyroY >= 32768) lGyroY -= 65536;
        if (lGyroZ >= 32768) lGyroZ -= 65536;

        // 保留原工程的坐标方向
        lGyroX = -lGyroX;
        lGyroY = -lGyroY;

        // 处理16位有符号数的上限
        if (lGyroX > 32767) lGyroX = 32767;
        if (lGyroY > 32767) lGyroY = 32767;

        sG[0] = (short)lGyroX;
        sG[1] = (short)lGyroY;
        sG[2] = (short)lGyroZ;
    }

    return uRes;
}
/**************************************************************************
	Function: 得到加速度值sAcc[3]
	返回  值：1:成功, 其他:错误代码
**************************************************************************/
/*uint8_t uMPU6050_Get_Acc(short *sA)
{
	uint8_t uBuf[6], uRes;
	uRes = uMPU6050_ReadData(MPU6050_ACCEL_XOUTH_REG, uBuf, 6);
	if (uRes == 1)
	{
		sA[0] = -((uint16_t)uBuf[0] << 8) | uBuf[1];
		sA[1] = -((uint16_t)uBuf[2] << 8) | uBuf[3];
		sA[2] = (((uint16_t)uBuf[4] << 8) | uBuf[5]);
		// printf("%d %d %d \r\n", sA[0], sA[1], sA[2]);
	}
	return uRes;
}*/
uint8_t uMPU6050_Get_Acc(short *sA)
{
    uint8_t uBuf[6], uRes;
    int32_t lAccX, lAccY, lAccZ;

    uRes = uMPU6050_ReadData(MPU6050_ACCEL_XOUTH_REG, uBuf, 6);

    if (uRes == 1)
    {
        // 拼接16位原始数据
        lAccX = ((int32_t)uBuf[0] << 8) | uBuf[1];
        lAccY = ((int32_t)uBuf[2] << 8) | uBuf[3];
        lAccZ = ((int32_t)uBuf[4] << 8) | uBuf[5];

        // 转换为有符号16位数值
        if (lAccX >= 32768) lAccX -= 65536;
        if (lAccY >= 32768) lAccY -= 65536;
        if (lAccZ >= 32768) lAccZ -= 65536;

        // 保留原工程的坐标方向
        lAccX = -lAccX;
        lAccY = -lAccY;

        // 处理16位有符号数的上限
        if (lAccX > 32767) lAccX = 32767;
        if (lAccY > 32767) lAccY = 32767;

        sA[0] = (short)lAccX;
        sA[1] = (short)lAccY;
        sA[2] = (short)lAccZ;
    }

    return uRes;
}
/**************************************************************************
	Function: 得到加速度及陀螺仪的真实模拟值
	返回  值：1:成功, 其他:错误代码
**************************************************************************/
void vGet_Gy_Acc(short *sA, short *sG, float *fA, float *fG)
{
	uint8_t i;

	for (i = 0; i < 3; i++)
	{
		fA[i] = (float)((float)sA[i] * 2.0f / 32768.0f) * CONSTANT_G; // 单位 m/s²
		fG[i] = (float)((float)sG[i] * 2000.0f / 32768.0f);			  // 单位 度
	}
}
