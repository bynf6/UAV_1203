/**************************************************************************
	@file    cSPL06.c
	@version V1.0
	@date    2023.3.22
**************************************************************************/
#include "cSPL06.h"

#define SPL06_BUF_SIZE 25
static float fTemp_FIFO[SPL06_BUF_SIZE]; // 温度缓存
static float fPre_FIFO[SPL06_BUF_SIZE];	 // 压力缓存

// 1 2 4 8 16 32 64 128 times(oversampling rate)
const u32 scaleFactor[8] = {524288, 1572864, 3670016, 7864320, 253952, 516096, 1040384, 2088960};

typedef struct
{
	int16_t c0;
	int16_t c1;
	int32_t c00;
	int32_t c10;
	int16_t c01;
	int16_t c11;
	int16_t c20;
	int16_t c21;
	int16_t c30;
} SPL06_CalibCoefficient_t;

SPL06_CalibCoefficient_t SPL06_Calib;

s32 kp = 0; // 气压校准参数
s32 kt = 0; // 温度校准参数
// SPL原始数据
s32 SPL06RawfPres = 0;
s32 SPL06RawfTemp = 0;

/**************************************************************************
	SPL06写数据函数
	返回  值：1:成功, 其他:错误代码
**************************************************************************/
uint8_t uSPL06_WriteReg(uint8_t uReg_Add, uint8_t uReg_Data)
{
	return uI2C_ByteWrite(uReg_Data, SPL06_I2C_ADDR, uReg_Add);
}

/**************************************************************************
	SPL06读数据函数
	返回  值：1:成功, 其他:错误代码
**************************************************************************/
uint8_t uSPL06_ReadData(uint8_t uReg_Add, uint8_t *uBuf, uint8_t uNum)
{
	return uI2C_BufferRead(uBuf, SPL06_I2C_ADDR, uReg_Add, uNum);
}

/**************************************************************************
	SPL06初始化
**************************************************************************/
uint8_t uSPL06_Init(void)
{
	u8 uData;
	if (uI2C_CheckDevice(SPL06_I2C_ADDR))
	{
		PRINT_INFO("SPL06 Lost\r\n");
		return 0;
	}
	// 复位
	vSPL06_Reset();
	if (uSPL06_ReadID() == SPL06_DEFAULT_CHIP_ID)
	{
		if (!vSPL06_Get_Calib_param())
			return 0;
		if (!uSPL06_WriteReg(SPL06_PRESSURE_CFG_REG, SPL06_Pre_MODE) ||
			!uSPL06_WriteReg(SPL06_TEMPERATURE_CFG_REG, SPL06_Temp_MODE))
			return 0;
		if ((SPL06_Pre_MODE & 0x0f) > SPL06_OVERSAMP_8)
		{
			if (!uSPL06_ReadData(SPL06_INT_FIFO_CFG_REG, &uData, 1) ||
				!uSPL06_WriteReg(SPL06_INT_FIFO_CFG_REG, uData | 0x04))
				return 0;
		}
		if ((SPL06_Temp_MODE & 0x0f) > SPL06_OVERSAMP_8)
		{
			if (!uSPL06_ReadData(SPL06_INT_FIFO_CFG_REG, &uData, 1) ||
				!uSPL06_WriteReg(SPL06_INT_FIFO_CFG_REG, uData | 0x08))
				return 0;
		}
		if (!uSPL06_WriteReg(SPL06_MODE_CFG_REG, SPL06_MODE))
			return 0;

		kp = scaleFactor[(SPL06_Pre_MODE & 0x0f)];
		kt = scaleFactor[(SPL06_Temp_MODE & 0x0f)];
		PRINT_INFO("SPL06 Init SUCCEED\r\n");
		return 1;
	}
	PRINT_INFO("SPL06 Init Failed\r\n");
	return 0;
}

/**************************************************************************
	vSPL06_Reset函数，SPL06复位
**************************************************************************/
void vSPL06_Reset(void)
{
	uSPL06_WriteReg(SPL06_RST_REG, 0x09);
	vDelay_ms(100);
	uSPL06_WriteReg(SPL06_RST_REG, 0x00);
}

/**************************************************************************
	uSPL06_ReadID函数，读取SPL06 ID并返回该值
	返回  值：ID
**************************************************************************/
uint8_t uSPL06_ReadID(void)
{
	uint8_t uData;
	if (!uSPL06_ReadData(SPL06_CHIP_ID, &uData, 1))
		return 0;
	return uData;
}

/**************************************************************************
	vSPL06_Get_Calib_param函数，读取SPL06 校验值，存储在SPL06_Calib中
	返回  值：无
**************************************************************************/
uint8_t vSPL06_Get_Calib_param(void)
{
	u8 uBuf[SPL06_CALIB_COEFFICIENT_LENGTH] = {0};

	if (!uSPL06_ReadData(SPL06_COEFFICIENT_CALIB_REG, uBuf, SPL06_CALIB_COEFFICIENT_LENGTH))
		return 0;

	SPL06_Calib.c0 = (int16_t)uBuf[0] << 4 | uBuf[1] >> 4;
	SPL06_Calib.c0 = (SPL06_Calib.c0 & 0x0800) ? (SPL06_Calib.c0 | 0xF000) : SPL06_Calib.c0;

	SPL06_Calib.c1 = (int16_t)(uBuf[1] & 0x0F) << 8 | uBuf[2];
	SPL06_Calib.c1 = (SPL06_Calib.c1 & 0x0800) ? (SPL06_Calib.c1 | 0xF000) : SPL06_Calib.c1;

	SPL06_Calib.c00 = (int32_t)uBuf[3] << 12 | (int32_t)uBuf[4] << 4 | (int32_t)uBuf[5] >> 4;
	SPL06_Calib.c00 = (SPL06_Calib.c00 & 0x080000) ? (SPL06_Calib.c00 | 0xFFF00000) : SPL06_Calib.c00;

	SPL06_Calib.c10 = (int32_t)(uBuf[5] & 0x0F) << 16 | (int32_t)uBuf[6] << 8 | (int32_t)uBuf[7];
	SPL06_Calib.c10 = (SPL06_Calib.c10 & 0x080000) ? (SPL06_Calib.c10 | 0xFFF00000) : SPL06_Calib.c10;

	SPL06_Calib.c01 = (int16_t)uBuf[8] << 8 | uBuf[9];
	SPL06_Calib.c11 = (int16_t)uBuf[10] << 8 | uBuf[11];
	SPL06_Calib.c20 = (int16_t)uBuf[12] << 8 | uBuf[13];
	SPL06_Calib.c21 = (int16_t)uBuf[14] << 8 | uBuf[15];
	SPL06_Calib.c30 = (int16_t)uBuf[16] << 8 | uBuf[17];
	return 1;
}

/**************************************************************************
	获取气压值和温度值
	返回  值：无
**************************************************************************/

/**
 * @brief 获取气压值和温度值
 *
 * @param fPres 气压值
 * @param fTemp 温度值
 */
uint8_t vSPL06_Get_PT(float *fPres, float *fTemp)
{
	u8 uData_Buf[SPL06_DATA_FRAME_SIZE];

	if (!uSPL06_ReadData(SPL06_PRESSURE_MSB_REG, uData_Buf, SPL06_DATA_FRAME_SIZE))
		return 0;
	SPL06RawfPres = (int32_t)uData_Buf[0] << 16 | (int32_t)uData_Buf[1] << 8 | (int32_t)uData_Buf[2];
	SPL06RawfPres = (SPL06RawfPres & 0x800000) ? (0xFF000000 | SPL06RawfPres) : SPL06RawfPres;

	SPL06RawfTemp = (int32_t)uData_Buf[3] << 16 | (int32_t)uData_Buf[4] << 8 | (int32_t)uData_Buf[5];
	SPL06RawfTemp = (SPL06RawfTemp & 0x800000) ? (0xFF000000 | SPL06RawfTemp) : SPL06RawfTemp;

	*fTemp = fSPL06_Get_Temp(SPL06RawfTemp);
	*fPres = fSPL06_Get_Pres(SPL06RawfPres, SPL06RawfTemp);
	return 1;
}

/**
 * @brief 将温度值转化为真实值
 *
 * @param rawfTemp 读取的寄存器温度值
 * @return float 返回真实的温度值
 */
float fSPL06_Get_Temp(int32_t rawfTemp)
{
	float fTCompensate;
	float fTsc;

	fTsc = rawfTemp / (float)kt;
	fTCompensate = SPL06_Calib.c0 * 0.5 + SPL06_Calib.c1 * fTsc;
	return fTCompensate;
}

/**
 * @brief 将气压值转化为真实值
 *
 * @param rawfPres 读取的气压值
 * @param rawfTemp 读取的温度值
 * @return float 真实的气压值
 */
float fSPL06_Get_Pres(int32_t rawfPres, int32_t rawfTemp)
{
	float fTsc, fPsc;
	float qua2, qua3;
	float fPCompensate;

	fTsc = rawfTemp / (float)kt;
	fPsc = rawfPres / (float)kp;

	qua2 = SPL06_Calib.c10 + fPsc * (SPL06_Calib.c20 + fPsc * SPL06_Calib.c30);
	qua3 = fTsc * fPsc * (SPL06_Calib.c11 + fPsc * SPL06_Calib.c21);

	fPCompensate = SPL06_Calib.c00 + fPsc * qua2 + fTsc * SPL06_Calib.c01 + qua3;
	// fPCompensate = SPL06_Calib.c00 + fPsc * qua2 + 0.9f *fTsc  * SPL06_Calib.c01 + qua3;
	return fPCompensate;
}

/**
 * @brief 将气压值转化为海拔
 *
 * @param fPres 真实的气压值
 * @return float 海拔高度
 */
float fSPL06_PresToAlt(float fPres)
{
	static float fnum = 1.0f / 5.256f;
	if (fPres)
		return 44330.f * (1.0f - powf((fPres / 101570.f), fnum));
	else
		return 0;
}

/**************************************************************************
 * 获取SPL06的气压，海拔和温度数据
 **************************************************************************/
float xSPL06_Get_Data(float fPres, float fTemp, _SPL06_ *SPL, uint8_t uAve_Flag)
{

	// 用滑动平均后的结果计算真实值，求平均值
	if (uAve_Flag)
	{
		static float fTemperature;
		static float fPressure;
		vFIFO_Queuf(fTemp_FIFO, fTemp, SPL06_BUF_SIZE); // 入栈用于滑动平均
		vFIFO_Queuf(fPre_FIFO, fPres, SPL06_BUF_SIZE);
		fTemperature = xAve_Get(fTemp_FIFO, SPL06_BUF_SIZE);
		fPressure = xAve_Get(fPre_FIFO, SPL06_BUF_SIZE);

		SPL->fTe = fTemperature; /*单位度*/
		SPL->fPr = fPressure;	 /*单位Pa*/
	}
	else
	{
		SPL->fTe = fTemp; /*单位度*/
		SPL->fPr = fPres; /*单位Pa*/
	}

	SPL->fHe = fSPL06_PresToAlt(SPL->fPr); /*转换成海拔m*/
	return SPL->fHe;
}
