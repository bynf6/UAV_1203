#ifndef __SPL06_H
#define __SPL06_H
#include "stm32f10x.h"
#include "wI2C.h"

#include "wSystem.h"
#include "cSensor.h"

#define SPL06_I2C_ADDR (0x77 << 1) // default address 0x77 or 0x76 (if the SDO pin is pulled-down to GND)
#define SPL06_DEFAULT_CHIP_ID (0x10)

#define SPL06_PRESSURE_MSB_REG (0x00)	   /* Pressure MSB Register 23:16*/
#define SPL06_PRESSURE_LSB_REG (0x01)	   /* Pressure LSB Register 15:8*/
#define SPL06_PRESSURE_XLSB_REG (0x02)	   /* Pressure XLSB Register 7:0*/
#define SPL06_TEMPERATURE_MSB_REG (0x03)   /* Temperature MSB Reg 23:16*/
#define SPL06_TEMPERATURE_LSB_REG (0x04)   /* Temperature LSB Reg 15:8*/
#define SPL06_TEMPERATURE_XLSB_REG (0x05)  /* Temperature XLSB Reg 7:0*/
#define SPL06_PRESSURE_CFG_REG (0x06)	   /* Pressure configuration Reg:PM_RATE:[6:4] PM_PRC[3:0]*/
#define SPL06_TEMPERATURE_CFG_REG (0x07)   /* Temperature configuration Reg:TMP_EXT[7] TMP_RATE:[6:4] TM_PRC[3:0] */
#define SPL06_MODE_CFG_REG (0x08)		   /* Mode and Status Configuration */
#define SPL06_INT_FIFO_CFG_REG (0x09)	   /* Interrupt and FIFO Configuration */
#define SPL06_INT_STATUS_REG (0x0A)		   /* Interrupt Status Reg */
#define SPL06_FIFO_STATUS_REG (0x0B)	   /* FIFO Status Reg */
#define SPL06_RST_REG (0x0C)			   /* Softreset Register */
#define SPL06_CHIP_ID (0x0D)			   /* Chip ID Register:PROD_ID[7:4] REV_ID[3:0] */
#define SPL06_COEFFICIENT_CALIB_REG (0x10) /* Coeffcient calibraion Register 0x10-0x21*/

#define SPL06_CALIB_COEFFICIENT_LENGTH (18)
#define SPL06_DATA_FRAME_SIZE (6)

#define TEMPERATURE_INTERNAL_SENSOR (0)
#define TEMPERATURE_EXTERNAL_SENSOR (1)

// 测量次数 times / S
#define SPL06_MEASURE_1 (0x00)
#define SPL06_MEASURE_2 (0x01)
#define SPL06_MEASURE_4 (0x02)
#define SPL06_MEASURE_8 (0x03)
#define SPL06_MEASURE_16 (0x04)
#define SPL06_MEASURE_32 (0x05)
#define SPL06_MEASURE_64 (0x06)
#define SPL06_MEASURE_128 (0x07)

// 过采样率
#define SPL06_OVERSAMP_1 (0x00)	  // 3.6ms		5Pa
#define SPL06_OVERSAMP_2 (0x01)	  // 5.2ms
#define SPL06_OVERSAMP_4 (0x02)	  // 8.4ms		2.5Pa
#define SPL06_OVERSAMP_8 (0x03)	  // 14.8ms
#define SPL06_OVERSAMP_16 (0x04)  // 27.6ms		1.2Pa
#define SPL06_OVERSAMP_32 (0x05)  // 53.2ms		0.9Pa
#define SPL06_OVERSAMP_64 (0x06)  // 104.4ms	0.5Pa
#define SPL06_OVERSAMP_128 (0x07) // 206.8ms

#define SPL06_Pre_MODE ((SPL06_MEASURE_128 << 4) | (SPL06_OVERSAMP_32))
#define SPL06_Temp_MODE (0x80 | (SPL06_MEASURE_32 << 4) | (SPL06_OVERSAMP_8))

#define SPL06_MODE (SPL06_CONTINUOUS_MODE)

#define SPL06_CONTINUOUS_MODE (0x07)
#define SPL06_Standby_MODE (0x00)
#define SPL06_Command_MODE (0x01)

/**************************************************************************
	SPL06读数据函数
	返回  值：1:成功, 其他:错误代码
**************************************************************************/
uint8_t uSPL06_ReadData(uint8_t uReg_Add, uint8_t *uBuf, uint8_t uNum);

/**************************************************************************
	SPL06写数据函数
	返回  值：1:成功, 其他:错误代码
**************************************************************************/
uint8_t uSPL06_WriteReg(uint8_t uReg_Add, uint8_t uReg_Data);

/**************************************************************************
	SPL06初始化
**************************************************************************/
uint8_t uSPL06_Init(void);

/**************************************************************************
	uSPL06_ReadID函数，读取SPL06 ID并返回该值
	返回  值：ID
**************************************************************************/
uint8_t uSPL06_ReadID(void);

/**************************************************************************
	vSPL06_Reset函数，SPL06复位
**************************************************************************/
void vSPL06_Reset(void);

/**************************************************************************
	vSPL06_Get_Calib_param函数，读取SPL06 校验值，存储在spl06Calib中
	返回  值：无
**************************************************************************/
void vSPL06_Get_Calib_param(void);

/**
 * @brief 将温度值转化为真实值
 *
 * @param rawfTemp 读取的寄存器温度值
 * @return float 返回真实的温度值
 */
float fSPL06_Get_Temp(int32_t rawTemp);

/**
 * @brief 将气压值转化为真实值
 *
 * @param rawfPres 读取的气压值
 * @param rawfTemp 读取的温度值
 * @return float 真实的气压值
 */
float fSPL06_Get_Pres(int32_t rawPres, int32_t rawTemp);

/**************************************************************************
 * 获取SPL06的气压，海拔和温度数据
 **************************************************************************/
float xSPL06_Get_Data(float fPres, float fTemp, _SPL06_ *SPL, uint8_t uAve_Flag);

/**
 * @brief 将气压值转化为海拔
 *
 * @param fPres 真实的气压值
 * @return float 海拔高度
 */
float fSPL06_PresToAlt(float fPres);

/**
 * @brief 获取气压值和温度值
 *
 * @param fPres 气压值
 * @param fTemp 温度值
 */
void vSPL06_Get_PT(float *fPres, float *fTemp);
#endif
