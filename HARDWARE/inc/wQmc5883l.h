#ifndef __WQMC5883L_H
#define __WQMC5883L_H

#include "stm32f10x.h"
#include "wSystem.h"
// SI pin to VDD
#define QMC5883L_ADDR (0x0D << 1)
// SI pin to END
// #define QMC5883L_ADDR (0x0C << 1)

#define QMC5883L_X_LSB_REG 0x00 // x轴磁力ADC值低八位[7:0]
#define QMC5883L_X_MSB_REG 0x01 // x轴磁力ADC值高八位[15:8]
#define QMC5883L_Y_LSB_REG 0x02 // y轴磁力ADC值低八位[7:0]
#define QMC5883L_Y_MSB_REG 0x03 // y轴磁力ADC值高八位[15:8]
#define QMC5883L_Z_LSB_REG 0x04 // z轴磁力ADC值低八位[7:0]
#define QMC5883L_Z_MSB_REG 0x05 // z轴磁力ADC值高八位[15:8]

#define QMC5883L_STATUS_REG 0x06 /*[0]:DRDY,Data Ready Register \
								   "0":no new data,"1":new data is ready */
								 /*[1]:OVL,Overflow flag\
								   "0":normal,"1":data overflow*/
								 /*[2]:DOR,Data Skip
								   "0":normal,"1":data skipped for reading*/
#define QMC5883L_TEMP_LSB_REG 0x07
#define QMC5883L_TEMP_MSB_REG 0x08

#define QMC5883L_CONRTOL_REG 0x09 //[7:6]OSR,[5:4]RNG,[3:2]ODR,[1:0]MODE

#define QMC5883L_RESET_REG 0x0B
#define QMC5883L_CHIP_ID_REG 0x0D

// 模块模式设置[1:0]
#define QMC5883L_CONRTOL_MODE0 0x00 // Standby
#define QMC5883L_CONRTOL_MODE1 0x01 // Continuous
#define QMC5883L_CONRTOL_MODE2 0x02 // Reserve
#define QMC5883L_CONRTOL_MODE3 0x03 // Reserve

// 数据采集频率[3:2]
#define QMC5883L_CONRTOL_ODR0 0x00 // 10Hz
#define QMC5883L_CONRTOL_ODR1 0x01 // 50Hz
#define QMC5883L_CONRTOL_ODR2 0x02 // 100Hz
#define QMC5883L_CONRTOL_ODR3 0x03 // 200Hz

// 灵敏度设置[5:4]
#define QMC5883L_CONRTOL_RNG0 0x00 // 2G
#define QMC5883L_CONRTOL_RNG1 0x01 // 8G
#define QMC5883L_CONRTOL_RNG2 0x02 // Reserve
#define QMC5883L_CONRTOL_RNG3 0x03 // Reserve

// 过采样率设置[7:6]
#define QMC5883L_CONRTOL_OSR0 0x00 // 512
#define QMC5883L_CONRTOL_OSR1 0x01 // 256
#define QMC5883L_CONRTOL_OSR2 0x02 // 128
#define QMC5883L_CONRTOL_OSR3 0x03 // 64

// 磁力计校准参数结构体
typedef struct
{
	int16_t Mag_max[3]; // 磁力计三轴测量范围右值
	int16_t Mag_min[3]; // 磁力计三轴测量范围左值
	int16_t Mag_val[3]; // 磁力计测量方向
	float Mag_gain[3];	// 磁力计三轴增益
} Mag_Cal_Param;

#define X_MIN -2155
#define X_MAX 807
#define X_GAIN 1
#define Y_MIN -2762
#define Y_MAX 62
#define Y_GAIN 1.0496
#define Z_MIN -628
#define Z_MAX 2065
#define Z_GAIN 1.0999

void vCalibrate(int16_t *input, Mag_Cal_Param *param);
void vMag_Calibration(void);
void vGet_Mag_Cal(void);
/**************************************************************************
QMC5883L初始化函数，返回值1:成功
**************************************************************************/
uint8_t uQMC5883L_Init(bool flag);

/**************************************************************************
QMC5883L写数据函数，返回值1:成功
**************************************************************************/
uint8_t uQMC5883L_WriteReg(uint8_t uReg_Add, uint8_t uReg_Data);

/**************************************************************************
QMC5883L读数据函数，返回值1:成功
**************************************************************************/
uint8_t uQMC5883L_ReadData(uint8_t uReg_Add, uint8_t *uBuf, uint8_t uNum);

// 发复位指令,没有从地址，设置为0xff
void vQMC5883L_Reset(void);
// 读取QMC5883L的ID值
uint8_t vQMC5883L_ReadID(void);

// 读取三轴磁力的ADC值
uint8_t vQMC5883L_Get_Mag(short *sM);

// 磁力计输出值校准
void vGet_Mag(short *sM, float *fM);

void judge(int16_t *In, int16_t *max, int16_t *min, int16_t *offset);
#endif /*__WQMC5883L_H*/
