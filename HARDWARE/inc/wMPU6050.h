#ifndef __WMPU6050_H
#define __WMPU6050_H

/******************************MPU6050参数宏定义*******************************/
#include "stm32f10x.h"

#define MPU6050_ADDR	(0X68<<1)  //MPU6050地址,模块的A0引脚接GND，IIC的7位地址为0x68，若接到VCC，需要改为0x69

#define MPU6050_I2CMST_DELAY_REG		0X67	//IIC主机延时管理寄存器
#define MPU6050_SIGPATH_RST_REG			0X68	//信号通道复位寄存器
#define MPU6050_MDETECT_CTRL_REG		0X69	//运动检测控制寄存器
#define MPU6050_USER_CTRL_REG			0X6A	//用户控制寄存器
#define MPU6050_PWR_MGMT1_REG			0X6B	//电源管理寄存器1
#define MPU6050_PWR_MGMT2_REG			0X6C	//电源管理寄存器2 
#define MPU6050_FIFO_CNTH_REG			0X72	//FIFO计数寄存器高八位
#define MPU6050_FIFO_CNTL_REG			0X73	//FIFO计数寄存器低八位
#define MPU6050_FIFO_RW_REG				0X74	//FIFO读写寄存器
#define MPU6050_DEVICE_ID_REG			0X75	//器件ID寄存器


//MPU6500的内部寄存器
#define MPU6050_SELF_TESTX_REG			0X0D	//自检寄存器X
#define MPU6050_SELF_TESTY_REG			0X0E	//自检寄存器Y
#define MPU6050_SELF_TESTZ_REG			0X0F	//自检寄存器Z
#define MPU6050_SELF_TESTA_REG			0X10	//自检寄存器A

#define MPU6050_SAMPLE_RATE_REG			0X19	//采样频率分频器
#define MPU6050_CFG_REG				    0X1A	//配置寄存器
#define MPU6050_GYRO_CFG_REG			0X1B	//陀螺仪配置寄存器
#define MPU6050_ACCEL_CFG_REG			0X1C	//加速度计配置寄存器
#define MPU6050_MOTION_DET_REG			0X1F	//运动检测阀值设置寄存器
#define MPU6050_FIFO_EN_REG				0X23	//FIFO使能寄存器
#define MPU6050_I2CMST_CTRL_REG			0X24	//IIC主机控制寄存器

#define MPU6050_I2CSLV0_ADDR_REG		0X25	//IIC从机0器件地址寄存器
#define MPU6050_I2CSLV0_REG				0X26	//IIC从机0数据地址寄存器
#define MPU6050_I2CSLV0_CTRL_REG		0X27	//IIC从机0控制寄存器

#define MPU6050_I2CSLV1_ADDR_REG		0X28	//IIC从机1器件地址寄存器
#define MPU6050_I2CSLV1_REG				0X29	//IIC从机1数据地址寄存器
#define MPU6050_I2CSLV1_CTRL_REG		0X2A	//IIC从机1控制寄存器

#define MPU6050_I2CSLV2_ADDR_REG		0X2B	//IIC从机2器件地址寄存器
#define MPU6050_I2CSLV2_REG				0X2C	//IIC从机2数据地址寄存器
#define MPU6050_I2CSLV2_CTRL_REG		0X2D	//IIC从机2控制寄存器

#define MPU6050_I2CSLV3_ADDR_REG		0X2E	//IIC从机3器件地址寄存器
#define MPU6050_I2CSLV3_REG				0X2F	//IIC从机3数据地址寄存器
#define MPU6050_I2CSLV3_CTRL_REG		0X30	//IIC从机3控制寄存器

#define MPU6050_I2CSLV4_ADDR_REG		0X31	//IIC从机4器件地址寄存器
#define MPU6050_I2CSLV4_REG				0X32	//IIC从机4数据地址寄存器
#define MPU6050_I2CSLV4_DO_REG			0X33	//IIC从机4写数据寄存器
#define MPU6050_I2CSLV4_CTRL_REG		0X34	//IIC从机4控制寄存器
#define MPU6050_I2CSLV4_DI_REG			0X35	//IIC从机4读数据寄存器

#define MPU6050_I2CMST_STA_REG			0X36	//IIC主机状态寄存器
#define MPU6050_INTBP_CFG_REG			0X37	//中断/旁路设置寄存器
#define MPU6050_INT_EN_REG				0X38	//中断使能寄存器
#define MPU6050_INT_STA_REG		  		0X3A	//中断状态寄存器

#define MPU6050_ACCEL_XOUTH_REG			0X3B	//加速度值,X轴高8位寄存器
#define MPU6050_ACCEL_XOUTL_REG			0X3C	//加速度值,X轴低8位寄存器
#define MPU6050_ACCEL_YOUTH_REG			0X3D	//加速度值,Y轴高8位寄存器
#define MPU6050_ACCEL_YOUTL_REG			0X3E	//加速度值,Y轴低8位寄存器
#define MPU6050_ACCEL_ZOUTH_REG			0X3F	//加速度值,Z轴高8位寄存器
#define MPU6050_ACCEL_ZOUTL_REG			0X40	//加速度值,Z轴低8位寄存器

#define MPU6050_TEMP_OUTH_REG			0X41	//温度值高八位寄存器
#define MPU6050_TEMP_OUTL_REG			0X42	//温度值低8位寄存器

#define MPU6050_GYRO_XOUTH_REG			0X43	//陀螺仪值,X轴高8位寄存器
#define MPU6050_GYRO_XOUTL_REG			0X44	//陀螺仪值,X轴低8位寄存器
#define MPU6050_GYRO_YOUTH_REG			0X45	//陀螺仪值,Y轴高8位寄存器
#define MPU6050_GYRO_YOUTL_REG			0X46	//陀螺仪值,Y轴低8位寄存器
#define MPU6050_GYRO_ZOUTH_REG			0X47	//陀螺仪值,Z轴高8位寄存器
#define MPU6050_GYRO_ZOUTL_REG			0X48	//陀螺仪值,Z轴低8位寄存器

#define MPU6050_I2CSLV0_DO_REG			0X63	//IIC从机0数据寄存器
#define MPU6050_I2CSLV1_DO_REG			0X64	//IIC从机1数据寄存器
#define MPU6050_I2CSLV2_DO_REG			0X65	//IIC从机2数据寄存器
#define MPU6050_I2CSLV3_DO_REG			0X66	//IIC从机3数据寄存器

#define MPU6050_GYRO_FS_250				0X00	//陀螺仪测量范围正负250度/s		
#define MPU6050_GYRO_FS_500				0X01	//陀螺仪测量范围正负500度/s		
#define MPU6050_GYRO_FS_1000			0X02	//陀螺仪测量范围正负1000度/s		
#define MPU6050_GYRO_FS_2000			0X03 	//陀螺仪测量范围正负2000度/s		


#define MPU6050_ACCEL_FS_2         		0X00	//加速度测量范围正负2g/s
#define MPU6050_ACCEL_FS_4				0X01
#define MPU6050_ACCEL_FS_8				0X02
#define MPU6050_ACCEL_FS_16				0X03  



/******************************wMPU6050.c需要用的自定义宏*******************************/


#define MPU6050_GYRO_RANGE 		MPU6050_GYRO_FS_2000	//正负2000度/s
#define MPU6050_ACCEL_RANGE 	MPU6050_ACCEL_FS_2		//2g范围 	
#define MPU6050_SMP_RATE 	500		//MPU采样率200hz

#ifndef	CONSTANT_G
#define CONSTANT_G      9.80665f
#endif


/**************************************************************************
	MPU6050初始化函数，返回值1:成功
**************************************************************************/
uint8_t uMPU6050_Init(void);

/**************************************************************************
	MPU6050写数据函数，返回值1:成功
**************************************************************************/
uint8_t uMPU6050_WriteReg(uint8_t uReg_Add,uint8_t uReg_Data);

/**************************************************************************
	MPU6050读数据函数，返回值1:成功
**************************************************************************/
uint8_t uMPU6050_ReadData(uint8_t uReg_Add,uint8_t* uBuf,uint8_t uNum);

/**************************************************************************
	MPU6050低通滤波器设置，返回值1:成功
**************************************************************************/
uint8_t uMPU6050_Set_LPF(uint16_t uLpf);

/**************************************************************************
	MPU6050采样率设置，返回值1:成功
**************************************************************************/
uint8_t uMPU6050_Set_Rate(uint16_t uRate);

/**************************************************************************
	获得陀螺仪值(校正后值)函数真实读取值为sGyro[3]+sBias_Gyro[3]，
	内部包括需要自己定义的宏CONTROL_DELAY及3个全局变量
	sBias_Cnt，sGyro[3]，sBias_Gyro[3]
	返回值1:成功
**************************************************************************/
uint8_t uMPU6050_Get_Gyro(short *sG);

/**************************************************************************
	获得加速度值(原始值)函数,内部包括需要自己定义的1个全局变量Acc[3]
	返回值1:成功
**************************************************************************/
uint8_t uMPU6050_Get_Acc(short *sA);

/**************************************************************************
  	Function: 得到加速度及陀螺仪的真实模拟值
	返回  值：1:成功, 其他:错误代码
**************************************************************************/
void vGet_Gy_Acc(short*sA, short*sG,float *fA,float *fG);

#endif  
