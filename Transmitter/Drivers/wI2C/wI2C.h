#ifndef __WI2C_H
#define __WI2C_H

#include "stm32f10x.h"

/**************************时钟配置********************************/
#define DEV_I2C_CLK                                   RCC_APB1Periph_I2C1 //I2C时钟使能
#define DEV_GPIO_CLK                                  RCC_APB2Periph_GPIOB   //GPIO口时钟使能 

/**************************GPIO口配置********************************/

#define DEV_I2C_SCL_GPIOx                             GPIOB   //GPIO口
#define DEV_I2C_SCL_GPIOPin                           GPIO_Pin_6 //SCL引脚
#define DEV_I2C_SDA_GPIOx                             GPIOB //GPIO口
#define DEV_I2C_SDA_GPIOPin                           GPIO_Pin_7//SDA引脚
#define DEV_GPIO_Mode                                 GPIO_Mode_AF_OD//GPIO口复用模式开漏推挽输出？
#define DEV_GPIO_Speed                                GPIO_Speed_50MHz//GPIO时钟频率

/**************************I2C配置********************************/
#define DEV_I2C_Clock_Speed                           100000  //I2C_Init中速率
#define DEV_I2C_OwnAddress1                           0xf0    //I2C_Init中地址
#define DEV_I2Cx                                      I2C1    //I2C_Init中I2Cx选择


#define DEV_I2C_TIMEOUT              ((uint32_t)0x1000)
#define DEV_I2C_LONG_TIMEOUT         ((uint32_t)(10 * DEV_I2C_TIMEOUT ))


/**************************I2C相关的函数********************************/
void vI2C_Bus_Init(void);//I2C初始化

/**************************************************************************
	I2C写数据，写一个字节到I2C设备，写的过程参考stm32参考手册主发送器时序图245
 	uS_Addr:从设备地址
	uI_Addr：从设备内部地址,不能为0xff
**************************************************************************/
uint8_t uI2C_ByteWrite(uint8_t uBuf, uint8_t uS_Addr, uint8_t uI_Addr);

/**************************************************************************
	从I2C设备里面读取一块数据 时序为：发地址写，发指令，发地址读，读数据
	@arg uBuf:存放从slave读取的数据的缓冲区指针
	@arg uS_Addr:接收数据的从设备的地址
	@arg uI_Addr:从设备内部地址
	@arg uNum:要从从设备读取的字节数
	@retval  正常返回1，异常返回0
**************************************************************************/
uint8_t uI2C_BufferRead(uint8_t* uBuf, uint8_t uS_Addr, uint8_t uI_Addr, u16 uNum);

/**************************************************************************
	@brief   从I2C设备里面读取一块数据时序为 :发地址读，读数据。
	与uI2C_ByteWrite配合使用（例如MS5611）
	@param   
	@arg uBuf:存放从slave读取的数据的缓冲区指针
	@arg uS_Addr:接收数据的从设备的地址
	@arg uNum:要从从设备读取的字节数
	@retval  正常返回1，异常返回0
**************************************************************************/
uint8_t uI2C_DataRead(uint8_t* uBuf, uint8_t uS_Addr, u16 uNum);

#endif

