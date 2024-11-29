#ifndef __WI2C_H
#define __WI2C_H

#include "stm32f10x.h"

#define I2C_WR 0 /* 写控制bit */
#define I2C_RD 1 /* 读控制bit */

/**************************时钟配置********************************/
#define DEV_GPIO_CLK RCC_APB2Periph_GPIOB // GPIO口时钟使能

/**************************GPIO口配置********************************/

#define DEV_I2C_SCL_GPIOx GPIOB			// GPIO口
#define DEV_I2C_SCL_GPIOPin GPIO_Pin_6	// SCL引脚
#define DEV_I2C_SDA_GPIOx GPIOB			// GPIO口
#define DEV_I2C_SDA_GPIOPin GPIO_Pin_7	// SDA引脚
#define DEV_GPIO_Mode GPIO_Mode_Out_OD	// GPIO口复用模式开漏
#define DEV_GPIO_Speed GPIO_Speed_50MHz // GPIO时钟频率

/**************************I2C配置********************************/
#define DEV_I2C_OwnAddress1 0xf0 // I2C_Init中地址
#define DEV_I2Cx I2C1			 // I2C_Init中I2Cx选择

/* 定义读写SCL和SDA的宏，已增加代码的可移植性和可阅读性 */
#if 0																	   /* 条件编译： 1 选择GPIO的库函数实现IO读写 */
#define I2C_SCL_1() GPIO_SetBits(DEV_I2C_SCL_GPIOx, DEV_I2C_SCL_GPIOPin)   /* SCL = 1 */
#define I2C_SCL_0() GPIO_ResetBits(DEV_I2C_SCL_GPIOx, DEV_I2C_SCL_GPIOPin) /* SCL = 0 */

#define I2C_SDA_1() GPIO_SetBits(DEV_I2C_SDA_GPIOx, DEV_I2C_SDA_GPIOPin)   /* SDA = 1 */
#define I2C_SDA_0() GPIO_ResetBits(DEV_I2C_SDA_GPIOx, DEV_I2C_SDA_GPIOPin) /* SDA = 0 */

#define I2C_SDA_READ() GPIO_ReadInputDataBit(DEV_I2C_SDA_GPIOx, DEV_I2C_SDA_GPIOPin) /* 读SDA口线状态 */

#else /* 这个分支选择直接寄存器操作实现IO读写 */
/*　注意：如下写法，在IAR最高级别优化时，会被编译器错误优化 */
#define I2C_SCL_1() DEV_I2C_SCL_GPIOx->BSRR = DEV_I2C_SCL_GPIOPin /* SCL = 1 */
#define I2C_SCL_0() DEV_I2C_SCL_GPIOx->BRR = DEV_I2C_SCL_GPIOPin  /* SCL = 0 */

#define I2C_SDA_1() DEV_I2C_SDA_GPIOx->BSRR = DEV_I2C_SDA_GPIOPin /* SDA = 1 */
#define I2C_SDA_0() DEV_I2C_SDA_GPIOx->BRR = DEV_I2C_SDA_GPIOPin  /* SDA = 0 */

#define I2C_SDA_READ() ((DEV_I2C_SDA_GPIOx->IDR & DEV_I2C_SDA_GPIOPin) != 0) /* 读SDA口线状态 */
#endif

/**************************I2C相关的函数********************************/
/**************************************************************************
	vSoftI2C_Bus_Init
	I2C初始化
**************************************************************************/
void vSoftI2C_Bus_Init(void);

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
uint8_t uI2C_BufferRead(uint8_t *uBuf, uint8_t uS_Addr, uint8_t uI_Addr, u16 uNum);

/***************************************************************************
 *	函 数 名: uI2C_CheckDevice
 *	功能说明: 检测I2C总线设备，CPU向发送设备地址，然后读取设备应答来判断该设备是否存在
 *	形    参：uAddress：设备的I2C总线地址
 *	返 回 值: 返回值 0 表示正确， 返回1表示未探测到
 ***************************************************************************/
uint8_t uI2C_CheckDevice(uint8_t uAddress);

#endif
