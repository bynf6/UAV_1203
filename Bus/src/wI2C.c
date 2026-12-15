/**************************************************************************
	@file    I2C.c
	@version V1.0
	@date    2022.01.22
**************************************************************************/
#include "wI2C.h"

/**
 * @brief 软件I2C引脚初始化
 *
 */
void vSoftI2C_Bus_Init(void)
{
	GPIO_InitTypeDef GPIO_Init_Struct;
	// 使能端口时钟
	RCC_APB2PeriphClockCmd(DEV_GPIO_CLK, ENABLE);
	// GPIO端口配置
	GPIO_Init_Struct.GPIO_Pin = DEV_I2C_SCL_GPIOPin | DEV_I2C_SDA_GPIOPin;
	GPIO_Init_Struct.GPIO_Mode = DEV_GPIO_Mode;	  // 复用推挽输出
	GPIO_Init_Struct.GPIO_Speed = DEV_GPIO_Speed; // 50M
	// 初始化GPIO
	GPIO_Init(DEV_I2C_SCL_GPIOx, &GPIO_Init_Struct);
}

/**
 * @brief 检测I2C总线设备，CPU向发送设备地址，然后读取设备应答来判断该设备是否存在
 *
 * @param uAddress 设备的I2C总线地址
 * @return uint8_t
 */
uint8_t uI2C_CheckDevice(uint8_t uAddress)
{
	uint8_t ucAck;

	vI2C_Start(); /* 发送启动信号 */

	/* 发送设备地址+读写控制bit（0 = w， 1 = r) bit7 先传 */
	vI2C_SendByte(uAddress | I2C_WR);
	ucAck = uI2C_WaitAck(); /* 检测设备的ACK应答 */

	vI2C_Stop(); /* 发送停止信号 */

	return ucAck;
}

/**
 * @brief I2C写数据，写一个字节到I2C设备写的过程参考stm32参考手册主发送器时序图245
 *
 * @param uBuf 写入的数据
 * @param uS_Addr 从设备地址
 * @param uI_Addr 从设备内部寄存器地址,不能为0xff
 * @return uint8_t
 */
uint8_t uI2C_ByteWrite(uint8_t uBuf, uint8_t uS_Addr, uint8_t uI_Addr)
{
	vI2C_Start();
	vI2C_SendByte(uS_Addr);
	if (uI2C_WaitAck())
	{
		vI2C_Stop();
		return 0;
	}
	vI2C_SendByte(uI_Addr);
	if (uI2C_WaitAck())
	{
		vI2C_Stop();
		return 0;
	}
	vI2C_SendByte(uBuf);
	if (uI2C_WaitAck())
	{
		vI2C_Stop();
		return 0;
	}
	vI2C_Stop();

	return 1;
}

/**************************************************************************
	@brief   从I2C设备里面读取一块数据时序为 :发地址写，发指令，发地址读，读数据
	@param
	@arg uBuf:缓冲区指针，用于存放从slave读取的数据
	@arg uS_Addr:接收数据的从设备地址
	@arg uI_Addr:从设备内部寄存器地址
	@arg uNum:要读取的字节数
	@return  正常返回1，异常返回0
*************************************************************************/
uint8_t uI2C_BufferRead(uint8_t *uBuf, uint8_t uS_Addr, uint8_t uI_Addr, uint16_t uNum)
{
	uint16_t i;

	if (uBuf == 0 || uNum == 0)
		return 0;

	/* 起始信号	*/
	vI2C_Start();
	/* 主机写数据到从地址	*/
	vI2C_SendByte(uS_Addr | I2C_WR);
	/* 等待应答信号	*/
	if (uI2C_WaitAck())
	{
		vI2C_Stop();
		return 0;
	}
	/* 发从地址来写	*/
	vI2C_SendByte(uI_Addr);
	if (uI2C_WaitAck())
	{
		vI2C_Stop();
		return 0;
	}
	/* 起始信号	*/
	vI2C_Start();
	/* 主机从从地址读数据	*/
	vI2C_SendByte(uS_Addr | I2C_RD);
	/* 等待应答信号	*/
	if (uI2C_WaitAck())
	{
		vI2C_Stop();
		return 0;
	}
	/* 读数据到uBuf	*/
	for (i = 0; i < uNum - 1U; i++)
	{
		*uBuf = uI2C_uReadByte(1);
		uBuf++;
	}
	/* 发送非应答信号，停止接收	*/
	*uBuf = uI2C_uReadByte(0);
	/* 停止信号 */
	vI2C_Stop();
	return 1;
}

/**
 * @brief I2C总线位延迟，最快400KHz
 *
 */
static void svI2C_Delay(void)
{
	uint8_t i;

	/*　
		下面的时间是通过逻辑分析仪测试得到的。
	工作条件：CPU主频72MHz ，MDK编译环境，1级优化

		循环次数为10时，SCL频率 = 205KHz
		循环次数为7时，SCL频率 = 347KHz， SCL高电平时间1.5us，SCL低电平时间2.87us
		循环次数为5时，SCL频率 = 421KHz， SCL高电平时间1.25us，SCL低电平时间2.375us
	*/
	//	vDelay_us(10);
	for (i = 0; i < 10; i++)
		;
}

/**
 * @brief CPU发起I2C总线启动信号
 *
 */
static void vI2C_Start(void)
{
	/* 当SCL高电平时，SDA出现一个下跳沿表示I2C总线启动信号 */
	I2C_SDA_1();
	I2C_SCL_1();
	svI2C_Delay();
	I2C_SDA_0();
	svI2C_Delay();
	I2C_SCL_0();
	svI2C_Delay();
}

/**
 * @brief CPU发起I2C总线停止信号
 *
 */
static void vI2C_Stop(void)
{
	/* 当SCL高电平时，SDA出现一个上跳沿表示I2C总线停止信号 */
	I2C_SDA_0();
	I2C_SCL_1();
	svI2C_Delay();
	I2C_SDA_1();
}

/**
 * @brief CPU向I2C总线设备发送8bit数据
 *
 * @param uBuf 等待发送的字节
 */
static void vI2C_SendByte(uint8_t uBuf)
{
	uint8_t uCnt;

	/* 先发送字节的高位bit7 */
	for (uCnt = 0; uCnt < 8; uCnt++)
	{
		/* 提取高位bit并发送 */
		if (uBuf & 0x80)
		{
			I2C_SDA_1();
		}
		else
		{
			I2C_SDA_0();
		}
		/* 发送数据	*/
		svI2C_Delay();
		I2C_SCL_1();
		svI2C_Delay();
		I2C_SCL_0();
		/* 若发送完成释放总线 */
		if (uCnt == 7)
		{
			I2C_SDA_1();
		}
		uBuf <<= 1; /* 左移一个bit */
		svI2C_Delay();
	}
}

/**
 * @brief CPU从I2C总线设备读取8bit数据
 *
 * @param uAck 是否发送应答信号,0不发送,1发送应答信号
 * @return uint8_t 读到的数据
 */
static uint8_t uI2C_uReadByte(u8 uAck)
{
	uint8_t uCnt;
	uint8_t uData;

	/* 读到第1个bit为数据的bit7 */
	uData = 0;
	for (uCnt = 0; uCnt < 8; uCnt++)
	{
		/* 左移读取下一个bit数据 */
		uData <<= 1;
		I2C_SCL_1();
		svI2C_Delay();
		/* 若SDA读取的bit为1,低位置1,否则置0 */
		if (I2C_SDA_READ())
		{
			uData++;
		}
		I2C_SCL_0();
		svI2C_Delay();
	}

	/* 是否发送应答信号 */
	if (uAck == 0)
		vI2C_NoAck();
	else
		vI2C_Ack();

	return uData;
}

/**
 * @brief CPU产生一个时钟,并读取器件的ACK应答信号
 *
 * @return uint8_t 返回0表示正确应答,1表示无器件响应
 */
static uint8_t uI2C_WaitAck(void)
{
	uint16_t uRetry;
	uint8_t uRespond;

	/* CPU释放SDA总线 */
	I2C_SDA_1();

	for (uRetry = 0; uRetry < 1000U; uRetry++)
	{
		svI2C_Delay();
		I2C_SCL_1();
		svI2C_Delay();

		if (!I2C_SDA_READ())
		{
			I2C_SCL_0();
			return 0;
		}

		I2C_SCL_0();
		svI2C_Delay();
	}

	I2C_SDA_1();
	I2C_SCL_0();
	uRespond = 1;
	return uRespond;
}

/**
 * @brief CPU产生一个ACK信号
 *
 */
static void vI2C_Ack(void)
{
	I2C_SDA_0(); /* CPU驱动SDA = 0 */
	svI2C_Delay();
	I2C_SCL_1(); /* CPU产生1个时钟 */
	svI2C_Delay();
	I2C_SCL_0();
	svI2C_Delay();
	I2C_SDA_1(); /* CPU释放SDA总线 */
}

/**
 * @brief CPU产生1个NACK信号
 *
 */
static void vI2C_NoAck(void)
{
	I2C_SDA_1(); /* CPU驱动SDA = 1 */
	svI2C_Delay();
	I2C_SCL_1(); /* CPU产生1个时钟 */
	svI2C_Delay();
	I2C_SCL_0();
	svI2C_Delay();
}
