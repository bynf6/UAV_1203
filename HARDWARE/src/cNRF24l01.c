/**************************************************************************
	@file    cNRF24l01.c
	@version V1.0
	@date    2023.03.22
**************************************************************************/
#include "cNRF24l01.h"
#include "wSysTick_Delay.h"
#include "cSPI.h"

u8 suRxBuf[RX_PLOAD_WIDTH]; // 接收数据缓存

static SemaphoreHandle_t hNRF1_Ready; // 数据已经成功读取，中断中使用
static SemaphoreHandle_t hNRF2_Ready; // 数据已经成功读取，中断中使用

/**************************************************************************
  NRF1引脚初始化，CE使用PA8 CSN使用PA4 IRQ使用PB0
**************************************************************************/
void vNRF1_SPI_Init(void)
{
	SPI_InitTypeDef SPI_InitStructure;
	GPIO_InitTypeDef GPIO_InitStructure;

	/*开启相应IO端口的时钟*/
	RCC_APB2PeriphClockCmd(NRF1_SPI_CLK | NRF1_CSN_GPIO_CLK | NRF1_CE_GPIO_CLK | NRF1_IRQ_GPIO_CLK | RCC_APB2Periph_AFIO, ENABLE);

	/*使能SPI1时钟*/
	RCC_APB2PeriphClockCmd(NRF1_SPI_Periph_CLK, ENABLE);

	/*配置 SPI_NRF1_SPI的 SCK,MISO,MOSI引脚 */
	GPIO_InitStructure.GPIO_Pin = NRF1_SPI_SCK_PIN | NRF1_SPI_MISO_PIN | NRF1_SPI_MOSI_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_10MHz;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP; // 复用功能
	GPIO_Init(NRF1_SPI_GPIO_PORT, &GPIO_InitStructure);

	/*配置SPI_NRF1_SPI的CE引脚,和SPI_NRF1_SPI的 CSN 引脚*/
	GPIO_InitStructure.GPIO_Pin = NRF1_CSN_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_10MHz;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_Init(NRF1_CSN_GPIO_PORT, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin = NRF1_CE_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_10MHz;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_Init(NRF1_CE_GPIO_PORT, &GPIO_InitStructure);

	// /*配置SPI_NRF1_SPI的IRQ引脚*/
	// GPIO_InitStructure.GPIO_Pin = NRF1_IRQ_PIN;
	// GPIO_InitStructure.GPIO_Speed = GPIO_Speed_10MHz;
	// GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU; // 上拉输入
	// GPIO_Init(NRF1_IRQ_GPIO_PORT, &GPIO_InitStructure);

	/* 这是自定义的宏，用于拉高csn引脚，NRF1进入空闲状态 */
	vNRF_CSN_HIGH(NRF1_SPIx);
	SPI_I2S_DeInit(NRF1_SPIx);
	SPI_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex; // 双线全双工
	SPI_InitStructure.SPI_Mode = SPI_Mode_Master;					   // 主模式
	SPI_InitStructure.SPI_DataSize = SPI_DataSize_8b;				   // 数据大小8位
	SPI_InitStructure.SPI_CPOL = SPI_CPOL_Low;						   // 时钟极性，空闲时为低
	SPI_InitStructure.SPI_CPHA = SPI_CPHA_1Edge;					   // 第1个边沿有效，上升沿为采样时刻
	SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;						   // NSS信号由软件产生
	SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_8; // 8分频，9MHz
	SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;				   // 高位在前
	SPI_InitStructure.SPI_CRCPolynomial = 7;
	SPI_Init(NRF1_SPIx, &SPI_InitStructure);
	/* Enable NRF1_SPIx  */
	SPI_Cmd(NRF1_SPIx, ENABLE);

	uNRF_Check(NRF1_SPIx); // 检查是否正常工作
}

/**************************************************************************
  NRF2引脚初始化，CE使用PA8 CSN使用PA4 IRQ使用PB0
**************************************************************************/
bool xNRF2_SPI_Init(void)
{
	SPI_InitTypeDef SPI_InitStructure;
	GPIO_InitTypeDef GPIO_InitStructure;

	/*开启相应IO端口的时钟*/
	RCC_APB2PeriphClockCmd(NRF2_SPI_CLK | NRF2_CSN_GPIO_CLK | NRF2_CE_GPIO_CLK | NRF2_IRQ_GPIO_CLK | RCC_APB2Periph_AFIO, ENABLE);

	/*使能SPI2时钟*/
	RCC_APB1PeriphClockCmd(NRF2_SPI_Periph_CLK, ENABLE);

	/*配置 SPI_NRF2_SPI的 SCK,MISO,MOSI引脚 */
	GPIO_InitStructure.GPIO_Pin = NRF2_SPI_SCK_PIN | NRF2_SPI_MISO_PIN | NRF2_SPI_MOSI_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_10MHz;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP; // 复用功能
	GPIO_Init(NRF2_SPI_GPIO_PORT, &GPIO_InitStructure);

	/*配置SPI_NRF2_SPI的CE引脚,和SPI_NRF2_SPI的 CSN 引脚*/
	GPIO_InitStructure.GPIO_Pin = NRF2_CSN_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_10MHz;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_Init(NRF2_CSN_GPIO_PORT, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin = NRF2_CE_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_10MHz;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_Init(NRF2_CE_GPIO_PORT, &GPIO_InitStructure);

	// /*配置SPI_NRF2_SPI的IRQ引脚*/
	// GPIO_InitStructure.GPIO_Pin = NRF2_IRQ_PIN;
	// GPIO_InitStructure.GPIO_Speed = GPIO_Speed_10MHz;
	// GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU; // 上拉输入
	// GPIO_Init(NRF2_IRQ_GPIO_PORT, &GPIO_InitStructure);

	/* 这是自定义的宏，用于拉高csn引脚，NRF2进入空闲状态 */
	vNRF_CSN_HIGH(NRF2_SPIx);
	SPI_I2S_DeInit(NRF2_SPIx);
	SPI_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex; // 双线全双工
	SPI_InitStructure.SPI_Mode = SPI_Mode_Master;					   // 主模式
	SPI_InitStructure.SPI_DataSize = SPI_DataSize_8b;				   // 数据大小8位
	SPI_InitStructure.SPI_CPOL = SPI_CPOL_Low;						   // 时钟极性，空闲时为低
	SPI_InitStructure.SPI_CPHA = SPI_CPHA_1Edge;					   // 第1个边沿有效，上升沿为采样时刻
	SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;						   // NSS信号由软件产生
	SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_8; // 8分频，9MHz
	SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;				   // 高位在前
	SPI_InitStructure.SPI_CRCPolynomial = 7;
	SPI_Init(NRF2_SPIx, &SPI_InitStructure);
	/* Enable NRF2_SPIx  */
	SPI_Cmd(NRF2_SPIx, ENABLE);

	NRF2_EXTI_Config();
	return uNRF_Check(NRF2_SPIx); // 检查是否正常工作
}

/**
 * @brief  配置嵌套向量中断控制器NVIC
 * @param  无
 * @retval 无
 */
static void NRF1_NVIC_Configuration(void)
{
	NVIC_InitTypeDef NVIC_InitStructure;

	/* 配置中断源：NRF1 */
	NVIC_InitStructure.NVIC_IRQChannel = NRF1_IRQ_INT_EXTI_IRQ;
	/* 配置抢占优先级 */
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 5;
	/* 配置子优先级 */
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	/* 使能中断通道 */
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}
/**
 * @brief  配置嵌套向量中断控制器NVIC
 * @param  无
 * @retval 无
 */
static void NRF2_NVIC_Configuration(void)
{
	NVIC_InitTypeDef NVIC_InitStructure;

	/* 配置中断源：NRF2 */
	NVIC_InitStructure.NVIC_IRQChannel = NRF2_IRQ_INT_EXTI_IRQ;
	/* 配置抢占优先级 */
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 5;
	/* 配置子优先级 */
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	/* 使能中断通道 */
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	/* 配置中断源：按键2，其他使用上面相关配置 */
	NVIC_InitStructure.NVIC_IRQChannel = NRF2_IRQ_INT_EXTI_IRQ;
	NVIC_Init(&NVIC_InitStructure);
}

/**
 * @brief  配置 IO为EXTI中断口，并设置中断优先级
 * @param  无
 * @retval 无
 */
void NRF1_EXTI_Config(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	EXTI_InitTypeDef EXTI_InitStructure;

	hNRF1_Ready = xSemaphoreCreateBinary();

	RCC_APB2PeriphClockCmd(NRF1_IRQ_INT_GPIO_CLK, ENABLE); /*开启按键GPIO口的时钟*/

	NRF1_NVIC_Configuration(); /* 配置 NVIC 中断*/

	/*--------------------------NRF1_IRQ配置-----------------------------*/
	GPIO_InitStructure.GPIO_Pin = NRF1_IRQ_INT_GPIO_PIN; /* 选择按键用到的GPIO */
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;		 /* 配置为浮空输入 */
	GPIO_Init(NRF1_IRQ_INT_GPIO_PORT, &GPIO_InitStructure);

	/* 选择EXTI的信号源 */
	GPIO_EXTILineConfig(NRF1_IRQ_INT_EXTI_PORTSOURCE, NRF1_IRQ_INT_EXTI_PINSOURCE);

	EXTI_InitStructure.EXTI_Line = NRF1_IRQ_INT_EXTI_LINE;
	EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;		/* EXTI为中断模式 */
	EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling; /* 上升沿中断 */
	EXTI_InitStructure.EXTI_LineCmd = ENABLE;				/* 使能中断 */
	EXTI_Init(&EXTI_InitStructure);
}

/**
 * @brief  配置 IO为EXTI中断口，并设置中断优先级
 * @param  无
 * @retval 无
 */
void NRF2_EXTI_Config(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	EXTI_InitTypeDef EXTI_InitStructure;

	hNRF2_Ready = xSemaphoreCreateBinary();
	RCC_APB2PeriphClockCmd(NRF2_IRQ_INT_GPIO_CLK, ENABLE); /*开启按键GPIO口的时钟*/
	NRF2_NVIC_Configuration();

	/*--------------------------NRF2_IRQ配置-----------------------------*/
	GPIO_InitStructure.GPIO_Pin = NRF2_IRQ_INT_GPIO_PIN; /* 选择按键用到的GPIO */
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;		 /* 配置为浮空输入 */
	GPIO_Init(NRF2_IRQ_INT_GPIO_PORT, &GPIO_InitStructure);

	/* 选择EXTI的信号源 */
	GPIO_EXTILineConfig(NRF2_IRQ_INT_EXTI_PORTSOURCE, NRF2_IRQ_INT_EXTI_PINSOURCE);

	EXTI_InitStructure.EXTI_Line = NRF2_IRQ_INT_EXTI_LINE;
	EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;		/* EXTI为中断模式 */
	EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling; /* 下降沿中断 */
	EXTI_InitStructure.EXTI_LineCmd = ENABLE;				/* 使能中断 */
	EXTI_Init(&EXTI_InitStructure);
}

/****************************************************************************
 * @brief 获取信号量，若没有信号量则一直等待
 *
 * @param NRF_SPIx
 * @return int 返回：1 获取信号量
 ***************************************************************************/
int xGet_NRFx_Semaphore(SPI_TypeDef *NRF_SPIx)
{
	if (NRF_SPIx == NRF1_SPIx)
		return xSemaphoreTake(hNRF1_Ready, portMAX_DELAY);
	else if (NRF_SPIx == NRF2_SPIx)
		return xSemaphoreTake(hNRF2_Ready, portMAX_DELAY);
	else
		return 0;
}

/***************************************************************************
 * @brief  主要用于nRF与MCU是否正常连接
 * @param  无
 * @retval SUCCESS/ERROR 连接正常/连接失败
 **************************************************************************/
u8 uNRF_Check(SPI_TypeDef *NRF_SPIx)
{
	u8 buf[5] = {0xC2, 0xC2, 0xC2, 0xC2, 0xC2};
	u8 buf1[5];
	u8 i;

	uNRF_WriteBuf(NRF_WRITE_REG + TX_ADDR, buf, 5, NRF_SPIx); /*写入5个字节的地址.  */
	uNRF_ReadBuf(TX_ADDR, buf1, 5, NRF_SPIx);				  /*读出写入的地址 */

	/*比较*/
	for (i = 0; i < 5; i++)
	{
		if (buf1[i] != 0xC2)
			break;
	}

	if (i == 5)
	{
		printf("nRF Connect\r\n");
		return SUCCESS; // MCU与nRF成功连接
	}
	else
	{
		printf("nRF Connect Failed\r\n");
		return ERROR; // MCU与nRF不正常连接
	}
}

/**************************************************************************
 * @brief 用于从nRF的接收缓冲区中读出数据
 *
 * @param NRF_SPIx 选择NRF模块
 * @return u8* 返回数据地址指针或空地址
 *************************************************************************/
u8 *uNRF_Rx_OK(SPI_TypeDef *NRF_SPIx)
{
	u8 uState;
	vNRF_CE_HIGH(NRF_SPIx); // 进入接收模式

	// 若寄存器存在数据则直接读出，否则等待接收
	if (xNRF_Read_IRQ(NRF_SPIx) == 0)
	{
	}
	else
	{
		// 超时自动重发机制
		if (!xGet_NRFx_Semaphore(NRF_SPIx)) // 等待数据
		{
			printf("UAV nrf reset\n");
			return NULL;
		}
	}

	vNRF_CE_LOW(NRF_SPIx); // 进入待机模式

	uState = uNRF_ReadReg(STATUS, NRF_SPIx); // 读取status寄存器的值
	uNRF_WriteReg(NRF_WRITE_REG + STATUS, uState, NRF_SPIx);

	vNRF_CE_HIGH(NRF_SPIx); // 进入接收模式
	/*判断是否接收到数据*/
	if (uState & RX_DR) // 接收到数据
	{
		uNRF_ReadBuf(RD_RX_PLOAD, suRxBuf, RX_PLOAD_WIDTH, NRF_SPIx); // 读取数据
		uNRF_WriteReg(FLUSH_RX, NOP, NRF_SPIx);						  // 清除RX FIFO寄存器
		// printf("from %d\n", (uState & 0x0e) >> 1);
		// printf("get\r\n");
		return suRxBuf;
	}
	else
	{
		// printf("NULL\r\n");
		return NULL;
	}
}

/************************************************************************
 * @brief 用于向nRF的发送缓冲区中写入数据
 *
 * @param uTxBuf 写入的数据
 * @param uNum 数据长度(无效)
 * @param NRF_SPIx NRF模块
 * @return u8 发送结果，成功返回TXDS,失败返回MAXRT或ERROR
 ***********************************************************************/
u8 uNRF_Frame_Send(u8 *uTxBuf, u8 uNum, SPI_TypeDef *NRF_SPIx)
{
	u8 uState;
	vNRF_CE_LOW(NRF_SPIx);										  // CE为低，进入待机模式
	uNRF_WriteBuf(WR_TX_PLOAD, uTxBuf, TX_PLOAD_WIDTH, NRF_SPIx); // 写数据到TX BU2个字节
	vNRF_CE_HIGH(NRF_SPIx);										  // CE为高，uTxBuf非空，发送数据包

	// 若寄存器内存在数据则直接读出，否则等待接收
	if (xNRF_Read_IRQ(NRF_SPIx) == 0)
	{
	}
	else
		xGet_NRFx_Semaphore(NRF_SPIx); // 等待数据发送
	// while (xNRF_Read_IRQ(NRF_SPIx) != 0)
	// 	;
	/*读取状态寄存器的值 */
	uState = uNRF_ReadReg(STATUS, NRF_SPIx);

	uNRF_WriteReg(NRF_WRITE_REG + STATUS, uState, NRF_SPIx); // 清除TX_DS或MAX_RT中断标志
	uNRF_WriteReg(FLUSH_TX, NOP, NRF_SPIx);					 // 清除TX FIFO寄存器

	/*判断中断类型*/
	if (uState & MAX_RT) // 达到最大重发次数
	{
		int num = uNRF_ReadReg(OBSERVE_TX, NRF_SPIx);
		// printf("MAX %d %d \r\n", (num >> 4), (num & 0xf));
		return MAX_RT;
	}

	else if (uState & TX_DS) // 发送完成
	{
		// printf("TX\r\n");
		return TX_DS;
	}
	else
	{
		// printf("Err\r\n");
		printf("0x%x\n", uState);
		return ERROR; // 其他原因发送失败
	}
}
/***************************************************************************
 * @brief 用于向nRF特定的寄存器写入数据
 *
 * @param uAddr 寄存器地址
 * @param uData 命令
 * @param NRF_SPIx 选择NRF模块
 * @return u8 nRF的status寄存器的状态
 **************************************************************************/
u8 uNRF_WriteReg(u8 uAddr, u8 uData, SPI_TypeDef *NRF_SPIx)
{
	u8 status;

	vNRF_CE_LOW(NRF_SPIx);	// 拉低CE使nRF进入待机状态
	vNRF_CSN_LOW(NRF_SPIx); // 置低CSN，使能nRF传输

	/*发送命令及寄存器号 */
	status = uSPI_RW(NRF_SPIx, uAddr);
	/*向寄存器写入数据*/
	uSPI_RW(NRF_SPIx, uData);

	/*CSN拉高，完成*/
	vNRF_CSN_HIGH(NRF_SPIx);

	/*返回状态寄存器的值*/
	return (status);
}

/***************************************************************************
 * @brief 用于从nRF寄存器读出数据
 *
 * @param uAddr 寄存器地址
 * @param NRF_SPIx 选择NRF模块
 * @return u8
 **************************************************************************/
u8 uNRF_ReadReg(u8 uAddr, SPI_TypeDef *NRF_SPIx)
{
	u8 reg_val;

	vNRF_CE_LOW(NRF_SPIx);	// 拉低CE使nRF进入待机状态
	vNRF_CSN_LOW(NRF_SPIx); // 置低CSN，使能nRF传输

	uSPI_RW(NRF_SPIx, uAddr);		  // 发送寄存器号
	reg_val = uSPI_RW(NRF_SPIx, NOP); // 读取寄存器的值

	vNRF_CSN_HIGH(NRF_SPIx); // CSN拉高，完成

	return reg_val;
}

/***************************************************************************
 * @brief 用于向nRF的寄存器中读取数据
 *
 * @param uAddr 寄存器地址
 * @param uBuf 用于存储将被读出的寄存器数据的数组，外部定义
 * @param uNum 读取数据长度
 * @param NRF_SPIx 选择NRF模块
 * @return u8 nRF的status寄存器的状态
 **************************************************************************/
u8 uNRF_ReadBuf(u8 uAddr, u8 *uBuf, u8 uNum, SPI_TypeDef *NRF_SPIx)
{
	u8 status, ucnt;

	vNRF_CE_LOW(NRF_SPIx);	// 拉低CE使nRF进入待机状态
	vNRF_CSN_LOW(NRF_SPIx); // 置低CSN，使能nRF传输

	status = uSPI_RW(NRF_SPIx, uAddr); // 发送寄存器号

	/*读取缓冲区数据*/
	for (ucnt = 0; ucnt < uNum; ucnt++)
		uBuf[ucnt] = uSPI_RW(NRF_SPIx, NOP); // 从nRF24L01读取数据

	vNRF_CSN_HIGH(NRF_SPIx); // CSN拉高，完成

	return status; // 返回寄存器状态值
}

/***************************************************************************
 * @brief 用于向nRF的寄存器中写入一串数据
 *
 * @param uAddr 寄存器地址
 * @param uBuf 存储了将要写入写寄存器数据的数组，外部定义
 * @param uNum 写入数据长度
 * @param NRF_SPIx 选择NRF模块
 * @return u8 nRF的status寄存器的状态
 **************************************************************************/
u8 uNRF_WriteBuf(u8 uAddr, u8 *uBuf, u8 uNum, SPI_TypeDef *NRF_SPIx)
{
	u8 status, ucnt;
	vNRF_CE_LOW(NRF_SPIx);	// 拉低CE使nRF进入待机状态
	vNRF_CSN_LOW(NRF_SPIx); // 置低CSN，使能nRF传输

	status = uSPI_RW(NRF_SPIx, uAddr); // 发送寄存器号

	/*向缓冲区写入数据*/
	for (ucnt = 0; ucnt < uNum; ucnt++)
		uSPI_RW(NRF_SPIx, *uBuf++); // 写数据到缓冲区

	vNRF_CSN_HIGH(NRF_SPIx); // CSN拉高，完成

	return (status); // 返回nRF24L01的状态
}

/***************************************************************************
 * @brief 选择哪个NRF模块的CE引脚拉低
 *
 * @param NRF_SPIx 选择NRF模块
 **************************************************************************/
void vNRF_CE_LOW(SPI_TypeDef *NRF_SPIx)
{
	if (NRF_SPIx == NRF2_SPIx)
		NRF2_CE_LOW();
	else if (NRF_SPIx == NRF1_SPIx)
		NRF1_CE_LOW();
}

/***************************************************************************
 * @brief 选择哪个NRF模块的CE引脚拉高
 *
 * @param NRF_SPIx 选择NRF模块
 **************************************************************************/
void vNRF_CE_HIGH(SPI_TypeDef *NRF_SPIx)
{
	if (NRF_SPIx == NRF2_SPIx)
		NRF2_CE_HIGH();
	else if (NRF_SPIx == NRF1_SPIx)
		NRF1_CE_HIGH();
}

/***************************************************************************
 * @brief 选择哪个NRF模块的CSN引脚拉低
 *
 * @param NRF_SPIx 选择NRF模块
 **************************************************************************/
void vNRF_CSN_LOW(SPI_TypeDef *NRF_SPIx)
{
	if (NRF_SPIx == NRF2_SPIx)
		NRF2_CSN_LOW();
	else if (NRF_SPIx == NRF1_SPIx)
		NRF1_CSN_LOW();
}

/***************************************************************************
 * @brief 选择哪个NRF模块的CSN引脚拉高
 *
 * @param NRF_SPIx 选择NRF模块
 **************************************************************************/
void vNRF_CSN_HIGH(SPI_TypeDef *NRF_SPIx)
{
	if (NRF_SPIx == NRF2_SPIx)
		NRF2_CSN_HIGH();
	else if (NRF_SPIx == NRF1_SPIx)
		NRF1_CSN_HIGH();
}

/**************************************************************************
 * @brief 选择获取哪个NRF模块的IRQ
 *
 * @param NRF_SPIx 选择NRF模块
 * @return int 返回引脚电平，1为高，0为低
 *************************************************************************/
int xNRF_Read_IRQ(SPI_TypeDef *NRF_SPIx)
{
	if (NRF_SPIx == NRF2_SPIx)
		return NRF2_Read_IRQ();
	else if (NRF_SPIx == NRF1_SPIx)
		return NRF1_Read_IRQ();
	else
		return 0;
}

/*********************************************************************************
 * @ 函数名  ： NRF1_IRQ_IRQHandler
 * @ 功能说明： 中断服务函数
 * @ 参数    ： 无
 * @ 返回值  ： 无
 ********************************************************************************/
void NRF1_IRQ_IRQHandler(void)
{
	BaseType_t pxHigherPriorityTaskWoken;
	// 确保是否产生了EXTI Line中断
	uint32_t ulReturn;
	/* 进入临界段，临界段可以嵌套 */
	ulReturn = taskENTER_CRITICAL_FROM_ISR();

	if (EXTI_GetITStatus(NRF1_IRQ_INT_EXTI_LINE) != RESET)
	{

		// printf("NRF1_IRQ IN\r\n");
		xSemaphoreGiveFromISR(hNRF1_Ready, NULL);
		// 如果需要的话进行一次任务切换
		portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);

		// 清除中断标志位
		EXTI_ClearITPendingBit(NRF1_IRQ_INT_EXTI_LINE);
	}

	/* 退出临界段 */
	taskEXIT_CRITICAL_FROM_ISR(ulReturn);
}

/*********************************************************************************
 * @ 函数名  ： NRF2_IRQ_IRQHandler
 * @ 功能说明： 中断服务函数
 * @ 参数    ： 无
 * @ 返回值  ： 无
 ********************************************************************************/
void NRF2_IRQ_IRQHandler(void)
{
	BaseType_t pxHigherPriorityTaskWoken;
	uint32_t ulReturn;
	/* 进入临界段，临界段可以嵌套 */
	ulReturn = taskENTER_CRITICAL_FROM_ISR();

	// 确保是否产生了EXTI Line中断
	if (EXTI_GetITStatus(NRF2_IRQ_INT_EXTI_LINE) != RESET)
	{
		// printf("NRF2_IRQ IN\r\n");
		xSemaphoreGiveFromISR(hNRF2_Ready, NULL);

		// 如果需要的话进行一次任务切换
		portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);

		// 清除中断标志位
		EXTI_ClearITPendingBit(NRF2_IRQ_INT_EXTI_LINE);
	}

	/* 退出临界段 */
	taskEXIT_CRITICAL_FROM_ISR(ulReturn);
}
