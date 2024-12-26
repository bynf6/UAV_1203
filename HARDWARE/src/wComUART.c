/**************************************************************************
	@file    cComUART.c
	@version V1.0
	@date    2024.11.27
**************************************************************************/
#include "wComUART.h"

// 未使用
uint8_t SendBuff[SENDBUFF_SIZE];

static SemaphoreHandle_t xUSART_Rx_Ready; // 串口接收信号量
static SemaphoreHandle_t xUSART_Tx_Ready; // 串口传输信号量

static void svUSARTx_IT_NVIC_Config(void)
{
	NVIC_InitTypeDef NVIC_InitStructure;

	NVIC_InitStructure.NVIC_IRQChannel = DEBUG_USART_IRQ;	  /* 配置USART为中断源 */
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 8; /* 抢断优先级*/
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;		  /* 子优先级 */
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			  /* 使能中断 */

	/* 初始化配置NVIC */
	NVIC_Init(&NVIC_InitStructure);
}

static void svUSARTx_DMA_NVIC_Config(void)
{
	NVIC_InitTypeDef NVIC_InitStructure;
	// DMA1通道4 NVIC 配置
	NVIC_InitStructure.NVIC_IRQChannel = DMA1_Channel4_IRQn;  /* 配置DMA中断源 */
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 8; // 抢占优先级
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;		  // 子优先级
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			  // IRQ通道使能
	NVIC_Init(&NVIC_InitStructure);							  // 根据指定的参数初始化NVIC寄存器
}

/**************************************************************************
 * USART GPIO 配置,工作参数配置，用于串口通信
 **************************************************************************/
void vUSARTx_Init(void)
{
	// 创建信号量
	xUSART_Rx_Ready = xSemaphoreCreateBinary();
	xUSART_Tx_Ready = xSemaphoreCreateBinary();
	xSemaphoreGive(xUSART_Rx_Ready);
	xSemaphoreGive(xUSART_Tx_Ready);

	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;

	DEBUG_USART_GPIO_APBxClkCmd(DEBUG_USART_GPIO_CLK, ENABLE); // 打开串口GPIO的时钟
	DEBUG_USART_APBxClkCmd(DEBUG_USART_CLK, ENABLE);		   // 打开串口外设的时钟

	// 将USART Tx的GPIO配置为推挽复用模式
	GPIO_InitStructure.GPIO_Pin = DEBUG_USART_TX_GPIO_PIN;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(DEBUG_USART_TX_GPIO_PORT, &GPIO_InitStructure);

	// 将USART Rx的GPIO配置为浮空输入模式
	GPIO_InitStructure.GPIO_Pin = DEBUG_USART_RX_GPIO_PIN;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_Init(DEBUG_USART_RX_GPIO_PORT, &GPIO_InitStructure);

	// 配置串口的工作参数
	USART_InitStructure.USART_BaudRate = DEBUG_USART_BAUDRATE;						// 配置波特率
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;						// 配置 针数据字长
	USART_InitStructure.USART_StopBits = USART_StopBits_1;							// 配置停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;								// 配置校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; // 配置硬件流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;					// 配置工作模式，收发一起
	USART_Init(DEBUG_USARTx, &USART_InitStructure);									// 完成串口的初始化配置

	svUSARTx_IT_NVIC_Config();										// 串口中断优先级配置
	USART_ITConfig(DEBUG_USARTx, USART_IT_RXNE, ENABLE);			// 开启串口接收中断
	USART_ClearFlag(DEBUG_USARTx, USART_FLAG_TC | USART_FLAG_RXNE); // 清除USART标志位
	USART_Cmd(DEBUG_USARTx, ENABLE);								// 使能串口

	vUSARTx_DMA_Config();	   // 开启DMA功能
	svUSARTx_DMA_CMD(DISABLE); // 不使能串口DMA传输,后续用到再使能
}

/**
 * @brief USARTx TX DMA 配置，内存到外设(USART1->DR)
 *
 */
void vUSARTx_DMA_Config(void)
{
	DMA_InitTypeDef DMA_InitStructure;

	RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);						// 开启DMA时钟
	DMA_InitStructure.DMA_PeripheralBaseAddr = USART_DR_ADDRESS;			// 设置DMA源地址：串口数据寄存器地址*/
	DMA_InitStructure.DMA_MemoryBaseAddr = (u32)SendBuff;					// 内存地址(要传输的变量的指针)
	DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralDST;						// 方向：从内存到外设
	DMA_InitStructure.DMA_BufferSize = SENDBUFF_SIZE;						// 传输大小
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;		// 外设地址不增
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;					// 内存地址自增
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte; // 外设数据单位
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;			// 内存数据单位
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;							// DMA模式，一次或者循环模式
	// DMA_InitStructure.DMA_Mode = DMA_Mode_Circular;
	DMA_InitStructure.DMA_Priority = DMA_Priority_Medium; //  优先级：中
	DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;		  // 禁止内存到内存的传输
	DMA_Init(USART_TX_DMA_CHANNEL, &DMA_InitStructure);	  // 配置DMA通道

	// 不使能DMA通道,后续用到再使能
	svDMA_CMD(DISABLE);

	svUSARTx_DMA_NVIC_Config();							   // 配置DMA的中断优先级
	DMA_ITConfig(USART_TX_DMA_CHANNEL, DMA_IT_TC, ENABLE); // 开启DMA1 4通道传输完成中断
}

/**
 * @brief 是否使能DMA传输
 *
 * @param NewState ENABLE使能，DISABLE不使能
 */
static void svDMA_CMD(FunctionalState NewState)
{
	DMA_Cmd(USART_TX_DMA_CHANNEL, NewState);
}

/**
 * @brief 是否使能串口DMA传输,发送功能
 *
 * @param NewState ENABLE使能，DISABLE不使能
 */
static void svUSARTx_DMA_CMD(FunctionalState NewState)
{
	USART_DMACmd(DEBUG_USARTx, USART_DMAReq_Tx, NewState);
}

/**
 * @brief 串口传输，等待发送完成占用CPU
 *
 * @param buffer 数据数组
 * @param size 数据长度
 */
void vUSARTx_Tx_Data(u8 *puBuffer, u16 uSize)
{
	// 防止空数据传输
	if (puBuffer == NULL || uSize == 0)
		return;

	xSemaphoreTake(xUSART_Tx_Ready, portMAX_DELAY);
	for (u16 i = 0; i < uSize; i++)
	{
		USART_SendData(DEBUG_USARTx, (uint8_t) * (puBuffer + i));
		/* 等待发送完毕 */
		while (USART_GetFlagStatus(DEBUG_USARTx, USART_FLAG_TXE) == RESET)
			;
	}

	xSemaphoreGive(xUSART_Tx_Ready);
}

/**
 * @brief 串口DMA传输，不占用CPU
 *
 * @param buffer 数据数组
 * @param size 数据长度
 */
void vUSARTx_DMA_Tx_Data(u8 *puBuffer, u16 uSize)
{
	// 防止空数据传输
	if (puBuffer == NULL || uSize == 0)
		return;
	// 获取DMA信号量，若为获取则等待其他应用释放0
	xSemaphoreTake(xUSART_Tx_Ready, portMAX_DELAY);
	svDMA_CMD(DISABLE);								 // 关闭USART1 TX DMA1通道
	USART_TX_DMA_CHANNEL->CMAR = (uint32_t)puBuffer; // 设置要发送的数据地址
	USART_TX_DMA_CHANNEL->CNDTR = uSize;			 // 设置要发送的字节数目
	svDMA_CMD(ENABLE);								 // 使能DMA传输
	svUSARTx_DMA_CMD(ENABLE);						 // 使能串口DMA传输
}

/**
 * @brief 串口是否接收完成
 *
 * @return int
 */
int xUSARTx_Rx_Status(void)
{
	return (xSemaphoreTake(xUSART_Rx_Ready, 0) == pdTRUE);
}

/**
 * @brief 串口中断服务函数，接收上位机传给无人机的数据并分析
 *
 */
void DEBUG_USART_IRQHandler(void)
{
	uint8_t uData;
	BaseType_t pxHigherPriorityTaskWoken;
	if (USART_GetITStatus(DEBUG_USARTx, USART_IT_RXNE) != RESET)
	{
		uData = USART_ReceiveData(DEBUG_USARTx);
		USART_ClearITPendingBit(DEBUG_USARTx, USART_IT_RXNE);
		
		if (xUSARTx_Rx_Check_IRQ(uData))
			xSemaphoreGiveFromISR(xUSART_Rx_Ready, &pxHigherPriorityTaskWoken);

		portYIELD_FROM_ISR(pxHigherPriorityTaskWoken); // 触发上下文切换
	}
}

/**
 * @brief 串口 TX DMA中断函数
 *
 */
void DMA1_Channel4_IRQHandler(void)
{
	BaseType_t pxHigherPriorityTaskWoken;

	if (DMA_GetITStatus(DMA1_IT_TC4) != RESET) // DMA发送完成标志
	{
		DMA_ClearITPendingBit(DMA1_IT_TC4); // 清除中断标志
		svUSARTx_DMA_CMD(DISABLE);
		xSemaphoreGiveFromISR(xUSART_Tx_Ready, &pxHigherPriorityTaskWoken); // 释放DMA信号量
	}

	// 如果需要的话进行一次任务切换，系统会判断是否需要进行切换
	portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
}
