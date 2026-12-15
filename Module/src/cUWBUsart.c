/**************************************************************************
	@file    cUWBUsart.c
	@version V1.0
	@date    2023.05.16
**************************************************************************/
#include "cUWBUsart.h"

// UWB串口接收数组
uint8_t uUWB_RX_BUF[UWB_RX_BUF_SIZE] = {0};

static SemaphoreHandle_t hUWB_Rx_Ready; // 串口接收信号量

/**
 * @brief UWB串口初始化
 *
 */
void vUWB_Init(void)
{
	// 信号量初始化
	hUWB_Rx_Ready = xSemaphoreCreateBinary();
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;

	UWB_USART_GPIO_APBxClkCmd(UWB_USART_GPIO_CLK, ENABLE); // 打开串口GPIO的时钟
	UWB_USART_APBxClkCmd(UWB_USART_CLK, ENABLE);		   // 打开串口外设的时钟

	// 将USART Rx的GPIO配置为浮空输入模式
	GPIO_InitStructure.GPIO_Pin = UWB_USART_RX_GPIO_PIN;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_Init(UWB_USART_RX_GPIO_PORT, &GPIO_InitStructure);

	// 配置串口的工作参数
	USART_InitStructure.USART_BaudRate = UWB_USART_BAUDRATE;						// 配置波特率
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;						// 配置 针数据字长
	USART_InitStructure.USART_StopBits = USART_StopBits_1;							// 配置停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;								// 配置校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; // 配置硬件流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx;									// 配置工作模式，收
	USART_Init(UWB_USARTx, &USART_InitStructure);									// 完成串口的初始化配置

	svNVIC_Config();
	USART_ITConfig(UWB_USARTx, USART_IT_IDLE, ENABLE); // 使能空闲中断
	USART_Cmd(UWB_USARTx, ENABLE);					   // 使能串口

	svUSARTx_DMA_Config();
	svUWB_DMA_CMD(ENABLE); // 使能串口DMA传输
}

/**
 * @brief 串口是否接收完成 portMAX_DELAY
 *
 * @return int
 */
int xUWB_Status(void)
{
	return (xSemaphoreTake(hUWB_Rx_Ready, portMAX_DELAY) == pdTRUE);
}

/**
 * @brief 初始化串口空闲中断优先级
 *
 */
static void svNVIC_Config(void)
{
	NVIC_InitTypeDef NVIC_InitStruct;
	NVIC_InitStruct.NVIC_IRQChannel = UWB_USART_IRQ;
	NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 8;
	NVIC_InitStruct.NVIC_IRQChannelSubPriority = 0;
	NVIC_Init(&NVIC_InitStruct);
}

/**
 * @brief USART2 RX DMA 配置，外设(USART2->DR)到内存
 *
 */
static void svUSARTx_DMA_Config(void)
{
	DMA_InitTypeDef DMA_InitStructure;
	RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);				 // 开启DMA时钟
	DMA_InitStructure.DMA_PeripheralBaseAddr = UWB_USART_DR_ADDRESS; // 设置DMA源地址：串口数据寄存器地址*/
	DMA_InitStructure.DMA_MemoryBaseAddr = UWB_USART_MD_ADDRESS;	 // 内存地址(要传输的变量的指针)
	DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC;				 // 方向：从外设到内存
	DMA_InitStructure.DMA_BufferSize = UWB_RX_BUF_SIZE;				 // 传输大小
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable; // 外设地址不增
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;			 // 内存地址自增

	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte; // 选择传输数据的Datasize

	// DMA_InitStructure.DMA_Mode = DMA_Mode_Normal ;
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;			// DMA模式，一次或者循环模式
	DMA_InitStructure.DMA_Priority = DMA_Priority_High;		// 优先级：高
	DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;			// 禁止内存到内存的传输
	DMA_Init(UWB_USART_RX_DMA_CHANNEL, &DMA_InitStructure); // 配置DMA通道

	// 使能DMA 6通道
	svDMA_CMD(ENABLE);
}

/**
 * @brief 是否使能DMA传输
 *
 * @param NewState ENABLE使能，DISABLE不使能
 */
static void svDMA_CMD(FunctionalState NewState)
{
	DMA_Cmd(UWB_USART_RX_DMA_CHANNEL, NewState);
}

/**
 * @brief 是否使能UWB串口DMA传输,接收功能
 *
 * @param NewState ENABLE使能，DISABLE不使能
 */
static void svUWB_DMA_CMD(FunctionalState NewState)
{
	USART_DMACmd(UWB_USARTx, USART_DMAReq_Rx, NewState);
}

/**
 * @brief 串口空闲中断，接收UWB模块数据
 *
 */
void UWB_USART_IRQHandler(void)
{
	// 若未初始化完毕
	if (!xOffset_Ready())
		return;

	if (USART_GetITStatus(UWB_USARTx, USART_IT_IDLE) != RESET) // 检查中断是否发生
	{
		USART_ReceiveData(UWB_USARTx);				  // 读取一次数据，不然会一直进中断
		USART_ClearFlag(UWB_USARTx, USART_FLAG_IDLE); // 清除串口空闲中断标志位

		svDMA_DataPack_IRQ();
	}
}

/**
 * @brief 中断内处理DMA传输数据
 *
 */
static void svDMA_DataPack_IRQ(void)
{
	BaseType_t pxHigherPriorityTaskWoken;
	// uint16_t t;
	svDMA_CMD(DISABLE);                  // 关闭DMA传输
	DMA_ClearFlag(DMA1_FLAG_TC6);       // 清除标志位

	{
		// t = DMA_GetCurrDataCounter(UWB_USART_RX_DMA_CHANNEL); // 获取剩余的数据数量
		// printf("Length = %d \r\n", UWB_RX_BUF_SIZE - t);
		// for (int i = 0; i < UWB_RX_BUF_SIZE - t; i++)
		// {
		// 	printf("%x ", uUWB_RX_BUF[i]);
		// }
		// printf("\r\n");
		//  （接收数据数量 = SENDBUFF_SIZE - 剩余未传输的数据数量）
	}

	// 解析接收的数据，释放信号量
	if (xUWB_Decode(&uUWB_RX_BUF[0]))
		xSemaphoreGiveFromISR(hUWB_Rx_Ready, &pxHigherPriorityTaskWoken);

	// 重新设置传输的数据数量
	DMA_SetCurrDataCounter(UWB_USART_RX_DMA_CHANNEL, UWB_RX_BUF_SIZE);
	svDMA_CMD(ENABLE); // 开启DMA传输

	portYIELD_FROM_ISR(pxHigherPriorityTaskWoken); // 触发上下文切换
}