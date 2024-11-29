/**************************************************************************
	@file    cUWBUsart.c
	@version V1.0
	@date    2023.05.16
**************************************************************************/
#include "cUWBUsart.h"

// UWB串口接收数组
// volatile uint8_t uUWB_RX_BUF[UWB_RX_BUF_SIZE] = {0};
volatile uint16_t uUWB_RX_BUF[UWB_RX_BUF_SIZE] = {0};

// 数据读取成功二值信号量
static SemaphoreHandle_t hUWB_Data_Ready;

static void svUSARTx_DMA_Config(DMA_type xDMA_type); // DMA配置
static void svNVIC_Config(void);					 // 中断优先级配置
/********************************************************************
 * @brief  UWB串口初始化
 *
 ********************************************************************/
void vUWB_Init(void)
{
	// 信号量初始化
	hUWB_Data_Ready = xSemaphoreCreateBinary();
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
	USART_InitStructure.USART_Mode = USART_Mode_Rx;									// 配置工作模式，收发一起

	USART_Init(UWB_USARTx, &USART_InitStructure);	   // 完成串口的初始化配置
	USART_ITConfig(UWB_USARTx, USART_IT_IDLE, ENABLE); // 使能空闲中断
	svNVIC_Config();
	USART_Cmd(UWB_USARTx, ENABLE); // 使能串口

	svUSARTx_DMA_Config(DMA_HalfWord);
}

// 中断优先级配置
static void svNVIC_Config(void)
{
	NVIC_InitTypeDef NVIC_InitStruct;
	NVIC_InitStruct.NVIC_IRQChannel = UWB_USART_IRQ;
	NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 8;
	NVIC_InitStruct.NVIC_IRQChannelSubPriority = 0;
	NVIC_Init(&NVIC_InitStruct);
}
/********************************************************************
 * @brief  USARTx TX DMA 配置，内存到外设(USART1->DR)
 * @param  无
 * @retval 无
 ********************************************************************/
static void svUSARTx_DMA_Config(DMA_type xDMA_type)
{
	DMA_InitTypeDef DMA_InitStructure;
	// 开启DMA时钟
	RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

	// 设置DMA源地址：串口数据寄存器地址*/
	DMA_InitStructure.DMA_PeripheralBaseAddr = UWB_USART_DR_ADDRESS;
	// 内存地址(要传输的变量的指针)
	DMA_InitStructure.DMA_MemoryBaseAddr = UWB_USART_MD_ADDRESS;
	// 方向：从外设到内存
	DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC;
	// 传输大小
	DMA_InitStructure.DMA_BufferSize = UWB_RX_BUF_SIZE;
	// 外设地址不增
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
	// 内存地址自增
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
	// 选择传输数据的Datasize
	switch (xDMA_type)
	{
	case DMA_Byte:
		DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
		DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
		break;
	case DMA_HalfWord:
		DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
		DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;
		break;
	case DMA_Word:
		DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Word;
		DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Word;
		break;

	default:
		break;
	}
	// DMA模式，一次或者循环模式
	//		DMA_InitStructure.DMA_Mode = DMA_Mode_Normal ;
	DMA_InitStructure.DMA_Mode = DMA_Mode_Circular;
	// 优先级：中
	DMA_InitStructure.DMA_Priority = DMA_Priority_Medium;
	// 禁止内存到内存的传输
	DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;
	// 配置DMA通道
	DMA_Init(UWB_USART_RX_DMA_CHANNEL, &DMA_InitStructure);
	// 使能DMA
	DMA_Cmd(UWB_USART_RX_DMA_CHANNEL, ENABLE);

	USART_DMACmd(UWB_USARTx, USART_DMAReq_Rx, ENABLE);
}

/********************************************************************
 * @brief  串口空闲中断.
 * @param  无
 * @retval 无
 ********************************************************************/
void UWB_USART_IRQHandler(void)
{

	// uint16_t t;
	if (USART_GetITStatus(UWB_USARTx, USART_IT_IDLE) != RESET) // 检查中断是否发生
	{
		DMA_Cmd(UWB_USART_RX_DMA_CHANNEL, DISABLE); // 关闭DMA传输

		// t = DMA_GetCurrDataCounter(UWB_USART_RX_DMA_CHANNEL); // 获取剩余的数据数量

		// printf("Length = %d \r\n", UWB_RX_BUF_SIZE - t);
		// for (int i = 0; i < UWB_RX_BUF_SIZE - t; i++)
		// {
		// 	printf("%x ", uUWB_RX_BUF[i]);
		// }

		// printf("\r\n");
		//  （接收数据数量 = SENDBUFF_SIZE - 剩余未传输的数据数量）

		// 重新设置传输的数据数量
		DMA_SetCurrDataCounter(UWB_USART_RX_DMA_CHANNEL, UWB_RX_BUF_SIZE);

		DMA_Cmd(UWB_USART_RX_DMA_CHANNEL, ENABLE); // 开启DMA传输

		USART_ReceiveData(UWB_USARTx);				  // 读取一次数据，不然会一直进中断
		USART_ClearFlag(UWB_USARTx, USART_FLAG_IDLE); // 清除串口空闲中断标志位

		// 若未初始化完毕
		if (!xOffset_Ready())
			return;

		// 解析接收的数据，释放信号量
		if (xUWB_UART_Decode())
		{
			xSemaphoreGiveFromISR(hUWB_Data_Ready, NULL);
		}
	}
}

/**************************************************************************
	vGet_UWB_Semaphore函数
	获取信号量
**************************************************************************/
int xGet_UWB_Semaphore(void)
{
	return xSemaphoreTake(hUWB_Data_Ready, portMAX_DELAY);
}
