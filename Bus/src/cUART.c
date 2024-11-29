/**************************************************************************
	@file    cUART.c
	@version V1.0
	@date    2023.03.22
**************************************************************************/
#include "cUART.h"
#include <string.h>
#include "wSystem.h"
/* FreeRTOS头文件 */
#include "FreeRTOS.h"
#include "FreeRTOSconfig.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include "cInterface.h"
// 重定向c库函数printf到串口，重定向后可使用printf函数
int fputc(int ch, FILE *f)
{

	/* 发送一个字节数据到串口 */
	USART_SendData(UARTx, (uint8_t)ch);
	/* 等待发送完毕 */
	while (USART_GetFlagStatus(UARTx, USART_FLAG_TXE) == RESET)
		;

	return (ch);
}

// 重定向c库函数scanf到串口，重写向后可使用scanf、getchar等函数
int fgetc(FILE *f)
{
	u16 uData;
	/* 等待串口输入数据 */
	while (USART_GetFlagStatus(UARTx, USART_FLAG_RXNE) == RESET)
		;
	uData = (int)USART_ReceiveData(UARTx);
	return uData;
}

