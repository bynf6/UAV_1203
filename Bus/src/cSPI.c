/**************************************************************************
	@file    cSPI.c
	@version V1.0
	@date    2023.03.22
**************************************************************************/
#include "cSPI.h"
#include "wSystem.h"

/**************************************************************************
 * @brief   SPI读/写一字节数据
 * @param   SPI端口及写入的数据
 *		@arg SPI口
 *		@arg uBuf
 * @retval  读取得的数据
 **************************************************************************/
u8 uSPI_RW(SPI_TypeDef *instance, u8 uData)
{
	u16 SPITimeout = SPIT_FLAG_TIMEOUT;
	/* 当 SPI发送缓冲器非空时等待 */
	while (SPI_I2S_GetFlagStatus(instance, SPI_I2S_FLAG_TXE) == RESET)
		;
	{
		if ((SPITimeout--) == 0)
		{
			printf("SPI TXE Timeout\r\n");
			return 0;
		}
	}
	/* 通过 SPI发送一字节数据 */
	SPI_I2S_SendData(instance, uData);

	SPITimeout = SPIT_FLAG_TIMEOUT;
	/* 当SPI接收缓冲器为空时等待 */
	while (SPI_I2S_GetFlagStatus(instance, SPI_I2S_FLAG_RXNE) == RESET)
		;
	{
		if ((SPITimeout--) == 0)
		{
			printf("SPI RXNE Timeout\r\n");
			return 0;
		}
	}
	/* Return the byte read from the SPI bus */
	return SPI_I2S_ReceiveData(instance);
}
