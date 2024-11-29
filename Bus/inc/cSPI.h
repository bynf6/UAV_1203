#ifndef __CSPI_H
#define	__CSPI_H


#include "stm32f10x.h"
#include <stdio.h>


#define SPIT_FLAG_TIMEOUT         1000
// #define SPIT_LONG_TIMEOUT         ((uint32_t)(10 * SPIT_FLAG_TIMEOUT))

/**************************************************************************
  * @brief   SPI读/写一字节数据
  * @param   SPI端口及写入的数据
  *		@arg SPI口
  *		@arg uBuf
  * @retval  读取得的数据
**************************************************************************/
u8 uSPI_RW(SPI_TypeDef *instance, u8 uData);

#endif /* __CSPI_H */
