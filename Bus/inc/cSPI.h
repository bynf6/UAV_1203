#ifndef __CSPI_H__
#define __CSPI_H__

#include "stm32f10x.h"
#include "stm32f10x_conf.h"
#include <stdio.h>
#include "cUART.h"

#define SPIT_FLAG_TIMEOUT 1000

u8 uSPI_RW(SPI_TypeDef *SPIx, u8 uData);

#endif /* __CSPI_H */
