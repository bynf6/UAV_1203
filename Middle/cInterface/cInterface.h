#ifndef __CINTERFACE_H__
#define __CINTERFACE_H__


#include "BSP.h"
#include "cInterface.h"


void vUSART_DMA_Send(u8 *uTbuf, u16 uLen);
void vUSART_Send(u8 *uTbuf, u16 uLen);
void PRINT_INFO(char *format, ...);

#endif /* __CINTERFACE_H__ */
