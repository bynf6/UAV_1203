#ifndef __CTRANSMISION_H__
#define __CTRANSMISION_H__

#include "cInterface.h"

#define USART_RX_WIDTH 50 // 接收数据通道有效数据宽度50Byte
#define USART_TX_WIDTH 50 // 发送数据通道有效数据宽度50Byte

typedef struct
{
    u8 uCnt;                     // 状态机检验收到的帧数据
    u8 uSta;                     // 状态机检验收到的帧数据
    u8 uFrame_Len;               // 保存帧的长度
    
    u8 uRx_Buff[USART_RX_WIDTH]; // 接收数据地址
} Receive_State;

u8 *pxANO_Rx_Frame(void);
bool xUSARTx_Rx_Check_IRQ(u8 uData);
static void svANO_Rx_ACK(u8 uHead, u8 uSum);
static bool sxANO_Sum_Check(u8 *uBuf, u8 uNum, u8 *uSum);

#endif /* __CTRANSMISION_H__ */
