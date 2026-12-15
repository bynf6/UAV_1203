/**
 * @file cTransmission.c
 * @author cwhforever (cwhyuhang@163.com)
 * @brief 该文件作为中间层,调用底层函数,为上层通讯处理提供接口帮助
 * @version 0.1
 * @date 2024-11-29
 *
 * @copyright Copyright (c) 2024
 *
 */

#include "cTransmission.h"

static Receive_State sxANO_Rx_State = {0};
/**
 * @brief 接收成功后，回传接收数据
 *
 * @return u8* 返回接收数据地址
 */
u8 *pxANO_Rx_Frame(void)
{
    u8 uSum;
    // 中断是否释放接收信号量
    if (xUSARTx_Rx_Status())
    {
        // 校验数据长度
        if (sxANO_Sum_Check(sxANO_Rx_State.uRx_Buff, sxANO_Rx_State.uFrame_Len, &uSum))
        {
            // 回传应答信号
            svANO_Rx_ACK(*(sxANO_Rx_State.uRx_Buff + 2), uSum);
            return &sxANO_Rx_State.uRx_Buff[0];
        }
        else
            return NULL;
    }
    return NULL;
}

/**
 * @brief 用于中断函数接收并校验数据
 * ANO前2个字节为帧头，第3个字节为功能位，第4个为发送数据长度Len，最后为sum校验位，总字节为len+5
 * LAN编码前2个字节为帧头,第3个字节为功能位，加5个字节数据，总共8个字节
 * 移植时，此函数应由用户根据自身使用的通信方式自行调用，比如串口每收到一字节数据，则调用此函数一次
 * @param uData 中断接收的字节数据
 * @return true 校验成功
 * @return false 校验失败
 */
bool xUSARTx_Rx_Check_IRQ(u8 uData)
{
    if (sxANO_Rx_State.uSta == 0 && uData == FHead[0]) // 帧头1
    {
        sxANO_Rx_State.uSta = 1;
        sxANO_Rx_State.uRx_Buff[0] = uData;
    }
    else if (sxANO_Rx_State.uSta == 1 && uData == FHead[1]) // 帧头2
    {
        sxANO_Rx_State.uSta = 2;
        sxANO_Rx_State.uRx_Buff[1] = uData;
    }
    else if (sxANO_Rx_State.uSta == 2 && uData < 0XF1)
    {
        sxANO_Rx_State.uSta = 3;
        sxANO_Rx_State.uRx_Buff[2] = uData;
    }
    // 处理ANO定义的帧，长为len+5
    else if (sxANO_Rx_State.uSta == 3 && uData < USART_RX_WIDTH - 4) // 数据长度
    {
        sxANO_Rx_State.uSta = 4;
        sxANO_Rx_State.uRx_Buff[3] = uData;
        sxANO_Rx_State.uCnt = 0;
    }
    else if (sxANO_Rx_State.uSta == 4 &&
             sxANO_Rx_State.uCnt < sxANO_Rx_State.uRx_Buff[3])
    {
        sxANO_Rx_State.uRx_Buff[4 + sxANO_Rx_State.uCnt] = uData;
        sxANO_Rx_State.uCnt++;
    }
    else if (sxANO_Rx_State.uSta == 4 &&
             sxANO_Rx_State.uCnt == sxANO_Rx_State.uRx_Buff[3])
    {
        sxANO_Rx_State.uRx_Buff[4 + sxANO_Rx_State.uCnt] = uData; // 接收sum校验位
        sxANO_Rx_State.uSta = 0;
        sxANO_Rx_State.uCnt = 0;
        // 帧长度
        sxANO_Rx_State.uFrame_Len = sxANO_Rx_State.uRx_Buff[3] + 5;
        return true;
    }

    ////处理自定义的帧，长为8
    // else if (sxANO_Rx_State.uSta == 6 && sxANO_Rx_State.uCnt < suLen-3)
    //{
    //	sxANO_Rx_State.uRx_Buff[3 + sxANO_Rx_State.uCnt++] = uData;
    //	if(sxANO_Rx_State.uCnt==suLlen-3)
    //	{
    //		sxANO_Rx_State.uSta = 0;
    //		sxANO_Rx_State.uCnt = 0;
    //		return suLlen;
    //	}

    //}
    else
    {
        sxANO_Rx_State.uSta = 0;
        sxANO_Rx_State.uCnt = 0;
    }
    return false;
}

/*************************************************************************
 * 接收应答信号，避免重复发送，由ANO协议确定
 *************************************************************************/
static void svANO_Rx_ACK(u8 uHead, u8 uSum)
{
    u8 uData[7] = {0};
    uData[0] = 0xAA;
    uData[1] = 0xAA;
    uData[2] = 0xEF;
    uData[3] = 2;
    uData[4] = uHead;
    uData[5] = uSum;

    u8 sum = 0;
    for (u8 i = 0; i < 6; i++)
        sum += uData[i];
    uData[6] = sum;

    vUSART_Send(uData, 7);
}

/**
 * @brief 校验接收数据的数据长度，与上位机双向校验
 *
 * @param uBuf 接收数据
 * @param uNum 数据长度
 * @param uSum 返回给上位机的校验值
 * @return true 数据长度正确
 * @return false 数据长度错误
 */
static bool sxANO_Sum_Check(u8 *uBuf, u8 uNum, u8 *uSum)
{
    u8 uTem = 0;

    if (uBuf == NULL || uNum < 5 || uNum > USART_RX_WIDTH)
        return false;

    for (u8 i = 0; i < (uNum - 1); i++)
        uTem += uBuf[i];

    if (uTem != uBuf[uNum - 1])
        return false; // 判断sum
    if (uBuf[0] != 0xAA || uBuf[1] != 0xAF)
        return false; // 判断帧头

    *uSum = uTem;
    return true;
}
