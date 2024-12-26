/**
 * @file cInterface.c
 * @author cwhforever (cwhyuhang@163.com)
 * @brief 接口文件,将底层代码封装,为应用层提供接口函数,例如:数据传输,数据获取,DEBUG调试等
 * @version 0.1
 * @date 2024-11-29
 *
 * @copyright Copyright (c) 2024
 *
 */
#include "cInterface.h"

/**
 * @brief 串口DMA传输
 *
 * @param uTbuf 数据地址
 * @param uLen 数据长度
 */
void vUSART_DMA_Send(u8 *uTbuf, u16 uLen)
{
    vUSARTx_DMA_Tx_Data(uTbuf, uLen);
}

/**
 * @brief 串口传输
 *
 * @param uTbuf 数据地址
 * @param uLen 数据长度
 */
void vUSART_Send(u8 *uTbuf, u16 uLen)
{
    vUSARTx_Tx_Data(uTbuf, uLen);
}

/**
 * @brief 不定长串口打印函数，替代printf,最大打印字符64字节
 *
 * @param format
 * @param ...
 */
void PRINT_INFO(char *format, ...)
{
    char buf[128];
    va_list ap;                // 声明字符指针 ap
    va_start(ap, format);      // 初始化 ap 变量
    vsprintf(buf, format, ap); // 使用参数列表发送格式化输出到字符串

    // vUSARTx_Tx_Data((uint8_t *)buf, strlen(buf));
    for (int i = 0; i < strlen(buf); i++)
    {

        USART_SendData(DEBUG_USARTx, (uint8_t)buf[i]);
        /* 等待发送完毕 */
        while (USART_GetFlagStatus(DEBUG_USARTx, USART_FLAG_TXE) == RESET)
            ;
    }
    va_end(ap);
}
