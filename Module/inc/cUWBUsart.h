#ifndef __CUWBUSART_H__
#define __CUWBUSART_H__

#include "stm32f10x.h"
#include <stdio.h>
#include "wSystem.h"

typedef enum
{
    DMA_Byte,
    DMA_HalfWord,
    DMA_Word,
} DMA_type;

// #define UART3
#ifdef UART3

// 串口工作参数宏定义
#define UWB_USARTx USART3
#define UWB_USART_CLK RCC_APB1Periph_USART3
#define UWB_USART_APBxClkCmd RCC_APB1PeriphClockCmd
#define UWB_USART_BAUDRATE 115200

// USART GPIO 引脚宏定义
#define UWB_USART_GPIO_CLK (RCC_APB2Periph_GPIOB)
#define UWB_USART_GPIO_APBxClkCmd RCC_APB2PeriphClockCmd

#define UWB_USART_TX_GPIO_PORT GPIOB
#define UWB_USART_TX_GPIO_PIN GPIO_Pin_10
#define UWB_USART_RX_GPIO_PORT GPIOB
#define UWB_USART_RX_GPIO_PIN GPIO_Pin_11

#define UWB_USART_IRQ USART3_IRQn
#define UWB_USART_IRQHandler USART3_IRQHandler

// 串口对应的DMA请求通道
#define UWB_USART_RX_DMA_CHANNEL DMA1_Channel3
// 外设寄存器地址
#define UWB_USART_DR_ADDRESS (USART3_BASE + 0x04)
// 一次发送的数据量
#define UWB_RX_BUF_SIZE 400

#else

// UWB串口参数宏定义
#define UWB_USARTx USART2
#define UWB_USART_CLK RCC_APB1Periph_USART2
#define UWB_USART_APBxClkCmd RCC_APB1PeriphClockCmd
#define UWB_USART_BAUDRATE 115200

#define UWB_USART_GPIO_CLK (RCC_APB2Periph_GPIOA)
#define UWB_USART_GPIO_APBxClkCmd RCC_APB2PeriphClockCmd

// UART引脚宏定义
#define UWB_USART_TX_GPIO_PORT GPIOA
#define UWB_USART_TX_GPIO_PIN GPIO_Pin_3
#define UWB_USART_RX_GPIO_PORT GPIOA
#define UWB_USART_RX_GPIO_PIN GPIO_Pin_2

#define UWB_USART_IRQHandler USART2_IRQHandler
#define UWB_USART_IRQ USART2_IRQn

#define UWB_USART_RX_DMA_CHANNEL DMA1_Channel6    // 串口对应的DMA请求通道
#define UWB_USART_DR_ADDRESS (USART2_BASE + 0x04) // 外设寄存器地址
#define UWB_USART_MD_ADDRESS ((u32)uUWB_RX_BUF)   // 内存地址
#define UWB_RX_BUF_SIZE 100                       // 最大接收数据长度

#endif

// extern volatile uint8_t uUWB_RX_BUF[UWB_RX_BUF_SIZE];
extern volatile uint16_t uUWB_RX_BUF[UWB_RX_BUF_SIZE];
/********************************************************************
 * @brief  UWB串口初始化
 * @param  无
 * @retval 无
 ********************************************************************/

void vUWB_Init(void);
/**************************************************************************
vGet_UWB_Semaphore函数
获取UWB数据信号量
**************************************************************************/
int xGet_UWB_Semaphore(void);

#endif /* __CUWBUSART_H__ */
