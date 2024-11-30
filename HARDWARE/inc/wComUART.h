#ifndef __CUSART_H__
#define __CUSART_H__

#include "stm32f10x.h"
#include "stm32f10x_conf.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "cTransmission.h"

// USART1
#define DEBUG_USARTx USART1
#define DEBUG_USART_CLK RCC_APB2Periph_USART1
#define DEBUG_USART_APBxClkCmd RCC_APB2PeriphClockCmd
#define DEBUG_USART_BAUDRATE 115200

// USART GPIO A
#define DEBUG_USART_GPIO_CLK (RCC_APB2Periph_GPIOA)
#define DEBUG_USART_GPIO_APBxClkCmd RCC_APB2PeriphClockCmd

#define DEBUG_USART_TX_GPIO_PORT GPIOA
#define DEBUG_USART_TX_GPIO_PIN GPIO_Pin_9
#define DEBUG_USART_RX_GPIO_PORT GPIOA
#define DEBUG_USART_RX_GPIO_PIN GPIO_Pin_10

#define DEBUG_USART_IRQ USART1_IRQn
#define DEBUG_USART_IRQHandler USART1_IRQHandler

#define USART_TX_DMA_CHANNEL DMA1_Channel4
#define USART_DR_ADDRESS (USART1_BASE + 0x04)
#define SENDBUFF_SIZE 1

void vUSARTx_Init(void);
void vUSARTx_DMA_Config(void);
void vUSARTx_Tx_Data(u8 *puBuffer, u16 uSize);
void vUSARTx_DMA_Tx_Data(u8 *puBuffer, u16 uSize);

int xUSARTx_Rx_Status(void);

static void sv_USARTx_IT_NVIC_Config(void);
static void sv_USARTx_DMA_NVIC_Config(void);
static void svDMA_CMD(FunctionalState NewState);
static void svUSARTx_DMA_CMD(FunctionalState NewState);

void DEBUG_USART_IRQHandler(void);

#endif /* __CUSART_H__ */
