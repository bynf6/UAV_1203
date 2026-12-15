#ifndef __wNRF24l01_H
#define __wNRF24l01_H

#include <stdio.h>
#include "stm32f10x.h"

/* nRF24L01工作模式 */
#define MODEL_RX        1   // 普通接收模式
#define MODEL_TX        2   // 普通发送模式
#define MODEL_RX2       3   // 接收模式2，用于双向传输
#define MODEL_TX2       4   // 发送模式2，用于双向传输

/* 地址宽度与固定负载长度 */
#define TX_ADR_WIDTH     5
#define TX_PLOAD_WIDTH  32

#define RX_ADR_WIDTH     5
#define RX_PLOAD_WIDTH  32

/* 当前无线射频通道 */
#define CHANAL 40

/*
 * nRF24L01 SPI命令
 * 具体含义参见nRF24L01数据手册。
 */
#define NRF_READ_REG   0x00
#define NRF_WRITE_REG  0x20
#define R_RX_PL_WID    0x60
#define RD_RX_PLOAD    0x61
#define WR_TX_PLOAD    0xA0
#define FLUSH_TX       0xE1
#define FLUSH_RX       0xE2
#define REUSE_TX_PL    0xE3
#define NOP            0xFF

/* nRF24L01寄存器地址 */
#define CONFIG         0x00
#define EN_AA          0x01
#define EN_RXADDR      0x02
#define SETUP_AW       0x03
#define SETUP_RETR     0x04
#define RF_CH          0x05
#define RF_SETUP       0x06
#define STATUS         0x07
#define OBSERVE_TX     0x08
#define CD             0x09
#define RX_ADDR_P0     0x0A
#define RX_ADDR_P1     0x0B
#define RX_ADDR_P2     0x0C
#define RX_ADDR_P3     0x0D
#define RX_ADDR_P4     0x0E
#define RX_ADDR_P5     0x0F
#define TX_ADDR        0x10
#define RX_PW_P0       0x11
#define RX_PW_P1       0x12
#define RX_PW_P2       0x13
#define RX_PW_P3       0x14
#define RX_PW_P4       0x15
#define RX_PW_P5       0x16
#define FIFO_STATUS    0x17

/* STATUS寄存器中的中断标志位 */
#define MAX_RT         0x10   // 达到最大自动重发次数
#define TX_DS          0x20   // 数据发送完成
#define RX_DR          0x40   // 接收到新数据

/*
 * NRF1引脚定义
 *
 * SPI1:
 *   PA5  -> SCK
 *   PA6  -> MISO
 *   PA7  -> MOSI
 *
 * 控制引脚:
 *   PA4  -> CSN
 *   PA15 -> CE
 *   PA8  -> IRQ
 */
#define NRF_SPI_GPIO_PORT    GPIOA
#define NRF_SPI_SCK_PIN      GPIO_Pin_5
#define NRF_SPI_MOSI_PIN     GPIO_Pin_7
#define NRF_SPI_MISO_PIN     GPIO_Pin_6

#define NRF_CSN_GPIO_PORT    GPIOA
#define NRF_CSN_PIN          GPIO_Pin_4
#define NRF_CSN_GPIO_CLK     RCC_APB2Periph_GPIOA

#define NRF_CE_GPIO_PORT     GPIOA
#define NRF_CE_PIN           GPIO_Pin_15
#define NRF_CE_GPIO_CLK      RCC_APB2Periph_GPIOA

#define NRF_IRQ_GPIO_PORT    GPIOA
#define NRF_IRQ_PIN          GPIO_Pin_8
#define NRF_IRQ_GPIO_CLK     RCC_APB2Periph_GPIOA

/* NRF1控制宏 */
#define NRF_CSN_HIGH()       GPIO_SetBits(NRF_CSN_GPIO_PORT, NRF_CSN_PIN)
#define NRF_CSN_LOW()        GPIO_ResetBits(NRF_CSN_GPIO_PORT, NRF_CSN_PIN)
#define NRF_CE_HIGH()        GPIO_SetBits(NRF_CE_GPIO_PORT, NRF_CE_PIN)
#define NRF_CE_LOW()         GPIO_ResetBits(NRF_CE_GPIO_PORT, NRF_CE_PIN)
#define NRF_Read_IRQ()       GPIO_ReadInputDataBit(NRF_IRQ_GPIO_PORT, NRF_IRQ_PIN)

/*
 * NRF2引脚定义
 *
 * 这一组定义来自原工程，目前先保留。
 * 在确认整个工程没有使用NRF2之前，不建议删除。
 */
#define NRF2_SPI_GPIO_PORT    GPIOB
#define NRF2_SPI_SCK_PIN      GPIO_Pin_13
#define NRF2_SPI_MOSI_PIN     GPIO_Pin_15
#define NRF2_SPI_MISO_PIN     GPIO_Pin_14

#define NRF2_CSN_GPIO_PORT    GPIOB
#define NRF2_CSN_PIN          GPIO_Pin_8
#define NRF2_CSN_GPIO_CLK     RCC_APB2Periph_GPIOB

#define NRF2_CE_GPIO_PORT     GPIOC
#define NRF2_CE_PIN           GPIO_Pin_7
#define NRF2_CE_GPIO_CLK      RCC_APB2Periph_GPIOC

#define NRF2_IRQ_GPIO_PORT    GPIOB
#define NRF2_IRQ_PIN          GPIO_Pin_12
#define NRF2_IRQ_GPIO_CLK     RCC_APB2Periph_GPIOB

#define NRF2_CSN_HIGH()       GPIO_SetBits(NRF2_CSN_GPIO_PORT, NRF2_CSN_PIN)
#define NRF2_CSN_LOW()        GPIO_ResetBits(NRF2_CSN_GPIO_PORT, NRF2_CSN_PIN)
#define NRF2_CE_HIGH()        GPIO_SetBits(NRF2_CE_GPIO_PORT, NRF2_CE_PIN)
#define NRF2_CE_LOW()         GPIO_ResetBits(NRF2_CE_GPIO_PORT, NRF2_CE_PIN)
#define NRF2_Read_IRQ()       GPIO_ReadInputDataBit(NRF2_IRQ_GPIO_PORT, NRF2_IRQ_PIN)

/* SPI与nRF24L01底层驱动 */
void vSPI_Bus_Init(void);

u8 uSPI_NRF_RW(u8 dat);
u8 uSPI_NRF_ReadReg(u8 reg);
u8 uSPI_NRF_WriteReg(u8 reg, u8 dat);
u8 uSPI_NRF_ReadBuf(u8 reg, u8 *pBuf, u8 bytes);
u8 uSPI_NRF_WriteBuf(u8 reg, u8 *pBuf, u8 bytes);

/* nRF24L01工作模式与收发接口 */
void vNRF_TX_Mode(void);
void vNRF_RX_Mode(void);

u8 uNRF_Rx_Dat(u8 *rxbuf);
u8 uNRF_Tx_Dat(u8 *txbuf);
u8 uNRF_Check(void);

/*
 * nRF24L01公共接口
 *
 * NRF_Init:
 *   model = MODEL_RX / MODEL_TX / MODEL_RX2 / MODEL_TX2
 *   ch    = 射频通道号
 *
 * NRF_Check_Event:
 *   检查nRF接收事件。
 *   接收端MAVLink解析流程由对应.c文件中的实现完成。
 */
void NRF_Init(u8 model, u8 ch);

uint8_t NRF_Write_Buf(uint8_t reg, uint8_t *pBuf, uint8_t uchars);
uint8_t NRF_Read_Buf(uint8_t reg, uint8_t *pBuf, uint8_t uchars);

void NRF_Check_Event(void);

#endif /* __wNRF24l01_H */
