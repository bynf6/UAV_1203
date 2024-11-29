#ifndef __CNRF4l01_H__
#define __CNRF4l01_H__

#include <stdio.h>
#include "stm32f10x.h"
#include "wSystem.h"

#define CHANNEL 50 // 频道选择

#define TX_ADR_WIDTH 5    // 发射地址宽度
#define TX_PLOAD_WIDTH 32 // 发射数据通道有效数据宽度0~32Byte

#define RX_ADR_WIDTH 5    // 接收地址宽度（与发射地址宽度相同）
#define RX_PLOAD_WIDTH 32 // 接收数据通道有效数据宽度0~32Byte

// SPI(nRF4L01) commands ,	NRF的SPI命令宏定义，详见NRF功能使用文档
#define NRF_READ_REG 0x00  // 读配置寄存器,低5位为寄存器地址
#define NRF_WRITE_REG 0x20 // 写配置寄存器,低5位为寄存器地址
#define R_RX_PL_WID 0x60   // 读取收到的数据字节数
#define RD_RX_PLOAD 0x61   // Define RX payload register address
#define WR_TX_PLOAD 0xA0   // Define TX payload register address
#define FLUSH_TX 0xE1      // 清除TX FIFO寄存器.发射模式下用
#define FLUSH_RX 0xE2      // 清除RX FIFO寄存器.接收模式下用
#define REUSE_TX_PL 0xE3   // Define reuse TX payload register command
#define NOP 0xFF           // Define No Operation, might be used to read status register

// SPI(nRF4L01) registers(addresses) ，NRF4L01 相关寄存器地址的宏定义
#define CONFIG 0x00      // 'Config' register address
#define EN_AA 0x01       // 'Enable Auto Acknowledgment' register address
#define EN_RXADDR 0x02   // 'Enabled RX addresses' register address
#define SETUP_AW 0x03    // 'Setup address width' register address
#define SETUP_RETR 0x04  // 'Setup Auto. Retrans' register address
#define RF_CH 0x05       // 'RF channel' register address
#define RF_SETUP 0x06    // 'RF setup' register address
#define STATUS 0x07      // 'Status' register address
#define OBSERVE_TX 0x08  // 'Observe TX' register address
#define CD 0x09          // 'Carrier Detect' register address
#define RX_ADDR_P0 0x0A  // 'RX address pipe0' register address
#define RX_ADDR_P1 0x0B  // 'RX address pipe1' register address
#define RX_ADDR_P2 0x0C  // 'RX address pipe2' register address
#define RX_ADDR_P3 0x0D  // 'RX address pipe3' register address
#define RX_ADDR_P4 0x0E  // 'RX address pipe4' register address
#define RX_ADDR_P5 0x0F  // 'RX address pipe5' register address
#define TX_ADDR 0x10     // 'TX address' register address
#define RX_PW_P0 0x11    // 'RX payload width, pipe0' register address
#define RX_PW_P1 0x12    // 'RX payload width, pipe1' register address
#define RX_PW_P2 0x13    // 'RX payload width, pipe2' register address
#define RX_PW_P3 0x14    // 'RX payload width, pipe3' register address
#define RX_PW_P4 0x15    // 'RX payload width, pipe4' register address
#define RX_PW_P5 0x16    // 'RX payload width, pipe5' register address
#define FIFO_STATUS 0x17 // 'FIFO Status Register' register address

#define DYNPD 0x1C   // 使能动态负载长度
#define FEATURE 0x1D // 特征寄存器

#define MAX_RT 0x10 // 达到最大重发次数中断标志位
#define TX_DS 0x20  // 发送完成中断标志位

#define RX_DR 0x40 // 接收到数据中断标志位

#define W_ACK_PAYLOAD 0xA8       // 接收方通过ACK发送三帧数据
#define W_TX_PAYLOAD_NO_ACK 0xB0 // 发射方 AUTOACK前提
/* NRF11 管脚 */
/* SPI1相关引脚 */
#define NRF1_SPI_Periph_CLK RCC_APB2Periph_SPI1
#define NRF1_SPIx SPI1
// NRF1 SPI1引脚
#define NRF1_SPI_GPIO_PORT GPIOA
#define NRF1_SPI_SCK_PIN GPIO_Pin_5
#define NRF1_SPI_MOSI_PIN GPIO_Pin_7
#define NRF1_SPI_MISO_PIN GPIO_Pin_6
#define NRF1_SPI_CLK RCC_APB2Periph_GPIOA
// NRF1 CSN引脚
#define NRF1_CSN_GPIO_PORT GPIOC
#define NRF1_CSN_PIN GPIO_Pin_6
#define NRF1_CSN_GPIO_CLK RCC_APB2Periph_GPIOC
// NRF1 CE引脚
#define NRF1_CE_GPIO_PORT GPIOC
#define NRF1_CE_PIN GPIO_Pin_5
#define NRF1_CE_GPIO_CLK RCC_APB2Periph_GPIOC
// NRF1 IRQ引脚
#define NRF1_IRQ_GPIO_PORT GPIOC
#define NRF1_IRQ_PIN GPIO_Pin_4
#define NRF1_IRQ_GPIO_CLK RCC_APB2Periph_GPIOC

#define NRF1_CSN_HIGH() GPIO_SetBits(NRF1_CSN_GPIO_PORT, NRF1_CSN_PIN)          // CSN拉高
#define NRF1_CSN_LOW() GPIO_ResetBits(NRF1_CSN_GPIO_PORT, NRF1_CSN_PIN)         // CSN置低
#define NRF1_CE_HIGH() GPIO_SetBits(NRF1_CE_GPIO_PORT, NRF1_CE_PIN)             // CE拉高
#define NRF1_CE_LOW() GPIO_ResetBits(NRF1_CE_GPIO_PORT, NRF1_CE_PIN)            // CE置低
#define NRF1_Read_IRQ() GPIO_ReadInputDataBit(NRF1_IRQ_GPIO_PORT, NRF1_IRQ_PIN) // 读取中断引脚

// #define GORUND_MODE
#ifdef GORUND_MODE

/* NRF2 管脚 */
/* SPI2相关引脚 */
#define NRF2_SPI_Periph_CLK RCC_APB1Periph_SPI2
#define NRF2_SPIx SPI2
// NRF2 SPI2引脚
#define NRF2_SPI_GPIO_PORT GPIOB
#define NRF2_SPI_SCK_PIN GPIO_Pin_13
#define NRF2_SPI_MOSI_PIN GPIO_Pin_15
#define NRF2_SPI_MISO_PIN GPIO_Pin_14
#define NRF2_SPI_CLK RCC_APB2Periph_GPIOB
// NRF2 CSN引脚
#define NRF2_CSN_GPIO_PORT GPIOB
#define NRF2_CSN_PIN GPIO_Pin_8
#define NRF2_CSN_GPIO_CLK RCC_APB2Periph_GPIOB
// NRF2 CE引脚
#define NRF2_CE_GPIO_PORT GPIOC
#define NRF2_CE_PIN GPIO_Pin_7
#define NRF2_CE_GPIO_CLK RCC_APB2Periph_GPIOC
// NRF2 IRQ引脚
#define NRF2_IRQ_GPIO_PORT GPIOB
#define NRF2_IRQ_PIN GPIO_Pin_12
#define NRF2_IRQ_GPIO_CLK RCC_APB2Periph_GPIOB
#else
/* NRF2 管脚 */
/* SPI2相关引脚 */
#define NRF2_SPI_Periph_CLK RCC_APB1Periph_SPI2
#define NRF2_SPIx SPI2
// NRF2 SPI2引脚
#define NRF2_SPI_GPIO_PORT GPIOB
#define NRF2_SPI_SCK_PIN GPIO_Pin_13
#define NRF2_SPI_MOSI_PIN GPIO_Pin_15
#define NRF2_SPI_MISO_PIN GPIO_Pin_14
#define NRF2_SPI_CLK RCC_APB2Periph_GPIOB
// NRF2 CSN引脚
#define NRF2_CSN_GPIO_PORT GPIOB
#define NRF2_CSN_PIN GPIO_Pin_12
#define NRF2_CSN_GPIO_CLK RCC_APB2Periph_GPIOB
// NRF2 CE引脚
#define NRF2_CE_GPIO_PORT GPIOA
#define NRF2_CE_PIN GPIO_Pin_8
#define NRF2_CE_GPIO_CLK RCC_APB2Periph_GPIOA
// NRF2 IRQ引脚
#define NRF2_IRQ_GPIO_PORT GPIOB
#define NRF2_IRQ_PIN GPIO_Pin_2
#define NRF2_IRQ_GPIO_CLK RCC_APB2Periph_GPIOB

#endif

#define NRF2_CSN_HIGH() GPIO_SetBits(NRF2_CSN_GPIO_PORT, NRF2_CSN_PIN)          // CSN拉高
#define NRF2_CSN_LOW() GPIO_ResetBits(NRF2_CSN_GPIO_PORT, NRF2_CSN_PIN)         // CSN置低
#define NRF2_CE_HIGH() GPIO_SetBits(NRF2_CE_GPIO_PORT, NRF2_CE_PIN)             // CE拉高
#define NRF2_CE_LOW() GPIO_ResetBits(NRF2_CE_GPIO_PORT, NRF2_CE_PIN)            // CE置低
#define NRF2_Read_IRQ() GPIO_ReadInputDataBit(NRF2_IRQ_GPIO_PORT, NRF2_IRQ_PIN) // 读取中断引脚

void vNRF_CE_LOW(SPI_TypeDef *NRF_SPIx);
void vNRF_CE_HIGH(SPI_TypeDef *NRF_SPIx);
void vNRF_CSN_LOW(SPI_TypeDef *NRF_SPIx);
void vNRF_CSN_HIGH(SPI_TypeDef *NRF_SPIx);
int xNRF_Read_IRQ(SPI_TypeDef *NRF_SPIx);

#define NRF1_IRQ_INT_GPIO_PORT GPIOC
#define NRF1_IRQ_INT_GPIO_CLK (RCC_APB2Periph_GPIOC | RCC_APB2Periph_AFIO)
#define NRF1_IRQ_INT_GPIO_PIN GPIO_Pin_4
#define NRF1_IRQ_INT_EXTI_PORTSOURCE GPIO_PortSourceGPIOC
#define NRF1_IRQ_INT_EXTI_PINSOURCE GPIO_PinSource4
#define NRF1_IRQ_INT_EXTI_LINE EXTI_Line4
#define NRF1_IRQ_INT_EXTI_IRQ EXTI4_IRQn

#define NRF1_IRQ_IRQHandler EXTI4_IRQHandler

#define NRF2_IRQ_INT_GPIO_PORT GPIOB
#define NRF2_IRQ_INT_GPIO_CLK (RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO)
#define NRF2_IRQ_INT_GPIO_PIN GPIO_Pin_2
#define NRF2_IRQ_INT_EXTI_PORTSOURCE GPIO_PortSourceGPIOB
#define NRF2_IRQ_INT_EXTI_PINSOURCE GPIO_PinSource2
#define NRF2_IRQ_INT_EXTI_LINE EXTI_Line2
#define NRF2_IRQ_INT_EXTI_IRQ EXTI2_IRQn

#define NRF2_IRQ_IRQHandler EXTI2_IRQHandler

/**************************************************************************
  NRF1引脚初始化
**************************************************************************/
void vNRF1_SPI_Init(void);

/**************************************************************************
  nRF2引脚初始化
**************************************************************************/
bool xNRF2_SPI_Init(void);

void NRF1_EXTI_Config(void);
void NRF2_EXTI_Config(void);

/***************************************************************************
 * @brief  主要用于nRF与MCU是否正常连接
 * @param
 *		@arg NRF_SPIx：选择SPI
 * @retval SUCCESS/ERROR 连接正常/连接失败
 **************************************************************************/
u8 uNRF_Check(SPI_TypeDef *NRF_SPIx);

/***************************************************************************
 * @brief   用于从nRF的接收缓冲区中读出数据	通过指针返回功能字
 *  * @param
 *		@arg NRF_SPIx：选择SPI
 *************************************************************************/
u8 *uNRF_Rx_OK(SPI_TypeDef *NRF_SPIx);


/***************************************************************************
 * @brief   用于向nRF的发送缓冲区中写入发送帧
 * @param
 *		@arg uTxBuf：存储了将要发送的数据的数组，外部定义
 *		@arg NRF_SPIx：选择SPI
 * @retval  发送结果，成功返回TXDS,失败返回MAXRT或ERROR
 **************************************************************************/
u8 uNRF_Frame_Send(u8 *uTxBuf, u8 uNum, SPI_TypeDef *NRF_SPIx);

/**
 * @brief 获取信号量
 * 
 * @param NRF_SPIx 
 * @return int 
 */
int xGet_NRFx_Semaphore(SPI_TypeDef *NRF_SPIx);

/**************************************************************************
 * @brief   用于向nRF特定的寄存器写入数据
 * @param
 *		@arg uAddr:nRF的命令+寄存器地址
 *		@arg uBuf:将要向寄存器写入的数据
 *		@arg NRF_SPIx：选择SPI
 * @retval  nRF的status寄存器的状态
 **************************************************************************/
u8 uNRF_WriteReg(u8 uAddr, u8 uData, SPI_TypeDef *NRF_SPIx);

/**************************************************************************
 * @brief   用于从nRF特定的寄存器读出数据
 * @param
 *		@arg reg:nRF的命令+寄存器地址
 *		@arg NRF_SPIx：选择SPI
 * @retval  寄存器中的数据
 **************************************************************************/
u8 uNRF_ReadReg(u8 uAddr, SPI_TypeDef *NRF_SPIx);

/***************************************************************************
 * @brief   用于向nRF的寄存器中读取数据
 * @param
 *		@arg uAddr: nRF的命令+寄存器地址
 *		@arg uBuf：用于存储将被读出的寄存器数据的数组，外部定义
 * 	  @arg uNum: pBuf的数据长度
 *		@arg NRF_SPIx：选择SPI
 * @retval  nRF的status寄存器的状态
 **************************************************************************/
u8 uNRF_ReadBuf(u8 uAddr, u8 *uBuf, u8 uNum, SPI_TypeDef *NRF_SPIx);

/***************************************************************************
 * @brief   用于向nRF的寄存器中写入一串数据
 * @param
 *		@arg uAddr : nRF的命令+寄存器地址
 *		@arg uBuf：存储了将要写入写寄存器数据的数组，外部定义
 * 	  @arg uNum: pBuf的数据长度
 *		@arg NRF_SPIx：选择SPI
 * @retval  nRF的status寄存器的状态
 **************************************************************************/
u8 uNRF_WriteBuf(u8 uAddr, u8 *uBuf, u8 uNum, SPI_TypeDef *NRF_SPIx);

#endif
