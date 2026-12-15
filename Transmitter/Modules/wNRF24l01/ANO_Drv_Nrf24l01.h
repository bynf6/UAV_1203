#ifndef __ANO_DRV_NRF24L01_H__
#define __ANO_DRV_NRF24L01_H__

#include "wSystem.h"

#define MODEL_RX				1			//普通接收
#define MODEL_TX				2			//普通发送
#define MODEL_RX2				3			//接收模式2,用于双向传输
#define MODEL_TX2				4			//发送模式2,用于双向传输

#define RX_PLOAD_WIDTH  32  	
#define TX_PLOAD_WIDTH  32  	
#define TX_ADR_WIDTH    5 	 	
#define RX_ADR_WIDTH    5   


	void ANO_NRF_Init(u8 model, u8 ch);	//初始化,model=1/2/3/4,ch为实用的通道号
	void ANO_NRF_TxPacket(uint8_t * tx_buf, uint8_t len);	//发送数据包,用于model 2/4
	void ANO_NRF_TxPacket_AP(uint8_t * tx_buf, uint8_t len);	//发送数据包,用于model 3
	uint8_t ANO_NRF_Check(void);//检查NRF模块是否正常工作
	void ANO_NRF_Check_Event(void);//检查是否有通信事件
	void NRF_Check_Ch(void);//对频
		
	extern uint8_t RX_LEN;
	extern uint8_t NRF24L01_2_RXDATA[RX_PLOAD_WIDTH];//nrf24l01接收到的数据
	extern uint8_t NRF24L01_2_TXDATA[RX_PLOAD_WIDTH];//nrf24l01需要发送的数据
	extern uint16_t NRF_SSI,NRF_SSI_CNT;//NRF信号强度
	extern u8 Check_Ch;
	extern uint8_t NRF_Evnet;
	
	uint8_t ANO_NRF_Read_Reg(uint8_t reg);
	uint8_t ANO_NRF_Write_Reg(uint8_t reg, uint8_t value);
	uint8_t ANO_NRF_Write_Buf(uint8_t reg, uint8_t *pBuf, uint8_t uchars);
	uint8_t ANO_NRF_Read_Buf(uint8_t reg, uint8_t *pBuf, uint8_t uchars);
void vSPI_Bus_Init(void);

/* NRF1 管脚 */
/* SPI1相关引脚 */
#define NRF_SPI_GPIO_PORT    GPIOA
#define NRF_SPI_SCK_PIN      GPIO_Pin_5   
#define NRF_SPI_MOSI_PIN     GPIO_Pin_7
#define NRF_SPI_MISO_PIN     GPIO_Pin_6

/* SPI数字输入的片选引脚，CSN为LOW低电平时工作 */
#define NRF_CSN_GPIO_PORT    GPIOC
#define NRF_CSN_PIN          GPIO_Pin_6
#define NRF_CSN_GPIO_CLK     RCC_APB2Periph_GPIOC

/* SPI数字输入的RX或者TX模式选择 */
#define NRF_CE_GPIO_PORT    GPIOC
#define NRF_CE_PIN          GPIO_Pin_5
#define NRF_CE_GPIO_CLK     RCC_APB2Periph_GPIOC

/* SPI数字输出的可屏蔽中断引脚 */
#define NRF_IRQ_GPIO_PORT    GPIOC
#define NRF_IRQ_PIN          GPIO_Pin_4
#define NRF_IRQ_GPIO_CLK     RCC_APB2Periph_GPIOC

#define ANO_SPI_CSN_H()		 GPIO_SetBits(NRF_CSN_GPIO_PORT, NRF_CSN_PIN)
#define ANO_SPI_CSN_L()		 GPIO_ResetBits(NRF_CSN_GPIO_PORT, NRF_CSN_PIN)		        //csn置低
#define NRF_CE_HIGH()	     GPIO_SetBits(NRF_CE_GPIO_PORT,NRF_CE_PIN)
#define NRF_CE_LOW()	     GPIO_ResetBits(NRF_CE_GPIO_PORT,NRF_CE_PIN)			      //CE置低
#define NRF_Read_IRQ()		 GPIO_ReadInputDataBit(NRF_IRQ_GPIO_PORT, NRF_IRQ_PIN)  //中断引脚


/* NRF2 管脚 */
/* SPI2相关引脚 */
#define NRF2_SPI_GPIO_PORT    GPIOB
#define NRF2_SPI_SCK_PIN      GPIO_Pin_13   
#define NRF2_SPI_MOSI_PIN     GPIO_Pin_15
#define NRF2_SPI_MISO_PIN     GPIO_Pin_14

#define NRF2_CSN_GPIO_PORT    GPIOB
#define NRF2_CSN_PIN          GPIO_Pin_8
#define NRF2_CSN_GPIO_CLK     RCC_APB2Periph_GPIOB

#define NRF2_CE_GPIO_PORT    GPIOC
#define NRF2_CE_PIN          GPIO_Pin_7
#define NRF2_CE_GPIO_CLK     RCC_APB2Periph_GPIOC

#define NRF2_IRQ_GPIO_PORT    GPIOB
#define NRF2_IRQ_PIN          GPIO_Pin_12
#define NRF2_IRQ_GPIO_CLK     RCC_APB2Periph_GPIOB


#define NRF2_CSN_HIGH()     GPIO_SetBits(NRF2_CSN_GPIO_PORT, NRF2_CSN_PIN)
#define NRF2_CSN_LOW()      GPIO_ResetBits(NRF2_CSN_GPIO_PORT, NRF2_CSN_PIN)		        //csn置低
#define NRF2_CE_HIGH()	    GPIO_SetBits(NRF2_CE_GPIO_PORT,NRF2_CE_PIN)
#define NRF2_CE_LOW()	      GPIO_ResetBits(NRF2_CE_GPIO_PORT,NRF2_CE_PIN)			      //CE置低
#define NRF2_Read_IRQ()		  GPIO_ReadInputDataBit ( NRF2_IRQ_GPIO_PORT, NRF2_IRQ_PIN)  //中断引脚


#endif















