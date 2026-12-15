/*
 * 函数名变更：
 *   ANO_NRF_Init        -> NRF_Init
 *   ANO_NRF_Check_Event -> NRF_Check_Event
 *   ANO_NRF_Write_Buf   -> NRF_Write_Buf
 *   ANO_NRF_Read_Buf    -> NRF_Read_Buf
 *
 * 除上述标识符改名外，不修改原有有效代码的执行逻辑、寄存器配置、
 * 时序、状态判断、返回值、LED/蜂鸣器行为以及函数内部结构。
 *
 * 注意：
 *   ANO_DT_Data_Receive_Anl() 仍保留原名，因为它本身确实属于旧 ANO 协议解析，
 *   不是单纯的 nRF 驱动遗留命名。后续整理 ANO_DT.c 时再决定是否删除。
 */

/*
 * 文件：wNRF24l01.c
 *
 * 功能：
 *   1. 配置 STM32F103 与 nRF24L01 的 SPI1 通信；
 *   2. 完成 nRF24L01 寄存器/缓冲区读写；
 *   3. 配置发送、接收模式；
 *   4. 完成固定 32 字节无线数据包的发送与接收；
 *   5. 保留原工程的状态指示、IRQ 超时保护及兼容接口。
 *
 * 整理原则：
 *   - 不修改原有有效代码的执行顺序和逻辑；
 *   - 不修改函数名、变量名、寄存器配置、延时、状态判断；
 *   - 只删除已经被注释掉的旧测试代码和重复注释；
 *   - 重新补充中文说明，方便后续阅读与维护。
 */

#include "wNRF24l01.h"
#include "wUsart.h"
#include "ANO_DT.h"

#include "FreeRTOS.h"
#include "task.h"
 /*
 * 无线收发缓冲区与地址。
 * 当前工程使用固定 32 字节 payload；
 * TX/RX 地址必须与通信另一端保持一致。
 */
u8 RX_BUF[RX_PLOAD_WIDTH];		
 u8 TX_BUF[TX_PLOAD_WIDTH];		
 u8 TX_ADDRESS[TX_ADR_WIDTH] = {0x34,0x43,0x10,0x10,0x01};  
 u8 RX_ADDRESS[RX_ADR_WIDTH] = {0x34,0x43,0x10,0x10,0x01};

/**
 * @brief  简单软件延时
 * @note   保留原工程实现，不用于精确计时。
 */
void Delay(__IO u32 nCount)
{
  for(; nCount != 0; nCount--);
} 

/**
 * @brief  初始化 nRF24L01 使用的 SPI1 和控制引脚
 *
 * 当前工程引脚：
 *   PA4  -> CSN
 *   PA5  -> SCK
 *   PA6  -> MISO
 *   PA7  -> MOSI
 *   PA8  -> IRQ
 *   PA15 -> CE
 *
 * PA15 上电后属于 JTAG 功能，因此必须关闭 JTAG 才能作为 CE 使用。
 * GPIO_Remap_SWJ_JTAGDisable 只关闭 JTAG，SWD 下载调试仍可保留。
 */
void vSPI_Bus_Init(void)
{
    SPI_InitTypeDef  SPI_InitStructure;
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | 
                           RCC_APB2Periph_AFIO  | 
                           NRF_CSN_GPIO_CLK     | 
                           NRF_CE_GPIO_CLK      | 
                           NRF_IRQ_GPIO_CLK, ENABLE);

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SPI1, ENABLE);

    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

    GPIO_InitStructure.GPIO_Pin = NRF_SPI_SCK_PIN | NRF_SPI_MOSI_PIN;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_10MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP; 
    GPIO_Init(NRF_SPI_GPIO_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = NRF_SPI_MISO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING; 
    GPIO_Init(NRF_SPI_GPIO_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = NRF_CSN_PIN;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_10MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(NRF_CSN_GPIO_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = NRF_CE_PIN;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_10MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(NRF_CE_GPIO_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = NRF_IRQ_PIN; 
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_10MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU; 
    GPIO_Init(NRF_IRQ_GPIO_PORT, &GPIO_InitStructure);

    NRF_CSN_HIGH();
    NRF_CE_LOW(); 

    SPI_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
    SPI_InitStructure.SPI_Mode = SPI_Mode_Master;
    SPI_InitStructure.SPI_DataSize = SPI_DataSize_8b;
    SPI_InitStructure.SPI_CPOL = SPI_CPOL_Low;
    SPI_InitStructure.SPI_CPHA = SPI_CPHA_1Edge;
    SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;
    SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_64;
    SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;
    SPI_InitStructure.SPI_CRCPolynomial = 7;
    SPI_Init(SPI1, &SPI_InitStructure);

    SPI_Cmd(SPI1, ENABLE);

}

 /**
 * @brief  SPI1 单字节全双工收发
 * @param  dat 需要发送给 nRF24L01 的一个字节
 * @return 同一次 SPI 传输中收到的字节
 */
u8 uSPI_NRF_RW(u8 dat)
{  	
   
  while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET);

  SPI_I2S_SendData(SPI1, dat);		

  while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET);

  return SPI_I2S_ReceiveData(SPI1);
}

/**
 * @brief  向 nRF24L01 写入一个命令/寄存器及一个数据字节
 * @param  reg 命令或寄存器地址
 * @param  dat 写入的数据
 * @return 发送命令时 nRF24L01 返回的 STATUS
 */
u8 uSPI_NRF_WriteReg(u8 reg,u8 dat)
{
 	u8 status;
	NRF_CE_LOW();
	
   NRF_CSN_LOW();

   status = uSPI_NRF_RW(reg);

   uSPI_NRF_RW(dat); 

  	NRF_CSN_HIGH();	

   	return(status);
}

/**
 * @brief  读取 nRF24L01 一个寄存器
 * @param  reg 寄存器地址
 * @return 寄存器值
 */
u8 uSPI_NRF_ReadReg(u8 reg)
{
 	u8 reg_val;

	NRF_CE_LOW();
	
 	NRF_CSN_LOW();

	uSPI_NRF_RW(reg); 

	reg_val = uSPI_NRF_RW(NOP);

	NRF_CSN_HIGH();		
   	
	return reg_val;
  }

/**
 * @brief  从 nRF24L01 连续读取多个字节
 * @param  reg   命令或寄存器地址
 * @param  pBuf  接收缓冲区
 * @param  bytes 读取长度
 * @return nRF24L01 返回的 STATUS
 *
 * @note 保留原工程末尾 NRF_CE_HIGH() 的行为，不改变已验证时序。
 */
u8 uSPI_NRF_ReadBuf(u8 reg,u8 *pBuf,u8 bytes)
{
 	u8 status, byte_cnt;

	NRF_CE_LOW();
	
	NRF_CSN_LOW();

	status = uSPI_NRF_RW(reg); 

	 for(byte_cnt=0;byte_cnt<bytes;byte_cnt++)		  
	   pBuf[byte_cnt] = uSPI_NRF_RW(NOP); 

	NRF_CSN_HIGH();	
	NRF_CE_HIGH();
 	return status;		
}

/**
 * @brief  向 nRF24L01 连续写入多个字节
 * @param  reg   命令或寄存器地址
 * @param  pBuf  待发送数据缓冲区
 * @param  bytes 写入长度
 * @return nRF24L01 返回的 STATUS
 */
u8 uSPI_NRF_WriteBuf(u8 reg ,u8 *pBuf,u8 bytes)
{
	 u8 status,byte_cnt;
	 NRF_CE_LOW();
   	 
	 NRF_CSN_LOW();			

  	 status = uSPI_NRF_RW(reg); 

	 for(byte_cnt=0;byte_cnt<bytes;byte_cnt++)
		uSPI_NRF_RW(*pBuf++);	

	NRF_CSN_HIGH();			
	
  	return (status);	
}

/**
 * @brief  配置 nRF24L01 为接收模式
 *
 * 开启 Pipe0 自动应答，设置接收地址、射频通道、固定负载宽度、
 * RF 参数和 CONFIG，最后 CE 拉高进入接收状态。
 */
void vNRF_RX_Mode(void)
{
	NRF_CE_LOW();	
	uSPI_NRF_WriteBuf(NRF_WRITE_REG+RX_ADDR_P0,RX_ADDRESS,RX_ADR_WIDTH);
	uSPI_NRF_WriteReg(NRF_WRITE_REG+EN_AA,0x01);    
	uSPI_NRF_WriteReg(NRF_WRITE_REG+EN_RXADDR,0x01);
	uSPI_NRF_WriteReg(NRF_WRITE_REG+RF_CH,CHANAL);      
	uSPI_NRF_WriteReg(NRF_WRITE_REG+RX_PW_P0,RX_PLOAD_WIDTH);
	uSPI_NRF_WriteReg(NRF_WRITE_REG+RF_SETUP,0x0f); 
	uSPI_NRF_WriteReg(NRF_WRITE_REG+CONFIG, 0x0f);  

  NRF_CE_HIGH();

}    

/**
 * @brief  配置 nRF24L01 为发送模式
 *
 * 自动应答开启时，RX_ADDR_P0 需要与本机 TX 地址配合使用。
 * 保留原工程 CE 拉高及 Delay(0xffff) 时序。
 */
void vNRF_TX_Mode(void)
{  
	NRF_CE_LOW();		
	uSPI_NRF_WriteBuf(NRF_WRITE_REG+TX_ADDR,TX_ADDRESS,TX_ADR_WIDTH);    
	uSPI_NRF_WriteBuf(NRF_WRITE_REG+RX_ADDR_P0,RX_ADDRESS,RX_ADR_WIDTH); 
	uSPI_NRF_WriteReg(NRF_WRITE_REG+EN_AA,0x01);     
	uSPI_NRF_WriteReg(NRF_WRITE_REG+EN_RXADDR,0x01); 
	uSPI_NRF_WriteReg(NRF_WRITE_REG+SETUP_RETR,0x1a);
	uSPI_NRF_WriteReg(NRF_WRITE_REG+RF_CH,CHANAL);   
	uSPI_NRF_WriteReg(NRF_WRITE_REG+RF_SETUP,0x0f);  
	uSPI_NRF_WriteReg(NRF_WRITE_REG+CONFIG,0x0e);    
	NRF_CE_HIGH();	
    Delay(0xffff); 
}

/**
 * @brief  检查 STM32 与 nRF24L01 的 SPI 通信是否正常
 *
 * 向 TX_ADDR 写入 5 个 0xC2，再读回逐字节比较。
 *
 * @return SUCCESS 读回数据完全一致
 * @return ERROR   SPI/模块连接检查失败
 */
u8 uNRF_Check(void)
{
	u8 buf[5]={0xC2,0xC2,0xC2,0xC2,0xC2};
	u8 buf1[5];
	u8 i; 
	 
	uSPI_NRF_WriteBuf(NRF_WRITE_REG+TX_ADDR,buf,5);	
	uSPI_NRF_ReadBuf(TX_ADDR,buf1,5); 	

	for(i=0;i<5;i++)
	{
		if(buf1[i]!=0xC2)
		break;
	} 
	       
	if(i==5)
    {	
        printf("\r\n  nRF与MCU连接成功！\r\n");
        return SUCCESS ;        
    }
		
	else
    {
        printf("\r\n  NRF1与MCU连接失败，请重新检查接线。\r\n");
        return ERROR ;        
    }

}

/**
 * @brief  发送一个固定 32 字节的 nRF24L01 数据包
 * @param  txbuf 待发送缓冲区，至少包含 TX_PLOAD_WIDTH 字节
 *
 * 原有发送流程保持不变：
 *   1. CE 拉低；
 *   2. 数据写入 TX FIFO；
 *   3. CE 拉高启动发送；
 *   4. 保留原来的短软件延时；
 *   5. 等待 IRQ 拉低，并设置超时保护；
 *   6. 读取 STATUS，清中断标志和 TX FIFO；
 *   7. 根据 MAX_RT / TX_DS 返回发送结果。
 *
 * 指示灯、蜂鸣器逻辑也完全保留原工程行为。
 */
u8 uNRF_Tx_Dat(u8 *txbuf)
{

	u8 state; 
	
	GPIO_ResetBits(GPIOB, GPIO_Pin_9);
	NRF_CE_LOW();	

	uSPI_NRF_WriteBuf(WR_TX_PLOAD,txbuf,TX_PLOAD_WIDTH);	

 	 NRF_CE_HIGH();	  

		for(volatile int i=0;i<5000;i++);

	uint32_t timeout = 20000;

while(NRF_Read_IRQ()!=0)
{
    if(timeout--== 0)
    {
			  
			 GPIO_SetBits(GPIOB, GPIO_Pin_9);
			 GPIO_ResetBits(GPIOB, GPIO_Pin_10);
        printf("IRQ Timeout!\r\n");
        printf("IRQ=%d\r\n", NRF_Read_IRQ());
        printf("STATUS=%02X\r\n", uSPI_NRF_ReadReg(STATUS));
        return ERROR;
    }
}

	state = uSPI_NRF_ReadReg(STATUS);

 static uint8_t print_cnt = 0;
   if(print_cnt < 5)
  {
    printf("TX STATUS=%02X\r\n", state);
    print_cnt++;
  }
          
	uSPI_NRF_WriteReg(NRF_WRITE_REG+STATUS,0x70); 		         
	uSPI_NRF_WriteReg(FLUSH_TX,0xff);    

	if(state&MAX_RT) 	
	{	
		
	 GPIO_SetBits(GPIOB, GPIO_Pin_9);	
	 GPIO_SetBits(GPIOB, GPIO_Pin_10);  
	 return MAX_RT; 
	}

	else if(state&TX_DS) 		
	{
		
		GPIO_ResetBits(GPIOB, GPIO_Pin_9);
		GPIO_SetBits(GPIOB, GPIO_Pin_10);  
		return TX_DS;
	}
	else			
  { 
    GPIO_SetBits(GPIOB, GPIO_Pin_9);
    GPIO_SetBits(GPIOB, GPIO_Pin_10);  	
		return ERROR;     		
	}
} 

/**
 * @brief  原工程的阻塞式固定长度接收接口
 * @param  rxbuf 接收缓冲区
 * @return RX_DR 或 ERROR
 *
 * @note 为了兼容原工程调用关系，本函数完整保留，不在本次整理中重构。
 */
u8 uNRF_Rx_Dat(u8 *rxbuf)
{
	u8 state; 
	NRF_CE_HIGH();	 
	 
	while(NRF_Read_IRQ()==0)
	{
		NRF_CE_LOW();  	 
           
		state=uSPI_NRF_ReadReg(STATUS);		
		uSPI_NRF_WriteReg(NRF_WRITE_REG+STATUS,state);		

		if(state&RX_DR) 
		{
			uSPI_NRF_ReadBuf(RD_RX_PLOAD,rxbuf,RX_PLOAD_WIDTH);
			uSPI_NRF_WriteReg(FLUSH_RX,NOP);          
			return RX_DR; 
		}
		else    
		  return ERROR;                    
	}
  
  return ERROR;                    
}

/**
 * @brief  按 model 配置 nRF24L01 工作模式
 * @param  model 原工程定义的 RX/TX/RX2/TX2 模式
 * @param  ch    射频通道
 *
 * 该函数属于原工程公共初始化接口，寄存器配置和分支结构全部保留。
 */
void NRF_Init(u8 model, u8 ch)
{

	uSPI_NRF_WriteBuf(NRF_WRITE_REG+TX_ADDR,TX_ADDRESS,TX_ADR_WIDTH);    
	uSPI_NRF_WriteBuf(NRF_WRITE_REG+RX_ADDR_P0,RX_ADDRESS,RX_ADR_WIDTH); 
	uSPI_NRF_WriteReg(NRF_WRITE_REG+EN_AA,0x01);     
	uSPI_NRF_WriteReg(NRF_WRITE_REG+EN_RXADDR,0x01); 
	uSPI_NRF_WriteReg(NRF_WRITE_REG+SETUP_RETR,0x1a);
	uSPI_NRF_WriteReg(NRF_WRITE_REG+RF_CH,ch);   
	uSPI_NRF_WriteReg(NRF_WRITE_REG+RF_SETUP,0x0f);  

	if(model==1)				
	{
		uSPI_NRF_WriteReg(NRF_WRITE_REG+RX_PW_P0,RX_PLOAD_WIDTH);								
		uSPI_NRF_WriteReg(NRF_WRITE_REG + CONFIG, 0x0f);   		 
	}
	else if(model==2)		
	{
		uSPI_NRF_WriteReg(NRF_WRITE_REG+RX_PW_P0,RX_PLOAD_WIDTH);								
		uSPI_NRF_WriteReg(NRF_WRITE_REG + CONFIG, 0x0e);   		 
	}
	else if(model==3)		
	{
		uSPI_NRF_WriteReg(FLUSH_TX,0xff);
		uSPI_NRF_WriteReg(FLUSH_RX,0xff);
		uSPI_NRF_WriteReg(NRF_WRITE_REG + CONFIG, 0x0f);   		 
		
		uSPI_NRF_RW(0x50);
		uSPI_NRF_RW(0x73);
		uSPI_NRF_WriteReg(NRF_WRITE_REG+0x1c,0x01);
		uSPI_NRF_WriteReg(NRF_WRITE_REG+0x1d,0x06);
	}
	else        
	{
		uSPI_NRF_WriteReg(NRF_WRITE_REG + CONFIG, 0x0e);   		 
		uSPI_NRF_WriteReg(FLUSH_TX,0xff);
		uSPI_NRF_WriteReg(FLUSH_RX,0xff);
		
		uSPI_NRF_RW(0x50);
		uSPI_NRF_RW(0x73);

		NRF_CE_LOW();

		for(volatile uint32_t i=0;i<500000;i++);
	}

}

uint8_t RX_LEN;
uint8_t NRF_Evnet=0;

/**
 * @brief  原工程 ANO 接收事件处理函数
 *
 * 检查 RX_DR，读取有效负载并调用 ANO_DT_Data_Receive_Anl()。
 * 目前仍保留该接口，等确认整个工程调用关系后再决定是否删除。
 */
void NRF_Check_Event(void)  
{
	u8 sta = uSPI_NRF_ReadReg(NRF_READ_REG + STATUS);

	if(sta & RX_DR)
	{
		RX_LEN = uSPI_NRF_ReadReg(R_RX_PL_WID);
		if(RX_LEN<33)
		{
			NRF_Read_Buf(RD_RX_PLOAD,RX_BUF,RX_LEN);
			ANO_DT_Data_Receive_Anl(RX_BUF , RX_LEN);  

			NRF_Evnet = 1;
		}
		else 
		{
			uSPI_NRF_WriteReg(FLUSH_RX,0xff);
		}
	}

	if(sta & TX_DS)
	{
		
	}

	if(sta & MAX_RT)
	{
		if(sta & 0x01)	
		{
			uSPI_NRF_WriteReg(FLUSH_TX,0xff);
		}
	}

	uSPI_NRF_WriteReg(NRF_WRITE_REG +STATUS, sta);
}

/**
 * @brief  原工程 ANO 层使用的 nRF 连续写缓冲接口
 */
uint8_t NRF_Write_Buf(uint8_t reg, uint8_t *pBuf, uint8_t uchars)
{
	uint8_t i;
	uint8_t status;
	NRF_CSN_LOW();				        
	status = uSPI_NRF_RW(reg);	
	for(i=0; i<uchars; i++)
	{
		uSPI_NRF_RW(pBuf[i]);		
	}
	NRF_CSN_HIGH();						
    return 	status;	
}

/**
 * @brief  原工程 ANO 层使用的 nRF 连续读缓冲接口
 */
uint8_t NRF_Read_Buf(uint8_t reg, uint8_t *pBuf, uint8_t uchars)
{
	uint8_t i;
	uint8_t status;
	NRF_CSN_LOW();						
	status = uSPI_NRF_RW(reg);	
	for(i=0; i<uchars; i++)
	{
		pBuf[i] = uSPI_NRF_RW(0);  	
	}
	
	NRF_CSN_HIGH();						
    return 	status;
}
