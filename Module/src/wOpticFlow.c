/**************************************************************************
	@file    wOpticFlow.c
	@version V1.0
	@date    2022.03.2
**************************************************************************/
#include "wOpticFlow.h"

float opticalflow_high = 500;		 // 默认1m=100cm=1000mm
RingBuff_t OpticalFlow_Ringbuf;		 // 读取的原始帧数据
flow_integral_frame opt_origin_data; // 原始帧拼接为数据

flow_float opt_data; // 光流真实值

const static u8 tab_focus[4] = {0x96, 0x26, 0xbc, 0x50};
const static u8 Sensor_cfg[] = {
	// 地址, 数据
	0x12, 0x80,
	0x11, 0x30,
	0x1b, 0x06,
	0x6b, 0x43,
	0x12, 0x20,
	0x3a, 0x00,
	0x15, 0x02,
	0x62, 0x81,
	0x08, 0xa0,
	0x06, 0x68,
	0x2b, 0x20,
	0x92, 0x25,
	0x27, 0x97,
	0x17, 0x01,
	0x18, 0x79,
	0x19, 0x00,
	0x1a, 0xa0,
	0x03, 0x00,
	0x13, 0x00,
	0x01, 0x13,
	0x02, 0x20,
	0x87, 0x16,
	0x8c, 0x01,
	0x8d, 0xcc,
	0x13, 0x07,
	0x33, 0x10,
	0x34, 0x1d,
	0x35, 0x46,
	0x36, 0x40,
	0x37, 0xa4,
	0x38, 0x7c,
	0x65, 0x46,
	0x66, 0x46,
	0x6e, 0x20,
	0x9b, 0xa4,
	0x9c, 0x7c,
	0xbc, 0x0c,
	0xbd, 0xa4,
	0xbe, 0x7c,
	0x20, 0x09,
	0x09, 0x03,
	0x72, 0x2f,
	0x73, 0x2f,
	0x74, 0xa7,
	0x75, 0x12,
	0x79, 0x8d,
	0x7a, 0x00,
	0x7e, 0xfa,
	0x70, 0x0f,
	0x7c, 0x84,
	0x7d, 0xba,
	0x5b, 0xc2,
	0x76, 0x90,
	0x7b, 0x55,
	0x71, 0x46,
	0x77, 0xdd,
	0x13, 0x0f,
	0x8a, 0x10,
	0x8b, 0x20,
	0x8e, 0x21,
	0x8f, 0x40,
	0x94, 0x41,
	0x95, 0x7e,
	0x96, 0x7f,
	0x97, 0xf3,
	0x13, 0x07,
	0x24, 0x58,
	0x97, 0x48,
	0x25, 0x08,
	0x94, 0xb5,
	0x95, 0xc0,
	0x80, 0xf4,
	0x81, 0xe0,
	0x82, 0x1b,
	0x83, 0x37,
	0x84, 0x39,
	0x85, 0x58,
	0x86, 0xff,
	0x89, 0x15,
	0x8a, 0xb8,
	0x8b, 0x99,
	0x39, 0x98,
	0x3f, 0x98,
	0x90, 0xa0,
	0x91, 0xe0,
	0x40, 0x20,
	0x41, 0x28,
	0x42, 0x26,
	0x43, 0x25,
	0x44, 0x1f,
	0x45, 0x1a,
	0x46, 0x16,
	0x47, 0x12,
	0x48, 0x0f,
	0x49, 0x0d,
	0x4b, 0x0b,
	0x4c, 0x0a,
	0x4e, 0x08,
	0x4f, 0x06,
	0x50, 0x06,
	0x5a, 0x56,
	0x51, 0x1b,
	0x52, 0x04,
	0x53, 0x4a,
	0x54, 0x26,
	0x57, 0x75,
	0x58, 0x2b,
	0x5a, 0xd6,
	0x51, 0x28,
	0x52, 0x1e,
	0x53, 0x9e,
	0x54, 0x70,
	0x57, 0x50,
	0x58, 0x07,
	0x5c, 0x28,
	0xb0, 0xe0,
	0xb1, 0xc0,
	0xb2, 0xb0,
	0xb3, 0x4f,
	0xb4, 0x63,
	0xb4, 0xe3,
	0xb1, 0xf0,
	0xb2, 0xa0,
	0x55, 0x00,
	0x56, 0x40,
	0x96, 0x50,
	0x9a, 0x30,
	0x6a, 0x81,
	0x23, 0x33,
	0xa0, 0xd0,
	0xa1, 0x31,
	0xa6, 0x04,
	0xa2, 0x0f,
	0xa3, 0x2b,
	0xa4, 0x0f,
	0xa5, 0x2b,
	0xa7, 0x9a,
	0xa8, 0x1c,
	0xa9, 0x11,
	0xaa, 0x16,
	0xab, 0x16,
	0xac, 0x3c,
	0xad, 0xf0,
	0xae, 0x57,
	0xc6, 0xaa,
	0xd2, 0x78,
	0xd0, 0xb4,
	0xd1, 0x00,
	0xc8, 0x10,
	0xc9, 0x12,
	0xd3, 0x09,
	0xd4, 0x2a,
	0xee, 0x4c,
	0x7e, 0xfa,
	0x74, 0xa7,
	0x78, 0x4e,
	0x60, 0xe7,
	0x61, 0xc8,
	0x6d, 0x70,
	0x1e, 0x39,
	0x98, 0x1a};

static void SensorConfig_UartSend(u8 dat)
{
	while (USART_GetFlagStatus(OPTICALFLOW_UART, USART_FLAG_TXE) == RESET)
		;
	USART_SendData(OPTICALFLOW_UART, dat);
}

/**************************************************/
uint8_t LC306_Config_Init(void)
{
	u16 i;
	u16 len;
	u8 recv[3];
	int recv_cnt;
	vDelay_ms(100);
	len = sizeof(Sensor_cfg);
	SensorConfig_UartSend(0xAA); // 0xAA指令
	SensorConfig_UartSend(0xAB); // 0xAB指令
	SensorConfig_UartSend(tab_focus[0]);
	SensorConfig_UartSend(tab_focus[1]);
	SensorConfig_UartSend(tab_focus[2]);
	SensorConfig_UartSend(tab_focus[3]);
	SensorConfig_UartSend(tab_focus[0] ^ tab_focus[1] ^ tab_focus[2] ^ tab_focus[3]);
	recv_cnt = 0;
	uint16_t LC306_Ready_Cnt = 65535;
	while (recv_cnt < 3) // 如接收不到模块返回的三个数，可延时10ms从0xAA指令开始重新配置
	{
		while (USART_GetFlagStatus(OPTICALFLOW_UART, USART_FLAG_RXNE) == RESET)
		{
			LC306_Ready_Cnt--;
			if (LC306_Ready_Cnt == 0)
				return 0;
		};
		recv[recv_cnt++] = USART_ReceiveData(OPTICALFLOW_UART);
	}
	if (((recv[0] ^ recv[1]) == recv[2]) & (recv[1] == 0x00))
		printf("AB Command configuration successconfig succefful\n");

	for (i = 0; i < len; i += 2) // 0xBB? 噶?
	{
		SensorConfig_UartSend(0xBB);
		SensorConfig_UartSend(SENSOR_IIC_ADDR);
		SensorConfig_UartSend(Sensor_cfg[i]);
		SensorConfig_UartSend(Sensor_cfg[i + 1]);
		SensorConfig_UartSend(SENSOR_IIC_ADDR ^ Sensor_cfg[i] ^ Sensor_cfg[i + 1]);
		recv_cnt = 0;
		while (recv_cnt < 3) // 如接收不到模块返回的三个数，可延时1ms重新发送0xBB指令
		{
			while (USART_GetFlagStatus(OPTICALFLOW_UART, USART_FLAG_RXNE) == RESET)
			{
			};
			recv[recv_cnt++] = USART_ReceiveData(OPTICALFLOW_UART);
		}
		if (((recv[0] ^ recv[1]) == recv[2]) & (recv[1] == 0x00))
			printf("BB Command configuration successconfig succefful\n");
	}
	SensorConfig_UartSend(0xDD); // 0xDD
	printf("LC306 Configuration success\n");
	return 1;
}

bool xLC306_Config_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	//	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	USART_InitStructure.USART_BaudRate = 19200;										//
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;						// 8bits
	USART_InitStructure.USART_StopBits = USART_StopBits_1;							// stop bit is 1
	USART_InitStructure.USART_Parity = USART_Parity_No;								// no parity
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; // no Hardware Flow Control
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;					// enable tx and rx
	USART_Init(USART3, &USART_InitStructure);										//
	USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);									// rx interrupt is enable
	USART_Cmd(USART3, ENABLE);
	RingBuff_Init(&OpticalFlow_Ringbuf);
	svUSARTx_NVIC_Config();
	return LC306_Config_Init();
}

/**
 * @brief
 *
 * @return uint8_t 1 解码成功;0 解码失败
 */
uint8_t Optflow_Prase(void) // 50hz
{
	for (uint16_t i = 0; i <= 14; i++)
	{
		if (OpticalFlow_Ringbuf.Ring_Buff[i] == 0xfe		  // 帧头
			&& OpticalFlow_Ringbuf.Ring_Buff[i + 1] == 0x0a	  // 帧长
			&& OpticalFlow_Ringbuf.Ring_Buff[i + 13] == 0x55) // 帧尾
		{
			opt_origin_data.pixel_flow_x_integral = (int16_t)(OpticalFlow_Ringbuf.Ring_Buff[i + 3] << 8) | OpticalFlow_Ringbuf.Ring_Buff[i + 2];
			opt_origin_data.pixel_flow_y_integral = (int16_t)(OpticalFlow_Ringbuf.Ring_Buff[i + 5] << 8) | OpticalFlow_Ringbuf.Ring_Buff[i + 4];
			opt_origin_data.integration_timespan = (int16_t)(OpticalFlow_Ringbuf.Ring_Buff[i + 7] << 8) | OpticalFlow_Ringbuf.Ring_Buff[i + 6];
			opt_origin_data.qual = OpticalFlow_Ringbuf.Ring_Buff[i + 12];
			opt_data.x = (opt_origin_data.pixel_flow_x_integral * opticalflow_high) / 10000.0f; // 单位:乘以高度单位mm后为实际位移mm
			opt_data.y = (opt_origin_data.pixel_flow_y_integral * opticalflow_high) / 10000.0f; // 单位:乘以高度单位mm后为实际位移mm
			opt_data.dt = (int16_t)(opt_origin_data.integration_timespan * 0.001f);				// 单位ms
			opt_data.qual = opt_origin_data.qual;

			Pixel_OF.fX_Data = opt_data.x;
			Pixel_OF.fY_Data = opt_data.y;
			return 1;
		}
	}
	return 0;
}
/********************************************************/
/**
 * @brief  RingBuff_Init
 * @param  void
 * @return void
 * @author 杰杰
 * @date   2018
 * @version v1.0
 * @note   初始化环形缓冲区
 */
void RingBuff_Init(RingBuff_t *ringBuff)
{
	// 初始化相关信息
	ringBuff->Head = 0;
	ringBuff->Tail = 0;
	ringBuff->Lenght = 0;
}

/**
 * @brief  Write_RingBuff
 * @param  u8 data
 * @return FLASE:环形缓冲区已满，写入失败;TRUE:写入成功
 * @author 杰杰
 * @date   2018
 * @version v1.0
 * @note   往环形缓冲区写入u8类型的数据
 */
uint8_t Write_RingBuff(uint8_t data, RingBuff_t *ringBuff)
{
	if (ringBuff->Lenght >= RINGBUFF_LEN) // 判断缓冲区是否已满
	{
		return 0;
	}
	ringBuff->Ring_Buff[ringBuff->Tail] = data;
	// ringBuff.Tail++;
	ringBuff->Tail = (ringBuff->Tail + 1) % RINGBUFF_LEN; // 防止越界非法访问
	ringBuff->Lenght++;
	return 1;
}

/**
 * @brief  Read_RingBuff
 * @param  u8 *rData，用于保存读取的数据
 * @return FLASE:环形缓冲区没有数据，读取失败;TRUE:读取成功
 * @author 杰杰
 * @date   2018
 * @version v1.0
 * @note   从环形缓冲区读取一个u8类型的数据
 */
uint8_t Read_RingBuff(uint8_t *rData, RingBuff_t *ringBuff)
{
	if (ringBuff->Lenght == 0) // 判断非空
	{
		return 0;
	}
	*rData = ringBuff->Ring_Buff[ringBuff->Head]; // 先进先出FIFO，从缓冲区头出
	// ringBuff.Head++;
	ringBuff->Head = (ringBuff->Head + 1) % RINGBUFF_LEN; // 防止越界非法访问
	ringBuff->Lenght--;
	return 1;
}

void RingBuf_Write(unsigned char data, RingBuff_t *ringBuff, uint16_t Length)
{
	ringBuff->Ring_Buff[ringBuff->Tail] = data; // 从尾部追加
	if (++ringBuff->Tail >= Length)				// 尾节点偏移
		ringBuff->Tail = 0;						// 大于数组最大长度 归零 形成环形队列
	if (ringBuff->Tail == ringBuff->Head)		// 如果尾部节点追到头部节点，则修改头节点偏移位置丢弃早期数据
	{
		if ((++ringBuff->Head) >= Length)
			ringBuff->Head = 0;
	}
}

uint8_t RingBuf_Read(unsigned char *pData, RingBuff_t *ringBuff)
{
	if (ringBuff->Head == ringBuff->Tail)
		return 1; // 如果头尾接触表示缓冲区为空
	else
	{
		*pData = ringBuff->Ring_Buff[ringBuff->Head]; // 如果缓冲区非空则取头节点值并偏移头节点
		if ((++ringBuff->Head) >= RINGBUFF_LEN)
			ringBuff->Head = 0;
		return 0; // 返回0，表示读取数据成功
	}
}

static void svUSARTx_NVIC_Config(void)
{
	NVIC_InitTypeDef NVIC_InitStructure;
	// DMA1通道4 NVIC 配置
	NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;		  /* 配置DMA中断源 */
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 8; // 抢占优先级
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;		  // 子优先级
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			  // IRQ通道使能
	NVIC_Init(&NVIC_InitStructure);							  // 根据指定的参数初始化NVIC寄存器
}

void USART3_IRQHandler(void)
{
	if (USART_GetFlagStatus(USART3, USART_FLAG_RXNE) == SET)
	{
		USART_ClearITPendingBit(USART3, USART_IT_RXNE);
		RingBuf_Write(USART_ReceiveData(USART3), &OpticalFlow_Ringbuf, 28); // 往环形队列里面写数据
	}
}
