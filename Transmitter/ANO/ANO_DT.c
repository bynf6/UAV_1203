/*
*************************************************************************
    @file    ANO_DT.c

    本文件目前同时保留两部分功能：

    1. 原工程 ANO 协议兼容代码
       包括上位机帧解析、校验、状态/PID等旧数据帧发送函数。
       这些函数仍使用 ANO_ 前缀，因为它们本身确实属于 ANO 协议。

    2. 当前遥控链路的 MAVLink 发送代码
       两个摇杆 + 六个按键通过 MAVLink RC_CHANNELS_OVERRIDE 发送，
       再由 nRF24L01 以固定32字节 payload 无线传输。

    整理原则：
    - 不修改已经在运行的 ANO 兼容逻辑；
    - 不修改 FreeRTOS 数据交换任务结构；
    - 删除已经注释掉的旧测试代码；
    - 删除已经确认未使用的 ADC_To_MAV() 测试函数；
    - 将已经实际改为 MAVLink 的 ANO_DT_Send_ADC()
      更名为 MAVLink_Send_RC_Override()；
    - 其余真正属于 ANO 协议的函数名暂时保持不变。
*************************************************************************
*/

#include "wSystem.h"
#include "ANO_DT.h"
#define MAVLINK_ALIGNED_FIELDS 0
#include "common/mavlink.h"
/* 旧 ANO 双向通信使用的二值信号量，由 vData_Exchange() 创建。 */
SemaphoreHandle_t hEx_Data_Ready;

/*
 * 旧 ANO 协议的数据拆分宏。
 * 将16位/32位整数或float按内存字节拆分后写入发送缓冲区。
 */
#define BYTE0(dwTemp)       ( *( (char *)(&dwTemp)	  ) )
#define BYTE1(dwTemp)       ( *( (char *)(&dwTemp) + 1) )
#define BYTE2(dwTemp)       ( *( (char *)(&dwTemp) + 2) )
#define BYTE3(dwTemp)       ( *( (char *)(&dwTemp) + 3) )

dt_flag_t f;			
u8 data_to_send[50];	

/**
 * @brief  原 ANO 协议的数据发送调度接口
 *
 * 当前函数体没有实际发送内容，但属于旧接口的一部分，暂时保留。
 */
void ANO_DT_Data_Exchange(void)
{

}

/**
 * @brief  通过调试串口逐字节发送 ANO 数据
 * @param  dataToSend 待发送缓冲区
 * @param  length     数据长度
 *
 * @note 这是旧 ANO 协议的串口发送接口，不是当前 MAVLink 无线发送接口。
 */
void ANO_DT_Send_Data(u8 *dataToSend , u8 length)
{
	int i;

	for (i = 0; i < length; i++)
	{
		USART_SendData(DEBUG_USARTx, (uint8_t)*dataToSend);
		
		while (USART_GetFlagStatus(DEBUG_USARTx, USART_FLAG_TXE) == RESET);		
		dataToSend++;
	}

}

/**
 * @brief  构造并发送旧 ANO 协议的校验应答帧
 */
static void ANO_DT_Send_Check(u8 head, u8 check_sum)
{
	data_to_send[0]=0xAA;
	data_to_send[1]=0xAA;
	data_to_send[2]=0xEF;
	data_to_send[3]=2;
	data_to_send[4]=head;
	data_to_send[5]=check_sum;
	
	u8 sum = 0;
	for(u8 i=0;i<6;i++)
		sum += data_to_send[i];
	data_to_send[6]=sum;

	ANO_DT_Send_Data(data_to_send, 7);
}

static u8 RxBuffer[50];
static u8 _data_cnt = 0;

/**
 * @brief  原 ANO 无线数据预解析状态机
 *
 * 按字节接收 0xAA 0xAA 开头的数据帧，完整接收后释放二值信号量。
 * 这是旧 ANO 双向通信兼容逻辑，因此保留 ANO 命名。
 */
void ANO_nRF_Data_Receive_Prepare(u8 data)
{
	static u8 state = 0;
	static u8 _data_len = 0;
	if (state == 0 && data == 0xAA)
	{
		state = 1;
		RxBuffer[0] = data;
	}
	else if (state == 1 && data == 0xAA)
	{
		state = 2;
		RxBuffer[1] = data;
	}
	else if (state == 2 && data < 0XF1)
	{
		state = 3;
		RxBuffer[2] = data;
	}
	else if (state == 3 && data < 50)
	{
		state = 4;
		RxBuffer[3] = data;
		_data_len = data;
		_data_cnt = 0;
	}
	else if (state == 4 && _data_len > 0)
	{
		_data_len--;
		RxBuffer[4 + _data_cnt++] = data;
		if (_data_len == 0)
		{
			state = 5;
		}
	}
	else if (state == 5)
	{
		RxBuffer[4 + _data_cnt] = data;

		xSemaphoreGiveFromISR(hEx_Data_Ready, NULL);
		state = 0;
	}
	else
	{
		state = 0;
	}

}

/**
 * @brief  原 ANO 串口数据预解析状态机
 *
 * 按字节识别 0xAA 0xAF 帧头并接收完整数据帧。
 */
void ANO_DT_Data_Receive_Prepare(u8 data)
{
	static u8 state = 0;
	static u8 _data_len = 0;
	if (state == 0 && data == 0xAA)
	{
		state = 1;
		RxBuffer[0] = data;
	}
	else if (state == 1 && data == 0xAF)
	{
		state = 2;
		RxBuffer[1] = data;
	}
	else if (state == 2 && data < 0XF1)
	{
		state = 3;
		RxBuffer[2] = data;
	}
	else if (state == 3 && data < 50)
	{
		state = 4;
		RxBuffer[3] = data;
		_data_len = data;
		_data_cnt = 0;
	}
	else if (state == 4 && _data_len > 0)
	{
		_data_len--;
		RxBuffer[4 + _data_cnt++] = data;
		if (_data_len == 0)
		{
			state = 5;
		}
	}
	else if (state == 5)
	{
		RxBuffer[4 + _data_cnt] = data;

		xSemaphoreGiveFromISR(hEx_Data_Ready, NULL);
		state = 0;
	}
	else
	{
		state = 0;
	}

}

/**
 * @brief  原 ANO 协议数据帧校验与解析
 * @param  data_buf 完整 ANO 数据帧
 * @param  num      数据帧长度
 *
 * @note 当前保留用于旧协议兼容，不参与 MAVLink RC_CHANNELS_OVERRIDE 的解析。
 */
void ANO_DT_Data_Receive_Anl(u8* data_buf, u8 num)
{
	u8 sum = 0;
	for (u8 i = 0; i < (num - 1); i++)
		sum += *(data_buf + i);
	if (!(sum == *(data_buf + num - 1)))		return;		
	if (!(*(data_buf) == 0xAA && *(data_buf + 1) == 0xAF))		return;		

	if (*(data_buf + 2) == 0X10)								
	{

		ANO_DT_Send_Check(*(data_buf + 2), sum);
		ANO_DT_Send_Check(*(data_buf + 2), sum);
	}

	if (*(data_buf + 2) == 0X11)								
	{

		ANO_DT_Send_Check(*(data_buf + 2), sum);
		ANO_DT_Send_Check(*(data_buf + 2), sum);
	}

}

extern __IO uint16_t ADC_ConvertedValue[NOFCHANEL];

/**
 * @brief  500Hz 数据交换任务
 *
 * 保留原 FreeRTOS 任务结构：
 * 1. 处理旧上位机双向通信信号量；
 * 2. 读取 ADC 和按键状态；
 * 3. 调用 MAVLink_Send_RC_Override() 发送当前遥控数据；
 * 4. 以 500Hz 周期运行。
 */
void vData_Exchange(void)
{
	u32 uLastWakeTime = uGetSysTickCnt();

	hEx_Data_Ready = xSemaphoreCreateBinary();
	while (1)
	{

		if (xSemaphoreTake(hEx_Data_Ready, 0) == pdTRUE )
		{	
            
            ANO_DT_Send_Check(RxBuffer[2], RxBuffer[_data_cnt + 5]);
            ANO_DT_Send_Check(RxBuffer[2], RxBuffer[_data_cnt + 5]);
            
            if((_data_cnt + 5)<=32)
            {
                
                uNRF_Tx_Dat(RxBuffer);
                memset(RxBuffer,0,sizeof(RxBuffer));
            }

		}

        MAVLink_Send_RC_Override(ADC_ConvertedValue[0],ADC_ConvertedValue[1],ADC_ConvertedValue[2],ADC_ConvertedValue[3]);

		vTaskDelayUntil(&uLastWakeTime, F2T(RATE_500_HZ));
	}

}

void ANO_DT_Send_Version(u8 hardware_type, u16 hardware_ver,u16 software_ver,u16 protocol_ver,u16 bootloader_ver)
{
	u8 _cnt=0;
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=0x00;
	data_to_send[_cnt++]=0;
	
	data_to_send[_cnt++]=hardware_type;
	data_to_send[_cnt++]=BYTE1(hardware_ver);
	data_to_send[_cnt++]=BYTE0(hardware_ver);
	data_to_send[_cnt++]=BYTE1(software_ver);
	data_to_send[_cnt++]=BYTE0(software_ver);
	data_to_send[_cnt++]=BYTE1(protocol_ver);
	data_to_send[_cnt++]=BYTE0(protocol_ver);
	data_to_send[_cnt++]=BYTE1(bootloader_ver);
	data_to_send[_cnt++]=BYTE0(bootloader_ver);
	
	data_to_send[3] = _cnt-4;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	data_to_send[_cnt++]=sum;
	
	ANO_DT_Send_Data(data_to_send, _cnt);
}

void ANO_DT_Send_Status(float angle_rol, float angle_pit, float angle_yaw, s32 alt, u8 fly_model, u8 armed)
{
	u8 _cnt=0;
	vs16 _temp;
	vs32 _temp2 = alt;
	
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=0x01;
	data_to_send[_cnt++]=0;
	
	_temp = (int)(angle_rol*100);
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = (int)(angle_pit*100);
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = (int)(angle_yaw*100);
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	
	data_to_send[_cnt++]=BYTE3(_temp2);
	data_to_send[_cnt++]=BYTE2(_temp2);
	data_to_send[_cnt++]=BYTE1(_temp2);
	data_to_send[_cnt++]=BYTE0(_temp2);
	
	data_to_send[_cnt++] = fly_model;
	
	data_to_send[_cnt++] = armed;
	
	data_to_send[3] = _cnt-4;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	data_to_send[_cnt++]=sum;
	
	ANO_DT_Send_Data(data_to_send, _cnt);
}

void ANO_DT_Send_Senser(s16 a_x,s16 a_y,s16 a_z,s16 g_x,s16 g_y,s16 g_z,s16 m_x,s16 m_y,s16 m_z,s32 bar)
{
	u8 _cnt=0;
	vs16 _temp;
	
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=0x02;
	data_to_send[_cnt++]=0;
	
	_temp = a_x;
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = a_y;
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = a_z;	
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	
	_temp = g_x;	
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = g_y;	
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = g_z;	
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	
	_temp = m_x;	
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = m_y;	
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = m_z;	
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	
	data_to_send[3] = _cnt-4;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	data_to_send[_cnt++] = sum;
	
	ANO_DT_Send_Data(data_to_send, _cnt);
}

void ANO_DT_Send_RCData(u16 thr,u16 yaw,u16 rol,u16 pit,u16 aux1,u16 aux2,u16 aux3,u16 aux4,u16 aux5,u16 aux6)
{
	u8 _cnt=0;
	u16 r,p,y;
	r = rol * 100;
	p = pit * 100;
	y = yaw * 100;
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=0x03;
	data_to_send[_cnt++]=0;
	data_to_send[_cnt++]=BYTE1(thr );
	data_to_send[_cnt++]=BYTE0(thr );
	data_to_send[_cnt++]=BYTE1(y);
	data_to_send[_cnt++]=BYTE0(y);
	data_to_send[_cnt++]=BYTE1(r);
	data_to_send[_cnt++]=BYTE0(r);
	data_to_send[_cnt++]=BYTE1(p);
	data_to_send[_cnt++]=BYTE0(p);
	data_to_send[_cnt++]=BYTE1(aux1);
	data_to_send[_cnt++]=BYTE0(aux1);
	data_to_send[_cnt++]=BYTE1(aux2);
	data_to_send[_cnt++]=BYTE0(aux2);
	data_to_send[_cnt++]=BYTE1(aux3);
	data_to_send[_cnt++]=BYTE0(aux3);
	data_to_send[_cnt++]=BYTE1(aux4);
	data_to_send[_cnt++]=BYTE0(aux4);
	data_to_send[_cnt++]=BYTE1(aux5);
	data_to_send[_cnt++]=BYTE0(aux5);
	data_to_send[_cnt++]=BYTE1(aux6);
	data_to_send[_cnt++]=BYTE0(aux6);

	data_to_send[3] = _cnt-4;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	
	data_to_send[_cnt++]=sum;
	
	ANO_DT_Send_Data(data_to_send, _cnt);
}
void ANO_DT_Send_Power(u16 votage, u16 current)
{
	u8 _cnt=0;
	u16 temp;
	
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=0x05;
	data_to_send[_cnt++]=0;
	
	temp = votage;
	data_to_send[_cnt++]=BYTE1(temp);
	data_to_send[_cnt++]=BYTE0(temp);
	temp = current;
	data_to_send[_cnt++]=BYTE1(temp);
	data_to_send[_cnt++]=BYTE0(temp);
	
	data_to_send[3] = _cnt-4;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	
	data_to_send[_cnt++]=sum;
	
	ANO_DT_Send_Data(data_to_send, _cnt);
}
void ANO_DT_Send_MotoPWM(u16 m_1,u16 m_2,u16 m_3,u16 m_4,u16 m_5,u16 m_6,u16 m_7,u16 m_8)
{
	u8 _cnt=0;
	
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=0x06;
	data_to_send[_cnt++]=0;
	
	data_to_send[_cnt++]=BYTE1(m_1);
	data_to_send[_cnt++]=BYTE0(m_1);
	data_to_send[_cnt++]=BYTE1(m_2);
	data_to_send[_cnt++]=BYTE0(m_2);
	data_to_send[_cnt++]=BYTE1(m_3);
	data_to_send[_cnt++]=BYTE0(m_3);
	data_to_send[_cnt++]=BYTE1(m_4);
	data_to_send[_cnt++]=BYTE0(m_4);
	data_to_send[_cnt++]=BYTE1(m_5);
	data_to_send[_cnt++]=BYTE0(m_5);
	data_to_send[_cnt++]=BYTE1(m_6);
	data_to_send[_cnt++]=BYTE0(m_6);
	data_to_send[_cnt++]=BYTE1(m_7);
	data_to_send[_cnt++]=BYTE0(m_7);
	data_to_send[_cnt++]=BYTE1(m_8);
	data_to_send[_cnt++]=BYTE0(m_8);
	
	data_to_send[3] = _cnt-4;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	
	data_to_send[_cnt++]=sum;
	
	ANO_DT_Send_Data(data_to_send, _cnt);
}
void ANO_DT_Send_PID(u8 group,float p1_p,float p1_i,float p1_d,float p2_p,float p2_i,float p2_d,float p3_p,float p3_i,float p3_d)
{
	u8 _cnt=0;
	vs16 _temp;
	
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=0x10+group-1;
	data_to_send[_cnt++]=0;

	_temp = p1_p ;
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = p1_i  ;
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = p1_d  ;
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = p2_p ;
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = p2_i  ;
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = p2_d ;
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = p3_p  ;
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = p3_i ;
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = p3_d ;
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	
	data_to_send[3] = _cnt-4;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	
	data_to_send[_cnt++]=sum;

	ANO_DT_Send_Data(data_to_send, _cnt);
}

void ANO_DT_Send_OF(float m1, float  m2, float  m3, float m4, float m5, float m6, float m7, float m8)
{
	u8 _cnt = 0;
	float _temp;

	data_to_send[_cnt++] = 0xAA;
	data_to_send[_cnt++] = 0xAA;
	data_to_send[_cnt++] = 0xF1;
	data_to_send[_cnt++] = 0;

	_temp = m1;
	data_to_send[_cnt++] = BYTE3(_temp);
	data_to_send[_cnt++] = BYTE2(_temp);
	data_to_send[_cnt++] = BYTE1(_temp);
	data_to_send[_cnt++] = BYTE0(_temp);
	_temp = m2;
	data_to_send[_cnt++] = BYTE3(_temp);
	data_to_send[_cnt++] = BYTE2(_temp);
	data_to_send[_cnt++] = BYTE1(_temp);
	data_to_send[_cnt++] = BYTE0(_temp);
	_temp = m3;
	data_to_send[_cnt++] = BYTE3(_temp);
	data_to_send[_cnt++] = BYTE2(_temp);
	data_to_send[_cnt++] = BYTE1(_temp);
	data_to_send[_cnt++] = BYTE0(_temp);
	_temp = m4;
	data_to_send[_cnt++] = BYTE3(_temp);
	data_to_send[_cnt++] = BYTE2(_temp);
	data_to_send[_cnt++] = BYTE1(_temp);
	data_to_send[_cnt++] = BYTE0(_temp);
	_temp = m5;
	data_to_send[_cnt++] = BYTE3(_temp);
	data_to_send[_cnt++] = BYTE2(_temp);
	data_to_send[_cnt++] = BYTE1(_temp);
	data_to_send[_cnt++] = BYTE0(_temp);
	_temp = m6;
	data_to_send[_cnt++] = BYTE3(_temp);
	data_to_send[_cnt++] = BYTE2(_temp);
	data_to_send[_cnt++] = BYTE1(_temp);
	data_to_send[_cnt++] = BYTE0(_temp);
	_temp = m7;
	data_to_send[_cnt++] = BYTE3(_temp);
	data_to_send[_cnt++] = BYTE2(_temp);
	data_to_send[_cnt++] = BYTE1(_temp);
	data_to_send[_cnt++] = BYTE0(_temp);
	_temp = m8;
	data_to_send[_cnt++] = BYTE3(_temp);
	data_to_send[_cnt++] = BYTE2(_temp);
	data_to_send[_cnt++] = BYTE1(_temp);
	data_to_send[_cnt++] = BYTE0(_temp);

	data_to_send[3] = _cnt - 4;

	u8 sum = 0;
	for (u8 i = 0; i < _cnt; i++)
		sum += data_to_send[i];

	data_to_send[_cnt++] = sum;

	ANO_DT_Send_Data(data_to_send, _cnt);

}

void ANO_DT_Send_PV(float m1, float  m2, float  m3, float m4, float m5, float m6, float m7, float m8)
{
	u8 _cnt = 0;
	float _temp;

	data_to_send[_cnt++] = 0xAA;
	data_to_send[_cnt++] = 0xAA;
	data_to_send[_cnt++] = 0xF2;
	data_to_send[_cnt++] = 0;

	_temp = m1;
	data_to_send[_cnt++] = BYTE3(_temp);
	data_to_send[_cnt++] = BYTE2(_temp);
	data_to_send[_cnt++] = BYTE1(_temp);
	data_to_send[_cnt++] = BYTE0(_temp);
	_temp = m2;
	data_to_send[_cnt++] = BYTE3(_temp);
	data_to_send[_cnt++] = BYTE2(_temp);
	data_to_send[_cnt++] = BYTE1(_temp);
	data_to_send[_cnt++] = BYTE0(_temp);
	_temp = m3;
	data_to_send[_cnt++] = BYTE3(_temp);
	data_to_send[_cnt++] = BYTE2(_temp);
	data_to_send[_cnt++] = BYTE1(_temp);
	data_to_send[_cnt++] = BYTE0(_temp);
	_temp = m4;
	data_to_send[_cnt++] = BYTE3(_temp);
	data_to_send[_cnt++] = BYTE2(_temp);
	data_to_send[_cnt++] = BYTE1(_temp);
	data_to_send[_cnt++] = BYTE0(_temp);
	_temp = m5;
	data_to_send[_cnt++] = BYTE3(_temp);
	data_to_send[_cnt++] = BYTE2(_temp);
	data_to_send[_cnt++] = BYTE1(_temp);
	data_to_send[_cnt++] = BYTE0(_temp);
	_temp = m6;
	data_to_send[_cnt++] = BYTE3(_temp);
	data_to_send[_cnt++] = BYTE2(_temp);
	data_to_send[_cnt++] = BYTE1(_temp);
	data_to_send[_cnt++] = BYTE0(_temp);
	_temp = m7;
	data_to_send[_cnt++] = BYTE3(_temp);
	data_to_send[_cnt++] = BYTE2(_temp);
	data_to_send[_cnt++] = BYTE1(_temp);
	data_to_send[_cnt++] = BYTE0(_temp);
	_temp = m8;
	data_to_send[_cnt++] = BYTE3(_temp);
	data_to_send[_cnt++] = BYTE2(_temp);
	data_to_send[_cnt++] = BYTE1(_temp);
	data_to_send[_cnt++] = BYTE0(_temp);

	data_to_send[3] = _cnt - 4;

	u8 sum = 0;
	for (u8 i = 0; i < _cnt; i++)
		sum += data_to_send[i];

	data_to_send[_cnt++] = sum;

	ANO_DT_Send_Data(data_to_send, _cnt);

}

/**
 * @brief  将12位ADC原始值转换为项目使用的RC通道值
 * @param  adc ADC原始值，正常范围0~4095
 * @return 1000~2000
 *
 * 映射关系：
 *   0    -> 1000
 *   2048 -> 约1500
 *   4095 -> 2000
 */
static uint16_t ADC_To_RC(uint16_t adc)
{
    if(adc > 4095)
    {
        adc = 4095;
    }

    return (uint16_t)(1000 + ((uint32_t)adc * 1000) / 4095);
}

/**
 * @brief  将遥控器的两个摇杆和六个按键封装为 MAVLink RC_CHANNELS_OVERRIDE
 *
 * 当前通道定义：
 *   CH1：右摇杆上下(油门)，ADC[1] -> 1000~2000
 *   CH2：左摇杆上下(俯仰)，ADC[3] -> 1000~2000
 *   CH3：左按键，松开1000 / 按下2000
 *   CH4：右按键，松开1000 / 按下2000
 *   CH5：右微调，松开1000 / 按下2000
 *   CH6：后微调，松开1000 / 按下2000
 *   CH7：左微调，松开1000 / 按下2000
 *   CH8：前微调，松开1000 / 按下2000
 *   CH9：左摇杆左右(横滚)，ADC[2](PA2) -> 1000~2000
 *
 * CH10~CH18 当前不用，全部填0（MAVLink v2 零尾裁剪后总长刚好32字节）。
 *
 * nRF24L01 固定发送32字节，因此发送前必须检查 MAVLink 帧长度不能超过32。
 */
void MAVLink_Send_RC_Override(uint16_t Yaw,
                              uint16_t thr,
                              uint16_t Roll,
                              uint16_t Pitch)
{
    static uint16_t print_cnt = 0;
    mavlink_message_t msg;
    uint8_t  mav_buf[50] = {0};
    uint16_t mav_len;
    uint16_t ch1, ch2, ch3, ch4, ch5, ch6, ch7, ch8, ch9;
    uint8_t  keys;

    (void)Yaw;

    /* 1. 摇杆 ADC 映射到 1000~2000：PA1 油门(CH1)、PA3 俯仰(CH2)、PA2 横滚(CH9) */
    ch1 = ADC_To_RC(thr);
    ch2 = ADC_To_RC(Pitch);
    ch9 = ADC_To_RC(Roll);

    /* 2. 六路防抖按键映射：松开 1000，按下 2000 */
    keys = uROCKER_ReadKeys();
    ch3 = (keys & (1 << 0)) ? 2000 : 1000;
    ch4 = (keys & (1 << 1)) ? 2000 : 1000;
    ch5 = (keys & (1 << 2)) ? 2000 : 1000;
    ch6 = (keys & (1 << 3)) ? 2000 : 1000;
    ch7 = (keys & (1 << 4)) ? 2000 : 1000;
    ch8 = (keys & (1 << 5)) ? 2000 : 1000;

    /* 3. 打包 MAVLink v2 RC_CHANNELS_OVERRIDE（零尾裁剪后刚好 32 字节） */
    mavlink_msg_rc_channels_override_pack(
        1, 1, &msg,
        1, 1,
        ch1, ch2, ch3, ch4, ch5, ch6, ch7, ch8,
        ch9, 0, 0, 0, 0, 0, 0, 0, 0, 0);

    mav_len = mavlink_msg_to_send_buffer(mav_buf, &msg);
    if (mav_len > 32)
    {
        printf("ERROR: MAV LEN=%u > 32\r\n", (unsigned int)mav_len);
        return;
    }

    if (++print_cnt >= 50)
    {
        print_cnt = 0;
        printf("RC TX: KEY=%02X CH1=%u CH2=%u CH9=%u CH3=%u CH4=%u CH5=%u CH6=%u CH7=%u CH8=%u LEN=%u\r\n",
               (unsigned int)keys,
               (unsigned int)ch1, (unsigned int)ch2, (unsigned int)ch9,
               (unsigned int)ch3, (unsigned int)ch4, (unsigned int)ch5,
               (unsigned int)ch6, (unsigned int)ch7, (unsigned int)ch8,
               (unsigned int)mav_len);
    }

    uNRF_Tx_Dat(mav_buf);
}
