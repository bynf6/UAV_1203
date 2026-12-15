/*
*************************************************************************
	@file    I2C.c
	@version V1.0
	@date    2022.01.22
*************************************************************************
*/
#include "wI2C.h"
#include "wSystem.h"

static __IO uint32_t uiI2CTimeout;//判定应答用
/*
*************************************************************************
  I2C引脚初始化，使用I2C1口，对应PB6与PB7  
*************************************************************************
*/

void vI2C_Bus_Init(void)
{				
	GPIO_InitTypeDef GPIO_Init_S;
	I2C_InitTypeDef  I2C_Init_S;
	//使能端口时钟
	RCC_APB2PeriphClockCmd(DEV_GPIO_CLK, ENABLE);
	RCC_APB1PeriphClockCmd(DEV_I2C_CLK, ENABLE);
	//GPIO端口配置
	GPIO_Init_S.GPIO_Pin 					= DEV_I2C_SCL_GPIOPin|DEV_I2C_SDA_GPIOPin;
	GPIO_Init_S.GPIO_Mode 					= DEV_GPIO_Mode;//复用推挽输出	
	GPIO_Init_S.GPIO_Speed 					= DEV_GPIO_Speed; //50M
	//初始化GPIO
	GPIO_Init(DEV_I2C_SCL_GPIOx, &GPIO_Init_S);
	GPIO_SetBits(GPIOB,GPIO_Pin_6|GPIO_Pin_7); 	//PB6,PB7 输出高
	//I2C配置
    I2C_Init_S.I2C_Mode 					= I2C_Mode_I2C;
    I2C_Init_S.I2C_DutyCycle 				= I2C_DutyCycle_2;
    I2C_Init_S.I2C_OwnAddress1				= DEV_I2C_OwnAddress1; //  STM32 的自身地址，不与从器件相同即可
    I2C_Init_S.I2C_Ack 						= I2C_Ack_Enable;
    I2C_Init_S.I2C_AcknowledgedAddress 		= I2C_AcknowledgedAddress_7bit;//寻址模式，与连接的设备匹配
    I2C_Init_S.I2C_ClockSpeed 				= DEV_I2C_Clock_Speed;  
    I2C_Init(DEV_I2Cx, &I2C_Init_S);
    I2C_Cmd(DEV_I2Cx, ENABLE);

}

/**************************************************************************
	@brief  I2C写数据，写一个字节到I2C设备，写的过程参考stm32参考手册主发送器时序图245
	@param   
	@arg uBuf:缓冲区指针
 	@arg uS_Addr:从设备地址
	@arg uI_Addr：从设备内部地址,不能为0xff
	@retval  无返回
**************************************************************************/
                      //发送的内容     从设备地址      寄存器地址                
uint8_t uI2C_ByteWrite(uint8_t uBuf, uint8_t uS_Addr, uint8_t uI_Addr)
{

	//if(xSemaphoreTake(IIC_Mutex,100)== pdPASS)
	uiI2CTimeout = DEV_I2C_LONG_TIMEOUT;
	
	/* 测试IIC是否被占用*/
	while(I2C_GetFlagStatus(DEV_I2Cx, I2C_FLAG_BUSY))   
	{
		if((uiI2CTimeout--) == 0) {printf("Write slave register 0x%x IIC Busy\r\n",uS_Addr);	taskEXIT_CRITICAL(); return 0;}
	} 
	
	/* 发送起始信号*/
	I2C_GenerateSTART(DEV_I2Cx, ENABLE);
	
	/* 测试EV5并清除 */
	while(!I2C_CheckEvent(DEV_I2Cx, I2C_EVENT_MASTER_MODE_SELECT))
	{
		if((uiI2CTimeout--) == 0) {printf("Write slave register 0x%x V5 failed\r\n",uS_Addr);	taskEXIT_CRITICAL(); return 0;}
	} 
	
	/* 发设备地址 */
	I2C_Send7bitAddress(DEV_I2Cx, (uS_Addr<<1), I2C_Direction_Transmitter);
	
	uiI2CTimeout = DEV_I2C_TIMEOUT;
	//从机接收地址后会产生应答信号，检测到信号产生EV6
	while(!I2C_CheckEvent(DEV_I2Cx, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)) 
	{
 		if((uiI2CTimeout--) == 0) {printf("Write slave register 0x%x V6 failed\r\n",uS_Addr);	taskEXIT_CRITICAL(); return 0;}
	}  
	/* 发送从设备寄存器准备写，不能为0xff */
	if (uI_Addr!=0XFF)
	{
		I2C_SendData(DEV_I2Cx, uI_Addr);
		uiI2CTimeout = DEV_I2C_TIMEOUT;
 		/* 数据发送成功，产生EV8*/
		while(!I2C_CheckEvent(DEV_I2Cx, I2C_EVENT_MASTER_BYTE_TRANSMITTED))
		{
			if((uiI2CTimeout--) == 0) {printf("Write slave register 0x%x V8 failed\r\n",uS_Addr);	taskEXIT_CRITICAL(); return 0;}
		} 
	}
	
	/* 发送要写的数据 */
	I2C_SendData(DEV_I2Cx, uBuf); 
	uiI2CTimeout = DEV_I2C_TIMEOUT;
	/* 数据发送成功，产生EV8 */
	while(!I2C_CheckEvent(DEV_I2Cx, I2C_EVENT_MASTER_BYTE_TRANSMITTED))	
	{
		if((uiI2CTimeout--) == 0) {printf("Write slave register 0x%x V8\r\n",uS_Addr);	taskEXIT_CRITICAL(); return 0;}
	} 
	/* 发送停止条件 */
	I2C_GenerateSTOP(DEV_I2Cx, ENABLE);

	return 1; //正常返回1
}

/**************************************************************************

	@brief   从I2C设备里面读取一块数据时序为 :发地址写，发指令，发地址读，读数据
	@param   
	@arg uBuf:存放从slave读取的数据的缓冲区指针
	@arg uS_Addr:接收数据的从设备的地址
	@arg uI_Addr:从设备内部地址
	@arg uNum:要从从设备读取的字节数
	@retval  正常返回1，异常返回0
*************************************************************************/
uint8_t uI2C_BufferRead(uint8_t* uBuf, 
						uint8_t uS_Addr, 
						uint8_t uI_Addr, 
						uint16_t uNum)
{


	uiI2CTimeout = DEV_I2C_LONG_TIMEOUT;	
	while(I2C_GetFlagStatus(DEV_I2Cx, I2C_FLAG_BUSY))    
	{
		if((uiI2CTimeout--) == 0) {printf("Read slave register 0x%x IIC busy\r\n",uS_Addr);	taskEXIT_CRITICAL(); return 0;}
	}
	
	I2C_GenerateSTART(DEV_I2Cx, ENABLE);
	uiI2CTimeout = DEV_I2C_TIMEOUT; 
	/* Test on EV5 and clear it */
	while(!I2C_CheckEvent(DEV_I2Cx, I2C_EVENT_MASTER_MODE_SELECT))
	{
		if((uiI2CTimeout--) == 0) {printf("Read slave register 0x%x  V5 1 failed\r\n",uS_Addr);	taskEXIT_CRITICAL(); return 0;}
	}
	/* Send device address for write，方向为写 */
	I2C_Send7bitAddress(DEV_I2Cx, (uS_Addr<<1), I2C_Direction_Transmitter);
	uiI2CTimeout = DEV_I2C_TIMEOUT;
	/* Test on EV6 and clear it */
	while(!I2C_CheckEvent(DEV_I2Cx, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)) 
	{
		if((uiI2CTimeout--) == 0){printf("Read slave register 0x%x  V6 1 failed\r\n",uS_Addr);	taskEXIT_CRITICAL(); return 0;}
	}
	/* Clear EV6 by setting again the PE bit */
	I2C_Cmd(DEV_I2Cx, ENABLE);
	/* 发从地址来写*/
 	I2C_SendData(DEV_I2Cx, uI_Addr);  
	uiI2CTimeout = DEV_I2C_TIMEOUT;
	/* 测试EV8并清除*/
	while(!I2C_CheckEvent(DEV_I2Cx, I2C_EVENT_MASTER_BYTE_TRANSMITTED))
	{
		if((uiI2CTimeout--) == 0) {printf("Read slave register 0x%x V8 failed\r\n",uS_Addr);	taskEXIT_CRITICAL(); return 0;}
	}	
	/*发开始条件 */  
	I2C_GenerateSTART(DEV_I2Cx, ENABLE);
	uiI2CTimeout = DEV_I2C_TIMEOUT;
	/* 测试EV5并清除*/
	while(!I2C_CheckEvent(DEV_I2Cx, I2C_EVENT_MASTER_MODE_SELECT))
	{
 		if((uiI2CTimeout--) == 0) {printf("Read slave register 0x%xV5 2 failed\r\n",uS_Addr);	taskEXIT_CRITICAL(); return 0;}
	}
	/* 发地址来读 */
	I2C_Send7bitAddress(DEV_I2Cx, (uS_Addr<<1), I2C_Direction_Receiver);
	uiI2CTimeout = DEV_I2C_TIMEOUT;
	/* 测试EV6并清除*/
	while(!I2C_CheckEvent(DEV_I2Cx, I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED))
	{
		if((uiI2CTimeout--) == 0) {printf("Read slave register 0x%x V6 2 failed\r\n",uS_Addr);	taskEXIT_CRITICAL(); return 0;}
	}
	while(uNum)  
	{
		if(uNum == 1)
		{
    		/* Disable Acknowledgement */
    		I2C_AcknowledgeConfig(DEV_I2Cx, DISABLE);  
    		/* 发停止条件*/
    		I2C_GenerateSTOP(DEV_I2Cx, ENABLE);
    	}
    	/* 测试EV7并清除*/
    	if(I2C_CheckEvent(DEV_I2Cx, I2C_EVENT_MASTER_BYTE_RECEIVED))  
    	{      
    		*uBuf = I2C_ReceiveData(DEV_I2Cx);
    		uBuf++; 
    		uNum--;        
    	}   
	}
	I2C_GenerateSTOP(DEV_I2Cx,ENABLE);
	/* 重启应答位 */
	I2C_AcknowledgeConfig(DEV_I2Cx, ENABLE);

	return 1; //正常返回1
}


/**************************************************************************

	@brief   从I2C设备里面读取一块数据时序为 :发地址读，读数据。
	与uI2C_ByteWrite配合使用（例如MS5611）
	@param   
	@arg uBuf:存放从slave读取的数据的缓冲区指针
	@arg uS_Addr:接收数据的从设备的地址
	@arg uNum:要从从设备读取的字节数
	@retval  正常返回1，异常返回0
**************************************************************************/
uint8_t uI2C_DataRead(uint8_t* uBuf, uint8_t uS_Addr, uint16_t uNum)
{  
	uiI2CTimeout = DEV_I2C_LONG_TIMEOUT;	
	while(I2C_GetFlagStatus(DEV_I2Cx, I2C_FLAG_BUSY))    
	{
		if((uiI2CTimeout--) == 0) return 0;
	}
	I2C_GenerateSTART(DEV_I2Cx, ENABLE);
	uiI2CTimeout = DEV_I2C_TIMEOUT; 
	/* Test on EV5 and clear it */
	while(!I2C_CheckEvent(DEV_I2Cx, I2C_EVENT_MASTER_MODE_SELECT))
	{
		if((uiI2CTimeout--) == 0) return 0;
	}
	I2C_Send7bitAddress(DEV_I2Cx, (uS_Addr<<1), I2C_Direction_Receiver);
	uiI2CTimeout = DEV_I2C_TIMEOUT;
	/* 测试EV6并清除*/
	while(!I2C_CheckEvent(DEV_I2Cx, I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED))
	{
		if((uiI2CTimeout--) == 0) return 0;
	}
	while(uNum)  
	{
		if(uNum == 1)
		{
    		/* Disable Acknowledgement */
    		I2C_AcknowledgeConfig(DEV_I2Cx, DISABLE);  
    		/* 发停止条件*/
    		I2C_GenerateSTOP(DEV_I2Cx, ENABLE);
    	}
    	/* 测试EV7并清除*/
    	if(I2C_CheckEvent(DEV_I2Cx, I2C_EVENT_MASTER_BYTE_RECEIVED))  
    	{      
    		*uBuf = I2C_ReceiveData(DEV_I2Cx);
    		uBuf++; 
    		uNum--;        
    	}   
	}
	/* 重启应答位 */
	I2C_AcknowledgeConfig(DEV_I2Cx, ENABLE);
	return 1; //正常返回1
}


