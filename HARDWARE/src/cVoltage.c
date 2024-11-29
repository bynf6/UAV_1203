/**************************************************************************
	@file    cPower.c
	@version V1.0
	@date    2023.03.22
**************************************************************************/
#include "cPowerADC.h"

static u16 suVoltage_Origin;

/**
 * @brief 配置ADC GPIO引脚
 *
 */
static void svADCx_GPIO_Config(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	// 打开 ADC IO端口时钟
	ADC_GPIO_APBxClock_FUN(ADC_GPIO_CLK, ENABLE);

	// 配置 ADC IO 引脚模式
	// 必须为模拟输入
	GPIO_InitStructure.GPIO_Pin = ADC_PIN;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;

	// 初始化 ADC IO
	GPIO_Init(ADC_PORT, &GPIO_InitStructure);
}

/**
 * @brief 配置ADC模式
 *
 */
static void svADCx_Mode_Config(void)
{
	ADC_InitTypeDef ADC_InitStructure;

	// 打开ADC时钟
	ADC_APBxClock_FUN(ADC_CLK, ENABLE);

	// ADC 模式配置
	ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;					// 只使用一个ADC，属于独立模式
	ADC_InitStructure.ADC_ScanConvMode = DISABLE;						// 禁止扫描模式，多通道才要，单通道不需要
	ADC_InitStructure.ADC_ContinuousConvMode = ENABLE;					// 连续转换模式
	ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None; // 不用外部触发转换，软件开启即可
	ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;				// 转换结果右对齐
	ADC_InitStructure.ADC_NbrOfChannel = 1;								// 转换通道1个

	// 初始化ADC
	ADC_Init(ADCx, &ADC_InitStructure);

	RCC_ADCCLKConfig(RCC_PCLK2_Div8); // 配置ADC时钟为PCLK2的8分频，即9MHz

	ADC_RegularChannelConfig(ADCx, ADC_CHANNEL, 1, ADC_SampleTime_239Cycles5); // 配置 ADC 通道转换顺序和采样时间

	ADC_ITConfig(ADCx, ADC_IT_EOC, ENABLE); // ADC 转换结束产生中断，在中断服务程序中读取转换值

	ADC_Cmd(ADCx, ENABLE); // 开启ADC ，并开始转换

	// 初始化ADC 校准寄存器
	ADC_ResetCalibration(ADCx);
	while (ADC_GetResetCalibrationStatus(ADCx))
		; // 等待校准寄存器初始化完成

	// ADC开始校准
	ADC_StartCalibration(ADCx);
	while (ADC_GetCalibrationStatus(ADCx))
		; // 等待校准完成

	// 由于没有采用外部触发，所以使用软件触发ADC转换
	ADC_SoftwareStartConvCmd(ADCx, ENABLE);
}

/**
 * @brief ADC中断优先级配置
 *
 */
static void svADC_NVIC_Config(void)
{
	NVIC_InitTypeDef NVIC_InitStructure;

	// 配置中断优先级
	NVIC_InitStructure.NVIC_IRQChannel = ADC_IRQ;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 6;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}

/************************************************************************
 * vV_ADC_Init函数
 * @brief  ADC初始化
 * @param  无
 * @retval 无
 ***********************************************************************/
void vVoltage_Driver_Init(void)
{
	svADCx_GPIO_Config();
	svADCx_Mode_Config();
	svADC_NVIC_Config();
}

/************************************************************************
 * ADC_IRQHandler函数
 * @brief  读取ADC值
 * @param  无
 * @retval 无
 ***********************************************************************/

/**
 * @brief ADC中断,将读取的ADC值转化为真实值
 *
 */
void ADC_IRQHandler(void)
{
	if (ADC_GetITStatus(ADCx, ADC_IT_EOC) == SET)
	{
		// 读取ADC的转换值
		suVoltage_Origin = ADC_GetConversionValue(ADCx);
	}
	ADC_ClearITPendingBit(ADCx, ADC_IT_EOC);
}

/**
 * @brief 读取电压值
 *
 * @param fV 返回电压值
 */
void vVoltage_Read(float *fV)
{
	*fV = (float)suVoltage_Origin / (1 << ADC_RANGE) * 3.3 * 2;
}

/*********************************************END OF FILE**********************/
