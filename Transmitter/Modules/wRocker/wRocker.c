/*
*************************************************************************
    @file    wRocker.c

    遥控器输入采集模块：
    1. ADC + DMA连续采集4路模拟量；
    2. 初始化6个实体按键GPIO；
    3. 读取按键原始电平；
    4. 对6个按键分别进行非阻塞软件防抖。

    整理原则：
    - 不修改ADC通道、DMA配置、采样时间和初始化顺序；
    - 不修改PB3~PB8按键映射；
    - 不修改按键高低电平判断；
    - 不修改防抖算法和计数阈值；
    - 只删除无效的历史注释代码，并补充中文说明。
*************************************************************************
*/

#include "wRocker.h"

/*
 * 按键状态必须连续5次与当前稳定状态不同，
 * 才确认发生按下或松开变化。
 */
#define KEY_DEBOUNCE_COUNT    5

/* DMA循环写入的4路ADC转换结果 */
__IO uint16_t ADC_ConvertedValue[NOFCHANEL] = {0, 0, 0, 0};


/**
 * @brief  初始化ADC输入GPIO
 *
 * 四路ADC引脚全部配置为模拟输入。
 * 引脚具体定义由 wRocker.h 中的 ADC_PIN1~ADC_PIN4 决定。
 */
static void ADCx_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    /* 开启ADC输入GPIO时钟 */
    ADC_GPIO_APBxClock_FUN(ADC_GPIO_CLK | RCC_APB2Periph_GPIOA, ENABLE);

    /* 配置ADC_PIN2~ADC_PIN4 */
    GPIO_InitStructure.GPIO_Pin = ADC_PIN2 |
                                  ADC_PIN3 |
                                  ADC_PIN4;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(ADC_PORT, &GPIO_InitStructure);

    /* 配置ADC_PIN1 */
    GPIO_InitStructure.GPIO_Pin = ADC_PIN1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
}


/**
 * @brief  初始化6个遥控器按键GPIO
 *
 * PB3、PB4上电后属于JTAG相关引脚，因此关闭JTAG释放这两个GPIO。
 * GPIO_Remap_SWJ_JTAGDisable只关闭JTAG，SWD下载调试仍然保留。
 *
 * 按键硬件具有外部上拉，因此GPIO配置为浮空输入；
 * 低电平表示按下，高电平表示松开。
 */
static void KEY_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(
        RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO,
        ENABLE
    );

    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

    GPIO_InitStructure.GPIO_Pin =
            KEY_LEFT_PIN       |
            KEY_RIGHT_PIN      |
            KEY_RIGHT_TRIM_PIN |
            KEY_BACK_TRIM_PIN  |
            KEY_LEFT_TRIM_PIN  |
            KEY_FRONT_TRIM_PIN;

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;

    GPIO_Init(KEY_GPIO_PORT, &GPIO_InitStructure);
}


/**
 * @brief  配置ADC和DMA连续采样
 *
 * ADC工作方式：
 * - 独立模式；
 * - 4通道扫描；
 * - 连续转换；
 * - 右对齐；
 * - 软件触发。
 *
 * DMA工作方式：
 * - 外设到内存；
 * - 半字传输；
 * - 内存地址递增；
 * - 循环模式；
 * - 自动持续更新 ADC_ConvertedValue[]。
 */
static void ADCx_Mode_Config(void)
{
    DMA_InitTypeDef DMA_InitStructure;
    ADC_InitTypeDef ADC_InitStructure;

    /* 开启DMA和ADC时钟 */
    RCC_AHBPeriphClockCmd(ADC_DMA_CLK, ENABLE);
    ADC_APBxClock_FUN(ADC_CLK, ENABLE);

    DMA_DeInit(ADC_DMA_CHANNEL);

    /* DMA：将ADC数据寄存器循环搬运到ADC_ConvertedValue[] */
    DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)(&(ADC_x->DR));
    DMA_InitStructure.DMA_MemoryBaseAddr = (u32)&ADC_ConvertedValue[0];
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC;
    DMA_InitStructure.DMA_BufferSize = NOFCHANEL;
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Circular;
    DMA_InitStructure.DMA_Priority = DMA_Priority_High;
    DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;

    DMA_Init(ADC_DMA_CHANNEL, &DMA_InitStructure);
    DMA_Cmd(ADC_DMA_CHANNEL, ENABLE);

    ADC_DeInit(ADC_x);

    /* ADC：4通道连续扫描 */
    ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;
    ADC_InitStructure.ADC_ScanConvMode = ENABLE;
    ADC_InitStructure.ADC_ContinuousConvMode = ENABLE;
    ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;
    ADC_InitStructure.ADC_NbrOfChannel = NOFCHANEL;

    ADC_Init(ADC_x, &ADC_InitStructure);

    /* PCLK2 / 8，当前ADC时钟为9MHz */
    RCC_ADCCLKConfig(RCC_PCLK2_Div8);

    /*
     * 4路规则通道转换顺序固定为1~4，
     * 采样时间保持239.5个ADC周期。
     */
    ADC_RegularChannelConfig(ADC_x, ADC_CHANNEL1, 1, ADC_SampleTime_239Cycles5);
    ADC_RegularChannelConfig(ADC_x, ADC_CHANNEL2, 2, ADC_SampleTime_239Cycles5);
    ADC_RegularChannelConfig(ADC_x, ADC_CHANNEL3, 3, ADC_SampleTime_239Cycles5);
    ADC_RegularChannelConfig(ADC_x, ADC_CHANNEL4, 4, ADC_SampleTime_239Cycles5);

    ADC_DMACmd(ADC_x, ENABLE);
    ADC_Cmd(ADC_x, ENABLE);

    /* ADC上电后先复位校准，再执行正式校准 */
    ADC_ResetCalibration(ADC_x);
    while(ADC_GetResetCalibrationStatus(ADC_x));

    ADC_StartCalibration(ADC_x);
    while(ADC_GetCalibrationStatus(ADC_x));

    /* 无外部触发，使用软件启动连续转换 */
    ADC_SoftwareStartConvCmd(ADC_x, ENABLE);
}


/**
 * @brief  初始化遥控器输入模块
 *
 * 初始化顺序保持原工程不变：
 * ADC GPIO -> ADC/DMA -> 按键GPIO。
 */
void vROCKER_Init(void)
{
    ADCx_GPIO_Config();
    ADCx_Mode_Config();
    KEY_GPIO_Config();
}


/**
 * @brief  直接读取6个按键原始状态
 * @return bit0~bit5分别代表6个按键
 *
 * bit0：左按键
 * bit1：右按键
 * bit2：右微调
 * bit3：后微调
 * bit4：左微调
 * bit5：前微调
 *
 * bit=1：按下
 * bit=0：松开
 *
 * @note 本函数只读取GPIO，不进行防抖。
 */
static uint8_t KEY_ReadRaw(void)
{
    uint8_t keys = 0;

    if(GPIO_ReadInputDataBit(KEY_GPIO_PORT, KEY_LEFT_PIN) == Bit_RESET)
    {
        keys |= (1 << 0);
    }

    if(GPIO_ReadInputDataBit(KEY_GPIO_PORT, KEY_RIGHT_PIN) == Bit_RESET)
    {
        keys |= (1 << 1);
    }

    if(GPIO_ReadInputDataBit(KEY_GPIO_PORT, KEY_RIGHT_TRIM_PIN) == Bit_RESET)
    {
        keys |= (1 << 2);
    }

    if(GPIO_ReadInputDataBit(KEY_GPIO_PORT, KEY_BACK_TRIM_PIN) == Bit_RESET)
    {
        keys |= (1 << 3);
    }

    if(GPIO_ReadInputDataBit(KEY_GPIO_PORT, KEY_LEFT_TRIM_PIN) == Bit_RESET)
    {
        keys |= (1 << 4);
    }

    if(GPIO_ReadInputDataBit(KEY_GPIO_PORT, KEY_FRONT_TRIM_PIN) == Bit_RESET)
    {
        keys |= (1 << 5);
    }

    return keys;
}


/**
 * @brief  读取6个按键并进行非阻塞软件防抖
 * @return 防抖后的按键位状态
 *
 * 每个按键都有独立计数器。
 * 当原始状态与当前稳定状态不同时开始计数；
 * 连续达到 KEY_DEBOUNCE_COUNT 次后才更新稳定状态。
 *
 * 这种实现不会使用延时函数，因此不会阻塞FreeRTOS任务。
 */
uint8_t uROCKER_ReadKeys(void)
{
    static uint8_t stable_keys = 0;

    static uint8_t debounce_cnt[6] =
    {
        0, 0, 0, 0, 0, 0
    };

    uint8_t raw_keys;
    uint8_t i;
    uint8_t mask;

    raw_keys = KEY_ReadRaw();

    for(i = 0; i < 6; i++)
    {
        mask = (uint8_t)(1 << i);

        if((raw_keys & mask) != (stable_keys & mask))
        {
            if(debounce_cnt[i] < KEY_DEBOUNCE_COUNT)
            {
                debounce_cnt[i]++;
            }

            if(debounce_cnt[i] >= KEY_DEBOUNCE_COUNT)
            {
                if(raw_keys & mask)
                {
                    stable_keys |= mask;
                }
                else
                {
                    stable_keys &= (uint8_t)(~mask);
                }

                debounce_cnt[i] = 0;
            }
        }
        else
        {
            debounce_cnt[i] = 0;
        }
    }

    return stable_keys;
}
