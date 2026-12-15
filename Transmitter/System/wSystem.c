/*
*************************************************************************
    @file    wSystem.c
    @version V1.0
    @date    2022.9.14

    系统初始化模块：
    1. 初始化系统时基、中断优先级和基础定时器；
    2. 初始化串口和 nRF24L01 所使用的 SPI；
    3. 检查 nRF24L01 与 MCU 的 SPI 连接；
    4. 连接正常后将 nRF24L01 配置为发送模式；
    5. 初始化摇杆/按键采集；
    6. 初始化 PB9 指示灯和 PB10 蜂鸣器。

    注意：
    当前工程已经使用 NRF_Init()，不再使用旧的 ANO_NRF_Init() 命名。
*************************************************************************
*/

#include "wSystem.h"

/* MAVLink测试函数使用 */
#define MAVLINK_ALIGNED_FIELDS 0
#include "common/mavlink.h"

#include "wSysTick_Delay.h"
#include "bsp_TiMbase.h"

#include "wRocker.h"
#include "wNRF24l01.h"

#include "ANO_DT.h"

/* nRF24L01连接状态：SUCCESS表示SPI通信检查通过 */
uint8_t NRF_ENABLE = 0;


/**
 * @brief  MAVLink基础打包测试
 *
 * 使用 MANUAL_CONTROL 构造一帧固定测试数据，并通过串口打印帧长度和原始字节。
 *
 * @note
 * 当前正式遥控数据已经使用 RC_CHANNELS_OVERRIDE。
 * 此函数目前不在 vSystem_Init() 中调用，暂时保留以避免影响其他文件可能存在的调用。
 * 等整个工程检查完毕后，如果确认没有任何地方使用，可以再删除。
 */
void mavlink_Test(void)
{
    mavlink_message_t msg;
    uint8_t buf[32] = {0};
    uint16_t len;
    uint16_t i;

    mavlink_msg_manual_control_pack(
        1,          // system_id
        1,          // component_id
        &msg,

        1,          // target system

        100,        // x -> Pitch
        200,        // y -> Roll
        300,        // z -> Throttle
        400,        // r -> Yaw

        0,          // buttons
        0,          // buttons2
        0,          // enabled_extensions
        0,          // s
        0,          // t
        0,          // aux1
        0,          // aux2
        0,          // aux3
        0,          // aux4
        0,          // aux5
        0           // aux6
    );

    len = mavlink_msg_to_send_buffer(buf, &msg);

    printf("MAVLink LEN = %d\r\n", len);

    for(i = 0; i < len; i++)
    {
        printf("%02X ", buf[i]);
    }

    printf("\r\n");
}


/**
 * @brief  系统硬件初始化
 *
 * 初始化顺序保持原工程不变：
 *
 * 系统时基
 *   -> NVIC
 *   -> 基础定时器
 *   -> USART
 *   -> SPI/nRF
 *   -> nRF连接检查及发送模式配置
 *   -> 摇杆/按键
 *   -> LED/蜂鸣器
 */
void vSystem_Init(void)
{
    /* 系统相关初始化 */
    vSysTick_Init();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);
    BASIC_TIM_Init();

    /* 串口初始化，用于调试信息输出 */
    vUsart_Init();
    printf("USART ok\r\n");

    /* 初始化 nRF24L01 使用的 SPI 和控制引脚 */
    vSPI_Bus_Init();

    /*
     * 上电后给 nRF24L01 留出稳定时间。
     * 保留原工程 100 ms 延时，不改变已验证初始化时序。
     */
    vDelay_ms(100);
    printf("Init Start\r\n");

    /*
     * 通过写入并读回 TX_ADDR 检查 STM32 与 nRF24L01 的 SPI 通信。
     */
    NRF_ENABLE = uNRF_Check();

    vDelay_ms(20);

    if (NRF_ENABLE == SUCCESS)
    {
        /*
         * nRF连接正常：
         * 配置为普通发送模式，射频通道为40。
         *
         * 这里保持原工程参数不变。
         */
        NRF_Init(MODEL_TX,40);

        /*
         * 保留原工程初始化后的软件延时。
         * 此处不修改延时长度和实现方式，避免改变已经跑通的上电时序。
         */
        for(volatile uint32_t i = 0; i < 500000; i++);
    }
    else
    {
        printf("nRF Error\r\n");
    }

    /*
     * 初始化摇杆 ADC 和按键 GPIO。
     * 当前按键读取及防抖逻辑由 wRocker 模块负责。
     */
    vROCKER_Init();

    /*
     * PB9  ：红色状态指示灯
     * PB10 ：蜂鸣器
     *
     * 保留原工程默认电平：
     * PB9 复位 -> 指示灯默认熄灭
     * PB10 置位 -> 保持原有蜂鸣器默认状态
     */
    GPIO_InitTypeDef GPIO_InitStruct;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_9|GPIO_Pin_10;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_ResetBits(GPIOB, GPIO_Pin_9);
    GPIO_SetBits(GPIOB, GPIO_Pin_10);
}
