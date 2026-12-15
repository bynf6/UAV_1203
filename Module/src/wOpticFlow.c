/* MTF-02P Micolink receiver on the currently configured USART3. */

#include "wOpticFlow.h"
#include "wSystem.h"
#include <stdio.h>
#if MTF02P_USE_PX4_MAVLINK
#include <string.h>
#include "checksum.h"
#endif


/* ==================== 全局变量 ==================== */

RingBuff_t OpticalFlow_Ringbuf;

flow_integral_frame opt_origin_data;

flow_float opt_data;

Vector2f opt_filter_data;
Vector2f opt_gyro_data;


/* ==================== 接收统计 ==================== */

volatile uint32_t LC306_RX_ByteCount = 0;

volatile uint32_t OF_ValidFrameCount = 0;
volatile uint32_t OF_ChecksumErrorCount = 0;
volatile uint32_t OF_FrameErrorCount = 0;
volatile uint32_t OF_RingOverflowCount = 0;
volatile uint32_t OF_UART_ErrorCount = 0;
volatile uint8_t OF_RawCaptureCount = 0;
uint8_t OF_RawCapture[32];
OF_MAVLink_Bench_t OF_MAVLink_Bench;
#if MTF02P_USE_PX4_MAVLINK
static uint8_t s_of_frame[52];
static uint8_t s_of_count;
static uint8_t s_of_expected;

static uint16_t of_u16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t of_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint8_t OF_MAVLink_Feed(uint8_t byte)
{
    uint8_t i, id, extra;
    uint16_t crc;
    const uint8_t *p;
    if (s_of_count == 0 && byte != 0xFE)
        return 0;
    if (s_of_count >= sizeof(s_of_frame)) {
        OF_MAVLink_Bench.parse_error_count++;
        s_of_count = 0;
        s_of_expected = 0;
        return 0;
    }
    s_of_frame[s_of_count++] = byte;
    if (s_of_count == 2) {
        if (s_of_frame[1] > 44U) {
            s_of_count = 0;
            OF_MAVLink_Bench.parse_error_count++;
            return 0;
        }
        s_of_expected = (uint8_t)(s_of_frame[1] + 8U);
    }
    if (s_of_expected == 0 || s_of_count < s_of_expected)
        return 0;
    id = s_of_frame[5];
    if (id == 106U && s_of_frame[1] == 44U)
        extra = 138U;
    else if (id == 132U && s_of_frame[1] == 14U)
        extra = 85U;
    else {
        OF_MAVLink_Bench.other_count++;
        s_of_count = 0;
        s_of_expected = 0;
        return 0;
    }
    crc_init(&crc);
    for (i = 1; i < s_of_expected - 2U; ++i)
        crc_accumulate(s_of_frame[i], &crc);
    crc_accumulate(extra, &crc);
    if (crc != of_u16(&s_of_frame[s_of_expected - 2U])) {
        OF_MAVLink_Bench.parse_error_count++;
        s_of_count = 0;
        s_of_expected = 0;
        return 0;
    }
    p = s_of_frame + 6;
    if (id == 106U) {
        OF_MAVLink_Bench.flow_time_us = (uint64_t)of_u32(p) |
            ((uint64_t)of_u32(p + 4) << 32);
        OF_MAVLink_Bench.integration_time_us = of_u32(p + 8);
        memcpy(&OF_MAVLink_Bench.integrated_x, p + 12, sizeof(float));
        memcpy(&OF_MAVLink_Bench.integrated_y, p + 16, sizeof(float));
        memcpy(&OF_MAVLink_Bench.distance_m, p + 36, sizeof(float));
        OF_MAVLink_Bench.quality = p[43];
        if (OF_MAVLink_Bench.integrated_x >= -1.0f &&
            OF_MAVLink_Bench.integrated_x <= 1.0f &&
            OF_MAVLink_Bench.integrated_y >= -1.0f &&
            OF_MAVLink_Bench.integrated_y <= 1.0f) {
            OF_MAVLink_Bench.window_x_urad +=
                (int32_t)(OF_MAVLink_Bench.integrated_x * 1000000.0f);
            OF_MAVLink_Bench.window_y_urad +=
                (int32_t)(OF_MAVLink_Bench.integrated_y * 1000000.0f);
            OF_MAVLink_Bench.window_quality_sum += OF_MAVLink_Bench.quality;
            OF_MAVLink_Bench.window_count++;
        }
        OF_MAVLink_Bench.flow_count++;
        OF_MAVLink_Bench.last_flow_tick = uGetSysTickCnt();
        OF_MAVLink_Bench.flow_fresh = 1U;
    } else {
        OF_MAVLink_Bench.range_time_ms = of_u32(p);
        OF_MAVLink_Bench.range_cm = of_u16(p + 8);
        OF_MAVLink_Bench.range_orientation = p[12];
        OF_MAVLink_Bench.range_count++;
        OF_MAVLink_Bench.last_range_tick = uGetSysTickCnt();
        OF_MAVLink_Bench.range_fresh = 1U;
    }
    s_of_count = 0;
    s_of_expected = 0;
    return 1;
}
#endif


/* ==================== 内部变量 ==================== */

/* 协议解析缓冲区 */

MTF02P_Sample MTF02P_LatestSample;
MTF02P_Parser MTF02P_ParserState;

static uint8_t s_OF_UART_Initialized = 0;


/* ==================== 函数声明 ==================== */

static void OF_USART3_NVIC_Init(void);

/* ============================================================
 * 1. 环形缓冲区初始化
 * ============================================================ */

void RingBuff_Init(RingBuff_t *ringBuff)
{
    if (ringBuff == NULL)
        return;

    ringBuff->Head = 0;
    ringBuff->Tail = 0;
    ringBuff->Lenght = 0;

    ringBuff->OverflowCount = 0;
}


/* ============================================================
 * 2. 环形缓冲区写入
 *
 * USART3中断中调用
 *
 * 返回：
 * 1：写入成功
 * 0：缓冲区已满
 * ============================================================ */

uint8_t Write_RingBuff(uint8_t data,
                       RingBuff_t *ringBuff)
{
    uint16_t next;

    if (ringBuff == NULL)
        return 0;

    next = ringBuff->Tail + 1;

    if (next >= RINGBUFF_LEN)
        next = 0;

    /* 判断缓冲区是否已满 */

    if (next == ringBuff->Head)
    {
        ringBuff->OverflowCount++;
        return 0;
    }

    ringBuff->Ring_Buff[ringBuff->Tail] = data;

    __DMB();

    ringBuff->Tail = next;

    if (ringBuff->Lenght < RINGBUFF_LEN - 1)
        ringBuff->Lenght++;

    return 1;
}


/* ============================================================
 * 3. 环形缓冲区读取
 *
 * 返回：
 * 1：读取成功
 * 0：缓冲区为空
 * ============================================================ */

uint8_t Read_RingBuff(uint8_t *rData,
                      RingBuff_t *ringBuff)
{
    uint32_t primask;

    if (ringBuff == NULL || rData == NULL)
        return 0;

    /* 短暂关闭中断，保护Head和Lenght */

    primask = __get_PRIMASK();

    __disable_irq();

    if (ringBuff->Head == ringBuff->Tail)
    {
        ringBuff->Lenght = 0;

        if (primask == 0)
            __enable_irq();

        return 0;
    }

    *rData = ringBuff->Ring_Buff[ringBuff->Head];

    ringBuff->Head++;

    if (ringBuff->Head >= RINGBUFF_LEN)
        ringBuff->Head = 0;

    if (ringBuff->Lenght > 0)
        ringBuff->Lenght--;

    if (primask == 0)
        __enable_irq();

    return 1;
}


/* ============================================================
 * 4. 兼容原环形缓冲接口
 * ============================================================ */

void RingBuf_Write(unsigned char data,
                   RingBuff_t *ringBuff,
                   uint16_t Length)
{
    (void)Length;

    Write_RingBuff(data, ringBuff);
}


uint8_t RingBuf_Read(unsigned char *pData,
                     RingBuff_t *ringBuff)
{
    if (Read_RingBuff(pData, ringBuff))
        return 0;

    return 1;
}


/* ============================================================
 * 5. USART3 NVIC配置
 * ============================================================ */

static void OF_USART3_NVIC_Init(void)
{
    NVIC_InitTypeDef NVIC_InitStructure;

    NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;

    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 8;

    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;

    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;

    NVIC_Init(&NVIC_InitStructure);
}


/* ============================================================
 * 6. UART初始化
 *
 * 注意：
 * 当前模块已经集成PMW3901和激光测距。
 * 模块自动输出数据，不再发送原LC306的配置指令。
 * ============================================================ */

bool xMTF02P_UART_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    USART_InitTypeDef USART_InitStructure;

    if (s_OF_UART_Initialized)
        return true;

    /* 开启GPIOB、AFIO时钟 */

    RCC_APB2PeriphClockCmd(
        RCC_APB2Periph_GPIOB |
        RCC_APB2Periph_AFIO,
        ENABLE
    );

    /* 开启USART3时钟 */

    RCC_APB1PeriphClockCmd(
        RCC_APB1Periph_USART3,
        ENABLE
    );

    /* USART3 TX：PB10 */

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;

    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_Init(GPIOB, &GPIO_InitStructure);


    /* USART3 RX：PB11 */

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;

    GPIO_Init(GPIOB, &GPIO_InitStructure);


    /* 复位USART3 */

    USART_DeInit(USART3);

    USART_StructInit(&USART_InitStructure);

    /* 波特率 */

    USART_InitStructure.USART_BaudRate = OF_UART_BAUDRATE;

    /* 8位数据 */

    USART_InitStructure.USART_WordLength = USART_WordLength_8b;

    /* 1位停止位 */

    USART_InitStructure.USART_StopBits = USART_StopBits_1;

    /* 无校验 */

    USART_InitStructure.USART_Parity = USART_Parity_No;

    USART_InitStructure.USART_HardwareFlowControl =
        USART_HardwareFlowControl_None;

    /* 收发模式 */

    USART_InitStructure.USART_Mode =
        USART_Mode_Rx | USART_Mode_Tx;

    USART_Init(USART3, &USART_InitStructure);


    /* 初始化缓冲区 */

    RingBuff_Init(&OpticalFlow_Ringbuf);

    MTF02P_Init(&MTF02P_ParserState);


    /* 清零统计数据 */

    LC306_RX_ByteCount = 0;

    OF_ValidFrameCount = 0;

    OF_ChecksumErrorCount = 0;

    OF_FrameErrorCount = 0;

    OF_RingOverflowCount = 0;

    OF_UART_ErrorCount = 0;


    /* 清理可能残留的接收数据 */

    {
        volatile uint16_t dummy;

        dummy = USART3->SR;

        dummy = USART3->DR;

        (void)dummy;
    }


    /* 配置NVIC */

    OF_USART3_NVIC_Init();

    /* 开启USART3 */

    USART_Cmd(USART3, ENABLE);

    /* 开启接收中断 */

    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);


    s_OF_UART_Initialized = 1;


    printf("\r\n[MTF-02P] USART3 initialized\r\n");

    printf("[MTF-02P] Baudrate = 115200, 8N1\r\n");

#if MTF02P_USE_PX4_MAVLINK
    printf("[MTF-02P] Parser = PX4 MAVLink (bench only)\r\n");
#else
    printf("[MTF-02P] Parser = Micolink\r\n");
#endif

    printf("[MTF-02P] Waiting for optical flow data\r\n");

    return true;
}


/* ============================================================
 * 7. 兼容原工程初始化函数
 * ============================================================ */

bool xLC306_Config_Init(void)
{
    return xMTF02P_UART_Init();
}


uint8_t LC306_Config_Init(void)
{
    return xMTF02P_UART_Init() ? 1 : 0;
}


bool xPMW3901_UART_Init(void)
{
    return xMTF02P_UART_Init();
}

/* Decode all queued UART bytes. The most recent complete range/flow sample wins. */
uint8_t Optflow_Prase(void)
{
    uint8_t data;
    uint8_t updated = 0;
#if MTF02P_USE_PX4_MAVLINK
    while (Read_RingBuff(&data, &OpticalFlow_Ringbuf)) {
        if (OF_MAVLink_Feed(data))
            updated = 1;
    }
    if (OF_MAVLink_Bench.flow_fresh &&
        (uGetSysTickCnt() - OF_MAVLink_Bench.last_flow_tick) > F2T(RATE_5_HZ))
        OF_MAVLink_Bench.flow_fresh = 0U;
    if (OF_MAVLink_Bench.range_fresh &&
        (uGetSysTickCnt() - OF_MAVLink_Bench.last_range_tick) > F2T(RATE_5_HZ))
        OF_MAVLink_Bench.range_fresh = 0U;
#else
    MTF02P_Sample sample;
    opt_data.update = 0;
    while (Read_RingBuff(&data, &OpticalFlow_Ringbuf)) {
        if (MTF02P_Feed(&MTF02P_ParserState, data, &sample)) {
            MTF02P_LatestSample = sample;
            updated = 1;
        }
    }
    OF_ValidFrameCount = MTF02P_ParserState.valid_frame_count;
    OF_ChecksumErrorCount = MTF02P_ParserState.checksum_error_count;
    OF_FrameErrorCount = MTF02P_ParserState.frame_error_count;
    if (updated) {
        opt_data.x = (float)MTF02P_LatestSample.flow_vel_x;
        opt_data.y = (float)MTF02P_LatestSample.flow_vel_y;
        opt_data.qual = MTF02P_LatestSample.flow_quality;
        opt_data.height_cm = MTF02P_LatestSample.distance_mm <= 327670U ?
            (int16_t)(MTF02P_LatestSample.distance_mm / 10U) : 0;
        opt_data.update = 1;
        Pixel_OF.fX_Data = opt_data.x;
        Pixel_OF.fY_Data = opt_data.y;
        Pixel_OF.fZ_Data = (float)opt_data.height_cm;
        Pixel_OF.uQuality = opt_data.qual;
    }
#endif
    return updated;
}

uint8_t Optflow_Parse(void)
{
    return Optflow_Prase();
}

/* ============================================================
 * 12. USART3接收中断
 *
 * 只负责收字节、写入环形缓冲区。
 * 不在中断中解析协议、不打印、不调用FreeRTOS API。
 *
 * ============================================================ */

void USART3_IRQHandler(void)
{
    uint16_t sr;
    uint16_t dr;
    uint16_t error_flags;

    sr = USART3->SR;
    error_flags = USART_FLAG_ORE |
                  USART_FLAG_NE  |
                  USART_FLAG_FE  |
                  USART_FLAG_PE;


    /* 统计UART硬件错误 */

    if (sr & error_flags)
    {
        OF_UART_ErrorCount++;
    }


    /* 接收数据 */

    if (sr & USART_FLAG_RXNE)
    {
        dr = USART3->DR;

        LC306_RX_ByteCount++;

        if (!Write_RingBuff(
                (uint8_t)(dr & 0x00FF),
                &OpticalFlow_Ringbuf))
        {
            OF_RingOverflowCount++;
        }
    }
    else if (sr & error_flags)
    {
        /* 读取DR，清除USART错误状态 */

        dr = USART3->DR;

        (void)dr;
    }
}
