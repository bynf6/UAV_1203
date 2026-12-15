
#ifndef __WOPTICFLOW_H__
#define __WOPTICFLOW_H__

#include "stm32f10x.h"
#include <stdint.h>
#include <stdbool.h>
#include "wMTF02P.h"

/* ==================== UART配置 ==================== */

#define OPTICALFLOW_UART USART3

#define OF_UART_BAUDRATE 115200
#define MTF02P_USE_PX4_MAVLINK 1
#define MTF02P_BENCH_DROPOUT_TEST 0

typedef struct {
    volatile uint32_t flow_count;
    volatile uint32_t range_count;
    volatile uint32_t other_count;
    volatile uint32_t parse_error_count;
    uint64_t flow_time_us;
    uint32_t integration_time_us;
    float integrated_x;
    float integrated_y;
    float distance_m;
    uint8_t quality;
    int32_t window_x_urad;
    int32_t window_y_urad;
    uint16_t window_count;
    uint16_t window_quality_sum;
    uint32_t range_time_ms;
    uint16_t range_cm;
    uint8_t range_orientation;
    uint32_t last_flow_tick;
    uint32_t last_range_tick;
    uint8_t flow_fresh;
    uint8_t range_fresh;
    uint8_t test_stage;
} OF_MAVLink_Bench_t;

extern OF_MAVLink_Bench_t OF_MAVLink_Bench;

/* 厂家协议：11字节 */



/* 环形缓冲区 */
#define RINGBUFF_LEN 128

/* ==================== 环形缓冲结构 ==================== */

typedef struct
{
    volatile uint16_t Head;
    volatile uint16_t Tail;
    volatile uint16_t Lenght;

    volatile uint32_t OverflowCount;

    uint8_t Ring_Buff[RINGBUFF_LEN];

} RingBuff_t;

/* ==================== 兼容原工程数据结构 ==================== */

typedef struct
{
    unsigned short frame_count_since_last_readout;

    signed short pixel_flow_x_integral;
    signed short pixel_flow_y_integral;

    signed short gyro_x_rate_integral;
    signed short gyro_y_rate_integral;
    signed short gyro_z_rate_integral;

    unsigned int integration_timespan;
    unsigned int sonar_timestamp;

    unsigned short ground_distance;

    signed short gyro_temperature;

    unsigned char qual;

} flow_integral_frame;


typedef struct
{
    float x;
    float y;

    unsigned short dt;

    unsigned char qual;
    unsigned char update;

    /* 新增：厂家协议激光高度，单位cm */
    int16_t height_cm;

    /* 新增：校验和 */
    uint8_t checksum;

} flow_float;


typedef struct
{
    float x;
    float y;

} Vector2f;


/* ==================== 全局变量 ==================== */

extern flow_integral_frame opt_origin_data;

extern Vector2f opt_filter_data;
extern Vector2f opt_gyro_data;

extern RingBuff_t OpticalFlow_Ringbuf;

extern flow_float opt_data;
extern MTF02P_Sample MTF02P_LatestSample;
extern MTF02P_Parser MTF02P_ParserState;

/* UART接收字节总数 */
extern volatile uint32_t LC306_RX_ByteCount;

/* 解析统计 */
extern volatile uint32_t OF_ValidFrameCount;
extern volatile uint32_t OF_ChecksumErrorCount;
extern volatile uint32_t OF_FrameErrorCount;
extern volatile uint32_t OF_RingOverflowCount;
extern volatile uint32_t OF_UART_ErrorCount;
extern volatile uint8_t OF_RawCaptureCount;
extern uint8_t OF_RawCapture[32];


/* ==================== 初始化接口 ==================== */

/* 新名称 */
bool xMTF02P_UART_Init(void);
bool xPMW3901_UART_Init(void);

/* 兼容原工程名称 */
bool xLC306_Config_Init(void);

uint8_t LC306_Config_Init(void);


/* ==================== 数据解析接口 ==================== */

/* 保留原工程函数名称 */
uint8_t Optflow_Prase(void);

/* 正确拼写的兼容接口 */
uint8_t Optflow_Parse(void);


/* ==================== 环形缓冲接口 ==================== */

void RingBuff_Init(RingBuff_t *ringBuff);

uint8_t Write_RingBuff(uint8_t data,
                       RingBuff_t *ringBuff);

uint8_t Read_RingBuff(uint8_t *rData,
                      RingBuff_t *ringBuff);

void RingBuf_Write(unsigned char data,
                   RingBuff_t *ringBuff,
                   uint16_t Length);

uint8_t RingBuf_Read(unsigned char *pData,
                     RingBuff_t *ringBuff);


/* USART3接收中断 */
void USART3_IRQHandler(void);


#endif
