#ifndef __WOPTICFLOW_H__
#define __WOPTICFLOW_H__

#include "stm32f10x.h"
#include "wSystem.h"
#include <stdio.h>

#define OPTICALFLOW_UART USART3
#define SENSOR_IIC_ADDR 0xdc

#define RINGBUFF_LEN 50 // 定义最大接收字节数 50

#define M_PI_F 3.141592653589793f
typedef struct
{
    uint16_t Head;
    uint16_t Tail;
    uint16_t Lenght;
    uint8_t Ring_Buff[RINGBUFF_LEN];
} RingBuff_t;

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
} flow_float;

typedef struct
{
    float x;
    float y;
} Vector2f;

extern flow_integral_frame opt_origin_data;
extern Vector2f opt_filter_data; // 滤波后的像素位移
extern Vector2f opt_gyro_data;   // 光流角速度
extern RingBuff_t OpticalFlow_Ringbuf;
extern flow_float opt_data;

bool xLC306_Config_Init(void);
uint8_t Optflow_Prase(void); // 50hz

static void svUSARTx_NVIC_Config(void);
static void SensorConfig_UartSend(u8 dat);
uint8_t LC306_Config_Init(void);
void RingBuff_Init(RingBuff_t *ringBuff);
uint8_t Write_RingBuff(uint8_t data, RingBuff_t *ringBuff);
uint8_t Read_RingBuff(uint8_t *rData, RingBuff_t *ringBuff);
void RingBuf_Write(unsigned char data, RingBuff_t *ringBuff, uint16_t Length);
uint8_t RingBuf_Read(unsigned char *pData, RingBuff_t *ringBuff);

#endif
