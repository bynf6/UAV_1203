#ifndef __CNRF_MODE_H__
#define __CNRF_MODE_H__

#include <stdio.h>
#include "stm32f10x.h"
#include "cNRF24l01.h"

typedef struct // Active MAVLink stick/button fields use 1000-2000; legacy frames may differ.
{
    int16_t roll;
    int16_t pitch;
    int16_t thr;
    int16_t yaw;
    int16_t AUX1;
    int16_t AUX2;
    int16_t AUX3;
    int16_t AUX4;
    int16_t AUX5;
    int16_t AUX6;
    int16_t Mode;
} NRF_Receive;

// 工作模式的配置
typedef enum
{
    L1 = 0x01,
    L2 = 0x02,
    F1 = 0x04,
    F2 = 0x08,
    F3 = 0x10,
    Ground1 = 0x20,
    Remote_Addr,
} UAV_ADDR;

typedef enum
{
    Empty = 0,
    TX_MODE,
    RX_MODE,
    DEBUG,
} NRF24L01_MODE;

typedef enum
{
    TX_Status1 = 0,
    TX_Status2,
    RX_Status1,
    RX_Status2,
    Complete,
    err404,

} CONNECT_STATUS;

typedef struct
{
    u8 *pSelf_Addr;      // 自身地址
    UAV_ADDR xNext_Addr; // 传递的下一个主机

    u8 uChannel;  // 自身频道

    NRF24L01_MODE Mode; // 收发模式

    // Re data
    /*------------------接收数据-----------------------*/
    uint8_t uCnt; // 接收计数
    uint8_t uReSendAddr;
    float fPos[3]; // 位置
    float fVel[3]; // 速度

    /*------------------数据收发计数-----------------------*/
    uint8_t TX_MAX;
    uint8_t TX_Send;
    uint8_t TX_Err;

    uint8_t Time;
    uint8_t RX_Time; // 接收次数

    u8 Flag;
    CONNECT_STATUS Connect; // 交替广播校验位
    u32 uLastWakeTime;

    u8 test;
} _UAV_NRF;

extern NRF_Receive NRF_Rx_Buf;
extern _UAV_NRF Leader1, Leader2, Follower1, Follower2, Follower3, G1, G2;
extern _UAV_NRF *UAV_Self;

u8 nSwarm_RX_Frame_Decode(_UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx);
u8 nSwarm_TX_Frame_Encode(_UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx);

u8 nRemote_RX_Frame_Decode(_UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx);

void vRemote_MAVLink_Test_Task(void *parameter);

void vNRF_RX_Mode(u8 uChannel, u8 *TxAddr, SPI_TypeDef *NRF_SPIx);
void vNRF_TX_Mode(u8 uChannel, u8 *TxAddr, SPI_TypeDef *NRF_SPIx);
void vUAV_NRF_Mode(NRF24L01_MODE MODE,_UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx);
void vUAV_Init(_UAV_NRF *UAV, UAV_ADDR addr);
u8 *xGetAddr(UAV_ADDR addr);
int xCheck_Send_Status(_UAV_NRF *UAV, uint8_t uStatus);

void vSet_UAV_INFO(_UAV_NRF *UAV, s16 *data);
void vNRF_RX_ALL(u8 uChannel, SPI_TypeDef *NRF_SPIx);

void vNRF_RX_Remote(u8 uChannel, SPI_TypeDef *NRF_SPIx);

bool xTransfer_BroadCast(_UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx);

void vReset_Info(_UAV_NRF *UAV);
void vSwarmUAV_Init(_UAV_NRF *UAV);
void vRemote_MAVLink_Test_Task(void *parameter);

#endif /*__CNRF_MODE_H__*/
