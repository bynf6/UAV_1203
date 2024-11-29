#ifndef __CNRF_MODE_H__
#define __CNRF_MODE_H__

#include <stdio.h>
#include "stm32f10x.h"
#include "cNRF24l01.h"

typedef struct // 接收遥控的控制数据，在0~4096间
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
    Ground2 = 0x40,
    Remote_Addr,
} UAV_ADDR;

typedef enum
{
    Empty = 0,
    TX_MODE,
    RX_MODE,
    DEBUG,
} NRF24L01_MODE;

typedef struct
{
    u8 *pSelf_Addr;     // 自身地址
    u8 uChannel;        // 自身频道
    u8 *pTX_Addr;       // 发送地址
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

    u32 uLastWakeTime;
} _UAV_NRF;

extern NRF_Receive NRF_Rx_Buf;
extern _UAV_NRF Leader1, Leader2, Follower1, Follower2, Follower3, G1, G2;
/*************************************************************
 * NRF通信解码,接收遥控器给的数据并解析
 **************************************************************/
u8 nNRF_RX_Frame_Decode(_UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx);

/*************************************************************
 * vANO_TX_Frame_Encode函数,无人机向遥控器发送各种数据
 **************************************************************/
u8 vNRF_TX_Frame_Encode(_UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx);

/***************************************************************************
 * @brief  配置并进入接收模式
 * @param
 *		@arg uChannel：选择nRF的通信频段0-125之间
 *		@arg NRF_SPIx：选择SPIx
 * @retval 无
 **************************************************************************/
void vNRF_RX_Mode(u8 uChannel, u8 *TxAddr, SPI_TypeDef *NRF_SPIx);

/***************************************************************************
 * @brief  配置并进入发送模式
 * @param
 *		@arg uChannel：选择nRF的通信频段0-125之间
 *		@arg TxAddr：发送地址
 *		@arg NRF_SPIx：选择SPIx
 * @retval 无
 **************************************************************************/
void vNRF_TX_Mode(u8 uChannel, u8 *TxAddr, SPI_TypeDef *NRF_SPIx);

void vUAV_NRF_Mode(_UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx);

int uUAV_Swarm(_UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx);
/**
 * @brief 无人机通讯结构体初始化
 *
 * @param UAV
 * @param addr
 */
void vUAV_Init(_UAV_NRF *UAV, UAV_ADDR addr);

void vUAV_TX(_UAV_NRF *UAV, UAV_ADDR send_addr);

void vUAV_RX(_UAV_NRF *UAV);
// 返回发送地址
u8 *xGetAddr(UAV_ADDR addr);
/**
 * @brief 判断发送状态
 *
 * @param UAV
 * @param uStatus
 */
int xCheck_Send_Status(_UAV_NRF *UAV, uint8_t uStatus);

void vSet_UAV_INFO(_UAV_NRF *UAV, s16 *data);
void vNRF_RX_ALL(u8 uChannel, SPI_TypeDef *NRF_SPIx);

void vNRF_RX_Remote(u8 uChannel, SPI_TypeDef *NRF_SPIx);
/**
 * @brief
 *
 * @param NRF_SPIx
 * @param uData
 * @return u8*
 */
u8 *uNRF_Rx_Info(SPI_TypeDef *NRF_SPIx, _UAV_NRF *UAV);
/**
 * @brief
 *
 * @param NRF_SPIx
 * @param uData
 * @return u8*
 */
// extern _UAV_NRF;
u8 *uNRF_Rx_Info(SPI_TypeDef *NRF_SPIx, _UAV_NRF *UAV);

#endif /*__CNRF_MODE_H__*/
