#ifndef __CUWB_H__
#define __CUWB_H__

#include "wSystem.h"
#include <string.h>
typedef struct
{
    u16 uMask;           // 有几个测距值有效
    uint64_t uRange[4];  // 测距数据
    u32 uFN;             // 串口帧数据++
    u16 uRN;             // 测距次数
    uint64_t uRANGETIME; // 测距时间
    char xrIDt_IDa[4];   // 当前角色
    u32 RX_POWER;        // 接收功率
} UWB_Rx_Struct;

typedef struct
{
    Mat Anchors, Xplus, Pplus, Input_Data;
    u32 uTof_t1;    // 第一次时间
    u32 uTof_t2;    // 测距时间
    float fData[4]; // 测距数据

    Mat Xminus, Pminus, Est_Y, H, Kk;    // 滤波过程矩阵
    Mat A, Q, R, B;                      // 状态转移矩阵A,过程噪声矩阵Q,测量噪声矩阵R,输入矩阵
    int State_Dims, Data_Dims, Pos_Dims; // 状态转移矩阵维度，数据维度，坐标维度
    int cnt;
} UWB_EKF_State;

extern UWB_EKF_State UWB_EKF;

/*************************************************************************
    vUWB_Task任务，获取UWB定位
**************************************************************************/
void vUWB_Task(void *pvParameters);
void vUWB_test(void *pvParameters);

/**************************************************************************
 * xUWB_UART_Decode
 * 解码UWB数据流，获取测距信息，并通过线性拟合补偿原始数据
 * 一次只解码一个UWB数据，需要解码4次才能实现一次定位
 **************************************************************************/
int xUWB_UART_Decode(void);
bool xUWB_Decode(u8 *pxBuf);
#endif /* __CUWB_H__*/
