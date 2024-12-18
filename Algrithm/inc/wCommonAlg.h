/**************************************************************************
    @file    wFilter.h
    @version V1.0
    @date    2022.02.25
    滤波器采用二阶Butterworth滤波器
**************************************************************************/
#ifndef __WCOMMONALG_H__
#define __WCOMMONALG_H__

#include "stm32f10x.h"
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
// #include "wSystem.h"

typedef struct
{
    float fEx;  // 测试用
    float fRef; // PID 参考期望
    float fErr; // 误差项 = 期望 - 反馈

    float fKp;  // KP比例项
    float fKi;  // KI积分项
    float fKd;  // KD微分项
    float fDt;  // 步长
    float fOut; // PID输出

    float fErr_last; // 前一次误差值
    float fD_err;    // 微分误差
    float fE_Int;    // 累计误差
    float fInt_Lim;  // 累计误差限幅

    float fKP_Out; // 比例项项输出值
    float fKI_Out; // 积分项输出值
    float fKD_Out; // 微分项输出值

} CTRL_PID_P;

/**************************************************************************
 * 帧数据处理的字节变换前四个处理发送，后一个处理接收
 **************************************************************************/
#define BYTE0(dwTemp) (*((char *)(&dwTemp)))
#define BYTE1(dwTemp) (*((char *)(&dwTemp) + 1))
#define BYTE2(dwTemp) (*((char *)(&dwTemp) + 2))
#define BYTE3(dwTemp) (*((char *)(&dwTemp) + 3))

#define BYTETOWORD(x, y) ((s16)(x << 8) | y)

/**************************************************************************
限幅函数，当x>min时,返回min,当x>max时,返回max,否则返回x
**************************************************************************/
#define LIMIT(x, min, max) ((x) < (min) ? (min) : ((x) > (max) ? (max) : (x)))

void vBut_LPF_Par_Set(float fSam_F, float fCut_F, float *fF_Par);
void vBut_LPF_O(float *fIn, float *fIn_D1, float *fIn_D2, float *fF_Par, uint8_t uSize, float *fOut);
void vPID_Control(CTRL_PID_P *Pid, float fErr);
float xCal_Inv_Sqrt(float fTem);
void vFIFO_Queuf(float *fBuff, float fData, uint16_t sNum);
void vFIFO_Queui(uint32_t *iBuff, int32_t iData, uint16_t sNum);
float xAve_Get(float *fBuff, uint16_t sNum);
uint32_t uxAve_Get(uint32_t *uBuff, uint16_t sNum);
uint8_t uxCheck_FIFO(float *fBuff, uint16_t uNum);
void vData_Bias_Movf(float *fOut, float *fIn, uint8_t uNum);
void vData_Bias_Movi(int32_t *iOut, int32_t *iIn, uint8_t uNum);

void vLarge_Num_F(float *fOut, float *fIn, float fDt, uint8_t uNum);
void vBut_LPF_First(const float *fIn, float fF_Par, uint8_t uSize, float *fOut);
void vSum_Two_Num(float *fOut, float *fIn, uint8_t uNum);
void vDiv_Two_Num(float *fOut, float fIn, uint8_t uNum);
float xDeadband_F(float fData, float fD_erradb);
void vBuf_BtoI(s16 *sData, u8 *uData, u8 uBias, u8 uLen);
void vPV_Dynamics(float *fP, float *fV, float fDt, float fAcc);
int xSgn(float num);

#endif
