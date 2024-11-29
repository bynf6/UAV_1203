/**************************************************************************
    @file    wCommonAlg.c
    @version V1.0
    @date    2022.02.25
    滤波器采用二阶Butterworth滤波器
**************************************************************************/
#include "wCommonAlg.h"

/**************************************************************************
 * 	Function: 二阶Butterworth滤波器参数求解,输入采样频率及截止频率,输出长度为5的一维数组
 **************************************************************************/
void vBut_LPF_Par_Set(float fSam_F, float fCut_F, float *fF_Par)
{
    float M_PI = 3.14159265358979323846264338327;
    float fFr = 0;
    float fOhm = 0;
    float fTem = 0;
    fFr = fSam_F / fCut_F;
    fOhm = tanf(M_PI / fFr);
    fTem = 1.0f + 2.0f * cosf(M_PI / 4.0f) * fOhm + fOhm * fOhm;
    fF_Par[0] = fOhm * fOhm / fTem;
    fF_Par[1] = 2.0f * fF_Par[0];
    fF_Par[2] = fF_Par[0];
    fF_Par[3] = 2.0f * (fOhm * fOhm - 1.0f) / fTem;
    fF_Par[4] = (1.0f - 2.0f * cosf(M_PI / 4.0f) * fOhm + fOhm * fOhm) / fTem;
}

/**
 * @brief 二阶Butterworth滤波器输出
 *
 * @param fIn 当前时刻数据
 * @param fIn_D1 上一时刻数据
 * @param fIn_D2 上两时刻数据
 * @param fF_Par 滤波器参数
 * @param uSize 数组长度
 * @param fOut 输出数据
 */
void vBut_LPF_O(float *fIn, float *fIn_D1, float *fIn_D2, float *fF_Par, uint8_t uSize, float *fOut)
{
    float fTem[uSize];

    uint8_t i;
    for (i = 0; i < uSize; i++)
    {
        fTem[i] = fIn[i] - fIn_D1[i] * fF_Par[3] - fIn_D2[i] * fF_Par[4];
        if (isnan(fTem[i]) || isinf(fTem[i]))
        {
            fTem[i] = fIn[i]; // 防止不合法值传播
        }
        fOut[i] = fTem[i] * fF_Par[0] + fIn_D1[i] * fF_Par[1] + fIn_D2[i] * fF_Par[2];
        fIn_D2[i] = fIn_D1[i];
        fIn_D1[i] = (float)fTem[i];
    }
}

/**************************************************************************
 * 	Function: PID算法，输入为结构体格式的pid参数及当前的误差
 * 输出为fOut存入pid结构体对应位置
 **************************************************************************/
void vPID_Control(CTRL_PID_P *Pid, float fErr)
{

    Pid->fErr = fErr;

    Pid->fE_Int += Pid->fErr * Pid->fDt;
    Pid->fD_err = (float)(Pid->fErr - Pid->fErr_last) / Pid->fDt;

    Pid->fKP_Out = Pid->fKp * Pid->fErr;
    Pid->fKI_Out = Pid->fKi * Pid->fE_Int;
    Pid->fKD_Out = Pid->fKd * Pid->fD_err;

    Pid->fErr_last = Pid->fErr;

    if (Pid->fKI_Out > Pid->fInt_Lim)
    {
        Pid->fKI_Out = Pid->fInt_Lim;
    }
    else if (Pid->fKI_Out < -Pid->fInt_Lim)
    {
        Pid->fKI_Out = -Pid->fInt_Lim;
    }

    Pid->fOut = Pid->fKP_Out + Pid->fKI_Out + Pid->fKD_Out;
}

/**************************************************************************
    平分根求逆的快速计算
**************************************************************************/
float xCal_Inv_Sqrt(float fTem)
{
    volatile long lI;
    volatile float fX;
    volatile float fY;
    volatile const float fF = 1.5f;

    fX = fTem * 0.5f;
    fY = fTem;
    lI = *((long *)&fY);
    lI = 0X5F375A86 - (lI >> 1);
    fY = *((float *)&lI);
    fY = fY * (fF - (fX * fY * fY));
    return fY;
}

/**************************************************************************
 * 	FIFO 队列，末尾为新存入数据fData
 **************************************************************************/
void vFIFO_Queuf(float *fBuff, float fData, uint16_t uNum)
{
    uint16_t i;

    for (i = 1; i < uNum; i++)
    {
        fBuff[i - 1] = fBuff[i];
    }

    fBuff[uNum - 1] = fData;
}

// iBuff缓存空间，iData缓存数据，uNum缓存长度
void vFIFO_Queui(uint32_t *iBuff, int32_t iData, uint16_t uNum)
{
    uint16_t i;
    // 压栈
    for (i = 1; i < uNum; i++)
    {
        iBuff[i - 1] = iBuff[i];
    }
    // 将数据压入栈尾
    iBuff[uNum - 1] = iData;
}

/**************************************************************************
    求返回FIFO平均值
**************************************************************************/
float xAve_Get(float *fBuff, uint16_t uNum)
{
    uint16_t i;
    float fSum = 0.0f;

    for (i = 0; i < uNum; i++)
    {
        fSum += fBuff[i];
    }

    return fSum / uNum;
}

uint32_t uxAve_Get(uint32_t *uBuff, uint16_t uNum)
{
    uint16_t i;
    uint64_t uSum = 0;

    for (i = 0; i < uNum; i++)
    {
        uSum += uBuff[i];
    }

    return (uint32_t)(uSum / uNum);
}
/**************************************************************************
 * 	FIFO 队列，末尾为新存入数据fData
 **************************************************************************/
uint8_t uxCheck_FIFO(float *fBuff, uint16_t uNum)
{
    uint16_t i, uCnt;

    for (i = 1, uCnt = 0; i < uNum; i++)
    {
        if (fBuff[i] < 0)
            uCnt++;
        else
            uCnt--;
    }
    if (abs(uCnt) <= 2)
        return 0;
    else
        return 1;
}
/**************************************************************************
    求两个数的差结果存在fout
**************************************************************************/
void vData_Bias_Movf(float *fOut, float *fIn, uint8_t uNum)
{
    uint8_t i;
    for (i = 0; i < uNum; i++)
    {
        fOut[i] -= fIn[i];
    }
}

void vData_Bias_Movi(int32_t *iOut, int32_t *iIn, uint8_t uNum)
{
    uint8_t i;
    for (i = 0; i < uNum; i++)
    {
        iOut[i] -= iIn[i];
    }
}

/**************************************************************************
    大数定律求统计平均，输入新的值fIn,输出fOut，步长fDt,维数uNum，
    uNum为3，fDt每次更新
    fOut = fIn * fDt + fOut * (1 - fDt)
**************************************************************************/
void vLarge_Num_F(float *fOut, float *fIn, float fDt, uint8_t uNum)
{
    uint8_t i;
    for (i = 0; i < uNum; i++)
    {
        fOut[i] = fIn[i] * fDt + fOut[i] * (1 - fDt);
    }
}

/**************************************************************************
 * Function: 一阶Butterworth滤波器输出,输入为fIn,滤波器参数fF_Par,输出为fOut
 * fOut = fIn * fF_Par + (1 - fF_Par) * fOut
 ***************************************************************************/
void vBut_LPF_First(const float *fIn, float fF_Par, uint8_t uSize, float *fOut)
{
    int i;
    for (i = 0; i < uSize; i++)
    {
        fOut[i] = fF_Par * fIn[i] + (1.0f - fF_Par) * fOut[i];
    }
}

/**************************************************************************
    求两个数组的和结果存在fout
**************************************************************************/
void vSum_Two_Num(float *fOut, float *fIn, uint8_t uNum)
{
    uint8_t i;
    for (i = 0; i < uNum; i++)
    {
        fOut[i] += fIn[i];
    }
}

/**************************************************************************
    数组除以一个数后保存数组
**************************************************************************/
void vDiv_Two_Num(float *fOut, float fIn, uint8_t uNum)
{
    uint8_t i;
    for (i = 0; i < uNum; i++)
    {
        fOut[i] = (float)(fOut[i] / fIn);
    }
}

/**************************************************************************
    死区函数，当Data绝对值小于deadband时为0，其他值时Data-deadband
**************************************************************************/
float xDeadband_F(float fData, float fDeadb)
{

    if (fData > fDeadb)
        fData -= fDeadb;
    else if (fData < -fDeadb)
        fData += fDeadb;
    else
        fData = 0;
    return fData;
}

/**************************************************************************
    接收帧中字节转成float型，输入为两个字节,偏置，限幅及变化尺度，返回为float型
************************************************************************/
float xByte_To_Float(u8 uData1, u8 uData2, u8 uLim, u16 uBias, u16 uRange, float fScale)
{
    s16 iTem = (s16)(uData1 << 8) | uData2;

    if (abs(iTem - uBias) < uLim)
        return 0;
    else
        return (iTem - uBias) / uRange * fScale;
}

/**************************************************************************
    16int转成float型，输入为16位int,偏置量，限幅及变换尺度，返回为float型
************************************************************************/
float xInt_To_Float(s16 sData, u8 uLim, u16 uBias, u16 uRange, float fScale)
{

    if (abs(sData - uBias) < uLim)
        return 0;
    else
        return (float)(sData - uBias) / uRange * fScale;
}

/************************************************************************************************
    Buf中无符号字节数组转成16Int型数组，输入为16位int型数组地址,字节数组地址，字节地址偏置及int数组长度
**********************************************************************************************/
void vBuf_BtoI(s16 *sData, u8 *uData, u8 uBias, u8 uLen)
{
    u8 i;
    for (i = 0; i < uLen; i++)
    {
        *(sData + i) = BYTETOWORD(uData[2 * i + uBias], uData[2 * i + uBias + 1]);
    }
}


/**
 * @brief 完整约束二阶动力学方程
 *
 * @param fP 位置
 * @param fV 速度
 * @param fDt 采用频率
 * @param fAcc 加速度
 */
void vPV_Dynamics(float *fP, float *fV, float fDt, float fAcc)
{
    float DVel = fAcc * fDt;
    *fP += *fV * fDt + DVel * fDt / 2;
    *fV += DVel;
}

/**
 * @brief 返回当前值的符合
 *
 * @param num 输入值
 * @return int ：1 +或-1 -
 */
int xSgn(float num)
{
    if (num > 0.0f)
    {
        return 1;
    }
    else
        return -1;
}
