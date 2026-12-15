/**************************************************************************
    @file    wEulerQ.c
    @version V1.0
    @date    2022.01.22
**************************************************************************/

#include <math.h>
#include "wEuler.h"

/**************************************************************************
    欧拉角求四元数
**************************************************************************/
void vEulerToQuat(float fR, float fP, float fY, float *fQ)
{
    // printf("Euler = %4.2f %4.2f %4.2f\r\n", fR, fP, fY);
    float roll = fR * ATR;
    float pitch = fP * ATR;
    float yaw = fY * ATR;

    // Calculate sin and cos values
    float cy = cos(yaw * 0.5f);
    float sy = sin(yaw * 0.5f);
    float cp = cos(pitch * 0.5f);
    float sp = sin(pitch * 0.5f);
    float cr = cos(roll * 0.5f);
    float sr = sin(roll * 0.5f);

    // Calculate fQ elements
    fQ[0] = sr * cp * cy - cr * sp * sy; // x
    fQ[1] = cr * sp * cy + sr * cp * sy; // y
    fQ[2] = cr * cp * sy - sr * sp * cy; // z
    fQ[3] = cr * cp * cy + sr * sp * sy; // w

    // printf("Q = %4.2f %4.2f %4.2f %4.2f\r\n", fQ[0], fQ[1], fQ[2], fQ[3]);
}

/**
 * @brief 四元数求机体到地面方向余弦矩阵EBDCM
 *
 * @param fDCM 旋转矩阵
 * @param fQ 四元数
 */
void vQuatToEBDCM(float *fQ, float fDCM[3][3])
{

    float x = fQ[0];
    float y = fQ[1];
    float z = fQ[2];
    float w = fQ[3];

    // Calculate rotation matrix elements
    fDCM[0][0] = 1 - 2 * y * y - 2 * z * z;
    fDCM[0][1] = 2 * x * y - 2 * w * z;
    fDCM[0][2] = 2 * x * z + 2 * w * y;

    fDCM[1][0] = 2 * x * y + 2 * w * z;
    fDCM[1][1] = 1 - 2 * x * x - 2 * z * z;
    fDCM[1][2] = 2 * y * z - 2 * w * x;

    fDCM[2][0] = 2 * x * z - 2 * w * y;
    fDCM[2][1] = 2 * y * z + 2 * w * x;
    fDCM[2][2] = 1 - 2 * x * x - 2 * y * y;
    // print_R(fDCM);
}
/**************************************************************************
    欧拉角求地面到机体方向余弦矩阵EBDCM。fR, fP, fY分别对应绕x，y，z旋转，输入为弧度
    Reb=RrRpRy,(从机体到地面就是EBDCM的转置)，从地面转到机体坐标系，先绕z轴旋转，再绕y轴旋转，再绕x轴旋转。
**************************************************************************/
void vEulerToEBDCM(float fR, float fP, float fY, float fDCM[3][3])
{

    // Convert Euler angles to radians
    float roll = fR * ATR;
    float pitch = fP * ATR;
    float yaw = fY * ATR;

    // Calculate sin and cos values
    float cy = cos(yaw);
    float sy = sin(yaw);
    float cp = cos(pitch);
    float sp = sin(pitch);
    float cr = cos(roll);
    float sr = sin(roll);

    // Calculate rotation matrix elements
    fDCM[0][0] = cy * cp;
    fDCM[0][1] = cy * sp * sr - sy * cr;
    fDCM[0][2] = cy * sp * cr + sy * sr;

    fDCM[1][0] = sy * cp;
    fDCM[1][1] = sy * sp * sr + cy * cr;
    fDCM[1][2] = sy * sp * cr - cy * sr;

    fDCM[2][0] = -sp;
    fDCM[2][1] = cp * sr;
    fDCM[2][2] = cp * cr;
    // print_R(fDCM);
}

/**************************************************************************
    四元数求欧拉角Roll,Pitch,Yaw.单位 度
**************************************************************************/
void vQuatToEuler(float *fQ, float *fE)
{
    float x = fQ[0], y = fQ[1], z = fQ[2], w = fQ[3];

    fE[0] = (float)atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y)) * RTA; // Roll
    fE[1] = (float)asinf(LIMIT(2.0f * (w * y - z * x), -1.0f, 1.0f)) * RTA;            // Pitch
    fE[2] = (float)atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)) * RTA; // Yaw
}
/**************************************************************************
    变换矩阵求欧拉角Roll,Pitch,Yaw.单位 度
**************************************************************************/
void vEBDCMToEuler(float fDCM[3][3], float *fE)
{
    fE[0] = atan2f(fDCM[2][1], fDCM[2][2]) * RTA;            // Roll.
    fE[1] = asinf(LIMIT(-fDCM[2][0], -1.0f, 1.0f)) * RTA;    // Pitch.
    fE[2] = atan2f(fDCM[1][0], fDCM[0][0]) * RTA;            // Yaw.
}
/**
 * @brief
 *
 *
 *
 * @param fDCM 旋转矩阵
 * @param fData 数据
 */
void vRotation_Data(float fDCM[3][3], float *fData)
{
    float fIn_Data[3] = {0, 0, 0};
    fIn_Data[0] = fData[0];
    fIn_Data[1] = fData[1];
    fIn_Data[2] = fData[2];

    fData[0] = (fDCM[0][0] * fIn_Data[0] + fDCM[0][1] * fIn_Data[1] + fDCM[0][2] * fIn_Data[2]);
    fData[1] = (fDCM[1][0] * fIn_Data[0] + fDCM[1][1] * fIn_Data[1] + fDCM[1][2] * fIn_Data[2]);
    fData[2] = (fDCM[2][0] * fIn_Data[0] + fDCM[2][1] * fIn_Data[1] + fDCM[2][2] * fIn_Data[2]);
    // printf("result = %4.2f %4.2f %4.2f\r\n", fData[0], fData[1], fData[2]);
}

/**************************************************************************
    四元数初始化：利用加速度计三轴加速度fA及磁力计测量fM实现
**************************************************************************/
void vQuat_Init(float *fA, float *fM, float *fQ)
{
    float fRoll, fPitch, fYaw;

    // 加速度计无法求得偏航角yaw

    fRoll = atan2f(fA[1], fA[2]);
    // 初始化Roll,Pitch (与vEBDCMToEuler符号一致: a_x = -g*sin(pitch), a_y = g*cos(pitch)*sin(roll))
    fPitch = atan2f(-fA[0], sqrtf(fA[1] * fA[1] + fA[2] * fA[2]));

    // 初始化Yaw
    if (fM[0] == 0)
        fYaw = 0;
    else
    {
        float fTem0, fTem1;
        // fRoll = atan2f(-fA[1], -fA[2]);
        // fPitch = -atan2f(fA[0], sqrtf(fA[1] * fA[1] + fA[2] * fA[2]));

        fTem0 = fM[0] * cosf(fPitch) + fM[1] * sinf(fRoll) * sinf(fPitch) + fM[2] * cosf(fRoll) * sinf(fPitch);
        fTem1 = fM[1] * cosf(fRoll) - fM[2] * sinf(fRoll);
        fYaw = atan2f(-fTem1, fTem0);
        // printf("fYaw = %4.2f\r\n", fYaw);
    }
    // fYaw = 3.1415926f / 2.0f;
    vEulerToQuat(fRoll * RTA, fPitch * RTA, fYaw * RTA, fQ);
}
/**************************************************************************
    四元数初始化：利用加速度计三轴加速度fA及磁力计测量fM实现
**************************************************************************/
void vEuler_Init(float *fA, float *fM, float *fE)
{
    float fRoll, fPitch, fYaw;

    // 加速度计无法求得偏航角yaw

    fRoll = atan2f(fA[1], fA[2]);
    // 初始化Roll,Pitch (与vEBDCMToEuler符号一致: a_x = -g*sin(pitch), a_y = g*cos(pitch)*sin(roll))
    fPitch = atan2f(-fA[0], sqrtf(fA[1] * fA[1] + fA[2] * fA[2]));

    // 初始化Yaw
    if (fM[0] == 0)
        fYaw = 0;
    else
    {
        float fTem0, fTem1;
        // fRoll = atan2f(-fA[1], -fA[2]);
        // fPitch = -atan2f(fA[0], sqrtf(fA[1] * fA[1] + fA[2] * fA[2]));

        fTem0 = fM[0] * cosf(fPitch) + fM[1] * sinf(fRoll) * sinf(fPitch) + fM[2] * cosf(fRoll) * sinf(fPitch);
        fTem1 = fM[1] * cosf(fRoll) - fM[2] * sinf(fRoll);
        fYaw = atan2f(-fTem1, fTem0);
        // printf("fYaw = %4.2f\r\n", fYaw);
    }
    // fYaw = 3.1415926f / 2.0f;
    fE[0] = fRoll * RTA;
    fE[1] = fPitch * RTA;
    fE[2] = fYaw * RTA;
}
/**
 * @brief Mahony互补滤波算法
 *
 * @param fGF 角速度
 * @param fAF 加速度
 * @param fMF 磁力计
 * @param qCF 增益参数
 * @param fG_E 校正误差的积分
 * @param fQ 四元数
 */
void vMahony_Comp_F(float *fGF, float *fAF, float *fMF, QUAV_CF_P qCF, float *fG_E, float *fQ)
{

    float fInv_N;
    float fG[3], fA[3], fM[3];
    float fHex = 0.0f;
    float fHey = 0.0f;
    float fHez = 0.0f;
    int has_mag;

    for (int i = 0; i < 3; i++)
    {

        fG[i] = fGF[i] * ATR; // 弧度制
        fA[i] = fAF[i];
        fM[i] = fMF[i];
    }

    has_mag = !((fM[0] == 0.0f) && (fM[1] == 0.0f) && (fM[2] == 0.0f));

    // 如果磁力计测量值有效
    if (has_mag)
    {
        float fHx, fHy, fHz, fBx, fBz;
        float fHwx, fHwy, fHwz;
        // 归一化磁场测量值
        fInv_N = xCal_Inv_Sqrt(fM[0] * fM[0] + fM[1] * fM[1] + fM[2] * fM[2]);
        fM[0] *= fInv_N;
        fM[1] *= fInv_N;
        fM[2] *= fInv_N;
        // 地球磁场参考方向
        fHx = 2.0f * (fM[0] * (0.5f - fQ[1] * fQ[1] - fQ[2] * fQ[2]) + fM[1] * (fQ[0] * fQ[1] - fQ[3] * fQ[2]) +
                      fM[2] * (fQ[0] * fQ[2] + fQ[3] * fQ[1]));
        fHy = 2.0f * (fM[0] * (fQ[0] * fQ[1] + fQ[3] * fQ[2]) + fM[1] * (0.5f - fQ[0] * fQ[0] - fQ[2] * fQ[2]) +
                      fM[2] * (fQ[1] * fQ[2] - fQ[3] * fQ[0]));
        fHz = 2.0f * fM[0] * (fQ[0] * fQ[2] - fQ[3] * fQ[1]) + 2.0f * fM[1] * (fQ[1] * fQ[2] + fQ[3] * fQ[0]) +
              2.0f * fM[2] * (0.5f - fQ[0] * fQ[0] - fQ[1] * fQ[1]);
        fBx = sqrtf(fHx * fHx + fHy * fHy);
        fBz = fHz;
        // 磁场估计方向
        fHwx = fBx * (0.5f - fQ[1] * fQ[1] - fQ[2] * fQ[2]) + fBz * (fQ[0] * fQ[2] - fQ[3] * fQ[1]);
        fHwy = fBx * (fQ[0] * fQ[1] - fQ[3] * fQ[2]) + fBz * (fQ[3] * fQ[0] + fQ[1] * fQ[2]);
        fHwz = fBx * (fQ[3] * fQ[1] + fQ[0] * fQ[2]) + fBz * (0.5f - fQ[0] * fQ[0] - fQ[1] * fQ[1]);
        // 矢量叉积得到修正误差
        fHex = (fM[1] * fHwz - fM[2] * fHwy);
        fHey = (fM[2] * fHwx - fM[0] * fHwz);
        fHez = (fM[0] * fHwy - fM[1] * fHwx);
    }

    // 如果加速度计测量值有效且接近1g（门控抑制振动/冲击对水平面的拉偏）
    {
        float fAccNormSq = fA[0] * fA[0] + fA[1] * fA[1] + fA[2] * fA[2];
        float fAccMin = 0.75f * CONSTANT_G;
        float fAccMax = 1.25f * CONSTANT_G;
        if (fAccNormSq >= fAccMin * fAccMin && fAccNormSq <= fAccMax * fAccMax)
        {
            float fHvx, fHvy, fHvz;
            fInv_N = 1.0f / sqrtf(fAccNormSq);
            fA[0] *= fInv_N;
            fA[1] *= fInv_N;
            fA[2] *= fInv_N;
            // 重力g在机体坐标下EBDCM第三行
            fHvx = 2.0f * (fQ[0] * fQ[2] - fQ[3] * fQ[1]);
            fHvy = 2.0f * (fQ[3] * fQ[0] + fQ[1] * fQ[2]);
            fHvz = 1.0f - 2.0f * (fQ[0] * fQ[0] + fQ[1] * fQ[1]);
            // 估计方向与测量方向叉积表示误差
            fHex += (fA[1] * fHvz - fA[2] * fHvy);
            fHey += (fA[2] * fHvx - fA[0] * fHvz);
            fHez += (fA[0] * fHvy - fA[1] * fHvx);
        }
    }

    // 比例积分误差修正：无磁力计时禁止积分偏航Z轴零偏，避免倾斜静置时攒出虚假偏航漂移
    if ((fHex != 0.0f) || (fHey != 0.0f) || (fHez != 0.0f))
    {
        const float fBiasIntLim = 0.10f; /* rad/s (~5.7 deg/s) */
        fG_E[0] = LIMIT(fG_E[0] + qCF.fKi * fHex * qCF.fDt, -fBiasIntLim, fBiasIntLim);
        fG_E[1] = LIMIT(fG_E[1] + qCF.fKi * fHey * qCF.fDt, -fBiasIntLim, fBiasIntLim);
        if (has_mag)
            fG_E[2] = LIMIT(fG_E[2] + qCF.fKi * fHez * qCF.fDt, -fBiasIntLim, fBiasIntLim);
        else
            fG_E[2] = 0.0f;
    }
    fG[0] += fG_E[0] + qCF.fKp * fHex;
    fG[1] += fG_E[1] + qCF.fKp * fHey;
    fG[2] += fG_E[2] + qCF.fKp * fHez;
    // printf("fG[3]=%4.2f %4.2f %4.2f \r\n", fG[0], fG[1], fG[2]);
    vQuat_Update(fG, qCF.fDt, fQ);
}

/**
 * @brief 单阶四元数迭代计算
 *
 * @param fG 计算的校正信号（迭代模型的系数）
 * @param fDt 步长
 * @param fQ 四元数
 */
void vQuat_Update(float *fG, float fDt, float *fQ)
{
    float fInv_N;
    float fQTem[4];

    fQTem[3] = 0.5f * (-fQ[0] * fG[0] - fQ[1] * fG[1] - fQ[2] * fG[2]);
    fQTem[0] = 0.5f * (+fQ[3] * fG[0] + fQ[1] * fG[2] - fQ[2] * fG[1]);
    fQTem[1] = 0.5f * (+fQ[3] * fG[1] - fQ[0] * fG[2] + fQ[2] * fG[0]);
    fQTem[2] = 0.5f * (+fQ[3] * fG[2] + fQ[0] * fG[1] - fQ[1] * fG[0]);

    fQ[0] += fDt * fQTem[0];
    fQ[1] += fDt * fQTem[1];
    fQ[2] += fDt * fQTem[2];
    fQ[3] += fDt * fQTem[3];

    // 精确归一化，避免快倒数平方根误差累积
    {
        float fNormSq = fQ[0] * fQ[0] + fQ[1] * fQ[1] + fQ[2] * fQ[2] + fQ[3] * fQ[3];
        if (fNormSq > 1e-12f)
        {
            fInv_N = 1.0f / sqrtf(fNormSq);
            fQ[0] *= fInv_N;
            fQ[1] *= fInv_N;
            fQ[2] *= fInv_N;
            fQ[3] *= fInv_N;
        }
        else
        {
            fQ[0] = 0.0f;
            fQ[1] = 0.0f;
            fQ[2] = 0.0f;
            fQ[3] = 1.0f;
        }
    }

    // printf("%4.2f %4.2f %4.2f %4.2f\r\n", fQ[0], fQ[1], fQ[2], fQ[3]);
}

/**************************************************************************
    vAc_BodyToNavi函数
    将机体坐标系下的加速度，转变到大地坐标系下的机身上
**************************************************************************/

/**
 * @brief 计算世界坐标系下的三轴加速度
 *
 * @param fDCM 旋转矩阵
 * @param fBody_Ac 机体坐标系加速度
 * @param fOut_Ac 世界坐标系加速度
 */
void vBodyToWorld(float fDCM[3][3], float *fBody_Ac, float *fOut_Ac)
{
    float fA[3];
    // 将加速度从机体坐标系转到大地坐标系,单位m/s²
    fA[0] = (fDCM[0][0] * fBody_Ac[0] + fDCM[0][1] * fBody_Ac[1] + fDCM[0][2] * fBody_Ac[2]);
    fA[1] = (fDCM[1][0] * fBody_Ac[0] + fDCM[1][1] * fBody_Ac[1] + fDCM[1][2] * fBody_Ac[2]);
    fA[2] = (fDCM[2][0] * fBody_Ac[0] + fDCM[2][1] * fBody_Ac[1] + fDCM[2][2] * fBody_Ac[2]);

    // 世界坐标系下无人机的加速度
    fOut_Ac[0] = fA[0];
    fOut_Ac[1] = fA[1];
    fOut_Ac[2] = fA[2] - CONSTANT_G;
}

void vDebug_fDCM(float fDCM[3][3])
{
    printf("%4.2f %4.2f %4.2f\r\n", fDCM[0][0], fDCM[0][1], fDCM[0][2]);
    printf("%4.2f %4.2f %4.2f\r\n", fDCM[1][0], fDCM[1][1], fDCM[1][2]);
    printf("%4.2f %4.2f %4.2f\r\n", fDCM[2][0], fDCM[2][1], fDCM[2][2]);
}

/**
 * @brief 求四元数的乘法，result = q1*q2
 *
 * @param q1:xyzw
 * @param q2:xyzw
 * @param result:xyzw
 */
float *xQuat_mul(float *fq1, float *fq2, float *result)
{

    result[0] = fq1[3] * fq2[0] + fq1[0] * fq2[3] + fq1[1] * fq2[2] - fq1[2] * fq2[1];
    result[1] = fq1[3] * fq2[1] - fq1[0] * fq2[2] + fq1[1] * fq2[3] + fq1[2] * fq2[0];
    result[2] = fq1[3] * fq2[2] + fq1[0] * fq2[1] - fq1[1] * fq2[0] + fq1[2] * fq2[3];
    result[3] = fq1[3] * fq2[3] - fq1[0] * fq2[0] - fq1[1] * fq2[1] - fq1[2] * fq2[2];
    return result;
}
/**
 * @brief 求四元数的逆，就是四元数的共轭
 *
 * @param fQ :xyzw
 */
float *xQuat_inv(float *fQ)
{
    float fInv_N = xCal_Inv_Sqrt(fQ[0] * fQ[0] + fQ[1] * fQ[1] + fQ[2] * fQ[2] + fQ[3] * fQ[3]);
    fQ[0] *= -fInv_N;
    fQ[1] *= -fInv_N;
    fQ[2] *= -fInv_N;
    fQ[3] *= fInv_N;
    return fQ;
}

/**
 * @brief 求四元数归一化
 *
 * @param fQ :xyzw
 */
float *xQuat_norm(float *fQ)
{
    // 归一化
    float fInv_N = xCal_Inv_Sqrt(fQ[0] * fQ[0] + fQ[1] * fQ[1] + fQ[2] * fQ[2] + fQ[3] * fQ[3]);
    fQ[0] *= fInv_N;
    fQ[1] *= fInv_N;
    fQ[2] *= fInv_N;
    fQ[3] *= fInv_N;
    return fQ;
}
