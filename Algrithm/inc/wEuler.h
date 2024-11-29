#ifndef __WEULARQ_H
#define __WEULARQ_H

#include "wSystem.h"
#include "cSensor.h"
/**************************************************************************
	欧拉角求四元数
**************************************************************************/
void vEularToQuat(float fR, float fP, float fY, float *fQ);



/**
 * @brief 四元数求机体到地面方向余弦矩阵EBDCM
 *
 * @param fDCM 旋转矩阵
 * @param fQ 四元数
 */
void vQuatToEBDCM(float *fQ, float fDCM[3][3]);
/**************************************************************************
	欧拉角求地面到机体方向余弦矩阵EBDCM。fR, fP, fY分别对应绕x，y，z旋转，输入为弧度
	Reb=RrRpRy,(从机体到地面就是EBDCM的转置)，从地面转到机体坐标系，先绕z轴旋转，再绕y轴旋转，再绕x轴旋转。
**************************************************************************/
void vEulerToEBDCM(float fR, float fP, float fY, float fDCM[3][3]);

/**************************************************************************
	四元数求欧拉角Roll,Pitch,Yaw.单位 度
**************************************************************************/
void vQuatToEuler(float *fQ, float *fE);
/**************************************************************************
	变换矩阵求欧拉角Roll,Pitch,Yaw.单位 度
**************************************************************************/
void vEBDCMToEuler(float fDCM[3][3], float *fE);
/**
 * @brief
 *
 *
 *
 * @param fDCM 旋转矩阵
 * @param fData 数据
 */
void vRotation_Data(float fDCM[3][3], float *fData);
/**************************************************************************
	四元数初始化：利用加速度计三轴加速度fA及磁力计测量fM实现
**************************************************************************/
void vQuat_Init(float *fA, float *fM, float *fQ);
/**************************************************************************
	四元数初始化：利用加速度计三轴加速度fA及磁力计测量fM实现
**************************************************************************/
void vEuler_Init(float *fA, float *fM, float *fE);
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
void vMahony_Comp_F(float *fGF, float *fAF, float *fMF, QUAV_CF_P qCF, float *fG_E, float *fQ);

/**
 * @brief 单阶四元数迭代计算
 *
 * @param fG 计算的校正信号（迭代模型的系数）
 * @param fDt 步长
 * @param fQ 四元数
 */
void vQuat_Update(float *fG, float fDt, float *fQ);
/**
 * @brief 计算世界坐标系下的三轴加速度
 *
 * @param fDCM 旋转矩阵
 * @param fBody_Ac 机体坐标系加速度
 * @param fOut_Ac 世界坐标系加速度
 */
void vBodyToWorld(float fDCM[3][3], float *fBody_Ac, float *fOut_Ac);

void vDebug_fDCM(float fDCM[3][3]);

/**
 * @brief 求四元数的乘法，result = q1*q2
 *
 * @param q1:xyzw
 * @param q2:xyzw
 * @param result:xyzw
 */
float *xQuat_mul(float *fq1, float *fq2, float *result);
/**
 * @brief 求四元数的逆，就是四元数的共轭
 *
 * @param fQ :xyzw
 */
float *xQuat_inv(float *fQ);

/**
 * @brief 求四元数归一化
 *
 * @param fQ :xyzw
 */
float *xQuat_norm(float *fQ);
#endif
