#ifndef __CKALMAN_H__
#define __CKALMAN_H__

#include "wSystem.h"


void vEKF_Init(int Data_Dims, int Dimension, float fUWB_dt);
/*********************************************************************
 * EKF_Mat_Create 输入状态矩阵维度，测量矩阵维度和坐标维度
 * 初始化EKF矩阵
 ********************************************************************/
void vEKF_Mat_Create(int A_size, int Data_size, int Dimension);

/***********************************************************************************
 * vEKF
 * 输入基站矩阵,测量值,Pplus,Xplus
 * 获取三维滤波坐标
 **********************************************************************************/
void vEKF(Mat *Anchor, Mat *Input_Data, Mat *Pplus, Mat *Xplus);

/***********************************************************************************
 * vKalman_Update
 * 卡尔曼更新步输入Xplus,Pplus,Xminus,Pminus,Y,Kk,H
 **********************************************************************************/
void vKalman_Update(Mat *Xplus, Mat *Pplus, Mat *Xminus, Mat *Pminus, Mat *Y, Mat *Kk, Mat *H, Mat *Est_Y);

/***********************************************************************************
 * vKalman_Predict
 * 卡尔曼预测步输入Xplus,Pplus,Xminus,Pminus,A,Q
 **********************************************************************************/
void vKalman_Jacobian(Mat *Xminus, Mat *BS, Mat *H, Mat *Est_Y);

/***********************************************************************************
 * vKalman_Predict
 * 卡尔曼预测步输入Xplus,Pplus,Xminus,Pminus,A,Q
 **********************************************************************************/
void vKalman_Predict(Mat *Xplus, Mat *Pplus, Mat *Xminus, Mat *Pminus, Mat *A, Mat *Q);

/***********************************************************************************
 * xKalman_K
 * 计算卡尔曼增益，输入K,P-,H,R
 **********************************************************************************/
Mat *xKalman_Kk(Mat *Kk, Mat *Pminus, Mat *H, Mat *R);

#endif /* __CMALMAN_H__ */
