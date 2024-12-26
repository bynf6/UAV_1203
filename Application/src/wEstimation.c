/**************************************************************************
    @file    wEstimation.c 实现传感器的读取及相关状态估计
    @version V2.0
    @date    2023.3.21

**************************************************************************/
#include "wEstimation.h"

__Est__ EstData = {
    .fDt = 1.0f / 200.f};    // 世界坐标系下位置估计
#define TIME_CONTANST_Z 2.0f // 可调
#define K_ACC_Z (5.0f / (TIME_CONTANST_Z * TIME_CONTANST_Z * TIME_CONTANST_Z))
#define K_VEL_Z (3.0f / (TIME_CONTANST_Z * TIME_CONTANST_Z))
#define K_POS_Z (3.0f / TIME_CONTANST_Z)

float High_Filter[3] = {
    0.03, // 0.015
    0.02, // 0.05
    0.02  // 0.03

};

/**************************************************************************
 * vSPL06_Fus
 * 气压计融合IMU输出高度
 * 获得融合高度用于定高
 **************************************************************************/
void vSPL06_Fus(u16 uHz)
{
    if (!Q_Alt.sensor.SPL06)
        return;
    // 校准参数
    float acc_correction, vel_correction, pos_correction;
    float fDt;
    float fHeight_Err;
    // Dt
    fDt = (1.0f / (float)uHz);

    SPL06.fSPL_Acc = xDeadband_F(EstData.Est_Acc[2], 0.05f);      // 去除Z轴死区
    vBut_LPF_First(&SPL06.fSPL_Acc, 0.2, 1, &SPL06.fSPL_Acc_LPF); // 低通滤波Z轴加速度

    fHeight_Err = SPL06.fSPL_Pos - SPL06.fSPL_Pos_Fus; // 气压计与估计量的差，单位m
    // fHeight_Err = Pixel_OF.fOF_PosZ*0.01 - SPL06.fSPL_Pos_Fus; // 气压计与估计量的差，单位m

    acc_correction = High_Filter[0] * fHeight_Err * K_ACC_Z; // 加速度校正量
    vel_correction = High_Filter[1] * fHeight_Err * K_VEL_Z; // 速度校正量
    pos_correction = High_Filter[2] * fHeight_Err * K_POS_Z; // 位置校正量

    //  动力学方程估计
    vPV_Dynamics(&SPL06.fSPL_Pos_Fus, &SPL06.fSPL_Vel_Fus, fDt, SPL06.fSPL_Acc_LPF);

    SPL06.fSPL_Acc_LPF += acc_correction; // 融合加速度
    SPL06.fSPL_Vel_Fus += vel_correction; // 融合后的速度
    SPL06.fSPL_Pos_Fus += pos_correction; // 融合后位置
}

/**************************************************************************
    vEstimation_Task
    世界坐标系下UWB和IMU融合
    获得世界坐标系下四旋翼的位置、速度，用于定位和轨迹跟踪
**************************************************************************/
void vEstimation_Task(void)
{
    // 三轴加速度去除死区
    EstData.Est_Acc[0] = xDeadband_F(EstData.Est_Acc[0], 0.03f);
    EstData.Est_Acc[1] = xDeadband_F(EstData.Est_Acc[1], 0.03f);
    EstData.Est_Acc[2] = xDeadband_F(EstData.Est_Acc[2], 0.03f);

    // 三轴加速度低通滤波
    vBut_LPF_First(&EstData.Est_Acc[0], 0.1, 1, &EstData.Dead_Acc[0]);
    vBut_LPF_First(&EstData.Est_Acc[1], 0.1, 1, &EstData.Dead_Acc[1]);
    vBut_LPF_First(&EstData.Est_Acc[2], 0.1, 1, &EstData.Dead_Acc[2]);

#ifdef UWB_FLAG

    vPV_Dynamics(&UWB_EKF.Xplus.element[0][0], &UWB_EKF.Xplus.element[3][0], 1.0f / RATE_200_HZ, EstData.Dead_Acc[0]);
    vPV_Dynamics(&UWB_EKF.Xplus.element[1][0], &UWB_EKF.Xplus.element[4][0], 1.0f / RATE_200_HZ, EstData.Dead_Acc[1]);
    vPV_Dynamics(&UWB_EKF.Xplus.element[2][0], &UWB_EKF.Xplus.element[5][0], 1.0f / RATE_200_HZ, EstData.Dead_Acc[2]);

    EstData.Est_Pos[0] = UWB_EKF.Xplus.element[0][0];
    EstData.Est_Pos[1] = UWB_EKF.Xplus.element[1][0];
    EstData.Est_Pos[2] = UWB_EKF.Xplus.element[2][0];
    EstData.Est_Vel[0] = UWB_EKF.Xplus.element[3][0];
    EstData.Est_Vel[1] = UWB_EKF.Xplus.element[4][0];
    EstData.Est_Vel[2] = UWB_EKF.Xplus.element[5][0];
#else
    // 气压计融合的高度
    EstData.Est_Vel[2] = SPL06.fSPL_Vel_Fus;
    EstData.Est_Pos[2] = SPL06.fSPL_Pos_Fus;
#endif
}


/**************************************************************************
 * xGet_Pos
 * 输入Axis：0,X轴 1,Y轴 2,Z轴
 * 返回：位置cm
 **************************************************************************/
float xGet_Pos(int Axis)
{
    return EstData.Est_Pos[Axis] * 100;
}

/**************************************************************************
 * xGet_Vel
 * 输入Axis：0,X轴 1,Y轴 2,Z轴
 * 返回：速度cm/s
 **************************************************************************/
float xGet_Vel(int Axis)
{
    return EstData.Est_Vel[Axis] * 100;
}

/**************************************************************************
 * xGet_Acc
 * 输入Axis：0,X轴 1,Y轴 2,Z轴
 * 返回：加速度cm/s²
 **************************************************************************/
float xGet_Acc(int Axis)
{
    return EstData.Est_Acc[Axis] * 100;
}
