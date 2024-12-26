/**************************************************************************
    @file    cStabilizingPID.h
    @version V1.0
    @date    2022.02.25
**************************************************************************/

#ifndef __CPID_H__
#define __CPID_H__

#include "wSystem.h"

// Flash存放PID参数地址
#define PID_Param_Addr ADDR_FLASH_PAGE_63
#define PID_Param_number 60

// 参考信号大地坐标下的xyz位置
#define xInt_Limit 100 // 积分项I输出限幅
#define xEuler_Err_Limit 25  // 姿态环限幅
#define xOmega_Err_Limit 100

extern CTRL_PID_P Q_Rpid, Q_Ppid, Q_Ypid;
extern CTRL_PID_P Q_GRpid, Q_GPpid, Q_GYpid;
extern CTRL_PID_P xPosX_Pid, xPosY_Pid, xPosZ_Pid;
extern CTRL_PID_P xVelX_Pid, xVelY_Pid, xVelZ_Pid;


/**************************************************************************
 * vAttitude_PID_Ctl
 * 姿态串级PID：角度环+速度环
 * 控制无人机飞行自稳
 **************************************************************************/
void vAttitude_PID_Ctl(void);

/**
 * @brief 获取无人机姿态环控制量,选择是否需要用无头(有头)模式
 *
 * @param fR roll横滚角控制量
 * @param fP pitch俯仰角控制量
 * @param fY yaw偏航角控制量
 */
void vGet_Attitude(float *fR, float *fP, float *fY);

/**************************************************************************
 * vSet_Attitude
 * 设置Roll,Pitch,Yaw的期望角度
 **************************************************************************/
void vSet_Attitude(float fRoll, float fPitch, float fYaw);

/**************************************************************************
 * ResetAllPID
 * 重置所有pid的数据
 **************************************************************************/
void vResetAllPID(void);

/**************************************************************************
 * vPid_Reset
 * 重置pid的数据
 **************************************************************************/
void vPid_Reset(CTRL_PID_P *pid);

/**************************************************************************
 * Set_PID_Param
 * 设置所有pid的数据
 **************************************************************************/
void vSet_PID_Param(void);

#endif /*__CPID_H__*/
