/*******************************************************************************
 * @file    cPID.h
 * @brief   姿态串级 PID、位置/高度串级 PID 及光流速度估计与外环接口
 ******************************************************************************/
#ifndef __CPID_H__
#define __CPID_H__

#include "wSystem.h"

/* Flash 存放 PID 参数地址（保留原接口定义） */
#define PID_Param_Addr    ADDR_FLASH_PAGE_63
#define PID_Param_number  60

/* 姿态与角速度闭环限幅参数 */
#define xInt_Limit        100     /* 通用积分输出限幅 */
#define xEuler_Err_Limit  40      /* 姿态角外环误差限幅 (deg) */
#define xOmega_Err_Limit  250     /* 角速度内环误差限幅 (deg/s) */
#define RP_RATE_SP_LIMIT  220.0f  /* Roll/Pitch 最大期望角速度 (deg/s) */
#define YAW_RATE_SP_LIMIT 120.0f  /* Yaw 最大期望角速度 (deg/s) */

/* 姿态外环（角度）与内环（角速度）PID 实例 */
extern CTRL_PID_P Q_Rpid, Q_Ppid, Q_Ypid;
extern CTRL_PID_P Q_GRpid, Q_GPpid, Q_GYpid;

/* 世界坐标系位置环与速度环 PID 实例 */
extern CTRL_PID_P xPosX_Pid, xPosY_Pid, xPosZ_Pid;
extern CTRL_PID_P xVelX_Pid, xVelY_Pid, xVelZ_Pid;

/**
 * @brief 姿态串级 PID 控制（外环纯 P 角度环 + 光流外环 + 内环滤波微分角速度环）
 */
void vAttitude_PID_Ctl(void);

/**
 * @brief 获取当前模式下的姿态期望值（NORMAL 为无头分解，其余为机体系直控）
 */
void vGet_Attitude(float *fR, float *fP, float *fY);

/**
 * @brief 平滑设置 Roll/Pitch/Yaw 期望指令
 */
void vSet_Attitude(float fRoll, float fPitch, float fYaw);

/**
 * @brief 重置所有 PID 状态与控制积分（保留光流后台观测器缓存）
 */
void ResetAllPID(void);

/**
 * @brief 200Hz 更新时序对齐的陀螺去旋转光流速度估计（锁定态同样运行）
 */
void vOpticFlow_UpdateEstimator(void);

/**
 * @brief 读取后台光流速度与标志位，供串口与黑匣子诊断使用
 */
void vOpticFlow_GetDebug(int8_t *forward_cms, int8_t *right_cms, uint8_t *flags);

/**
 * @brief 光流是否满足自主任务模式启动条件（有效且高度 >=25cm）
 */
bool xOpticFlow_IsReadyForMission(void);

/**
 * @brief 启动/复位 1m 往返自主任务状态机（记住当前起点与航向）
 */
void vMission_RoundTrip_Start(float yaw0_deg);
void vMission_RoundTrip_Reset(void);
uint8_t xMission_GetRoundTripStage(void);

/**
 * @brief 重置单个 PID 结构体状态
 */
void vPid_Reset(CTRL_PID_P *pid);

/**
 * @brief 初始化姿态、水平与高度串级 PID 默认参数
 */
void Set_PID_Param(void);

#endif /* __CPID_H__ */
