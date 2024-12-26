#ifndef __WESTIMATION_H__
#define __WESTIMATION_H__

#include "wSystem.h"

/******************************wEstimation.c需要用的宏*******************************/
#ifndef PI
#define PI 3.1415926f
#endif

#ifndef RTA
#define RTA 180.0f / 3.1415926f
#endif

#ifndef ATR
#define ATR 3.1415926f / 180.0f
#endif

#ifndef RATE_100_HZ
#define RATE_100_HZ 100
#endif

// #ifndef F2T(X)
// #define F2T(X) ((unsigned int)((configTICK_RATE_HZ/(X))))
// #endif

#ifndef CONTROL_DELAY
#define CONTROL_DELAY 500 // 主要通过统计平均500次求解加速度计及陀螺测量偏差，用于校正
#endif

#ifndef MPU6050_SMP_RATE
#define MPU6050_SMP_RATE 500 // MPU采样率200hz
#endif

#ifndef BLPF_CUT_F
#define BLPF_CUT_F 30.0f // 低通滤波器截止频率
#endif

#ifndef CONSTANT_G
#define CONSTANT_G 9.80665f
#endif

// 速度及加速度Buf
#define VXYZ_BUF_SIZE 10
/******************************结构体定义******************************/

typedef struct
{
    float fDt;
    float Dead_Acc[3];

    float Est_Pos[3];
    float Est_Vel[3];
    float Est_Acc[3];
    float fFly_Yaw; // 起飞时的yaw角度作为正方向
} __Est__;

typedef enum // 三轴坐标
{
    X = 0,
    Y = 1,
    Z = 2
} __Axis;

// 位置估计数据
extern __Est__ EstData;
extern float fEBDCM[3][3]; // 旋转矩阵，从机体坐标系到世界坐标系
extern QUAV_ALT_P Q_Alt;   // 无人机姿态参数
extern _SPL06_ SPL06;      // 气压计结构体

/******************************全局变量的声明*******************************/

/**************************************************************************
    vSPL06_Fus
    气压计融合IMU输出高度
    获得融合高度用于定高
**************************************************************************/
void vSPL06_Fus(u16 uHz);

/**************************************************************************
    vFus_Task
    UWB和IMU位置融合
    获得三轴位置、速度，用于定位和轨迹跟踪
**************************************************************************/
void vEstimation_Task(void);

/**************************************************************************
 * vUWB_IMU_Fus
 * UWB定位坐标融合IMU
 **************************************************************************/
void vUWB_IMU_Fus(float fDt);

/**************************************************************************
 * xGet_Pos
 * 输入Axis：0,X轴 1,Y轴 2,Z轴
 * 返回：位置cm
 **************************************************************************/
float xGet_Pos(int Axis);

/**************************************************************************
 * xGet_Vel
 * 输入Axis：0,X轴 1,Y轴 2,Z轴
 * 返回：速度cm/s
 **************************************************************************/
float xGet_Vel(int Axis);

/**************************************************************************
 * xGet_Acc
 * 输入Axis：0,X轴 1,Y轴 2,Z轴
 * 返回：加速度cm/s²
 **************************************************************************/
float xGet_Acc(int Axis);

#endif
