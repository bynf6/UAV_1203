/**************************************************************************
    @file    wControl.h
    @version V1.0
    @date    2022.02.25
**************************************************************************/
#ifndef __WMODE_CONTROL_H__
#define __WMODE_CONTROL_H__

#include "wSystem.h"

// 飞行模式切换命令
enum flyState
{
    GROUND = 0x00, // 处于地面
    TAKE_OFF,      // 上升状态
    FLYING,        // 处于空中
    LANDING        // 降落
};

typedef struct
{
    enum flyState Fly_State; // 无人机飞行状态

    float fClick_High; // 遥控一键起飞高度,速度控制一键起飞,高度控制直接控制高度

    float fEx_Pos[3]; // 期望位置cm
    float fEx_Vel[3]; // 期望速度cm/s 多用于测试内环调参

    float fGround_Pos[3]; // 起飞前地面坐标cm

    bool Height_FLAG; // 高度环标志位
    bool Pos_FLAG;    // XY位置环标志位

} __PosCtrl__;

#define Pos_Err_Limit 20 // 位置环误差限幅
#define Vel_Err_Limit 50 // 速度环误差限幅

#define MAX_Vel 50 // 无人机飞行最大速度

extern __PosCtrl__ Ctrl_Alt;
/**************************************************************************
 * vMode_Controller函数
 * 设置当前无人机工作模式
 **************************************************************************/
void vMode_Controller(void);

/**************************************************************************
 * xGet_FLYState
 * 返回无人机的飞行状态
 * GROUND处于地面, TAKE_OFF上升状态,FLYING处于空中,LANDING降落
 **************************************************************************/
enum flyState xGet_FLYState(void);

/**************************************************************************
 * xReadyToFly
 * 获取无人机当前状态
 * 返回值：0自锁状态，1正常可飞行状态
 **************************************************************************/
bool xReadyToFly(void);

/**************************************************************************
 * vPos_Controller
 * 遥控器进入位置控制模式
 * 遥控器控制无人机的位置，在当前位置作为(0,0)点，XY轴的限制范围内飞行
 **************************************************************************/
void vPos_Controller(void);

/**************************************************************************
 * vFly_State_Mode
 * 无人机飞行状态模式切换
 **************************************************************************/
void vFly_State_Mode(void);

/**************************************************************************
 * vPosXY_PID_Ctl
 * 无人机XY轴串级PID控制，位置环+速度环
 **************************************************************************/
void vPosXY_PID_Ctl(void);

/**************************************************************************
 * vHeight_PID_Ctl
 * 无人机Z轴串级PID控制，位置环+速度环
 **************************************************************************/
void vHeight_PID_Ctl(void);

/**************************************************************************
 * vSet_Height
 * 设置无人机Z轴高度
 **************************************************************************/
void vSet_Height(float fEx_Height);

/**************************************************************************
 * vSet_PosXY
 * 设置无人机位置坐标
 **************************************************************************/
void vSet_PosXY(float fEx_PosX, float fEx_PosY);

/**
 * @brief 获取当前坐标到目标坐标的偏航角误差
 *
 * @param fEx_PosX 目标x
 * @param fEx_PosY 目标y
 * @return float 偏航角误差
 */
float xGet_Angle(float fEx_PosX, float fEx_PosY);

/**
 * @brief 设置为位置环控制
 *
 * @param Mode true位置环，false速度环
 */
void vSet_Height_Ctl(bool Mode);

/**
 * @brief 获取当前高度控制模式
 *
 * @return true 位置环
 * @return false 速度环
 */
bool xGet_Height_Ctl_Mode(void);

/**
 * @brief 设置位置控制模式
 *
 * @param Mode true位置环，false速度环
 */
void vSet_Pos_Ctl(bool Mode);

/**
 * @brief 获取当前位置控制模式
 *
 * @return true XY轴位置控制
 * @return false XY轴姿态控制
 */
bool xGet_Pos_Ctl_Mode(void);

#endif /*__WMODE_CONTROL_H__*/
