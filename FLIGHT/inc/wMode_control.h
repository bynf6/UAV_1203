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

// 无人机位置控制输入
typedef struct
{
    enum flyState Fly_State; // 无人机飞行状态

    float fClick_Height; // 一键起飞高度,速度控制一键起飞,高度控制直接控制高度

    float fEx_Pos[3]; // 期望位置cm
    float fEx_Vel[3]; // 期望速度cm/s 多用于测试内环调参

    float fStay_Pos[3]; // 起飞前地面坐标cm

    bool Height_FLAG; // 高度环标志位
    bool Pos_FLAG;    // XY位置环标志位

} __PosCtrl__;

#define Pos_Err_Limit 50  // 位置环误差限幅
#define Vel_Err_Limit 100 // 速度环误差限幅

#define MAX_Vel 50 // 无人机飞行最大速度

extern __PosCtrl__ Ctrl_Alt;
void vMode_Controller(void);
void vHeight_PID_Ctl(void);
void vPosXY_PID_Ctl(void);
enum flyState xGet_FLYState(void);
void vSet_PosXY(float fEx_PosX, float fEx_PosY);

bool xReadyToFly(void);
void vUAV_Lock(void);

float xGet_Angle(float fEx_PosX, float fEx_PosY);

static void svPos_Controller(void);
static void svFly_State_Mode(void);
static void svSet_Height(float fEx_Height);
static void svSet_Height_Ctl(bool Mode);
static bool sxGet_Height_Ctl_Mode(void);
static void svSet_Pos_Ctl(bool Mode);
static bool sxGet_Pos_Ctl_Mode(void);
#endif /*__WMODE_CONTROL_H__*/
