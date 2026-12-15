/*******************************************************************************
 * @file    wMode_control.h
 * @brief   飞行状态机枚举、位置/高度控制结构体与安全上锁接口
 ******************************************************************************/
#ifndef __WMODE_CONTROL_H__
#define __WMODE_CONTROL_H__

#include "wSystem.h"

/* 飞行阶段状态机 */
enum flyState
{
    GROUND = 0x00, /* 地面待机 */
    TAKE_OFF,      /* 平滑起飞爬升 */
    FLYING,        /* 空中定高悬停 / 手动升降 / 自主任务 */
    LANDING        /* 两段式自动降落 */
};

/* 可扩展自主控制模式枚举（后续新增任务模式直接追加枚举并在调度器注册） */
typedef enum
{
    CTRL_MODE_MANUAL_HOLD = 0, /* 基础模式：人工遥控 + 松杆光流定点定高 */
    CTRL_MODE_ONEKEY_TAKEOFF,  /* 模式 1：一键起飞至固定高度 1.2m */
    CTRL_MODE_ONEKEY_LAND,     /* 模式 2：两段式一键自动降落并触地自锁 */
    CTRL_MODE_ROUNDTRIP_1M     /* 模式 3：记住起点 -> 前飞 1m -> 停稳 -> 返回起点悬停 */
} CtrlMode_t;

/* 1m 往返任务子阶段 */
typedef enum
{
    RT_IDLE = 0,
    RT_GO_FORWARD,  /* 向起点正前方飞 1m */
    RT_HOLD_FAR,    /* 1m 处短暂停稳 */
    RT_RETURN_HOME, /* 返回起点 */
    RT_HOLD_HOME    /* 回到起点停稳后切回 MANUAL_HOLD */
} RoundTripStage_t;

/* 位置与高度控制输入状态 */
typedef struct
{
    enum flyState Fly_State; /* 当前飞行阶段 */
    CtrlMode_t    Ctrl_Mode; /* 当前自主控制模式 */
    float fClick_Height;     /* 一键起飞目标悬停高度 (cm) */
    float fEx_Pos[3];        /* 期望位置 (cm) */
    float fEx_Vel[3];        /* 期望速度 (cm/s) */
    float fStay_Pos[3];      /* 起飞前地面参考坐标 (cm) */
    bool  Height_FLAG;       /* Z 轴控制模式：true 位置环，false 速度环 */
    bool  Pos_FLAG;          /* XY 轴控制模式：true 位置环，false 速度环 */
} __PosCtrl__;

/* 最近一次锁定/停机原因（用于黑匣子落盘诊断） */
typedef enum
{
    LOCK_REASON_NONE = 0,
    LOCK_REASON_CH4,
    LOCK_REASON_RC_LOST,
    LOCK_REASON_TILT,
    LOCK_REASON_IMU_FAIL,
    LOCK_REASON_LAND,
    LOCK_REASON_AUTO_TIMEOUT,
    LOCK_REASON_NAN,
    LOCK_REASON_OTHER
} LockReason_t;

#define Pos_Err_Limit 200 /* 位置环误差限幅 (cm) */
#define Vel_Err_Limit 100 /* 速度环误差限幅 (cm/s) */
#define MAX_Vel       50  /* 最大水平飞行速度 (cm/s) */

extern __PosCtrl__ Ctrl_Alt;

void          vMode_Controller(void);
void          vHeight_PID_Ctl(void);
void          vPosXY_PID_Ctl(void);
enum flyState xGet_FLYState(void);
void          vSet_PosXY(float fEx_PosX, float fEx_PosY);

bool          xReadyToFly(void);
void          vUAV_Lock(void);
void          vUAV_LockWithReason(LockReason_t reason);
LockReason_t  xUAV_GetLastLockReason(void);
const char   *pcUAV_LockReasonName(LockReason_t reason);
float         xGet_Angle(float fEx_PosX, float fEx_PosY);

CtrlMode_t    xCtrlMode_Get(void);
bool          xCtrlMode_Request(CtrlMode_t mode);
void          vCtrlMode_AbortToHold(void);
const char   *pcCtrlMode_Name(CtrlMode_t mode);

static void svPos_Controller(void);
static void svFly_State_Mode(void);
static void svSet_Height(float fEx_Height);
static void svSet_Height_Ctl(bool Mode);
static bool sxGet_Height_Ctl_Mode(void);
static void svSet_Pos_Ctl(bool Mode);
static bool sxGet_Pos_Ctl_Mode(void);

#endif /* __WMODE_CONTROL_H__ */
