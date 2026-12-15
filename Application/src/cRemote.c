/*******************************************************************************
 * @file    cRemote.c
 * @brief   遥控通道解析、解锁/急停安全互锁与摇杆/按键指令映射
 ******************************************************************************/
#include "cRemote.h"

/* ================================ 遥控映射参数 ================================ */
#define RC_CH_MIN            1000
#define RC_CH_MID            1500
#define RC_CH_MAX            2000

#define RC_BUTTON_THRESHOLD  1500
#define RC_RAW_VALID_MIN     900
#define RC_THR_LOW_MAX       1100  /* 解锁/起飞安全互锁要求油门 <= 1100 */

#define RC_STICK_DEADZONE    25    /* 俯仰/横滚摇杆中位死区 */
#define RC_MAX_ANGLE         11.0f /* 摇杆满行程期望倾角 (deg，兼顾响应明显与平稳操控) */

#define RC_PITCH_BUTTON_CMD  3.0f  /* CH6/CH8 按键微调俯仰倾角 (deg) */
#define RC_YAW_BUTTON_CMD    5.0f  /* CH5/CH7 按键偏航旋转指令 (对应约 40 deg/s) */

Remote_Struct Remote;
static Machine Status = WAITING_1;

/* =================================== 模式与安全互锁 =================================== */
/**
 * @brief 遥控数据解析与解锁/上锁/地面超时保护管理
 */
int xRC_Data_Anl(u16 uHz)
{
    static uint16_t uCnt = 0;

    svRemote_Data();

    /* 锁定态：仅响应 CH3 解锁 */
    if (Q_Alt.Mode == LOCK)
    {
        svRemote_Unlock(&Status);
        uCnt = 0;
        return 0;
    }

    /* CH4：任意状态立即上锁停桨 */
    if (Remote.AUX2)
    {
        Remote.AUX2 = 0;
        Remote.AUX1 = 0;
        uCnt = 0;
        vUAV_LockWithReason(LOCK_REASON_CH4);
        return 0;
    }

    /* 地面起飞安全互锁：油门须在最低位且机身基本水平 (<20°) */
    if (Remote.AUX1 && xGet_FLYState() == GROUND)
    {
        if (NRF_Rx_Buf.thr < RC_RAW_VALID_MIN ||
            NRF_Rx_Buf.thr > RC_THR_LOW_MAX ||
            !isfinite(Q_Alt.fEu[0]) || !isfinite(Q_Alt.fEu[1]) ||
            fabsf(Q_Alt.fEu[0]) >= 20.0f || fabsf(Q_Alt.fEu[1]) >= 20.0f)
        {
            Remote.AUX1 = 0;
        }
    }

    /* 根据可用传感器选择飞行模式 */
    if (Q_Alt.sensor.OpticFlow)
        Q_Alt.Mode = HEIGHT;
    else
        Q_Alt.Mode = NORMAL;

    /* 解锁后停留在地面超过 10 秒未起飞，自动重新上锁 */
    if (xGet_FLYState() == GROUND)
    {
        uCnt++;
        if (uCnt >= (uint16_t)(uHz * 10U))
        {
            uCnt = 0;
            vUAV_LockWithReason(LOCK_REASON_AUTO_TIMEOUT);
            return 0;
        }
    }
    else
    {
        uCnt = 0;
    }

    return 1;
}

/**
 * @brief CH3 解锁条件检查（气压计在线 + 最低油门 + CH4 松开 + 机身水平 <20°）
 */
static void svRemote_Unlock(Machine *Status)
{
    (void)Status;

    if (Remote.AUX1)
    {
        if (Q_Alt.sensor.SPL06 &&
            NRF_Rx_Buf.thr >= RC_RAW_VALID_MIN &&
            NRF_Rx_Buf.thr <= RC_THR_LOW_MAX &&
            NRF_Rx_Buf.AUX2 >= RC_RAW_VALID_MIN &&
            NRF_Rx_Buf.AUX2 <= RC_BUTTON_THRESHOLD &&
            isfinite(Q_Alt.fEu[0]) && isfinite(Q_Alt.fEu[1]) &&
            fabsf(Q_Alt.fEu[0]) < 20.0f && fabsf(Q_Alt.fEu[1]) < 20.0f)
        {
            Q_Alt.Mode = NORMAL;
        }
        svReset_State();
    }

    /* 锁定状态下忽略 CH4 */
    Remote.AUX2 = 0;
}

static void svReset_State(void)
{
    Status = WAITING_1;
    Remote.AUX1 = 0;
    Remote.AUX2 = 0;
}

/* =================================== 通道数据映射 =================================== */
/**
 * @brief 将 NRF_Rx_Buf 原始通道值（1000~2000）映射为飞控物理控制量
 */
static void svRemote_Data(void)
{
    s32 thrRaw;
    s32 pitchRaw, pitchOffset;
#if CFG_RC_ROLL_ENABLE
    s32 rollRaw, rollOffset;
#endif
    u8 bAUX1, bAUX2, bAUX3, bAUX4, bAUX5, bAUX6;

    static u8 sButtonInit = 0;
    static u8 sLastAUX1 = 0;
    static u8 sLastAUX2 = 0;
    static u8 sLastAUX6 = 0;

    /* 1. CH1 油门：1000~2000 -> PWM 区间 */
    thrRaw = (s32)NRF_Rx_Buf.thr;
    if (thrRaw < RC_CH_MIN)
        thrRaw = RC_CH_MIN;
    if (thrRaw > RC_CH_MAX)
        thrRaw = RC_CH_MAX;

    Remote.fThr = MOTOR_PWM_MIN +
                  (float)(thrRaw - RC_CH_MIN) * (float)Motor_PWM_Range / 1000.0f;

    /* 2. CH2 俯仰摇杆：中心 1500，死区 ±25，范围 ±15° */
    pitchRaw = (s32)NRF_Rx_Buf.pitch;
    if (pitchRaw < RC_RAW_VALID_MIN || pitchRaw > 2100)
    {
        Remote.fPitch = 0.0f;
    }
    else
    {
        if (pitchRaw < RC_CH_MIN)
            pitchRaw = RC_CH_MIN;
        if (pitchRaw > RC_CH_MAX)
            pitchRaw = RC_CH_MAX;

        pitchOffset = pitchRaw - RC_CH_MID;
        if (pitchOffset >= -RC_STICK_DEADZONE && pitchOffset <= RC_STICK_DEADZONE)
            pitchOffset = 0;

        {
            /* 轻 Expo 曲线（0.80 线性 + 0.20 三次方）：推杆响应清晰跟手 */
            float norm = (float)pitchOffset / 500.0f;
            float shaped = 0.80f * norm + 0.20f * norm * norm * norm;
            Remote.fPitch = shaped * RC_MAX_ANGLE;
        }
    }

    /* 3. CH9 横滚摇杆（左摇杆左右）：中心 1500，死区 ±25，范围 ±11.0° */
#if CFG_RC_ROLL_ENABLE
    rollRaw = (s32)NRF_Rx_Buf.roll;
    if (rollRaw < RC_RAW_VALID_MIN || rollRaw > 2100)
    {
        Remote.fRoll = 0.0f;
    }
    else
    {
        if (rollRaw < RC_CH_MIN)
            rollRaw = RC_CH_MIN;
        if (rollRaw > RC_CH_MAX)
            rollRaw = RC_CH_MAX;

        rollOffset = rollRaw - RC_CH_MID;
        if (rollOffset >= -RC_STICK_DEADZONE && rollOffset <= RC_STICK_DEADZONE)
            rollOffset = 0;
#if CFG_RC_ROLL_INVERT
        rollOffset = -rollOffset;
#endif
        {
            float norm = (float)rollOffset / 500.0f;
            float shaped = 0.80f * norm + 0.20f * norm * norm * norm;
            Remote.fRoll = shaped * RC_MAX_ANGLE;
        }
    }
#else
    Remote.fRoll = 0.0f;
#endif

    /* 4. CH3~CH8 按键：1000 松开，2000 按下（CH3/CH4 仅取上升沿事件） */
    bAUX1 = (NRF_Rx_Buf.AUX1 > RC_BUTTON_THRESHOLD);
    bAUX2 = (NRF_Rx_Buf.AUX2 > RC_BUTTON_THRESHOLD);
    bAUX3 = (NRF_Rx_Buf.AUX3 > RC_BUTTON_THRESHOLD);
    bAUX4 = (NRF_Rx_Buf.AUX4 > RC_BUTTON_THRESHOLD);
    bAUX5 = (NRF_Rx_Buf.AUX5 > RC_BUTTON_THRESHOLD);
    bAUX6 = (NRF_Rx_Buf.AUX6 > RC_BUTTON_THRESHOLD);

    Remote.AUX1 = 0;
    Remote.AUX2 = 0;
    Remote.MissionTrig = 0;

    if (!sButtonInit)
    {
        sLastAUX1 = bAUX1;
        sLastAUX2 = bAUX2;
        sLastAUX6 = bAUX6;
        sButtonInit = 1;
    }
    else
    {
        if (bAUX1 && !sLastAUX1)
            Remote.AUX1 = 1;        /* CH3 上升沿：解锁 / 一键起飞(1.2m) / 一键降落 */
        if (bAUX2 && !sLastAUX2)
            Remote.AUX2 = 1;        /* CH4 上升沿：急停上锁 */
        if (bAUX6 && !sLastAUX6)
            Remote.MissionTrig = 1; /* CH8 上升沿：触发/取消 1m 往返模式 */
    }

    sLastAUX1 = bAUX1;
    sLastAUX2 = bAUX2;
    sLastAUX6 = bAUX6;

    Remote.AUX3 = bAUX3;
    Remote.AUX4 = bAUX4;
    Remote.AUX5 = bAUX5;
    Remote.AUX6 = bAUX6;

    /* 5. 按键偏航（CH5 右转，CH7 左转）与微调俯仰（开启模式框架后 CH8 专用于任务触发） */
    Remote.fYaw = 0.0f;
    if (Remote.AUX3 && !Remote.AUX5)
        Remote.fYaw = -RC_YAW_BUTTON_CMD;
    else if (Remote.AUX5 && !Remote.AUX3)
        Remote.fYaw = RC_YAW_BUTTON_CMD;

#if !CFG_CTRL_MODE_FRAMEWORK
    if (Remote.AUX6 && !Remote.AUX4)
        Remote.fPitch = -RC_PITCH_BUTTON_CMD;
    else if (Remote.AUX4 && !Remote.AUX6)
        Remote.fPitch = RC_PITCH_BUTTON_CMD;
    else if (Remote.AUX4 && Remote.AUX6)
        Remote.fPitch = 0.0f;
#endif

    /* 6. 油门映射为 Z 轴速度与高度期望 */
    {
        float fVel = sxUint_To_Float((u16)Remote.fThr,
                                     (u8)(Motor_PWM_Range * 0.2f),
                                     (u16)(Motor_PWM_Range / 2.0f + MOTOR_PWM_MIN),
                                     (u16)Motor_PWM_Range,
                                     200.0f);
        vBut_LPF_First(&fVel, 0.3f, 1, &Remote.fVelZ);
    }

    Remote.fPosZ = Remote_Min_Height +
                   ((Remote.fThr - MOTOR_PWM_MIN) *
                    (Remote_Max_Height - Remote_Min_Height) /
                    (MOTOR_PWM_MAX - MOTOR_PWM_MIN));
}

static float sxUint_To_Float(u16 uData, u8 uLim, u16 uBias, u16 uRange, float fScale)
{
    s32 diff = (s32)uData - (s32)uBias;

    if (uRange == 0)
        return 0.0f;
    if (diff >= -(s32)uLim && diff <= (s32)uLim)
        return 0.0f;

    return (float)diff / (float)uRange * fScale;
}
