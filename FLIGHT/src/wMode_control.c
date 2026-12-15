/*******************************************************************************
 * @file    wMode_control.c
 * @brief   飞行模式调度、起飞/悬停/自动与手动降落状态机及 Z/XY 高度位置串级 PID
 ******************************************************************************/
#include "wMode_control.h"
#include "wOpticFlow.h"

/* =================================== 全局与私有状态 =================================== */
__PosCtrl__ Ctrl_Alt;
u32 Tasktime = 0;

static volatile LockReason_t s_last_lock_reason = LOCK_REASON_NONE;
static uint8_t  s_thr_manual_active = 0U; /* CH1 推到中位区间后激活手动升降与手动降落 */
static uint16_t s_land_cnt = 0U;          /* 触地确认计数 (200Hz) */
static float    s_land_trim = 0.0f;       /* 降落阶段自适应卸荷油门 (PWM) */
static float    s_takeoff_sp_cm = 0.0f;   /* 起飞平滑斜坡高度期望 (cm) */

/* =================================== 模式总调度 =================================== */
/**
 * @brief 根据当前飞行模式分派姿态或位置控制指令
 */
void vMode_Controller(void)
{
    if (Q_Alt.Mode != LOCK)
        svFly_State_Mode();

    switch (Q_Alt.Mode)
    {
    case HEIGHT: /* 定高定点模式 */
        svSet_Pos_Ctl(true);
        svPos_Controller();
        break;

    case NORMAL: /* 姿态自稳 + 定高模式（当前主飞模式） */
        vSet_Attitude(Remote.fRoll, Remote.fPitch, Remote.fYaw);
        break;

    default:
        break;
    }
}

static void svPos_Controller(void)
{
    Ctrl_Alt.fEx_Pos[X] = Remote.fPitch * 12;
    Ctrl_Alt.fEx_Pos[Y] = Remote.fRoll * 12;
    vSet_PosXY(Ctrl_Alt.fStay_Pos[X] + Ctrl_Alt.fEx_Pos[X],
               Ctrl_Alt.fStay_Pos[Y] + Ctrl_Alt.fEx_Pos[Y]);
    Ctrl_Alt.fEx_Vel[X] = Remote.fPitch * 12;
    Ctrl_Alt.fEx_Vel[Y] = Remote.fRoll * 12;
}

/* ================================ 起飞/悬停/降落状态机 ================================ */
/**
 * @brief 管理 GROUND -> TAKE_OFF -> FLYING -> LANDING 全流程高度控制与触地自锁
 */
static void svFly_State_Mode(void)
{
    uint16_t rng_cm = 0U;
    uint8_t rng_ok;
    uint32_t primask = __get_PRIMASK();
    bool near_gnd;

    __disable_irq();
    rng_ok = OF_MAVLink_Bench.range_fresh;
    if (rng_ok)
        rng_cm = OF_MAVLink_Bench.range_cm;
    if (!primask)
        __enable_irq();

    near_gnd = ((rng_ok != 0U) && (rng_cm <= 25U)) || (xGet_Pos(Z) <= 22.0f);

    switch (Ctrl_Alt.Fly_State)
    {
    case GROUND: /* 地面待机：CH3 上升沿触发模式 1（一键起飞 1.2m） */
        s_thr_manual_active = 0U;
        s_land_cnt = 0U;
        s_land_trim = 0.0f;
        s_takeoff_sp_cm = 0.0f;
        Ctrl_Alt.Ctrl_Mode = CTRL_MODE_MANUAL_HOLD;
        Ctrl_Alt.fEx_Pos[Z] = 0.0f;
        Ctrl_Alt.fEx_Vel[Z] = 0.0f;
        Ctrl_Alt.fClick_Height = CFG_TAKEOFF_HEIGHT_CM; /* 固定一键起飞高度 1.2m */
        Ctrl_Alt.fStay_Pos[X] = xGet_Pos(X);
        Ctrl_Alt.fStay_Pos[Y] = xGet_Pos(Y);
        Remote.MissionTrig = 0;

        if (Remote.AUX1)
        {
            Ctrl_Alt.Fly_State = TAKE_OFF;
            Ctrl_Alt.Ctrl_Mode = CTRL_MODE_ONEKEY_TAKEOFF;
            Remote.AUX1 = 0;
        }
        break;

    case TAKE_OFF: /* 模式 1（一键起飞 1.2m）：中途再按 CH3 立即切模式 2 自动降落 */
        Remote.MissionTrig = 0;
        if (Remote.AUX1)
        {
            Remote.AUX1 = 0;
            s_land_cnt = 0U;
            s_land_trim = 0.0f;
            Ctrl_Alt.Fly_State = LANDING;
            Ctrl_Alt.Ctrl_Mode = CTRL_MODE_ONEKEY_LAND;
            break;
        }
        svSet_Height_Ctl(true);
#if CFG_SMOOTH_TOF_ALTITUDE
        if (!xMotor_IntegratorsEnabled())
        {
            /* 软起转完成瞬间给出 20cm 初始目标，干脆拉离地面效应区，避免四脚蹭地横滑 */
            s_takeoff_sp_cm = LIMIT(xGet_Pos(Z) + 20.0f, 20.0f, Ctrl_Alt.fClick_Height);
        }
        else
        {
            /* 低空 0~50cm 以 45cm/s 干脆穿出地面效应，50~120cm 回落 36cm/s 平稳无超调停在 1.2m */
            float step_cm = (xGet_Pos(Z) < 50.0f) ? 0.225f : 0.18f;
            float lead_cm = (xGet_Pos(Z) < 50.0f) ? 24.0f  : 18.0f;
            s_takeoff_sp_cm += step_cm;
            if (s_takeoff_sp_cm > xGet_Pos(Z) + lead_cm)
                s_takeoff_sp_cm = xGet_Pos(Z) + lead_cm;
            if (s_takeoff_sp_cm > Ctrl_Alt.fClick_Height)
                s_takeoff_sp_cm = Ctrl_Alt.fClick_Height;
        }
        Ctrl_Alt.fEx_Pos[Z] = s_takeoff_sp_cm;

        if ((s_takeoff_sp_cm >= Ctrl_Alt.fClick_Height && xGet_Pos(Z) >= (Ctrl_Alt.fClick_Height - 6.0f)) ||
            (xGet_Pos(Z) >= 25.0f && Remote.fThr >= 420.0f))
        {
            Ctrl_Alt.fEx_Pos[Z] = (xGet_Pos(Z) >= 25.0f && Remote.fThr >= 420.0f)
                                  ? xGet_Pos(Z) : Ctrl_Alt.fClick_Height;
            Ctrl_Alt.Fly_State = FLYING;
            Ctrl_Alt.Ctrl_Mode = CTRL_MODE_MANUAL_HOLD;
        }
#else
        Ctrl_Alt.fEx_Pos[Z] = xGet_Pos(Z) + 20.0f;
        if (xGet_Pos(Z) >= (Ctrl_Alt.fClick_Height - 15.0f) ||
            (xGet_Pos(Z) >= 25.0f && Remote.fThr >= 420.0f))
        {
            Ctrl_Alt.fEx_Pos[Z] = (xGet_Pos(Z) >= 25.0f && Remote.fThr >= 420.0f)
                                  ? xGet_Pos(Z) : Ctrl_Alt.fClick_Height;
            Ctrl_Alt.Fly_State = FLYING;
            Ctrl_Alt.Ctrl_Mode = CTRL_MODE_MANUAL_HOLD;
        }
#endif
        break;

    case FLYING: /* 悬停/飞行：支持定高、CH1 手动升降、CH3 模式 2 自动降落、CH8 模式 3 往返 */
        if (Remote.AUX1 || xGet_Pos(Z) > Remote_Limit_Height)
        {
            Remote.AUX1 = 0;
            Remote.MissionTrig = 0;
            vMission_RoundTrip_Reset();
            s_land_cnt = 0U;
            s_land_trim = 0.0f;
            Ctrl_Alt.Fly_State = LANDING;
            Ctrl_Alt.Ctrl_Mode = CTRL_MODE_ONEKEY_LAND;
            break;
        }

#if CFG_CTRL_MODE_FRAMEWORK
        /* CH8 上升沿：在松杆定点悬停与“前飞 1m 再返回”自主模式之间切换 */
        if (Remote.MissionTrig)
        {
            Remote.MissionTrig = 0;
            if (Ctrl_Alt.Ctrl_Mode == CTRL_MODE_ROUNDTRIP_1M)
                vCtrlMode_AbortToHold();
            else
                (void)xCtrlMode_Request(CTRL_MODE_ROUNDTRIP_1M);
        }
#else
        Remote.MissionTrig = 0;
#endif

        /* 油门杆推入中位区 (>=1420) 后激活手动高度控制 */
        if (Remote.fThr >= 420.0f)
            s_thr_manual_active = 1U;

        if (!s_thr_manual_active)
        {
            svSet_Height_Ctl(true);
            Ctrl_Alt.fEx_Pos[Z] = Ctrl_Alt.fClick_Height;
            s_land_cnt = 0U;
            s_land_trim = 0.0f;
        }
        else if (Remote.fThr >= 420.0f && Remote.fThr <= 580.0f)
        {
            /* CH1 居中死区 (1420~1580)：锁定当前高度悬停 */
            svSet_Height_Ctl(true);
            s_land_cnt = 0U;
            s_land_trim = 0.0f;
        }
        else if (Remote.fThr > 580.0f)
        {
            /* CH1 上推 (>1580)：比例爬升（最高 +45 cm/s，限高 175 cm） */
            float vz_up = ((Remote.fThr - 580.0f) / 420.0f) * 45.0f;
            if (xGet_Pos(Z) >= 175.0f)
                vz_up = 0.0f;
            svSet_Height_Ctl(false);
            Ctrl_Alt.fEx_Vel[Z] = vz_up;
            Ctrl_Alt.fEx_Pos[Z] = LIMIT(xGet_Pos(Z), 15.0f, 175.0f);
            xPosZ_Pid.fE_Int = 0.0f;
            s_land_cnt = 0U;
            s_land_trim = 0.0f;
        }
        else
        {
            /* CH1 下拉 (<1420)：比例下降（近地 25cm 内柔化至 -16 cm/s，低油门触地自锁） */
            float vz_dn = -((420.0f - Remote.fThr) / 420.0f) * 38.0f;
            if (near_gnd && vz_dn < -16.0f)
                vz_dn = -16.0f;
            svSet_Height_Ctl(false);
            Ctrl_Alt.fEx_Vel[Z] = vz_dn;
            Ctrl_Alt.fEx_Pos[Z] = (xGet_Pos(Z) > 0.0f) ? xGet_Pos(Z) : 0.0f;
            xPosZ_Pid.fE_Int = 0.0f;

            if (Remote.fThr < 130.0f)
            {
                bool on_gnd;
                if (xGet_Vel(Z) > (0.5f * vz_dn))
                    s_land_trim = LIMIT(s_land_trim + 0.30f, 0.0f, 240.0f);

                on_gnd = (((rng_ok != 0U) && (rng_cm <= 8U)) ||
                          (xGet_Pos(Z) <= 18.0f && s_land_trim >= 100.0f)) &&
                         (fabsf(xGet_Vel(Z)) < 15.0f);
                if (on_gnd)
                {
                    if (++s_land_cnt >= 70U)
                        vUAV_LockWithReason(LOCK_REASON_LAND);
                }
                else if (s_land_cnt > 0U)
                {
                    s_land_cnt--;
                }
            }
            else
            {
                if (xGet_Vel(Z) > (0.5f * vz_dn))
                    s_land_trim = LIMIT(s_land_trim + 0.15f, 0.0f, 80.0f);
                s_land_cnt = 0U;
            }
        }
        break;

    case LANDING: /* 模式 2（一键自动降落）：两段缓降 (-28 -> -15 cm/s) + 卸荷触地自锁 */
    {
        float land_vz = near_gnd ? -15.0f : -28.0f;
        bool td_ok;

        Remote.AUX1 = 0;
        Remote.MissionTrig = 0;
        Ctrl_Alt.Ctrl_Mode = CTRL_MODE_ONEKEY_LAND;
        svSet_Height_Ctl(false);
        Ctrl_Alt.fEx_Vel[Z] = land_vz;
        Ctrl_Alt.fEx_Pos[Z] = (xGet_Pos(Z) > 0.0f) ? xGet_Pos(Z) : 0.0f;
        xPosZ_Pid.fE_Int = 0.0f;

        if (xGet_Vel(Z) > (0.6f * land_vz))
            s_land_trim = LIMIT(s_land_trim + (near_gnd ? 0.35f : 0.20f), 0.0f, 240.0f);

        /* 近地明显触地冲击直接停桨 */
        if (near_gnd && fabsf(xGet_Acc(Z)) > 350.0f)
        {
            vUAV_LockWithReason(LOCK_REASON_LAND);
            break;
        }

        td_ok = (((rng_ok != 0U) && (rng_cm <= 8U)) ||
                 (xGet_Pos(Z) <= 20.0f && s_land_trim >= 110.0f)) &&
                (fabsf(xGet_Vel(Z)) < 15.0f);
        if (td_ok)
        {
            if (++s_land_cnt >= 70U)
                vUAV_LockWithReason(LOCK_REASON_LAND);
        }
        else if (s_land_cnt > 0U)
        {
            s_land_cnt--;
        }
        break;
    }

    default:
        vUAV_Lock();
        break;
    }

    svSet_Height(Ctrl_Alt.fEx_Pos[Z]);
}

/* =================================== Z / XY 串级位置 PID =================================== */
/**
 * @brief Z 轴高度位置外环 + 垂直速度内环 PID（含推力饱和抗饱和与软起转积分冻结）
 */
void vHeight_PID_Ctl(void)
{
    /* 1. Z 轴位置外环 */
    if (sxGet_Height_Ctl_Mode())
    {
        vPID_Control(&xPosZ_Pid, LIMIT(xPosZ_Pid.fRef - xGet_Pos(Z), -Pos_Err_Limit, +Pos_Err_Limit));
        if (Ctrl_Alt.Fly_State == TAKE_OFF)
        {
            /* 起飞阶段冻结位置积分，防止受限或手扶时积分顶满 */
            xPosZ_Pid.fE_Int = 0.0f;
            xPosZ_Pid.fKI_Out = 0.0f;
            xPosZ_Pid.fOut = xPosZ_Pid.fKP_Out + xPosZ_Pid.fKD_Out;
        }
        xVelZ_Pid.fRef = xPosZ_Pid.fOut;
#if CFG_SMOOTH_TOF_ALTITUDE
        xVelZ_Pid.fRef = LIMIT(xVelZ_Pid.fRef, -35.0f, 38.0f);
#endif
    }
    else
    {
        xVelZ_Pid.fRef = Ctrl_Alt.fEx_Vel[Z];
    }

    /* 2. Z 轴垂直速度内环 */
    {
        float prev_int = xVelZ_Pid.fE_Int;
        float v_err = LIMIT(xVelZ_Pid.fRef - xGet_Vel(Z), -Vel_Err_Limit, +Vel_Err_Limit);
        vPID_Control(&xVelZ_Pid, v_err);
#if CFG_SMOOTH_TOF_ALTITUDE
        /* 总推力触顶或触底时条件冻结同向积分 */
        if ((Power_Ctl.uThrust >= 795U && v_err > 0.0f) ||
            (Power_Ctl.uThrust <= 105U && v_err < 0.0f))
        {
            xVelZ_Pid.fE_Int = prev_int;
            xVelZ_Pid.fKI_Out = LIMIT(xVelZ_Pid.fKi * prev_int, -xVelZ_Pid.fInt_Lim, xVelZ_Pid.fInt_Lim);
            xVelZ_Pid.fOut = xVelZ_Pid.fKP_Out + xVelZ_Pid.fKI_Out + xVelZ_Pid.fKD_Out;
        }
#else
        (void)prev_int;
#endif
    }

    /* 3. 软起转阶段冻结高度双环积分，避免未离地时预积累造成窜升 */
    if (!xMotor_IntegratorsEnabled())
    {
        xPosZ_Pid.fE_Int = 0.0f;
        xPosZ_Pid.fKI_Out = 0.0f;
        xVelZ_Pid.fE_Int = 0.0f;
        xVelZ_Pid.fKI_Out = 0.0f;
        xVelZ_Pid.fOut = xVelZ_Pid.fKP_Out + xVelZ_Pid.fKD_Out;
    }

    /* 4. 更新总推力期望（基础油门 + 速度环输出 - 降落卸荷量） */
    if (Ctrl_Alt.Fly_State == TAKE_OFF)
        vSet_Thrust(LIMIT(xVelZ_Pid.fOut, -150.0f, 180.0f) + Power_Ctl.uBase_Thrust);
    else
        vSet_Thrust(LIMIT(xVelZ_Pid.fOut, -300.0f, 300.0f) + Power_Ctl.uBase_Thrust - s_land_trim);
}

void vPosXY_PID_Ctl(void)
{
    if (sxGet_Pos_Ctl_Mode())
    {
        vPID_Control(&xPosX_Pid, LIMIT(xPosX_Pid.fRef - xGet_Pos(X), -Pos_Err_Limit, Pos_Err_Limit));
        vPID_Control(&xPosY_Pid, LIMIT(xPosY_Pid.fRef - xGet_Pos(Y), -Pos_Err_Limit, Pos_Err_Limit));
        xVelX_Pid.fRef = xPosX_Pid.fOut;
        xVelY_Pid.fRef = xPosY_Pid.fOut;
    }
    else
    {
        xVelX_Pid.fRef = Ctrl_Alt.fEx_Vel[X];
        xVelY_Pid.fRef = Ctrl_Alt.fEx_Vel[Y];
    }

    vPID_Control(&xVelX_Pid, LIMIT(xVelX_Pid.fRef - xGet_Vel(X), -Vel_Err_Limit, Vel_Err_Limit));
    vPID_Control(&xVelY_Pid, LIMIT(xVelY_Pid.fRef - xGet_Vel(Y), -Vel_Err_Limit, Vel_Err_Limit));
    vSet_Attitude(xVelY_Pid.fOut, xVelX_Pid.fOut, Remote.fYaw);
}

/* =================================== 状态接口与安全上锁 =================================== */
static void svSet_Height(float fEx_Height)
{
    xPosZ_Pid.fRef = fEx_Height;
}

void vSet_PosXY(float fEx_PosX, float fEx_PosY)
{
    xPosX_Pid.fRef = fEx_PosX;
    xPosY_Pid.fRef = fEx_PosY;
}

enum flyState xGet_FLYState(void)
{
    return Ctrl_Alt.Fly_State;
}

/**
 * @brief 原子化安全上锁并记录首次停机原因（供黑匣子记录）
 */
void vUAV_LockWithReason(LockReason_t reason)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    if (Q_Alt.Mode != LOCK && reason != LOCK_REASON_NONE)
        s_last_lock_reason = reason;
    Q_Alt.Mode = LOCK;
    Ctrl_Alt.Fly_State = GROUND;
    Ctrl_Alt.Ctrl_Mode = CTRL_MODE_MANUAL_HOLD;
    Ctrl_Alt.fEx_Pos[Z] = 0.0f;
    Ctrl_Alt.fEx_Vel[Z] = 0.0f;
    xPosZ_Pid.fRef = 0.0f;
    s_thr_manual_active = 0U;
    s_land_cnt = 0U;
    s_land_trim = 0.0f;
    s_takeoff_sp_cm = 0.0f;
    Track_path.Cnt = 5;
    if (!primask)
        __enable_irq();
}

void vUAV_Lock(void)
{
    vUAV_LockWithReason(LOCK_REASON_OTHER);
}

LockReason_t xUAV_GetLastLockReason(void)
{
    return s_last_lock_reason;
}

const char *pcUAV_LockReasonName(LockReason_t reason)
{
    switch (reason)
    {
    case LOCK_REASON_CH4:          return "CH4";
    case LOCK_REASON_RC_LOST:      return "RC_LOST";
    case LOCK_REASON_TILT:         return "TILT";
    case LOCK_REASON_IMU_FAIL:     return "IMU_FAIL";
    case LOCK_REASON_LAND:         return "LAND";
    case LOCK_REASON_AUTO_TIMEOUT: return "TIMEOUT";
    case LOCK_REASON_NAN:          return "NAN";
    case LOCK_REASON_OTHER:        return "OTHER";
    default:                       return "NONE";
    }
}

bool xReadyToFly(void)
{
    return (Q_Alt.Mode != LOCK);
}

float xGet_Angle(float fEx_PosX, float fEx_PosY)
{
    float delta_X = xGet_Pos(X) - fEx_PosX * 100;
    float delta_Y = xGet_Pos(Y) - fEx_PosY * 100;
    return atan2f(delta_Y, delta_X) * RTA;
}

/* ================================ 可扩展自主控制模式管理 ================================ */
CtrlMode_t xCtrlMode_Get(void)
{
    return Ctrl_Alt.Ctrl_Mode;
}

/**
 * @brief 请求切换自主控制模式（预留扩展入口，后续新模式统一在此注册准入检查）
 */
bool xCtrlMode_Request(CtrlMode_t mode)
{
    switch (mode)
    {
    case CTRL_MODE_MANUAL_HOLD:
        vCtrlMode_AbortToHold();
        return true;

    case CTRL_MODE_ONEKEY_TAKEOFF:
        if (Q_Alt.Mode != LOCK && Ctrl_Alt.Fly_State == GROUND)
        {
            Ctrl_Alt.Fly_State = TAKE_OFF;
            Ctrl_Alt.Ctrl_Mode = CTRL_MODE_ONEKEY_TAKEOFF;
            return true;
        }
        return false;

    case CTRL_MODE_ONEKEY_LAND:
        if (Q_Alt.Mode != LOCK && Ctrl_Alt.Fly_State != GROUND)
        {
            vMission_RoundTrip_Reset();
            s_land_cnt = 0U;
            s_land_trim = 0.0f;
            Ctrl_Alt.Fly_State = LANDING;
            Ctrl_Alt.Ctrl_Mode = CTRL_MODE_ONEKEY_LAND;
            return true;
        }
        return false;

    case CTRL_MODE_ROUNDTRIP_1M:
#if CFG_CTRL_MODE_FRAMEWORK && CFG_OPTIC_FLOW_XY_CTRL
        if (Q_Alt.Mode != LOCK &&
            Ctrl_Alt.Fly_State == FLYING &&
            xMotor_IntegratorsEnabled() &&
            xOpticFlow_IsReadyForMission())
        {
            /* 记住当前起点与航向，启动前飞 1m -> 返回起点任务 */
            vMission_RoundTrip_Start(Q_Alt.fEu[2]);
            Ctrl_Alt.Ctrl_Mode = CTRL_MODE_ROUNDTRIP_1M;
            return true;
        }
#endif
        return false;

    default:
        return false;
    }
}

/**
 * @brief 安全中止当前自主任务并平稳退回松杆定点悬停
 */
void vCtrlMode_AbortToHold(void)
{
    vMission_RoundTrip_Reset();
    if (Ctrl_Alt.Fly_State == FLYING)
        Ctrl_Alt.Ctrl_Mode = CTRL_MODE_MANUAL_HOLD;
}

const char *pcCtrlMode_Name(CtrlMode_t mode)
{
    switch (mode)
    {
    case CTRL_MODE_ONEKEY_TAKEOFF: return "TAKEOFF_1.2M";
    case CTRL_MODE_ONEKEY_LAND:    return "AUTO_LAND";
    case CTRL_MODE_ROUNDTRIP_1M:   return "ROUNDTRIP_1M";
    default:                       return "MANUAL_HOLD";
    }
}

static void svSet_Height_Ctl(bool Mode)
{
    Ctrl_Alt.Height_FLAG = Mode;
}

static bool sxGet_Height_Ctl_Mode(void)
{
    return Ctrl_Alt.Height_FLAG;
}

static void svSet_Pos_Ctl(bool Mode)
{
    Ctrl_Alt.Pos_FLAG = Mode;
}

static bool sxGet_Pos_Ctl_Mode(void)
{
    return Ctrl_Alt.Pos_FLAG;
}
