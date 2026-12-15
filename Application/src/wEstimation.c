/*******************************************************************************
 * @file    wEstimation.c
 * @brief   低空 MTF-02P 激光测距主导 + SPL06 气压计无缝切换与 IMU 垂向加速度高度融合
 ******************************************************************************/
#include <math.h>
#include "wEstimation.h"
#include "wOpticFlow.h"

/* ================================ 高度互补融合参数 ================================ */
#define TIME_CONTANST_Z 2.0f
#define K_ACC_Z         (5.0f / (TIME_CONTANST_Z * TIME_CONTANST_Z * TIME_CONTANST_Z))
#define K_VEL_Z         (3.0f / (TIME_CONTANST_Z * TIME_CONTANST_Z))
#define K_POS_Z         (3.0f / TIME_CONTANST_Z)

__Est__ EstData = {
    .fDt = 1.0f / 200.f
};

float High_Filter[3] = {0.03f, 0.02f, 0.02f};

static float    s_tof_ground_m    = 0.03f; /* 锁定态记录的激光地面零点 (m) */
static uint32_t s_tof_vel_time_ms = 0U;
static float    s_tof_vel_pos_m   = 0.0f;
static float    s_tof_vel_mps     = 0.0f;
static uint8_t  s_tof_vel_valid   = 0U;

/* =================================== 高度与垂向速度融合 =================================== */
/**
 * @brief 200Hz 高度融合：2~220cm 优先融合倾角校正后的 MTF-02P 激光测距，超量程无缝切回 SPL06
 */
void vSPL06_Fus(u16 uHz)
{
    uint16_t rng_cm = 0U;
    uint32_t rng_time_ms = 0U;
    uint8_t rng_ok;
    uint32_t primask;
    float cos_tilt;
    bool tof_ok;
    float tof_m = 0.0f;
    float meas_pos_m;
    float pos_gain, vel_gain;
    float acc_correction, vel_correction, pos_correction;
    float fDt;
    float fHeight_Err;

    if (!Q_Alt.sensor.SPL06)
        return;

    /* 1. 原子读取激光测距与时间戳，并按倾角余弦换算垂直高度 */
    primask = __get_PRIMASK();
    __disable_irq();
    rng_ok = OF_MAVLink_Bench.range_fresh;
    if (rng_ok)
    {
        rng_cm      = OF_MAVLink_Bench.range_cm;
        rng_time_ms = OF_MAVLink_Bench.range_time_ms;
    }
    if (!primask)
        __enable_irq();

    cos_tilt = cosf(Q_Alt.fEu[0] * ATR) * cosf(Q_Alt.fEu[1] * ATR);
    tof_ok   = (rng_ok != 0U) && (rng_cm >= 2U) && (rng_cm <= 220U) && (cos_tilt >= 0.75f);
    if (tof_ok)
        tof_m = (float)rng_cm * 0.01f * cos_tilt;

    /* 2. 锁定态持续刷新地面零点与气压零偏，清零高度融合状态 */
    if (Q_Alt.Mode == LOCK)
    {
        if (tof_ok && rng_cm <= 25U)
            s_tof_ground_m = tof_m;
        s_tof_vel_time_ms = rng_time_ms;
        s_tof_vel_pos_m   = 0.0f;
        s_tof_vel_mps     = 0.0f;
        s_tof_vel_valid   = 0U;
        SPL06.fSPL_Acc     = 0.0f;
        SPL06.fSPL_Acc_LPF = 0.0f;
        SPL06.fSPL_Vel_Fus = 0.0f;
        SPL06.fSPL_Pos_Fus = 0.0f;
        if (tof_ok)
            SPL06.fBias_He = SPL06.fHe;
        return;
    }

    fDt = 1.0f / (float)uHz;

    SPL06.fSPL_Acc = xDeadband_F(EstData.Est_Acc[2], 0.05f);
    vBut_LPF_First(&SPL06.fSPL_Acc, 0.2f, 1, &SPL06.fSPL_Acc_LPF);

    /* 3. 低空激光测距主导 + 测距差分垂向速度估计；失效时回退 SPL06 */
    if (tof_ok)
    {
        meas_pos_m = tof_m - s_tof_ground_m;
        if (meas_pos_m < 0.0f)
            meas_pos_m = 0.0f;

        if (rng_time_ms != s_tof_vel_time_ms)
        {
            uint32_t dt_ms = rng_time_ms - s_tof_vel_time_ms;
#if CFG_SMOOTH_TOF_ALTITUDE
            const uint32_t min_dt_ms = 35U;
            const uint32_t max_dt_ms = 250U;
            const float    v_lpf     = 0.45f;
#else
            const uint32_t min_dt_ms = 80U;
            const uint32_t max_dt_ms = 300U;
            const float    v_lpf     = 0.35f;
#endif
            if (s_tof_vel_time_ms != 0U && dt_ms >= min_dt_ms && dt_ms <= max_dt_ms)
            {
                float raw_v = LIMIT((meas_pos_m - s_tof_vel_pos_m) *
                                    (1000.0f / (float)dt_ms), -1.5f, 1.5f);
                s_tof_vel_mps += v_lpf * (raw_v - s_tof_vel_mps);
                s_tof_vel_valid   = 1U;
                s_tof_vel_time_ms = rng_time_ms;
                s_tof_vel_pos_m   = meas_pos_m;
            }
            else if (s_tof_vel_time_ms == 0U || dt_ms > max_dt_ms)
            {
                s_tof_vel_time_ms = rng_time_ms;
                s_tof_vel_pos_m   = meas_pos_m;
                s_tof_vel_mps     = 0.0f;
                s_tof_vel_valid   = 0U;
            }
        }

        /* 持续慢速对齐气压计零偏，确保超量程切换回气压计时高度不跳变 */
        SPL06.fBias_He += 0.02f * ((SPL06.fHe - meas_pos_m) - SPL06.fBias_He);
        SPL06.fSPL_Pos  = meas_pos_m;
        vel_gain = 0.06f;
        pos_gain = 0.10f;
    }
    else
    {
        s_tof_vel_valid   = 0U;
        s_tof_vel_time_ms = 0U;
        meas_pos_m = SPL06.fSPL_Pos;
        vel_gain = High_Filter[1];
        pos_gain = High_Filter[2];
    }

    /* 4. 三阶互补滤波预测与校正 */
    fHeight_Err    = LIMIT(meas_pos_m - SPL06.fSPL_Pos_Fus, -0.35f, 0.35f);
    acc_correction = High_Filter[0] * fHeight_Err * K_ACC_Z;
    vel_correction = vel_gain       * fHeight_Err * K_VEL_Z;
    pos_correction = pos_gain       * fHeight_Err * K_POS_Z;

    vPV_Dynamics(&SPL06.fSPL_Pos_Fus, &SPL06.fSPL_Vel_Fus, fDt, SPL06.fSPL_Acc_LPF);

    SPL06.fSPL_Acc_LPF += acc_correction;
    SPL06.fSPL_Vel_Fus += vel_correction;
    SPL06.fSPL_Pos_Fus += pos_correction;

    if (tof_ok && s_tof_vel_valid)
    {
#if CFG_SMOOTH_TOF_ALTITUDE
        SPL06.fSPL_Vel_Fus = 0.55f * SPL06.fSPL_Vel_Fus + 0.45f * s_tof_vel_mps;
#else
        SPL06.fSPL_Vel_Fus = 0.35f * SPL06.fSPL_Vel_Fus + 0.65f * s_tof_vel_mps;
#endif
    }
}

/* =================================== 状态估计发布与单位换算 =================================== */
void vEstimation_Task(void)
{
    EstData.Est_Acc[0] = xDeadband_F(EstData.Est_Acc[0], 0.03f);
    EstData.Est_Acc[1] = xDeadband_F(EstData.Est_Acc[1], 0.03f);
    EstData.Est_Acc[2] = xDeadband_F(EstData.Est_Acc[2], 0.03f);

    vBut_LPF_First(&EstData.Est_Acc[0], 0.1, 1, &EstData.Dead_Acc[0]);
    vBut_LPF_First(&EstData.Est_Acc[1], 0.1, 1, &EstData.Dead_Acc[1]);
    vBut_LPF_First(&EstData.Est_Acc[2], 0.1, 1, &EstData.Dead_Acc[2]);

    /* 发布融合后的 Z 轴高度与垂直速度（UWB 未启用） */
    EstData.Est_Vel[2] = SPL06.fSPL_Vel_Fus;
    EstData.Est_Pos[2] = SPL06.fSPL_Pos_Fus;
}

float xGet_Pos(int Axis)
{
    return EstData.Est_Pos[Axis] * 100; /* m -> cm */
}

float xGet_Vel(int Axis)
{
    return EstData.Est_Vel[Axis] * 100; /* m/s -> cm/s */
}

float xGet_Acc(int Axis)
{
    return EstData.Est_Acc[Axis] * 100; /* m/s^2 -> cm/s^2 */
}
