/*******************************************************************************
 * @file    cPID.c
 * @brief   PX4 风格姿态串级 PID、光流去旋转速度估计/外环及默认参数配置
 *
 * 机体系坐标系约定（从 Z 轴正方向俯视）：
 *           M1(左前 CCW)    机头(-X)    M2(右前 CW)
 *                 \            |            /
 *                  \           |           /
 *           左(-Y) ------------+------------ 右(+Y)
 *                  /           |           \
 *                 /            |            \
 *           M3(左后 CW)     机尾(+X)    M4(右后 CCW)
 *   - Roll > 0：右翼下倾（向右飞）；Pitch > 0：机头下倾（向前飞）
 ******************************************************************************/
#include "cPID.h"
#include "wOpticFlow.h"

/* ================================ 全局 PID 实例 ================================ */
CTRL_PID_P Q_Rpid, Q_Ppid, Q_Ypid;
CTRL_PID_P Q_GRpid, Q_GPpid, Q_GYpid;

CTRL_PID_P xPosX_Pid, xPosY_Pid, xPosZ_Pid;
CTRL_PID_P xVelX_Pid, xVelY_Pid, xVelZ_Pid;

/* ============================ 内环微分与光流估计私有状态 ============================ */
static float s_rate_last_gyro[3];
static float s_rate_d_filt[3];
static uint8_t s_rate_init[3];

#define ROLL_BODY_TRIM_DEG  (-1.8f)  /* 机体系横滚预配平（抵消起飞固定右滑，空中由光流慢积分精修） */
#define PITCH_BODY_TRIM_DEG (0.0f)   /* 机体系俯仰配平角 (正值低头向前) */

#define OF_GYRO_HIST_LEN    6U       /* 6 * 10ms = 60ms 历史缓存，对齐光流曝光与串口延迟 */
#define OF_VEL_KP_DEG       (0.065f) /* 光流速度阻尼比例增益（零滞后干脆刹停） */
#define OF_VEL_KI_DEG       (0.030f) /* 光流慢速自动配平积分增益（约 2.5s 吸收残余安装微倾） */
#define OF_TRIM_I_MAX_DEG   (3.5f)   /* 光流自动配平限幅 (deg) */
#define OF_ANGLE_MAX_DEG    (5.5f)   /* 光流外环最大叠加倾角 (deg) */
#define OF_POS_KP_DEG_CM    (0.020f) /* 位置保持比例增益 (deg/cm，柔和拉回不超调) */
#define OF_POS_ANGLE_MAX    (2.0f)   /* 位置拉回分量最大倾角 (deg) */
#define OF_MIN_RANGE_CM     (8U)     /* MTF-02P 官方最小工作距离 8cm，离地即提早介入光流制动 */
#define OF_MIN_QUALITY      (75U)    /* 有效光流最低质量门限 */

static int16_t s_of_gy_hist[OF_GYRO_HIST_LEN][2]; /* 历史角速度缓存 (cdeg/s) */
static uint8_t s_of_gy_head = 0U;
static uint8_t s_of_gy_div = 0U;
static uint32_t s_of_last_cnt = 0U;
static float s_of_vr_cms = 0.0f;     /* 机体系向右线速度滤波值 (cm/s) */
static float s_of_vf_cms = 0.0f;     /* 机体系向前线速度滤波值 (cm/s) */
static uint8_t s_of_valid = 0U;
static uint8_t s_of_hold_active = 0U;

#if CFG_OPTIC_FLOW_XY_CTRL
static float s_of_roll_i = 0.0f;     /* 光流横滚慢速自动配平角 (deg) */
static float s_of_pitch_i = 0.0f;    /* 光流俯仰慢速自动配平角 (deg) */
static float s_of_out_r_deg = 0.0f;  /* 光流外环轻度去噪状态 (tau≈15ms，无闭环相位滞后) */
static float s_of_out_p_deg = 0.0f;
static float s_of_r_blend = 1.0f;    /* 松杆后 0.25s 渐入权重 (仅防松杆瞬间猛踹，悬停态恒为 1.0) */
static float s_of_p_blend = 1.0f;
#endif
#if CFG_OPTIC_FLOW_POS_HOLD
static float s_of_pos_r_cm = 0.0f;
static float s_of_pos_f_cm = 0.0f;
static float s_of_hold_yaw = 0.0f;
static uint8_t s_of_brake_cnt = 0U;  /* 松杆后速度刹停确认计数，避免未停稳锁点回弹 */
#endif
#if CFG_CTRL_MODE_FRAMEWORK && CFG_OPTIC_FLOW_XY_CTRL
#define RT_CRUISE_SPEED_CMS   45.0f  /* 往返巡航速度 (cm/s，动作清晰干脆) */
#define RT_LAT_SPEED_MAX_CMS  25.0f  /* 侧向纠偏最大速度 (cm/s) */
#define RT_POS_KP_VEL         1.10f  /* 前向位置误差 -> 速度期望增益 (1/s) */
#define RT_LAT_KP_VEL         0.70f  /* 侧向位置误差 -> 速度期望增益 (1/s) */
#define RT_ARRIVE_TOL_CM      8.0f   /* 到位距离判定阈值 (cm) */
#define RT_ARRIVE_VEL_CMS     12.0f  /* 到位速度判定阈值 (cm/s) */
#define RT_ARRIVE_TICKS       40U    /* 连续 0.20s 满足到位条件 */
#define RT_HOLD_FAR_TICKS     300U   /* 1m 处明显停稳悬停 1.50s 后再返航 */
#define RT_HOLD_HOME_TICKS    160U   /* 回到起点停稳 0.80s 后交回常规悬停 */
#define RT_LEG_TIMEOUT_TICKS  1200U  /* 单程安全超时 6.0s */
#define RT_FLOW_LOST_TICKS    120U   /* 光流失效超 0.6s 立即中止任务 */

static uint8_t  s_rt_stage = RT_IDLE;
static uint16_t s_rt_timer = 0U;
static uint16_t s_rt_arrive_cnt = 0U;
static uint16_t s_rt_lost_cnt = 0U;
static float    s_rt_pos_f_cm = 0.0f; /* 相对起点的前向位移 (cm) */
static float    s_rt_pos_r_cm = 0.0f; /* 相对起点的侧向位移 (cm) */
static float    s_rt_yaw0 = 0.0f;     /* 按下 CH8 时锁存的机头基准航向 (deg) */
#endif

/* =================================== 内环角速度 PID =================================== */
/**
 * @brief PX4 风格角速度内环更新
 * @note  测量值微分 + 一阶低通(alpha=0.65) + D 项输出限幅 + 饱和条件抗饱和（允许退饱和）
 */
static void svRate_PID_Update(CTRL_PID_P *pid, uint8_t axis, float rate_sp, float gyro,
                              float d_lim, bool int_enabled, bool saturated)
{
    const float d_alpha = 0.65f;
    float err;
    float d_raw;

    if (pid->fDt <= 0.0f)
        return;

    err = LIMIT(rate_sp - gyro, -xOmega_Err_Limit, xOmega_Err_Limit);
    pid->fErr = err;

    /* 仅在软起转完成且未同向饱和时累加积分，避免起飞或打满时积分饱和 */
    if (int_enabled && pid->fKi > 0.0f && pid->fInt_Lim > 0.0f)
    {
        if (!saturated || (err * pid->fE_Int < 0.0f))
        {
            float int_lim = pid->fInt_Lim / pid->fKi;
            pid->fE_Int = LIMIT(pid->fE_Int + err * pid->fDt, -int_lim, int_lim);
        }
    }

    /* 对陀螺测量值求微分，消除期望阶跃引起的微分冲击 */
    if (!s_rate_init[axis])
    {
        s_rate_last_gyro[axis] = gyro;
        s_rate_d_filt[axis] = 0.0f;
        s_rate_init[axis] = 1U;
        d_raw = 0.0f;
    }
    else
    {
        d_raw = -(gyro - s_rate_last_gyro[axis]) / pid->fDt;
        s_rate_last_gyro[axis] = gyro;
    }

    s_rate_d_filt[axis] += d_alpha * (d_raw - s_rate_d_filt[axis]);
    pid->fD_err = s_rate_d_filt[axis];

    pid->fKP_Out = pid->fKp * err;
    pid->fKI_Out = LIMIT(pid->fKi * pid->fE_Int, -pid->fInt_Lim, pid->fInt_Lim);
    pid->fKD_Out = LIMIT(pid->fKd * pid->fD_err, -d_lim, d_lim);
    pid->fErr_last = err;
    pid->fOut = pid->fKP_Out + pid->fKI_Out + pid->fKD_Out;
}

/* ================================ 光流速度估计与外环补偿 ================================ */
/**
 * @brief 200Hz 更新时序对齐的陀螺去旋转光流速度估计（符合实测 PX4 坐标系）
 */
void vOpticFlow_UpdateEstimator(void)
{
    uint32_t of_cnt, of_dt_us;
    float of_ix, of_iy;
    uint16_t of_rng_cm;
    uint8_t of_q, of_f_ok, of_r_ok;
    uint32_t primask;
    float cos_tilt;
    bool of_valid;

    /* 每 10ms 记录一次滤波后角速度，对齐 MTF-02P 约 25ms 曝光与串口延迟 */
    if (++s_of_gy_div >= 2U)
    {
        s_of_gy_div = 0U;
        s_of_gy_hist[s_of_gy_head][0] = (int16_t)LIMIT(Q_Alt.fGy[0] * 100.0f, -32000.0f, 32000.0f);
        s_of_gy_hist[s_of_gy_head][1] = (int16_t)LIMIT(Q_Alt.fGy[1] * 100.0f, -32000.0f, 32000.0f);
        s_of_gy_head = (uint8_t)((s_of_gy_head + 1U) % OF_GYRO_HIST_LEN);
    }

    primask = __get_PRIMASK();
    __disable_irq();
    of_cnt    = OF_MAVLink_Bench.flow_count;
    of_dt_us  = OF_MAVLink_Bench.integration_time_us;
    of_ix     = OF_MAVLink_Bench.integrated_x;
    of_iy     = OF_MAVLink_Bench.integrated_y;
    of_q      = OF_MAVLink_Bench.quality;
    of_f_ok   = OF_MAVLink_Bench.flow_fresh;
    of_r_ok   = OF_MAVLink_Bench.range_fresh;
    of_rng_cm = OF_MAVLink_Bench.range_cm;
    if (!primask)
        __enable_irq();

    cos_tilt = cosf(Q_Alt.fEu[0] * ATR) * cosf(Q_Alt.fEu[1] * ATR);
    of_valid = (of_f_ok != 0U) && (of_r_ok != 0U) &&
               (of_q >= OF_MIN_QUALITY) &&
               (of_rng_cm >= OF_MIN_RANGE_CM) && (of_rng_cm <= 220U) &&
               (of_dt_us >= 5000U) && (of_dt_us <= 100000U) &&
               (cos_tilt >= 0.75f) &&
               isfinite(of_ix) && isfinite(of_iy);
    s_of_valid = of_valid ? 1U : 0U;

    if (of_valid)
    {
        if (of_cnt != s_of_last_cnt)
        {
            /* 取 t-30ms 与 t-20ms 角速度均值去旋转，再按倾角修正后激光高度换算线速度 */
            uint8_t idx2 = (uint8_t)((s_of_gy_head + OF_GYRO_HIST_LEN - 2U) % OF_GYRO_HIST_LEN);
            uint8_t idx3 = (uint8_t)((s_of_gy_head + OF_GYRO_HIST_LEN - 3U) % OF_GYRO_HIST_LEN);
            float gy_x_deg = 0.005f * (float)((int32_t)s_of_gy_hist[idx2][0] + (int32_t)s_of_gy_hist[idx3][0]);
            float gy_y_deg = 0.005f * (float)((int32_t)s_of_gy_hist[idx2][1] + (int32_t)s_of_gy_hist[idx3][1]);
            float dt_s = (float)of_dt_us * 1.0e-6f;
            float wx = LIMIT(of_ix / dt_s, -6.0f, 6.0f);
            float wy = LIMIT(of_iy / dt_s, -6.0f, 6.0f);
            float derot_x = wx - (gy_x_deg * ATR);
            float derot_y = wy + (gy_y_deg * ATR);
            float h_cm = LIMIT((float)of_rng_cm * cos_tilt, 8.0f, 200.0f);
            float vr = LIMIT(-derot_x * h_cm, -120.0f, 120.0f);
            float vf = LIMIT( derot_y * h_cm, -120.0f, 120.0f);

            s_of_vr_cms += 0.25f * (vr - s_of_vr_cms);
            s_of_vf_cms += 0.25f * (vf - s_of_vf_cms);

#if CFG_CTRL_MODE_FRAMEWORK && CFG_OPTIC_FLOW_XY_CTRL
            if (xCtrlMode_Get() == CTRL_MODE_ROUNDTRIP_1M && s_rt_stage != RT_IDLE)
            {
                /* 投影到按下 CH8 时的基准航向坐标系，消除飞行中偏航微漂对 1m 往返轨迹的影响 */
                float dyaw = (Q_Alt.fEu[2] - s_rt_yaw0) * ATR;
                float cos_d = cosf(dyaw);
                float sin_d = sinf(dyaw);
                float vm_f =  vf * cos_d + vr * sin_d;
                float vm_r = -vf * sin_d + vr * cos_d;
                s_rt_pos_f_cm = LIMIT(s_rt_pos_f_cm + vm_f * dt_s, -180.0f, 180.0f);
                s_rt_pos_r_cm = LIMIT(s_rt_pos_r_cm + vm_r * dt_s, -120.0f, 120.0f);
            }
            else
#endif
#if CFG_OPTIC_FLOW_XY_CTRL && CFG_OPTIC_FLOW_POS_HOLD
            if (s_of_hold_active)
            {
                if (fabsf(Remote.fRoll) <= 0.25f)
                    s_of_pos_r_cm = LIMIT(s_of_pos_r_cm + vr * dt_s, -80.0f, 80.0f);
                if (fabsf(Remote.fPitch) <= 0.25f)
                    s_of_pos_f_cm = LIMIT(s_of_pos_f_cm + vf * dt_s, -80.0f, 80.0f);
            }
#endif
            s_of_last_cnt = of_cnt;
        }
    }
    else
    {
        s_of_last_cnt = of_cnt;
        s_of_vr_cms *= 0.96f;
        s_of_vf_cms *= 0.96f;
    }
}

/**
 * @brief 计算光流外环期望倾角补偿（由 CFG_OPTIC_FLOW_XY_CTRL 控制开关）
 */
static void svOpticFlow_OuterComp(bool int_enabled, bool rp_sat, float *out_roll_deg, float *out_pitch_deg)
{
    *out_roll_deg = 0.0f;
    *out_pitch_deg = 0.0f;

    if (Ctrl_Alt.Fly_State == LANDING)
    {
        s_of_hold_active = 0U;
        vMission_RoundTrip_Reset();
#if CFG_OPTIC_FLOW_POS_HOLD
        s_of_pos_r_cm = s_of_pos_f_cm = 0.0f;
        s_of_brake_cnt = 0U;
#endif
#if CFG_OPTIC_FLOW_XY_CTRL
        s_of_roll_i = s_of_pitch_i = 0.0f;
        s_of_out_r_deg = s_of_out_p_deg = 0.0f;
        s_of_r_blend = s_of_p_blend = 1.0f;
#endif
        return;
    }

#if CFG_OPTIC_FLOW_XY_CTRL
    {
        uint16_t of_rng_cm = OF_MAVLink_Bench.range_cm;
        /* 摇杆已有 ±25 死区，只要输出 >0.25° 即视为飞手主动打杆，立刻松开旧原点绝不回拉 */
        bool roll_stick  = (fabsf(Remote.fRoll) > 0.25f);
        bool pitch_stick = (fabsf(Remote.fPitch) > 0.25f);
        bool yaw_stick   = (fabsf(Remote.fYaw) > 1.0f);
        float pos_roll_deg = 0.0f;
        float pos_pitch_deg = 0.0f;

#if CFG_CTRL_MODE_FRAMEWORK
        /* 模式 3：记住起点 -> 前飞 1m -> 停稳 -> 返回起点悬停 */
        if (xCtrlMode_Get() == CTRL_MODE_ROUNDTRIP_1M && s_rt_stage != RT_IDLE)
        {
            /* 1. 飞手打杆（俯仰/横滚 >1.5° 或偏航键）最高优先级接管，立即中止自主任务 */
            if (fabsf(Remote.fRoll) > 1.5f || fabsf(Remote.fPitch) > 1.5f || yaw_stick)
            {
                vCtrlMode_AbortToHold();
            }
            else if (!s_of_valid || of_rng_cm < 20U)
            {
                if (++s_rt_lost_cnt >= RT_FLOW_LOST_TICKS)
                    vCtrlMode_AbortToHold();
            }
            else
            {
                float dyaw = (Q_Alt.fEu[2] - s_rt_yaw0) * ATR;
                float cos_d = cosf(dyaw);
                float sin_d = sinf(dyaw);
                float vm_f =  s_of_vf_cms * cos_d + s_of_vr_cms * sin_d;
                float vm_r = -s_of_vf_cms * sin_d + s_of_vr_cms * cos_d;
                float target_f = (s_rt_stage == RT_GO_FORWARD || s_rt_stage == RT_HOLD_FAR)
                                 ? CFG_MISSION_FWD_DIST_CM : 0.0f;
                float err_f = target_f - s_rt_pos_f_cm;
                float err_r = 0.0f - s_rt_pos_r_cm;
                float vf_sp = LIMIT(RT_POS_KP_VEL * err_f, -RT_CRUISE_SPEED_CMS, RT_CRUISE_SPEED_CMS);
                float vr_sp = LIMIT(RT_LAT_KP_VEL * err_r, -RT_LAT_SPEED_MAX_CMS, RT_LAT_SPEED_MAX_CMS);
                float pitch_m = LIMIT(OF_VEL_KP_DEG * (vf_sp - vm_f), -5.0f, 5.0f);
                float roll_m  = LIMIT(OF_VEL_KP_DEG * (vr_sp - vm_r), -5.0f, 5.0f);

                s_rt_lost_cnt = 0U;
                s_rt_timer++;
                s_of_hold_active = 1U;

                /* 仅在两端停稳阶段允许微调自动配平积分，巡航阶段保持已有配平值 */
                if ((s_rt_stage == RT_HOLD_FAR || s_rt_stage == RT_HOLD_HOME) &&
                    int_enabled && !rp_sat)
                {
                    const float dt_ctrl = 1.0f / (float)RATE_200_HZ;
                    s_of_roll_i  = LIMIT(s_of_roll_i  - OF_VEL_KI_DEG * s_of_vr_cms * dt_ctrl,
                                         -OF_TRIM_I_MAX_DEG, OF_TRIM_I_MAX_DEG);
                    s_of_pitch_i = LIMIT(s_of_pitch_i - OF_VEL_KI_DEG * s_of_vf_cms * dt_ctrl,
                                         -OF_TRIM_I_MAX_DEG, OF_TRIM_I_MAX_DEG);
                }

                /* 四阶段往返状态流转 */
                switch (s_rt_stage)
                {
                case RT_GO_FORWARD:
                    if (fabsf(err_f) <= RT_ARRIVE_TOL_CM && fabsf(vm_f) <= RT_ARRIVE_VEL_CMS)
                    {
                        if (++s_rt_arrive_cnt >= RT_ARRIVE_TICKS)
                        {
                            s_rt_stage = RT_HOLD_FAR;
                            s_rt_timer = 0U;
                            s_rt_arrive_cnt = 0U;
                        }
                    }
                    else
                    {
                        s_rt_arrive_cnt = 0U;
                    }
                    if (s_rt_timer >= RT_LEG_TIMEOUT_TICKS)
                    {
                        s_rt_stage = RT_HOLD_FAR;
                        s_rt_timer = 0U;
                        s_rt_arrive_cnt = 0U;
                    }
                    break;

                case RT_HOLD_FAR:
                    if (s_rt_timer >= RT_HOLD_FAR_TICKS)
                    {
                        s_rt_stage = RT_RETURN_HOME;
                        s_rt_timer = 0U;
                        s_rt_arrive_cnt = 0U;
                    }
                    break;

                case RT_RETURN_HOME:
                    if (fabsf(err_f) <= RT_ARRIVE_TOL_CM && fabsf(vm_f) <= RT_ARRIVE_VEL_CMS)
                    {
                        if (++s_rt_arrive_cnt >= RT_ARRIVE_TICKS)
                        {
                            s_rt_stage = RT_HOLD_HOME;
                            s_rt_timer = 0U;
                            s_rt_arrive_cnt = 0U;
                        }
                    }
                    else
                    {
                        s_rt_arrive_cnt = 0U;
                    }
                    if (s_rt_timer >= RT_LEG_TIMEOUT_TICKS)
                    {
                        s_rt_stage = RT_HOLD_HOME;
                        s_rt_timer = 0U;
                        s_rt_arrive_cnt = 0U;
                    }
                    break;

                case RT_HOLD_HOME:
                    if (s_rt_timer >= RT_HOLD_HOME_TICKS)
                    {
                        /* 顺利返航并稳停：无缝交接回松杆原地定点悬停 */
                        vCtrlMode_AbortToHold();
#if CFG_OPTIC_FLOW_POS_HOLD
                        s_of_hold_active = 1U;
                        s_of_pos_r_cm = 0.0f;
                        s_of_pos_f_cm = 0.0f;
                        s_of_hold_yaw = Q_Alt.fEu[2];
#endif
                    }
                    break;

                default:
                    vCtrlMode_AbortToHold();
                    break;
                }

                /* 将起点坐标系下的期望制动/推进倾角旋回当前机体系（快速 15ms 去噪，零相位滞后） */
                {
                    float raw_p = LIMIT(pitch_m * cos_d - roll_m * sin_d + s_of_pitch_i,
                                        -OF_ANGLE_MAX_DEG, OF_ANGLE_MAX_DEG);
                    float raw_r = LIMIT(pitch_m * sin_d + roll_m * cos_d + s_of_roll_i,
                                        -OF_ANGLE_MAX_DEG, OF_ANGLE_MAX_DEG);
                    s_of_out_p_deg += 0.25f * (raw_p - s_of_out_p_deg);
                    s_of_out_r_deg += 0.25f * (raw_r - s_of_out_r_deg);
                    s_of_r_blend = 1.0f;
                    s_of_p_blend = 1.0f;
                    *out_pitch_deg = s_of_out_p_deg;
                    *out_roll_deg  = s_of_out_r_deg;
                }
                return;
            }
        }
#endif

        if (s_of_valid && int_enabled && !rp_sat && of_rng_cm >= 20U)
        {
            const float dt_ctrl = 1.0f / (float)RATE_200_HZ;
            if (!roll_stick)
            {
                s_of_roll_i = LIMIT(s_of_roll_i - OF_VEL_KI_DEG * s_of_vr_cms * dt_ctrl,
                                    -OF_TRIM_I_MAX_DEG, OF_TRIM_I_MAX_DEG);
            }
            if (!pitch_stick)
            {
                s_of_pitch_i = LIMIT(s_of_pitch_i - OF_VEL_KI_DEG * s_of_vf_cms * dt_ctrl,
                                     -OF_TRIM_I_MAX_DEG, OF_TRIM_I_MAX_DEG);
            }
        }

#if CFG_OPTIC_FLOW_POS_HOLD
        /* 先速度阻尼刹停至 <15cm/s 并稳住 0.25s 后再锁存原点，彻底消除松杆回弹过调 */
        if (Ctrl_Alt.Fly_State == FLYING && s_of_valid && int_enabled &&
            of_rng_cm >= 25U && !roll_stick && !pitch_stick && !yaw_stick)
        {
            if (!s_of_hold_active)
            {
                if (fabsf(s_of_vr_cms) < 15.0f && fabsf(s_of_vf_cms) < 15.0f)
                {
                    if (++s_of_brake_cnt >= 50U)
                    {
                        s_of_hold_active = 1U;
                        s_of_pos_r_cm = 0.0f;
                        s_of_pos_f_cm = 0.0f;
                        s_of_hold_yaw = Q_Alt.fEu[2];
                        s_of_brake_cnt = 50U;
                    }
                }
                else
                {
                    s_of_brake_cnt = 0U;
                }
            }
            else
            {
                float dyaw = Q_Alt.fEu[2] - s_of_hold_yaw;
                if (dyaw > 180.0f)
                    dyaw -= 360.0f;
                else if (dyaw < -180.0f)
                    dyaw += 360.0f;
                if (fabsf(dyaw) > 15.0f)
                {
                    s_of_pos_r_cm = 0.0f;
                    s_of_pos_f_cm = 0.0f;
                    s_of_hold_yaw = Q_Alt.fEu[2];
                }
            }

            if (s_of_hold_active)
            {
                pos_roll_deg  = LIMIT(-OF_POS_KP_DEG_CM * s_of_pos_r_cm, -OF_POS_ANGLE_MAX, OF_POS_ANGLE_MAX);
                pos_pitch_deg = LIMIT(-OF_POS_KP_DEG_CM * s_of_pos_f_cm, -OF_POS_ANGLE_MAX, OF_POS_ANGLE_MAX);
            }
        }
        else
        {
            s_of_hold_active = 0U;
            s_of_brake_cnt = 0U;
            s_of_pos_r_cm = 0.0f;
            s_of_pos_f_cm = 0.0f;
        }
#else
        (void)yaw_stick;
        s_of_hold_active = 0U;
#endif

        {
            float raw_r, raw_p;

            /* 打杆时清零渐入权重，松杆后 0.25s 线性渐入制动增益；悬停态恒为 1.0，零相位滞后 */
            if (roll_stick)
                s_of_r_blend = 0.0f;
            else if (s_of_r_blend < 1.0f)
                s_of_r_blend = LIMIT(s_of_r_blend + 0.02f, 0.0f, 1.0f);

            if (pitch_stick)
                s_of_p_blend = 0.0f;
            else if (s_of_p_blend < 1.0f)
                s_of_p_blend = LIMIT(s_of_p_blend + 0.02f, 0.0f, 1.0f);

            raw_r = LIMIT(s_of_r_blend * (-OF_VEL_KP_DEG * s_of_vr_cms + pos_roll_deg) + s_of_roll_i,
                          -OF_ANGLE_MAX_DEG, OF_ANGLE_MAX_DEG);
            raw_p = LIMIT(s_of_p_blend * (-OF_VEL_KP_DEG * s_of_vf_cms + pos_pitch_deg) + s_of_pitch_i,
                          -OF_ANGLE_MAX_DEG, OF_ANGLE_MAX_DEG);

            /* 快速 15ms 轻滤波（alpha=0.25）：不引入闭环相位滞后，避免 3s 周期前后摇晃 */
            s_of_out_r_deg += 0.25f * (raw_r - s_of_out_r_deg);
            s_of_out_p_deg += 0.25f * (raw_p - s_of_out_p_deg);
            *out_roll_deg  = s_of_out_r_deg;
            *out_pitch_deg = s_of_out_p_deg;
        }
    }
#else
    (void)int_enabled;
    (void)rp_sat;
    s_of_hold_active = 0U;
#endif
}

void vOpticFlow_GetDebug(int8_t *forward_cms, int8_t *right_cms, uint8_t *flags)
{
    *forward_cms = (int8_t)LIMIT(s_of_vf_cms, -127.0f, 127.0f);
    *right_cms   = (int8_t)LIMIT(s_of_vr_cms, -127.0f, 127.0f);
    *flags = (uint8_t)((s_of_valid ? 0x80U : 0U) |
                       (s_of_hold_active ? 0x40U : 0U));
}

bool xOpticFlow_IsReadyForMission(void)
{
    uint16_t rng_cm = OF_MAVLink_Bench.range_cm;
    return (s_of_valid != 0U) && (rng_cm >= 25U) && (rng_cm <= 200U);
}

void vMission_RoundTrip_Start(float yaw0_deg)
{
#if CFG_CTRL_MODE_FRAMEWORK && CFG_OPTIC_FLOW_XY_CTRL
    s_rt_stage = RT_GO_FORWARD;
    s_rt_timer = 0U;
    s_rt_arrive_cnt = 0U;
    s_rt_lost_cnt = 0U;
    s_rt_pos_f_cm = 0.0f;
    s_rt_pos_r_cm = 0.0f;
    s_rt_yaw0 = yaw0_deg;
#else
    (void)yaw0_deg;
#endif
}

void vMission_RoundTrip_Reset(void)
{
#if CFG_CTRL_MODE_FRAMEWORK && CFG_OPTIC_FLOW_XY_CTRL
    s_rt_stage = RT_IDLE;
    s_rt_timer = 0U;
    s_rt_arrive_cnt = 0U;
    s_rt_lost_cnt = 0U;
    s_rt_pos_f_cm = 0.0f;
    s_rt_pos_r_cm = 0.0f;
#endif
}

uint8_t xMission_GetRoundTripStage(void)
{
#if CFG_CTRL_MODE_FRAMEWORK && CFG_OPTIC_FLOW_XY_CTRL
    return s_rt_stage;
#else
    return 0U;
#endif
}

/* =================================== 姿态串级 PID 主控 =================================== */
/**
 * @brief 姿态串级 PID：外环纯 P 角度环（叠加配平与光流补偿）+ 内环抗饱和角速度环
 */
void vAttitude_PID_Ctl(void)
{
    bool int_enabled = xMotor_IntegratorsEnabled();
    bool rp_sat      = xMotor_IsRPSaturated();
    bool yaw_sat     = xMotor_IsYawSaturated();
    float of_roll_deg = 0.0f;
    float of_pitch_deg = 0.0f;

    /* 1. 获取期望姿态并叠加机体系配平与光流速度阻尼倾角 */
    vGet_Attitude(&Q_Alt.fCtrl[0], &Q_Alt.fCtrl[1], &Q_Alt.fCtrl[2]);
    svOpticFlow_OuterComp(int_enabled, rp_sat, &of_roll_deg, &of_pitch_deg);
    Q_Alt.fCtrl[0] += ROLL_BODY_TRIM_DEG + of_roll_deg;
    Q_Alt.fCtrl[1] += PITCH_BODY_TRIM_DEG + of_pitch_deg;

    /* 2. Roll/Pitch 角度外环（纯 P） */
    vPID_Control(&Q_Rpid, LIMIT((Q_Alt.fCtrl[0] - Q_Alt.fEu[0]), -xEuler_Err_Limit, xEuler_Err_Limit));
    vPID_Control(&Q_Ppid, LIMIT((Q_Alt.fCtrl[1] - Q_Alt.fEu[1]), -xEuler_Err_Limit, xEuler_Err_Limit));
    Q_Rpid.fOut = LIMIT(Q_Rpid.fOut, -RP_RATE_SP_LIMIT, RP_RATE_SP_LIMIT);
    Q_Ppid.fOut = LIMIT(Q_Ppid.fOut, -RP_RATE_SP_LIMIT, RP_RATE_SP_LIMIT);

    /* 3. Yaw 外环：有偏航指令时按速率旋转并刷新锁定航向，否则保持当前航向 */
    if (fabsf(Q_Alt.fCtrl[2]) > 1.0f)
    {
        Q_Alt.fEu_init[2] = Q_Alt.fEu[2];
        Q_Ypid.fOut = LIMIT(Q_Alt.fCtrl[2] * 8.0f, -YAW_RATE_SP_LIMIT, YAW_RATE_SP_LIMIT);
    }
    else
    {
        float fE = Q_Alt.fEu_init[2] - Q_Alt.fEu[2];
        if (!isfinite(fE))
        {
            fE = 0.0f;
        }
        else
        {
            fE = fmodf(fE + 180.0f, 360.0f);
            if (fE < 0.0f)
                fE += 360.0f;
            fE -= 180.0f;
        }
        vPID_Control(&Q_Ypid, LIMIT(fE, -xEuler_Err_Limit, xEuler_Err_Limit));
        Q_Ypid.fOut = LIMIT(Q_Ypid.fOut, -YAW_RATE_SP_LIMIT, YAW_RATE_SP_LIMIT);
    }

    /* 4. 三轴角速度内环（滤波测量微分 + 饱和抗积分饱和） */
    svRate_PID_Update(&Q_GRpid, 0U, Q_Rpid.fOut, Q_Alt.fGy[0], 120.0f, int_enabled, rp_sat);
    svRate_PID_Update(&Q_GPpid, 1U, Q_Ppid.fOut, Q_Alt.fGy[1], 120.0f, int_enabled, rp_sat);
    svRate_PID_Update(&Q_GYpid, 2U, Q_Ypid.fOut, Q_Alt.fGy[2], 60.0f,  int_enabled, yaw_sat);
}

void vGet_Attitude(float *fR, float *fP, float *fY)
{
    if (Q_Alt.Mode == NORMAL)
    {
        /* 无头模式：按起飞航向差分解期望倾角到机体系 Roll/Pitch */
        float yawRad = (Q_Alt.fEu[2] - Q_Alt.fEu_init[2]) * ATR;
        float cosYaw = cosf(yawRad);
        float sinYaw = sinf(yawRad);
        *fR = sinYaw * Q_Ppid.fRef + cosYaw * Q_Rpid.fRef;
        *fP = cosYaw * Q_Ppid.fRef - sinYaw * Q_Rpid.fRef;
    }
    else
    {
        /* 有头模式：直接输出机体系姿态期望 */
        *fR = Q_Rpid.fRef;
        *fP = Q_Ppid.fRef;
    }
    *fY = Q_Ypid.fRef;
}

void vSet_Attitude(float fRoll, float fPitch, float fYaw)
{
    /* 200Hz 轻度一阶平滑 (tau≈60ms)，推杆响应清晰利落、回中平顺 */
    Q_Rpid.fRef = 0.92f * Q_Rpid.fRef + 0.08f * (-fRoll);
    Q_Ppid.fRef = 0.92f * Q_Ppid.fRef + 0.08f * (+fPitch);
    Q_Ypid.fRef = 0.90f * Q_Ypid.fRef + 0.10f * (+fYaw);
}

/* =================================== PID 状态复位与参数配置 =================================== */
void ResetAllPID(void)
{
    vPid_Reset(&Q_Rpid);
    vPid_Reset(&Q_Ppid);
    vPid_Reset(&Q_Ypid);

    vPid_Reset(&Q_GRpid);
    vPid_Reset(&Q_GPpid);
    vPid_Reset(&Q_GYpid);

    vPid_Reset(&xPosZ_Pid);
    vPid_Reset(&xPosX_Pid);
    vPid_Reset(&xPosY_Pid);

    vPid_Reset(&xVelZ_Pid);
    vPid_Reset(&xVelX_Pid);
    vPid_Reset(&xVelY_Pid);

    s_rate_last_gyro[0] = s_rate_last_gyro[1] = s_rate_last_gyro[2] = 0.0f;
    s_rate_d_filt[0]    = s_rate_d_filt[1]    = s_rate_d_filt[2]    = 0.0f;
    s_rate_init[0]      = s_rate_init[1]      = s_rate_init[2]      = 0U;

    /* 保留光流后台速度估计与陀螺延迟缓存，仅清零控制积分与定点标志 */
#if CFG_OPTIC_FLOW_XY_CTRL
    s_of_roll_i = 0.0f;
    s_of_pitch_i = 0.0f;
    s_of_out_r_deg = 0.0f;
    s_of_out_p_deg = 0.0f;
    s_of_r_blend = 1.0f;
    s_of_p_blend = 1.0f;
#endif
#if CFG_OPTIC_FLOW_POS_HOLD
    s_of_pos_r_cm = 0.0f;
    s_of_pos_f_cm = 0.0f;
    s_of_brake_cnt = 0U;
#endif
    s_of_hold_active = 0U;
    vMission_RoundTrip_Reset();
}

void vPid_Reset(CTRL_PID_P *pid)
{
    pid->fErr      = 0.0f;
    pid->fErr_last = 0.0f;
    pid->fD_err    = 0.0f;
    pid->fE_Int    = 0.0f;
    pid->fKP_Out   = 0.0f;
    pid->fKI_Out   = 0.0f;
    pid->fKD_Out   = 0.0f;
}

void Set_PID_Param(void)
{
    const float dt = 1.0f / (float)RATE_200_HZ;

    ResetAllPID();

    /* 1. 姿态角度外环（纯 P，避免双积分饱和） */
    Q_Rpid.fKp = 5.8f; Q_Rpid.fKi = 0.0f; Q_Rpid.fKd = 0.0f; Q_Rpid.fDt = dt; Q_Rpid.fInt_Lim = 0.0f;
    Q_Ppid.fKp = 5.8f; Q_Ppid.fKi = 0.0f; Q_Ppid.fKd = 0.0f; Q_Ppid.fDt = dt; Q_Ppid.fInt_Lim = 0.0f;
    Q_Ypid.fKp = 3.5f; Q_Ypid.fKi = 0.0f; Q_Ypid.fKd = 0.0f; Q_Ypid.fDt = dt; Q_Ypid.fInt_Lim = 0.0f;

    /* 2. 姿态角速度内环（适配 1S 有刷空心杯减速齿轮响应；放大 Yaw 积分吸收四路齿轮扭矩不平衡） */
    Q_GRpid.fKp = 1.15f; Q_GRpid.fKi = 0.08f; Q_GRpid.fKd = 0.06f; Q_GRpid.fDt = dt; Q_GRpid.fInt_Lim = 80.0f;
    Q_GPpid.fKp = 1.15f; Q_GPpid.fKi = 0.08f; Q_GPpid.fKd = 0.06f; Q_GPpid.fDt = dt; Q_GPpid.fInt_Lim = 80.0f;
    Q_GYpid.fKp = 4.50f; Q_GYpid.fKi = 0.60f; Q_GYpid.fKd = 0.02f; Q_GYpid.fDt = dt; Q_GYpid.fInt_Lim = 130.0f;

    /* 3. XY 水平位置/速度环（预留 HEIGHT 模式使用） */
    xPosX_Pid.fKp = 1.48f;  xPosX_Pid.fKi = 0.051f; xPosX_Pid.fKd = 0.00251f; xPosX_Pid.fDt = dt; xPosX_Pid.fInt_Lim = xInt_Limit;
    xPosY_Pid.fKp = 1.48f;  xPosY_Pid.fKi = 0.051f; xPosY_Pid.fKd = 0.00251f; xPosY_Pid.fDt = dt; xPosY_Pid.fInt_Lim = xInt_Limit;
    xVelX_Pid.fKp = 0.046f; xVelX_Pid.fKi = 0.005f; xVelX_Pid.fKd = 0.002f;   xVelX_Pid.fDt = dt; xVelX_Pid.fInt_Lim = xInt_Limit;
    xVelY_Pid.fKp = 0.46f;  xVelY_Pid.fKi = 0.005f; xVelY_Pid.fKd = 0.002f;   xVelY_Pid.fDt = dt; xVelY_Pid.fInt_Lim = xInt_Limit;

    /* 4. Z 轴定高串级 PID */
#if CFG_SMOOTH_TOF_ALTITUDE
    /* 外环纯 P（抑制双积分超调）+ 内环积分（快速自适应电池差异，干脆起飞并精准锁高） */
    xPosZ_Pid.fKp = 1.05f; xPosZ_Pid.fKi = 0.0f;  xPosZ_Pid.fKd = 0.0f;    xPosZ_Pid.fDt = dt; xPosZ_Pid.fInt_Lim = 0.0f;
    xVelZ_Pid.fKp = 1.05f; xVelZ_Pid.fKi = 0.45f; xVelZ_Pid.fKd = 0.010f;  xVelZ_Pid.fDt = dt; xVelZ_Pid.fInt_Lim = 110.0f;
#else
    xPosZ_Pid.fKp = 0.78f; xPosZ_Pid.fKi = 0.080f; xPosZ_Pid.fKd = 0.02f;  xPosZ_Pid.fDt = dt; xPosZ_Pid.fInt_Lim = xInt_Limit;
    xVelZ_Pid.fKp = 0.92f; xVelZ_Pid.fKi = 0.095f; xVelZ_Pid.fKd = 0.01f;  xVelZ_Pid.fDt = dt; xVelZ_Pid.fInt_Lim = xInt_Limit;
#endif
}
