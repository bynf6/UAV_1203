/*******************************************************************************
 * @file    cPower_control.c
 * @brief   电池电压前馈解耦、0.6s 软起转、优先级退饱和混控与 Flash 环形黑匣子
 ******************************************************************************/
#include "cPower_control.h"
#include "wOpticFlow.h"

/* ============================= 内部 Flash 黑匣子与软起转参数 ============================= */
#define BLACKBOX_FLASH_ADDR ((uint32_t)0x0800FC00U) /* STM32F103C8 Page 63 (1KB) */
#define BLACKBOX_MAGIC      ((uint32_t)0xA55A5AA9U)
#define BLACKBOX_MAX_ITEMS  28U /* 8 + 28 * 24 = 680B，每 0.35s 一条覆盖约 9.8s 飞行 */

#define SPOOL_IDLE_TICKS    40U  /* 0.20s 平滑起转至怠速 MOTOR_IDLE_PWM */
#define SPOOL_TOTAL_TICKS   120U /* 0.60s 软起转总时长（随后放开积分器） */

typedef struct
{
    uint16_t ms;          /* 相对起飞时刻 (ms) */
    int16_t  roll_ddeg;   /* 姿态角 (0.1 deg) */
    int16_t  pitch_ddeg;
    int16_t  yaw_ddeg;
    int16_t  z_cm;        /* 融合高度 (cm) */
    uint8_t  range_cm;    /* 激光测距 (cm) */
    uint8_t  flags;       /* bit0..3: fly_state, 4: rp_sat, 5: yaw_sat, 6: hold, 7: flow_ok */
    uint8_t  pwm4[4];     /* uPWM[0..3] / 4 (0..250 -> 0..1000) */
    uint8_t  target_z_cm; /* 目标高度 (cm) */
    uint8_t  flow_quality;/* 光流质量 */
    int8_t   forward_cms; /* 光流前向速度 (cm/s) */
    int8_t   right_cms;   /* 光流右向速度 (cm/s) */
    uint8_t  vbat_20mv;   /* 电池电压编码：3000mV + value * 20mV */
    int8_t   vz_cms;      /* 融合垂直速度 (cm/s) */
    int8_t   vz_sp_cms;   /* 期望垂直速度 (cm/s) */
    uint8_t  thrust4;     /* 总推力 uThrust / 4 */
} BlackboxItem_t;         /* 单条 24 字节 */

typedef struct
{
    uint32_t       magic;
    uint16_t       count;
    uint8_t        lock_reason;
    uint8_t        reserved;
    BlackboxItem_t items[BLACKBOX_MAX_ITEMS];
} BlackboxLog_t; /* 总计 680 字节，位于 Page 63 (1KB) 内 */

/* =================================== 全局与私有状态 =================================== */
extern volatile TickType_t RC_LastFrameTick;
extern volatile uint8_t RC_FrameSeen;

volatile uint8_t MotorBench_StartCount;
volatile uint8_t MotorBench_StopCount;
Power_Ctl_Struct Power_Ctl;

static BlackboxLog_t g_bb_ram;
static uint8_t g_bb_active = 0U;
static uint8_t g_bb_div = 0U;
static uint8_t g_bb_head = 0U;
static uint16_t g_bb_total = 0U;
static TickType_t g_bb_start_tick = 0U;

static uint16_t s_spool_ticks = 0U;
static uint8_t s_rp_saturated = 0U;
static uint8_t s_yaw_saturated = 0U;
static float s_vbat_lpf = 0.0f;
static float s_k_bat = 1.0f;

/* =================================== 电池电压前馈解耦 =================================== */
/**
 * @brief 计算慢滤波 1S 电池电压前馈缩放系数 k_bat = clamp(V_ref / V_lpf, min, max)
 * @note  飞行中仅单向缓慢向下跟踪真实掉压，拒绝 VDDA 跌落引起的 ADC 虚高反冲；
 *        异常电压（<2.6V 或 >4.6V）自动回退 1.0
 */
float fPower_ComputeVbatScale(float vbat_raw, float *lpf_state, bool in_flight)
{
    float k;

    if (lpf_state == NULL || !isfinite(vbat_raw) || vbat_raw < 2.60f || vbat_raw > 4.60f)
        return 1.0f;

    if (*lpf_state < 2.60f || *lpf_state > 4.60f || !isfinite(*lpf_state))
    {
        *lpf_state = vbat_raw;
    }
    else if (in_flight)
    {
        if (vbat_raw < *lpf_state)
            *lpf_state += 0.01f * (vbat_raw - *lpf_state); /* 200Hz 下 tau≈0.50s 仅向下跟踪 */
    }
    else
    {
        *lpf_state += 0.02f * (vbat_raw - *lpf_state);     /* 地面/锁定态 tau≈0.25s 双向跟踪 */
    }

    k = CFG_VBAT_REF_V / (*lpf_state);
    return LIMIT(k, CFG_VBAT_K_MIN, CFG_VBAT_K_MAX);
}

float fPower_GetVbatScale(void)
{
    return s_k_bat;
}

/* =================================== Flash 环形黑匣子 =================================== */
static int16_t sClampI16(float value)
{
    if (isnan(value) || isinf(value))
        return 0;
    if (value > 32767.0f)
        return 32767;
    if (value < -32768.0f)
        return -32768;
    return (int16_t)value;
}

static void svBlackbox_SaveToFlash(LockReason_t reason)
{
    uint16_t count = (g_bb_total < BLACKBOX_MAX_ITEMS) ? g_bb_total : BLACKBOX_MAX_ITEMS;
    uint16_t start = (g_bb_total < BLACKBOX_MAX_ITEMS) ? 0U : (uint16_t)g_bb_head;
    uint32_t hdr[2];
    uint16_t k;

    /* 忽略不足 2 条的瞬时误触解锁，避免覆盖上一次有效飞行记录 */
    if (count < 2U)
        return;

    hdr[0] = BLACKBOX_MAGIC;
    hdr[1] = (uint32_t)count | (((uint32_t)reason & 0xFFU) << 16);

    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
    if (FLASH_ErasePage(BLACKBOX_FLASH_ADDR) == FLASH_COMPLETE)
    {
        if (FLASH_ProgramWord(BLACKBOX_FLASH_ADDR, hdr[0]) == FLASH_COMPLETE &&
            FLASH_ProgramWord(BLACKBOX_FLASH_ADDR + 4U, hdr[1]) == FLASH_COMPLETE)
        {
            for (k = 0U; k < count; k++)
            {
                uint16_t idx = (uint16_t)((start + k) % BLACKBOX_MAX_ITEMS);
                const uint32_t *w = (const uint32_t *)&g_bb_ram.items[idx];
                uint32_t base = BLACKBOX_FLASH_ADDR + 8U + (uint32_t)k * sizeof(BlackboxItem_t);
                uint32_t j;

                for (j = 0U; j < (sizeof(BlackboxItem_t) / 4U); j++)
                {
                    if (FLASH_ProgramWord(base + j * 4U, w[j]) != FLASH_COMPLETE)
                        break;
                }
                if (j < (sizeof(BlackboxItem_t) / 4U))
                    break;
            }
        }
    }
    FLASH_Lock();
}

void vBlackbox_PrintOnBoot(void)
{
    const BlackboxLog_t *bb = (const BlackboxLog_t *)BLACKBOX_FLASH_ADDR;
    uint16_t i;

    if (bb->magic != BLACKBOX_MAGIC || bb->count == 0U || bb->count > BLACKBOX_MAX_ITEMS)
    {
        printf("[BLACKBOX] empty\r\n");
        return;
    }

    printf("[BLACKBOX] last_flight count=%u reason=%s\r\n",
           (unsigned int)bb->count,
           pcUAV_LockReasonName((LockReason_t)bb->lock_reason));

    for (i = 0U; i < bb->count; i++)
    {
        const BlackboxItem_t *it = &bb->items[i];
        printf("[BB %02u] t=%ums rpy_ddeg=(%d,%d,%d) z=%dcm target=%ucm rng=%u q=%u vf=%d vr=%dcm/s vb=%umV vz=%d sp=%d thrust=%u flg=0x%02X pwm=(%u,%u,%u,%u)\r\n",
               (unsigned int)i,
               (unsigned int)it->ms,
               (int)it->roll_ddeg, (int)it->pitch_ddeg, (int)it->yaw_ddeg,
               (int)it->z_cm,
               (unsigned int)it->target_z_cm,
               (unsigned int)it->range_cm,
               (unsigned int)it->flow_quality,
               (int)it->forward_cms,
               (int)it->right_cms,
               3000U + (unsigned int)it->vbat_20mv * 20U,
               (int)it->vz_cms,
               (int)it->vz_sp_cms,
               (unsigned int)it->thrust4 * 4U,
               (unsigned int)it->flags,
               (unsigned int)it->pwm4[0] * 4U,
               (unsigned int)it->pwm4[1] * 4U,
               (unsigned int)it->pwm4[2] * 4U,
               (unsigned int)it->pwm4[3] * 4U);
    }
}

/* =================================== 混控状态查询与初始化 =================================== */
bool xMotor_IsRPSaturated(void)
{
    return s_rp_saturated != 0U;
}

bool xMotor_IsYawSaturated(void)
{
    return s_yaw_saturated != 0U;
}

bool xMotor_IntegratorsEnabled(void)
{
    return (s_spool_ticks >= SPOOL_TOTAL_TICKS);
}

void vInit_Power_Param(void)
{
    Power_Ctl.uBase_Thrust = MOTOR_PWM_MIN + 480;
}

/* =================================== 200Hz 动力输出主控 =================================== */
/**
 * @brief 执行软起转、倾角升力补偿、电压前馈缩放、优先级退饱和混控与黑匣子采样
 */
void vMotor_Power(void)
{
#if RC_INTEGRATION_BENCH
#if MOTOR_SINGLE_BENCH
    static uint8_t bench_button_ready = 0U;
    static uint8_t bench_started = 0U;
    static uint8_t bench_running = 0U;
    static TickType_t bench_start_tick = 0U;
    TickType_t now = xTaskGetTickCount();
    uint8_t safe_input = RC_FrameSeen &&
        (now - RC_LastFrameTick) <= pdMS_TO_TICKS(100U) &&
        Q_Alt.Mode == LOCK &&
        NRF_Rx_Buf.thr >= 900 && NRF_Rx_Buf.thr <= 1100 &&
        NRF_Rx_Buf.AUX1 <= 1500 && NRF_Rx_Buf.AUX2 <= 1500;
#elif FOUR_MOTOR_BENCH
    TickType_t now = xTaskGetTickCount();
    uint8_t safe_input = RC_FrameSeen &&
        (now - RC_LastFrameTick) <= pdMS_TO_TICKS(100U) &&
        Q_Alt.Mode != LOCK &&
        NRF_Rx_Buf.thr >= 900 && NRF_Rx_Buf.thr <= 2100;
    u16 four_pwm = 0U;
#endif
    Power_Ctl.uPWM[0] = 0;
    Power_Ctl.uPWM[1] = 0;
    Power_Ctl.uPWM[2] = 0;
    Power_Ctl.uPWM[3] = 0;
    vSet_PWM(&Power_Ctl.uPWM[0]);

#if MOTOR_SINGLE_BENCH
    if (!bench_started && safe_input && NRF_Rx_Buf.AUX3 <= 1500)
        bench_button_ready = 1U;
    if (!bench_started && bench_button_ready && safe_input && NRF_Rx_Buf.AUX3 > 1500)
    {
        bench_started = 1U;
        bench_running = 1U;
        bench_start_tick = now;
        MotorBench_StartCount++;
    }
    if (bench_running &&
        (!safe_input || NRF_Rx_Buf.AUX3 <= 1500 || (now - bench_start_tick) >= pdMS_TO_TICKS(200U)))
    {
        bench_running = 0U;
        MotorBench_StopCount++;
    }
    if (bench_running)
        vMotor_Bench_Set(MOTOR_SINGLE_BENCH_INDEX, MOTOR_SINGLE_BENCH_PWM);
#elif FOUR_MOTOR_BENCH
    if (safe_input && NRF_Rx_Buf.thr > 1050)
    {
        uint32_t thr_span = (uint32_t)(NRF_Rx_Buf.thr - 1050);
        if (thr_span > 950U)
            thr_span = 950U;
        four_pwm = (u16)((thr_span * FOUR_MOTOR_BENCH_MAX) / 950U);
    }
    Power_Ctl.uPWM[0] = four_pwm;
    Power_Ctl.uPWM[1] = four_pwm;
    Power_Ctl.uPWM[2] = four_pwm;
    Power_Ctl.uPWM[3] = four_pwm;
    vMotor_Four_Bench_Set(four_pwm);
#endif
    return;
#endif

    if (xReadyToFly() && xGet_FLYState() != GROUND)
    {
#if CFG_VBAT_FEEDFORWARD
        s_k_bat = fPower_ComputeVbatScale(Q_Alt.fVoltage, &s_vbat_lpf, true);
#else
        s_k_bat = 1.0f;
#endif
        if (s_spool_ticks < SPOOL_TOTAL_TICKS)
            s_spool_ticks++;

        if (s_spool_ticks <= SPOOL_IDLE_TICKS)
        {
            /* 阶段 1 (0~0.20s)：四路同步拉起至怠速，锁定航向并清零积分 */
            u16 idle_pwm = (u16)(((uint32_t)s_spool_ticks * (uint32_t)MOTOR_IDLE_PWM) / SPOOL_IDLE_TICKS);
            s_rp_saturated = 0U;
            s_yaw_saturated = 0U;
            Q_Alt.fEu_init[2] = Q_Alt.fEu[2];
            ResetAllPID();
            Power_Ctl.uPWM[0] = idle_pwm;
            Power_Ctl.uPWM[1] = idle_pwm;
            Power_Ctl.uPWM[2] = idle_pwm;
            Power_Ctl.uPWM[3] = idle_pwm;
            vSet_PWM(&Power_Ctl.uPWM[0]);
        }
        else
        {
            /* 阶段 2 (0.20~0.60s 软爬坡 -> 0.60s 后全闭环)：统一乘以 k_bat 维持等效电机电压恒定 */
            float cos_tilt  = LIMIT(cosf(Q_Alt.fEu[0] * ATR) * cosf(Q_Alt.fEu[1] * ATR), 0.75f, 1.0f);
            float roll_cmd  = Q_GRpid.fOut * s_k_bat;
            float pitch_cmd = Q_GPpid.fOut * s_k_bat;
            float yaw_cmd   = Q_GYpid.fOut * s_k_bat;
            float thrust_cmd = LIMIT(((float)Power_Ctl.uThrust / cos_tilt) * s_k_bat,
                                     (float)MOTOR_IDLE_PWM, MOTOR_TILT_THRUST_MAX);

            if (s_spool_ticks < SPOOL_TOTAL_TICKS)
            {
                float ramp = (float)(s_spool_ticks - SPOOL_IDLE_TICKS) /
                             (float)(SPOOL_TOTAL_TICKS - SPOOL_IDLE_TICKS);
                thrust_cmd = (float)MOTOR_IDLE_PWM + ramp * (thrust_cmd - (float)MOTOR_IDLE_PWM);
                svSet_Motor_PWM(thrust_cmd, roll_cmd * ramp, pitch_cmd * ramp, yaw_cmd * ramp);
            }
            else
            {
                svSet_Motor_PWM(thrust_cmd, roll_cmd, pitch_cmd, yaw_cmd);
            }
        }

        /* 环形黑匣子采样（200Hz / 70 ≈ 2.86Hz，每 0.35s 一条） */
        if (!g_bb_active)
        {
            g_bb_active = 1U;
            g_bb_div = 0U;
            g_bb_head = 0U;
            g_bb_total = 0U;
            g_bb_start_tick = xTaskGetTickCount();
        }
        if (g_bb_div == 0U)
        {
            BlackboxItem_t *it = &g_bb_ram.items[g_bb_head];
            uint16_t rng = 0U;
            uint8_t rng_fresh, quality, of_flags;
            int8_t forward_cms, right_cms;
            uint32_t primask = __get_PRIMASK();

            __disable_irq();
            rng_fresh = OF_MAVLink_Bench.range_fresh;
            quality   = OF_MAVLink_Bench.quality;
            if (rng_fresh)
                rng = OF_MAVLink_Bench.range_cm;
            if (!primask)
                __enable_irq();

            vOpticFlow_GetDebug(&forward_cms, &right_cms, &of_flags);

            it->ms           = (uint16_t)((xTaskGetTickCount() - g_bb_start_tick) * portTICK_PERIOD_MS);
            it->roll_ddeg    = sClampI16(Q_Alt.fEu[0] * 10.0f);
            it->pitch_ddeg   = sClampI16(Q_Alt.fEu[1] * 10.0f);
            it->yaw_ddeg     = sClampI16(Q_Alt.fEu[2] * 10.0f);
            it->z_cm         = sClampI16(xGet_Pos(Z));
            it->range_cm     = (rng_fresh && rng <= 255U) ? (uint8_t)rng : (rng_fresh ? 255U : 0U);
            it->target_z_cm  = (uint8_t)LIMIT((int16_t)Ctrl_Alt.fEx_Pos[Z], 0, 255);
            it->flow_quality = quality;
            it->forward_cms  = forward_cms;
            it->right_cms    = right_cms;
            it->vbat_20mv    = (uint8_t)LIMIT((int32_t)(Q_Alt.fVoltage * 50.0f) - 150, 0, 255);
            it->vz_cms       = (int8_t)LIMIT(xGet_Vel(Z), -127.0f, 127.0f);
            it->vz_sp_cms    = (int8_t)LIMIT(xVelZ_Pid.fRef, -127.0f, 127.0f);
            it->thrust4      = (uint8_t)((Power_Ctl.uThrust > 1000U ? 1000U : Power_Ctl.uThrust) / 4U);
            it->flags        = (uint8_t)(((uint8_t)xGet_FLYState() & 0x0FU) |
                                         (s_rp_saturated ? 0x10U : 0x00U) |
                                         (s_yaw_saturated ? 0x20U : 0x00U) | of_flags);
            it->pwm4[0]      = (uint8_t)((Power_Ctl.uPWM[0] > 1000U ? 1000U : Power_Ctl.uPWM[0]) / 4U);
            it->pwm4[1]      = (uint8_t)((Power_Ctl.uPWM[1] > 1000U ? 1000U : Power_Ctl.uPWM[1]) / 4U);
            it->pwm4[2]      = (uint8_t)((Power_Ctl.uPWM[2] > 1000U ? 1000U : Power_Ctl.uPWM[2]) / 4U);
            it->pwm4[3]      = (uint8_t)((Power_Ctl.uPWM[3] > 1000U ? 1000U : Power_Ctl.uPWM[3]) / 4U);

            g_bb_head = (uint8_t)((g_bb_head + 1U) % BLACKBOX_MAX_ITEMS);
            if (g_bb_total < 0xFFFFU)
                g_bb_total++;
        }
        if (++g_bb_div >= 70U)
            g_bb_div = 0U;
    }
    else
    {
        /* 锁定或地面待机态：先立即停桨输出 0，再将本次飞行黑匣子写入内部 Flash */
#if CFG_VBAT_FEEDFORWARD
        s_k_bat = fPower_ComputeVbatScale(Q_Alt.fVoltage, &s_vbat_lpf, false);
#else
        s_k_bat = 1.0f;
#endif
        s_spool_ticks = 0U;
        s_rp_saturated = 0U;
        s_yaw_saturated = 0U;
        ResetAllPID();
        vSet_Attitude(0, 0, 0);
        vSet_Thrust(MOTOR_PWM_MIN);
        svReset_Power();

        if (g_bb_active)
        {
            g_bb_active = 0U;
            svBlackbox_SaveToFlash(xUAV_GetLastLockReason());
        }
    }
}

/* =================================== 优先级退饱和混控 =================================== */
/**
 * @brief X 型四轴优先级退饱和混控（Roll/Pitch > Thrust > Yaw，带怠速下限）
 * @note  电机逻辑索引固定为：[0]=M4(右后 CCW), [1]=M2(右前 CW), [2]=M1(左前 CCW), [3]=M3(左后 CW)
 */
static void svSet_Motor_PWM(float thrust, float fRoll, float fPitch, float fYaw)
{
    static const float yaw_sign[4] = {-1.0f, 1.0f, -1.0f, 1.0f};
    const float idle_pwm = (float)MOTOR_IDLE_PWM;
    const float max_pwm  = (float)MOTOR_PWM_MAX;
    float rp[4];
    float min_rp, max_rp;
    float y_scale = 1.0f;
    uint8_t rp_sat = 0U;
    uint8_t yaw_sat = 0U;
    uint8_t i;

    if (fabsf(fRoll) > (float)RPY_LIMIT || fabsf(fPitch) > (float)RPY_LIMIT)
        rp_sat = 1U;
    if (fabsf(fYaw) > (float)YAW_MIX_LIMIT)
        yaw_sat = 1U;

    fRoll  = LIMIT(fRoll,  -(float)RPY_LIMIT,     (float)RPY_LIMIT);
    fPitch = LIMIT(fPitch, -(float)RPY_LIMIT,     (float)RPY_LIMIT);
    fYaw   = LIMIT(fYaw,   -(float)YAW_MIX_LIMIT, (float)YAW_MIX_LIMIT);

    rp[0] = -fRoll + fPitch;
    rp[1] = -fRoll - fPitch;
    rp[2] =  fRoll - fPitch;
    rp[3] =  fRoll + fPitch;

    min_rp = max_rp = rp[0];
    for (i = 1U; i < 4U; i++)
    {
        if (rp[i] < min_rp) min_rp = rp[i];
        if (rp[i] > max_rp) max_rp = rp[i];
    }

    /* 优先保证 Roll/Pitch 力矩完整，按超限量平移总推力 */
    if (thrust + max_rp > max_pwm)
    {
        thrust = max_pwm - max_rp;
        rp_sat = 1U;
    }
    if (thrust + min_rp < idle_pwm)
    {
        thrust = idle_pwm - min_rp;
        rp_sat = 1U;
    }

    /* 仅在 Roll/Pitch + Thrust 剩余裕度内按比例分配 Yaw */
    if (fabsf(fYaw) > 0.01f)
    {
        for (i = 0U; i < 4U; i++)
        {
            float base = thrust + rp[i];
            float dy = yaw_sign[i] * fYaw;
            float headroom = (dy > 0.0f) ? (max_pwm - base) : (base - idle_pwm);
            float s;
            if (headroom < 0.0f)
                headroom = 0.0f;
            s = headroom / fabsf(dy);
            if (s < y_scale)
                y_scale = s;
        }
        if (y_scale < 1.0f)
            yaw_sat = 1U;
        fYaw *= y_scale;
    }

    s_rp_saturated = rp_sat;
    s_yaw_saturated = yaw_sat;

    for (i = 0U; i < 4U; i++)
    {
        float out = thrust + rp[i] + yaw_sign[i] * fYaw + 0.5f;
        Power_Ctl.uPWM[i] = (u16)LIMIT((int16_t)out, MOTOR_PWM_MIN, MOTOR_PWM_MAX);
    }

    vSet_PWM(&Power_Ctl.uPWM[0]);
}

static void svReset_Power(void)
{
    Power_Ctl.uPWM[0] = MOTOR_PWM_MIN;
    Power_Ctl.uPWM[1] = MOTOR_PWM_MIN;
    Power_Ctl.uPWM[2] = MOTOR_PWM_MIN;
    Power_Ctl.uPWM[3] = MOTOR_PWM_MIN;
    vSet_PWM(&Power_Ctl.uPWM[0]);
}

void vSet_Thrust(float fThrust)
{
    Power_Ctl.uThrust = LIMIT(fThrust, MOTOR_PWM_MIN, 0.8 * Motor_PWM_Range + MOTOR_PWM_MIN);
}

void vUpdate_BaseThrust(u16 uHz)
{
    static u16 uCnt;

    if (xGet_FLYState() != FLYING)
        return;

    /* 悬停态垂直速度持续 5 秒小于 10cm/s 时，吸收油门稳态残差 */
    if (fabs(xGet_Vel(Z)) < 10.0f)
    {
        uCnt++;
        if (uCnt == uHz * 5)
        {
            uCnt = 0;
            Power_Ctl.uBase_Thrust = Power_Ctl.uThrust;
            xPosZ_Pid.fE_Int = 0;
            xVelZ_Pid.fE_Int = 0;
        }
    }
    else
    {
        uCnt = 0;
    }
}
