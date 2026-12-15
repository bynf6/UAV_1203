/*******************************************************************************
 * @file    wSystem.c
 * @brief   飞控系统初始化及 FreeRTOS 各周期核心任务实现
 ******************************************************************************/
#include "wSystem.h"

/* ================================ 私有函数与全局变量 ================================ */
static void svUAV_Param_Init(void);

/* 浮点诊断量安全缩放为定点数（越界或 NaN 时返回 INT32_MIN） */
static int32_t sBenchScale(float value, float scale)
{
    if (!(value >= -100.0f && value <= 100.0f))
        return INT32_MIN;
    return (int32_t)(value * scale);
}

static int32_t sIMUScale(float value, float scale)
{
    if (!(value >= -1000.0f && value <= 1000.0f))
        return INT32_MIN;
    return (int32_t)(value * scale);
}

volatile uint16_t RC_Cnt;
volatile TickType_t RC_LastFrameTick;
volatile uint8_t RC_FrameSeen;

extern volatile uint8_t MotorBench_StartCount;
extern volatile uint8_t MotorBench_StopCount;

SPI_TypeDef *Self_NRF_SPIx = NRF2_SPIx;

_Pixel_Flow_ Pixel_OF = {
    .fX_Data  = 0,
    .fY_Data  = 0,
    .fX_Ang   = 0,
    .fY_Ang   = 0,
    .fX_Int   = 0,
    .fY_Int   = 0,
    .fOF_PosX = 0,
    .fOF_PosY = 0
};

static void svUAV_Param_Init(void)
{
    vInit_Power_Param();
}

/* =================================== 系统初始化 =================================== */
/**
 * @brief 完成硬件驱动、滤波与 PID 参数、动力参数及 IMU 静止校准初始化
 * @return 1 成功，0 失败
 */
int xSystem_Init(void)
{
    if (!xBPS_Init())
        return 0;

    vALT_Init();        /* 姿态解算与低通滤波器初始化 */
    Set_PID_Param();    /* 姿态/高度/位置串级 PID 参数初始化 */
    svUAV_Param_Init(); /* 动力与基础油门参数初始化 */

    if (!vIMU_Offset_Init()) /* 静止采集陀螺零偏并按重力方向初始化姿态 */
        return 0;

#if CFG_VBAT_FEEDFORWARD
    vVoltage_Read(&Q_Alt.fVoltage);
#endif
    return 1;
}

/* =================================== 200Hz 主飞控环 =================================== */
/**
 * @brief 200Hz 最高优先级主循环：传感器采集、姿态/高度融合、模式状态机、安全保护与 PID 混控
 */
void vLoop_200Hz_Task(void *parameter)
{
    u32 uLastWakeTime = uGetSysTickCnt();
    u16 uBaroResetCount = 0;
    u8 uTiltCutCnt = 0;
    bool wasFlying = false;

    (void)parameter;

    while (1)
    {
        /* 1. 传感器采集与姿态/高度/光流速度估计 */
        vGetSensorData();
#if CFG_VBAT_FEEDFORWARD
        vVoltage_Read(&Q_Alt.fVoltage); /* 200Hz 读取连续 ADC 缓存供电压前馈解耦 */
#endif
        /* 所有软件 I2C 传感器访问统一收敛到 200Hz 任务中，避免总线竞争 */
        if (++uBaroResetCount >= RATE_200_HZ)
        {
            uBaroResetCount = 0;
            if (Q_Alt.sensor.SPL06)
                vReset_SPL06();
        }

        vSPL06_Fus(RATE_200_HZ);
        vEstimation_Task();
        vOpticFlow_UpdateEstimator(); /* 锁定态也持续刷新光流速度估计，便于台架观测 */

        /* 2. 遥控解析与起飞/悬停/降落状态机 */
        xRC_Data_Anl(RATE_200_HZ);
        vMode_Controller();

        /* 3. 200Hz 快速安全保护（500ms 断链 / NaN / 翻覆停机） */
        if (xReadyToFly())
        {
            TickType_t now = xTaskGetTickCount();
            TickType_t last_tick;
            uint8_t seen;

            taskENTER_CRITICAL();
            seen = RC_FrameSeen;
            last_tick = RC_LastFrameTick;
            taskEXIT_CRITICAL();

            if (!seen || (now - last_tick) > pdMS_TO_TICKS(500U))
                vUAV_LockWithReason(LOCK_REASON_RC_LOST);
        }

        if (xReadyToFly() && xGet_FLYState() != GROUND)
        {
            float ar = fabsf(Q_Alt.fEu[0]);
            float ap = fabsf(Q_Alt.fEu[1]);

            if (!isfinite(Q_Alt.fEu[0]) || !isfinite(Q_Alt.fEu[1]) || !isfinite(Q_Alt.fEu[2]) ||
                !isfinite(Q_Alt.fGy[0]) || !isfinite(Q_Alt.fGy[1]) || !isfinite(Q_Alt.fGy[2]))
            {
                uTiltCutCnt = 0;
                vUAV_LockWithReason(LOCK_REASON_NAN);
            }
            else if (ar > 60.0f || ap > 60.0f)
            {
                uTiltCutCnt = 0;
                vUAV_LockWithReason(LOCK_REASON_TILT);
            }
            else if (ar > 45.0f || ap > 45.0f)
            {
                if (++uTiltCutCnt >= 20U) /* 连续 100ms 超过 45° 判定翻覆停机 */
                {
                    uTiltCutCnt = 0;
                    vUAV_LockWithReason(LOCK_REASON_TILT);
                }
            }
            else
            {
                uTiltCutCnt = 0;
            }
        }
        else
        {
            uTiltCutCnt = 0;
        }

        /* 4. PID 闭环计算与电机混控输出 */
        if (xReadyToFly() && xGet_FLYState() != GROUND)
        {
            wasFlying = true;
            if (Q_Alt.Mode == HEIGHT)
                vPosXY_PID_Ctl();

            vHeight_PID_Ctl();
            vAttitude_PID_Ctl();
        }
        else
        {
            if (wasFlying)
            {
                ResetAllPID();
                wasFlying = false;
            }
            /* 地面/锁定态持续刷新起飞基准航向 */
            Q_Alt.fEu_init[0] = Q_Alt.fEu[0];
            Q_Alt.fEu_init[1] = Q_Alt.fEu[1];
            EstData.fFly_Yaw = Q_Alt.fEu_init[2] = Q_Alt.fEu[2];
        }

        vMotor_Power();

        vTaskDelayUntil(&uLastWakeTime, F2T(RATE_200_HZ));
    }
}

/* =================================== 辅助周期任务 =================================== */
void vLoop_50Hz_Task(void *parameter)
{
    u32 uLastWakeTime = uGetSysTickCnt();
    (void)parameter;

    while (1)
    {
        vTaskDelayUntil(&uLastWakeTime, F2T(RATE_50_HZ));
    }
}

void vLoop_25Hz_Task(void *parameter)
{
    u32 uLastWakeTime = uGetSysTickCnt();
    (void)parameter;

    while (1)
    {
        vANO_Communication(); /* 上位机数据交互 */
        vTaskDelayUntil(&uLastWakeTime, F2T(RATE_25_HZ));
    }
}

void vLoop_10Hz_Task(void *parameter)
{
    u32 uLastWakeTime = uGetSysTickCnt();
    (void)parameter;

    while (1)
    {
        /* 极端倾角备份自锁保护 */
        if (fabsf(Q_Alt.fEu[0]) > 60.0f || fabsf(Q_Alt.fEu[1]) > 60.0f)
            vUAV_LockWithReason(LOCK_REASON_TILT);

        vLED_Task();
        vTaskDelayUntil(&uLastWakeTime, F2T(RATE_10_HZ));
    }
}

/* =================================== 1Hz 监控与诊断任务 =================================== */
/**
 * @brief 1Hz 电压采样、遥控在线检测及 USART1 全量诊断信息输出
 */
void vLoop_1Hz_Task(void *parameter)
{
    u32 uLastWakeTime = uGetSysTickCnt();
    u16 uReceived;
    uint32_t last_of_bytes = 0;
    uint8_t raw_dumped = 0;

    (void)parameter;

    while (1)
    {
        /* 1. 电池电压采样与遥控失联备份检查 */
        vVoltage_Read(&Q_Alt.fVoltage);

        taskENTER_CRITICAL();
        uReceived = RC_Cnt;
        RC_Cnt = 0;
        taskEXIT_CRITICAL();

        if (uReceived == 0)
            vUAV_LockWithReason(LOCK_REASON_RC_LOST);

        /* 2. MTF-02P 光流与测距接收状态打印 */
        {
            uint32_t bytes = LC306_RX_ByteCount;
#if MTF02P_USE_PX4_MAVLINK
            OF_MAVLink_Bench_t bench;
            taskENTER_CRITICAL();
            bench = OF_MAVLink_Bench;
            OF_MAVLink_Bench.window_x_urad = 0;
            OF_MAVLink_Bench.window_y_urad = 0;
            OF_MAVLink_Bench.window_count = 0;
            OF_MAVLink_Bench.window_quality_sum = 0;
            taskEXIT_CRITICAL();
#else
            uint32_t valid, bad_sum, bad_frame, unknown, seq_gap;
            MTF02P_Sample sample;
            taskENTER_CRITICAL();
            valid = MTF02P_ParserState.valid_frame_count;
            bad_sum = MTF02P_ParserState.checksum_error_count;
            bad_frame = MTF02P_ParserState.frame_error_count;
            unknown = MTF02P_ParserState.unknown_message_count;
            seq_gap = MTF02P_ParserState.sequence_gap_count;
            sample = MTF02P_LatestSample;
            taskEXIT_CRITICAL();
#endif
            printf("[MTF02P RX] total=%lu bytes/s=%lu overflow=%lu uart_err=%lu\r\n",
                   (unsigned long)bytes,
                   (unsigned long)(bytes - last_of_bytes),
                   (unsigned long)OF_RingOverflowCount,
                   (unsigned long)OF_UART_ErrorCount);
#if MTF02P_USE_PX4_MAVLINK
            printf("[MTF02P MAV] flow=%lu range=%lu other=%lu parse_err=%lu\r\n",
                   (unsigned long)bench.flow_count,
                   (unsigned long)bench.range_count,
                   (unsigned long)bench.other_count,
                   (unsigned long)bench.parse_error_count);
            printf("[MTF02P STATUS] flow_fresh=%u range_fresh=%u test_stage=%u\r\n",
                   (unsigned int)bench.flow_fresh,
                   (unsigned int)bench.range_fresh,
                   (unsigned int)bench.test_stage);
            printf("[MTF02P WINDOW] n=%u sum_xy_urad=(%ld,%ld) avg_q=%u\r\n",
                   (unsigned int)bench.window_count,
                   (long)bench.window_x_urad,
                   (long)bench.window_y_urad,
                   bench.window_count ?
                       (unsigned int)(bench.window_quality_sum / bench.window_count) : 0U);
            if (bench.flow_fresh)
            {
                printf("[MTF02P FLOW] dt_us=%lu xy_urad=(%ld,%ld) dist_mm=%ld q=%u\r\n",
                       (unsigned long)bench.integration_time_us,
                       (long)sBenchScale(bench.integrated_x, 1000000.0f),
                       (long)sBenchScale(bench.integrated_y, 1000000.0f),
                       (long)sBenchScale(bench.distance_m, 1000.0f),
                       (unsigned int)bench.quality);
            }
            if (bench.range_fresh)
            {
                printf("[MTF02P RANGE] cm=%u orient=%u time_ms=%lu\r\n",
                       (unsigned int)bench.range_cm,
                       (unsigned int)bench.range_orientation,
                       (unsigned long)bench.range_time_ms);
            }
#else
            printf("[MTF02P FRAME] valid=%lu checksum=%lu frame_err=%lu other_id=%lu seq_gap=%lu\r\n",
                   (unsigned long)valid, (unsigned long)bad_sum,
                   (unsigned long)bad_frame, (unsigned long)unknown,
                   (unsigned long)seq_gap);
            if (valid != 0U)
            {
                printf("[MTF02P DATA] seq=%u t=%lu dist_mm=%lu tof=%u flow=(%d,%d) quality=%u status=%u\r\n",
                       (unsigned int)sample.seq, (unsigned long)sample.time_ms,
                       (unsigned long)sample.distance_mm, (unsigned int)sample.tof_status,
                       (int)sample.flow_vel_x, (int)sample.flow_vel_y,
                       (unsigned int)sample.flow_quality, (unsigned int)sample.flow_status);
            }
#endif
            last_of_bytes = bytes;
        }

        if (!raw_dumped && OF_RawCaptureCount >= 32U)
        {
            uint8_t i;
            printf("[MTF02P RAW]");
            for (i = 0; i < 32U; ++i)
                printf(" %02X", (unsigned int)OF_RawCapture[i]);
            printf("\r\n");
            raw_dumped = 1;
        }

        /* 3. IMU 姿态角、角速度与加速度打印 */
        {
            float eu[3], gy[3], ac[3];
            uint8_t i;

            taskENTER_CRITICAL();
            for (i = 0; i < 3U; ++i)
            {
                eu[i] = Q_Alt.fEu[i];
                gy[i] = Q_Alt.fGy[i];
                ac[i] = Q_Alt.fAc[i];
            }
            taskEXIT_CRITICAL();

            printf("[IMU] rpy_cdeg=(%ld,%ld,%ld) gyro_cdeg_s=(%ld,%ld,%ld) acc_mms2=(%ld,%ld,%ld)\r\n",
                   (long)sIMUScale(eu[0], 100.0f), (long)sIMUScale(eu[1], 100.0f),
                   (long)sIMUScale(eu[2], 100.0f), (long)sIMUScale(gy[0], 100.0f),
                   (long)sIMUScale(gy[1], 100.0f), (long)sIMUScale(gy[2], 100.0f),
                   (long)sIMUScale(ac[0], 1000.0f), (long)sIMUScale(ac[1], 1000.0f),
                   (long)sIMUScale(ac[2], 1000.0f));
        }

        /* 4. 遥控通道原始值与解算控制指令打印 */
        {
            int16_t thr, pitch, roll, aux1, aux2, aux3, aux4, aux5, aux6;
            int32_t cmd_roll, cmd_pitch, cmd_yaw;
            int mode, fly;

            taskENTER_CRITICAL();
            thr = NRF_Rx_Buf.thr;
            pitch = NRF_Rx_Buf.pitch;
            roll = NRF_Rx_Buf.roll;
            aux1 = NRF_Rx_Buf.AUX1;
            aux2 = NRF_Rx_Buf.AUX2;
            aux3 = NRF_Rx_Buf.AUX3;
            aux4 = NRF_Rx_Buf.AUX4;
            aux5 = NRF_Rx_Buf.AUX5;
            aux6 = NRF_Rx_Buf.AUX6;
            cmd_roll = sIMUScale(Remote.fRoll, 100.0f);
            cmd_pitch = sIMUScale(Remote.fPitch, 100.0f);
            cmd_yaw = sIMUScale(Remote.fYaw, 100.0f);
            mode = (int)Q_Alt.Mode;
            fly = (int)xGet_FLYState();
            taskEXIT_CRITICAL();

            printf("[RC BENCH] frames/s=%u mode=%d fly=%d thr=%d pitch=%d roll=%d aux1=%d aux2=%d\r\n",
                   (unsigned int)uReceived, mode, fly,
                   (int)thr, (int)pitch, (int)roll, (int)aux1, (int)aux2);
            printf("[RC CMD] aux3=%d aux4=%d aux5=%d aux6=%d roll_cdeg=%ld pitch_cdeg=%ld yaw_cdeg=%ld\r\n",
                   (int)aux3, (int)aux4, (int)aux5, (int)aux6,
                   (long)cmd_roll, (long)cmd_pitch, (long)cmd_yaw);
        }

        /* 5. 飞行状态、电池电压/补偿系数、后台光流速度与四路 PWM 打印 */
        {
            int mode, fly;
            int32_t z_cm, target_cm, vbat_mv, kbat_pct;
            int8_t of_vf, of_vr;
            uint8_t of_flg;
            float roll_mix, pitch_mix, yaw_mix;
            float yaw_outer, yaw_integral;
            uint16_t pwm[4];
            uint8_t i;

            taskENTER_CRITICAL();
            mode = (int)Q_Alt.Mode;
            fly = (int)xGet_FLYState();
            z_cm = sIMUScale(xGet_Pos(Z), 1.0f);
            target_cm = sIMUScale(Ctrl_Alt.fEx_Pos[Z], 1.0f);
            vbat_mv = sIMUScale(Q_Alt.fVoltage, 1000.0f);
            kbat_pct = sIMUScale(fPower_GetVbatScale(), 100.0f);
            vOpticFlow_GetDebug(&of_vf, &of_vr, &of_flg);
            roll_mix = Q_GRpid.fOut;
            pitch_mix = Q_GPpid.fOut;
            yaw_mix = Q_GYpid.fOut;
            yaw_outer = Q_Ypid.fOut;
            yaw_integral = Q_Ypid.fKI_Out;
            for (i = 0; i < 4U; ++i)
                pwm[i] = Power_Ctl.uPWM[i];
            taskEXIT_CRITICAL();
            (void)of_flg;

            printf("[FLIGHT BENCH] mode=%d fly=%d cmode=%u rt=%u z_cm=%ld target_cm=%ld vbat_mv=%ld kbat=%ld%% of_vf=%d of_vr=%d pwm=(%u,%u,%u,%u)\r\n",
                   mode, fly,
                   (unsigned int)xCtrlMode_Get(),
                   (unsigned int)xMission_GetRoundTripStage(),
                   (long)z_cm, (long)target_cm, (long)vbat_mv, (long)kbat_pct,
                   (int)of_vf, (int)of_vr,
                   (unsigned int)pwm[0], (unsigned int)pwm[1],
                   (unsigned int)pwm[2], (unsigned int)pwm[3]);
#if MOTOR_SINGLE_BENCH
            printf("[MOTOR BENCH] pcb_m=4 pwm=%u starts=%u stops=%u\r\n",
                   (unsigned int)MOTOR_SINGLE_BENCH_PWM,
                   (unsigned int)MotorBench_StartCount,
                   (unsigned int)MotorBench_StopCount);
#endif
            if (fly != GROUND)
            {
                printf("[PID BENCH] inner_rpy=(%ld,%ld,%ld) yaw_outer=%ld yaw_i=%ld\r\n",
                       (long)sIMUScale(roll_mix, 1.0f),
                       (long)sIMUScale(pitch_mix, 1.0f),
                       (long)sIMUScale(yaw_mix, 1.0f),
                       (long)sIMUScale(yaw_outer, 1.0f),
                       (long)sIMUScale(yaw_integral, 1.0f));
                roll_mix = LIMIT(roll_mix, -RPY_LIMIT, RPY_LIMIT);
                pitch_mix = LIMIT(pitch_mix, -RPY_LIMIT, RPY_LIMIT);
                yaw_mix = LIMIT(yaw_mix, -YAW_MIX_LIMIT, YAW_MIX_LIMIT);
                printf("[MIX BENCH] delta_m1_m2_m3_m4=(%ld,%ld,%ld,%ld)\r\n",
                       (long)sIMUScale(-roll_mix + pitch_mix - yaw_mix, 1.0f),
                       (long)sIMUScale(-roll_mix - pitch_mix + yaw_mix, 1.0f),
                       (long)sIMUScale(roll_mix - pitch_mix - yaw_mix, 1.0f),
                       (long)sIMUScale(roll_mix + pitch_mix + yaw_mix, 1.0f));
            }
        }

        /* 6. SPL06 气压原始值与高度融合状态打印 */
        {
            float he, bias_he, te, bias_te, temp_comp;
            float raw_h, baro_h, fused_h, fused_v, acc_z;

            taskENTER_CRITICAL();
            he = SPL06.fHe;
            bias_he = SPL06.fBias_He;
            te = SPL06.fTe;
            bias_te = SPL06.fBias_Te;
            temp_comp = SPL06.fSPL_Temp_Pos;
            raw_h = SPL06.fHeight;
            baro_h = SPL06.fSPL_Pos;
            fused_h = SPL06.fSPL_Pos_Fus;
            fused_v = SPL06.fSPL_Vel_Fus;
            acc_z = EstData.Est_Acc[Z];
            taskEXIT_CRITICAL();

            printf("[BARO RAW] he_cm=%ld bias_cm=%ld te_cdeg=%ld bias_te_cdeg=%ld temp_cm=%ld rel_cm=%ld\r\n",
                   (long)sIMUScale(he, 100.0f),
                   (long)sIMUScale(bias_he, 100.0f),
                   (long)sIMUScale(te, 100.0f),
                   (long)sIMUScale(bias_te, 100.0f),
                   (long)sIMUScale(temp_comp, 100.0f),
                   (long)sIMUScale(raw_h, 100.0f));
            printf("[BARO FUS] baro_cm=%ld fused_cm=%ld vel_cms=%ld acc_mms2=%ld\r\n",
                   (long)sIMUScale(baro_h, 100.0f),
                   (long)sIMUScale(fused_h, 100.0f),
                   (long)sIMUScale(fused_v, 100.0f),
                   (long)sIMUScale(acc_z, 1000.0f));
        }

        vTaskDelayUntil(&uLastWakeTime, F2T(RATE_1_HZ));
    }
}

/* =================================== 通信与传感器任务 =================================== */
/* 保留旧版非 MAVLink 遥控解析任务接口 */
void vRemote_Anl_Task(void *parameter)
{
    u32 uLastWakeTime = uGetSysTickCnt();
    (void)parameter;

    vNRF_RX_Remote(40, Self_NRF_SPIx);
    while (1)
    {
        if (nRemote_RX_Frame_Decode(NULL, Self_NRF_SPIx))
        {
            RC_Cnt++;
            xRC_Data_Anl(RATE_100_HZ);
        }
        vTaskDelayUntil(&uLastWakeTime, F2T(RATE_100_HZ));
    }
}

/* 保留集群通信任务接口 */
void vRx_Task(void *parameter)
{
    u8 Rate = RATE_25_HZ;
    (void)parameter;

    vSwarmUAV_Init(UAV_Self);
    while (1)
    {
        UAV_Self->Time++;

        if (UAV_Self->Mode == RX_MODE)
            nSwarm_RX_Frame_Decode(UAV_Self, Self_NRF_SPIx);

        xTransfer_BroadCast(UAV_Self, Self_NRF_SPIx);

        if (UAV_Self->Mode == TX_MODE && UAV_Self->Connect == Complete)
            nSwarm_TX_Frame_Encode(UAV_Self, Self_NRF_SPIx);

        if (UAV_Self->TX_Send == 5)
        {
            UAV_Self->Connect = TX_Status1;
            UAV_Self->TX_Send++;
        }

        vTaskDelayUntil(&UAV_Self->uLastWakeTime, F2T(Rate));
    }
}

/**
 * @brief 50Hz MTF-02P 光流与测距 MAVLink 解析任务
 */
void vOF_Task(void *parameter)
{
    u32 wake = uGetSysTickCnt();
#if MTF02P_USE_PX4_MAVLINK && MTF02P_BENCH_DROPOUT_TEST
    u32 bench_start = wake;
#endif
    (void)parameter;

    while (1)
    {
#if MTF02P_USE_PX4_MAVLINK && MTF02P_BENCH_DROPOUT_TEST
        if (OF_MAVLink_Bench.test_stage == 0U &&
            (uGetSysTickCnt() - bench_start) >= 5U * F2T(RATE_1_HZ))
        {
            USART_ITConfig(USART3, USART_IT_RXNE, DISABLE);
            OF_MAVLink_Bench.test_stage = 1U;
        }
        else if (OF_MAVLink_Bench.test_stage == 1U &&
                 (uGetSysTickCnt() - bench_start) >= 8U * F2T(RATE_1_HZ))
        {
            volatile uint16_t discard;
            discard = USART3->SR;
            discard = USART3->DR;
            (void)discard;
            USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);
            OF_MAVLink_Bench.test_stage = 2U;
        }
#endif
        (void)Optflow_Prase();
        vTaskDelayUntil(&wake, F2T(RATE_50_HZ));
    }
}

void vShow_HeapSize(void)
{
    PRINT_INFO("HeapSize: %d Kb\r\n", xPortGetFreeHeapSize());
}
