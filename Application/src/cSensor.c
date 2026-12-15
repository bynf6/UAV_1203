/*******************************************************************************
 * @file    cSensor.c
 * @brief   MPU6050/SPL06 传感器采集、Mahony 互补姿态解算、开机静止零偏校准与 LED 指示
 ******************************************************************************/
#include <math.h>
#include "wEstimation.h"
#include "cSensor.h"

/* =================================== 全局与私有状态 =================================== */
float fEBDCM[3][3]; /* 机体系到世界系旋转矩阵 */
QUAV_ALT_P Q_Alt;   /* 飞控姿态与传感器状态总结构体 */
_SPL06_ SPL06;      /* SPL06 气压计数据结构体 */
int LED_flag = 0;
int LED_cnt = 0;

float fM[3] = {0, 0, 0}; /* 无磁力计时的空磁矢量 */

static u8 uSPL06_Cnt = 0;
static float fPre_Read, fTemp_Read;
static float sfGy_Int_E[3]; /* Mahony 互补滤波角速度积分误差 */

static short ssGy[3], ssAcc[3], ssMag[3];
static float sfGy[3], sfAcc[3], sfMag[3];
static float sfGy_D1[3], sfAcc_D1[3], sfMag_D1[3];
static float sfGy_D2[3], sfAcc_D2[3], sfMag_D2[3];
static float sfAcc_Bias[3], sfGy_Bias[3];
static float sfBF_P[5]; /* 二阶 Butterworth 低通滤波器系数 */

static QUAV_CF_P Q_Cf = {
    .fKp = 1.0f,
    .fKi = 0.05f,
    .fDt = 1.0f / RATE_200_HZ
};

/* =================================== 200Hz 传感器与姿态解算 =================================== */
/**
 * @brief 读取六轴 IMU 与气压计，完成去偏、二阶低通滤波与 Mahony 四元数姿态更新
 */
void vGetSensorData(void)
{
    QUAV_CF_P qCfRun = Q_Cf;
    static u8 suImuFailCnt = 0;

    /* 锁定态提高加速度修正带宽以快速收敛；飞行态降低 Kp 抑制桨叶振动干扰 */
    qCfRun.fKp = (Q_Alt.Mode == LOCK) ? 2.0f : 0.8f;
    qCfRun.fKi = 0.02f;

    /* 1. 读取 MPU6050 六轴数据（连续 20 次失败触发 IMU_FAIL 保护上锁） */
    if (Q_Alt.sensor.MPU6050)
    {
        if (uMPU6050_Get_Acc(ssAcc) != 1 || uMPU6050_Get_Gyro(ssGy) != 1)
        {
            if (xReadyToFly() && ++suImuFailCnt >= 20U)
                vUAV_LockWithReason(LOCK_REASON_IMU_FAIL);
            return;
        }
        suImuFailCnt = 0;

        vGet_Gy_Acc(ssAcc, ssGy, sfAcc, sfGy);
        vData_Bias_Movf(sfAcc, sfAcc_Bias, 3);
        vData_Bias_Movf(sfGy, sfGy_Bias, 3);
        vBut_LPF_O(sfAcc, sfAcc_D1, sfAcc_D2, sfBF_P, 3, Q_Alt.fAc);
        vBut_LPF_O(sfGy,  sfGy_D1,  sfGy_D2,  sfBF_P, 3, Q_Alt.fGy);
    }

    /* 2. 可选磁力计读取 */
    if (Q_Alt.sensor.QMC5883L)
    {
        uxQMC5883L_Get_Mag(ssMag);
        vGet_Mag(ssMag, sfMag);
        vBut_LPF_O(sfMag, sfMag_D1, sfMag_D2, sfBF_P, 3, Q_Alt.fMa);
    }

    /* 3. SPL06 气压计 25Hz 降频读取 */
    if (Q_Alt.sensor.SPL06)
    {
        uSPL06_Cnt++;
        if (uSPL06_Cnt % (RATE_200_HZ / RATE_25_HZ) == 0)
        {
            if (vSPL06_Get_PT(&fPre_Read, &fTemp_Read))
                vSPL06_Task(RATE_25_HZ);
        }
    }

    /* 4. Mahony 互补滤波更新姿态四元数（无磁力计时对偏航陀螺加死区抑制静漂） */
    if (Q_Alt.sensor.QMC5883L)
    {
        vMahony_Comp_F(Q_Alt.fGy, Q_Alt.fAc, Q_Alt.fMa, qCfRun, sfGy_Int_E, Q_Alt.fQ);
    }
    else
    {
        Q_Alt.fGy[2] = xDeadband_F(Q_Alt.fGy[2], 0.35f);
        vMahony_Comp_F(Q_Alt.fGy, Q_Alt.fAc, fM, qCfRun, sfGy_Int_E, Q_Alt.fQ);
    }

    /* 四元数半球规范化，保证符号连续 */
    if (Q_Alt.fQ[3] < 0.0f)
    {
        Q_Alt.fQ[0] = -Q_Alt.fQ[0];
        Q_Alt.fQ[1] = -Q_Alt.fQ[1];
        Q_Alt.fQ[2] = -Q_Alt.fQ[2];
        Q_Alt.fQ[3] = -Q_Alt.fQ[3];
    }

    vQuatToEBDCM(Q_Alt.fQ, fEBDCM);
    vEBDCMToEuler(fEBDCM, Q_Alt.fEu);
    vBodyToWorld(fEBDCM, Q_Alt.fAc, EstData.Est_Acc);
}

/* =================================== 25Hz 气压计解算 =================================== */
void vSPL06_Task(u16 uHz)
{
    SPL06.dt = 1.0f / (float)uHz;
    xSPL06_Get_Data(fPre_Read, fTemp_Read, &SPL06, 0);

    /* SPL06 驱动内部已完成温度补偿，不再叠加冗余线性温补项 */
    SPL06.fSPL_Temp_Pos = 0.0f;
    SPL06.fHeight = SPL06.fHe - SPL06.fBias_He;
    vBut_LPF_First(&SPL06.fHeight, 0.7, 1, &SPL06.fHeight_LPF);

    SPL06.fVel = (SPL06.fHeight_LPF - SPL06.fOld_Height) / SPL06.dt;
    vBut_LPF_First(&SPL06.fVel, 0.2, 1, &SPL06.fSPL_Vel_LPF);
    SPL06.fOld_Height = SPL06.fHeight_LPF;

    SPL06.fSPL_Pos = SPL06.fHeight_LPF;
    SPL06.fSPL_Vel = SPL06.fSPL_Vel_LPF;
}

/* =================================== 开机静止零偏校准 =================================== */
/**
 * @brief 开机 200Hz 静止采集 500 点计算陀螺零偏，结合芯片加速度球面拟合零偏按重力初始化姿态
 * @return true 校准完成，false I2C 持续读取失败
 */
bool vIMU_Offset_Init(void)
{
    u16 Offset_Cnt = 0;
    u16 Failed_Reads = 0;
    u16 Move_Warn_Cnt = 0;

    sfAcc_Bias[0] = sfAcc_Bias[1] = sfAcc_Bias[2] = 0.0f;
    sfGy_Bias[0]  = sfGy_Bias[1]  = sfGy_Bias[2]  = 0.0f;
    sfGy_Int_E[0] = sfGy_Int_E[1] = sfGy_Int_E[2] = 0.0f;

    while (!xOffset_Ready())
    {
        if (uMPU6050_Get_Acc(ssAcc) != 1 || uMPU6050_Get_Gyro(ssGy) != 1)
        {
            if (++Failed_Reads >= RATE_200_HZ * 5U)
                return false;
            vDelay_ms(5);
            continue;
        }
        Failed_Reads = 0;

        if (Q_Alt.sensor.QMC5883L)
        {
            uxQMC5883L_Get_Mag(ssMag);
            vGet_Mag(ssMag, sfMag);
        }

        vGet_Gy_Acc(ssAcc, ssGy, sfAcc, sfGy);

        /* 静止检测：校准期间若机身晃动则重置重采，防止带入错误零偏 */
#if CFG_STRICT_IMU_BOOT_CAL
        if (Offset_Cnt >= 10U &&
            (fabsf(sfGy[0] - sfGy_Bias[0]) > 4.0f ||
             fabsf(sfGy[1] - sfGy_Bias[1]) > 4.0f ||
             fabsf(sfGy[2] - sfGy_Bias[2]) > 4.0f ||
             fabsf(sfAcc[0] - sfAcc_Bias[0]) > 0.80f ||
             fabsf(sfAcc[1] - sfAcc_Bias[1]) > 0.80f ||
             fabsf(sfAcc[2] - sfAcc_Bias[2]) > 0.80f))
#else
        if (Offset_Cnt >= 10U &&
            (fabsf(sfGy[0] - sfGy_Bias[0]) > 10.0f ||
             fabsf(sfGy[1] - sfGy_Bias[1]) > 10.0f ||
             fabsf(sfGy[2] - sfGy_Bias[2]) > 10.0f))
#endif
        {
            Offset_Cnt = 0;
            sfAcc_Bias[0] = sfAcc_Bias[1] = sfAcc_Bias[2] = 0.0f;
            sfGy_Bias[0]  = sfGy_Bias[1]  = sfGy_Bias[2]  = 0.0f;
            if ((Move_Warn_Cnt++ % 200U) == 0U)
                printf("[IMU CAL] moving, keep aircraft flat and still...\r\n");
            vDelay_ms(5);
            continue;
        }

        Offset_Cnt++;
        vLarge_Num_F(sfAcc_Bias, sfAcc, 1.0f / Offset_Cnt, 3);
        vLarge_Num_F(sfGy_Bias,  sfGy,  1.0f / Offset_Cnt, 3);

        if (Offset_Cnt == CONTROL_DELAY)
        {
            /* 扣除 5 姿态球面拟合标定得到的本板 MPU6050 芯片固有加速度零偏 (m/s^2) */
            static const float kAccChipBias[3] = {-0.838f, -0.187f, -0.252f};
            float avgAcc[3];

            avgAcc[0] = sfAcc_Bias[0] - kAccChipBias[0];
            avgAcc[1] = sfAcc_Bias[1] - kAccChipBias[1];
            avgAcc[2] = sfAcc_Bias[2] - kAccChipBias[2];

            sfAcc_Bias[0] = kAccChipBias[0];
            sfAcc_Bias[1] = kAccChipBias[1];
            sfAcc_Bias[2] = kAccChipBias[2];

            Q_Alt.sensor.QMC5883L ? vQuat_Init(avgAcc, sfMag, Q_Alt.fQ)
                                  : vQuat_Init(avgAcc, fM,    Q_Alt.fQ);
            vQuatToEuler(Q_Alt.fQ, Q_Alt.fEu);

            printf("Ground UAV Attitude [%4.2f,%4.2f,%4.2f] (gravity)\r\n",
                   Q_Alt.fEu[0], Q_Alt.fEu[1], Q_Alt.fEu[2]);

            if (Q_Alt.sensor.SPL06)
                vReset_SPL06();

            Q_Alt.uFly_F = 1;
            printf("uFly_F ready\r\n");
            vBlackbox_PrintOnBoot();
        }
        vDelay_ms(5);
    }
    return true;
}

void vReset_SPL06(void)
{
    if (Q_Alt.Mode != LOCK)
        return;

    if (vSPL06_Get_PT(&fPre_Read, &fTemp_Read))
    {
        SPL06.fBias_He = xSPL06_Get_Data(fPre_Read, fTemp_Read, &SPL06, 0);
        SPL06.fBias_Te = SPL06.fTe;
    }
}

void vALT_Init(void)
{
    Q_Alt.uFly_F = 0;
    vUAV_Lock();
    vBut_LPF_Par_Set(RATE_200_HZ, BLPF_CUT_F, sfBF_P);
}

bool xOffset_Ready(void)
{
    return (Q_Alt.uFly_F != 0);
}

/* =================================== 10Hz LED 状态指示 =================================== */
void vLED_Task(void)
{
    static int j = 0, last_j = 0;

    if (Get_PID[0] == 1 && Get_PID[1] == 1)
    {
        if (LED_flag != 2 && LED_flag != 1)
        {
            LED_flag = 1;
            LED1_ON(); LED2_ON(); LED3_OFF(); LED4_OFF();
            LED_cnt = 0;
        }
        if (LED_cnt == 3)
        {
            LED_cnt = 0;
            if (++j == 4)
            {
                j = 0;
                LED_flag = 0;
                Get_PID[0] = 0;
                Get_PID[1] = 0;
                LED_ON();
            }
        }
    }
    else if (Get_PID[2] == 1 && Get_PID[3] == 1)
    {
        if (LED_flag != 2 && LED_flag != 1)
        {
            LED_flag = 2;
            LED1_OFF(); LED2_ON(); LED3_ON(); LED4_OFF();
            LED_cnt = 0;
        }
        if (LED_cnt == 3)
        {
            LED_cnt = 0;
            if (++j == 4)
            {
                j = 0;
                LED_flag = 0;
                Get_PID[2] = 0;
                Get_PID[3] = 0;
                LED_ON();
            }
        }
    }
    else if (Q_Alt.Mode == LOCK)
    {
        /* 锁定态：四灯依次流水 */
        LED_flag = 0;
        LED_OFF();
        if (LED_cnt == 1)      LED1_Toggle();
        else if (LED_cnt == 2) LED2_Toggle();
        else if (LED_cnt == 3) LED3_Toggle();
        else if (LED_cnt == 4) LED4_Toggle();
        else                   LED_cnt = 0;
    }
    else if (Q_Alt.Mode == NORMAL)
    {
        /* 解锁姿态模式：执行自主往返任务时四灯规律闪烁提示，普通悬停四灯常亮 */
        if (xCtrlMode_Get() == CTRL_MODE_ROUNDTRIP_1M)
        {
            if (LED_flag != 6)
            {
                LED_flag = 6;
                LED_ON();
                LED_cnt = 0;
            }
            if (LED_cnt >= 3)
            {
                LED_TOGGLE();
                LED_cnt = 0;
            }
        }
        else if (LED_flag != 2 && LED_flag != 1 && LED_flag != 3)
        {
            LED_flag = 3;
            LED_ON();
            LED_cnt = 0;
        }
    }
    else if (Q_Alt.Mode == HEIGHT)
    {
        /* 解锁定高模式：四灯同步快闪 */
        if (LED_flag != 2 && LED_flag != 1 && LED_flag != 4)
        {
            LED_flag = 4;
            LED_OFF();
            LED_cnt = 0;
        }
        if (LED_cnt == 2)
        {
            LED_TOGGLE();
            LED_cnt = 0;
        }
    }
    else if (Q_Alt.Mode == TRACKING)
    {
        if (LED_flag != 2 && LED_flag != 1 && LED_flag != 5)
        {
            LED_flag = 5;
            LED_OFF();
        }
        if (LED_cnt == 10)
        {
            LED_TOGGLE();
            LED_cnt = 0;
        }
    }
    else
    {
        vTaskDelay(100);
    }

    if (j != last_j)
    {
        last_j = j;
        LED_TOGGLE();
    }

    LED_cnt++;
}
