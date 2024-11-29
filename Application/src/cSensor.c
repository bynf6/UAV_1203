/**************************************************************************
    @file    wEstimation.c 实现传感器的读取及相关状态估计
    @version V2.0
    @date    2023.3.21

    载体坐标系选用东北天(ENU)，东为x，北为y，天为z，北向为机头
    绕各轴旋转,逆时针为正方向，x轴：俯仰角，y轴：横滚角，z轴：偏航角
    世界坐标系n，载体坐标系b
    b绕ZXY轴旋转得到n

**************************************************************************/
#include <math.h>

#include "wEstimation.h"
#include "cSensor.h"

/*-------------------------------------------------------------------------------*/
float fEBDCM[3][3]; // 旋转矩阵，从机体坐标系到世界坐标系
QUAV_ALT_P Q_Alt;    // 无人机姿态参数
_SPL06_ SPL06;       // 气压计结构体
int LED_flag = 0;
int LED_cnt = 0;
/*-------------------------------------------------------------------------------*/
static u8 uSPL06_Cnt = 0;           // 气压计读取数据计数
static float fPre_Read, fTemp_Read; // 读取气压值，温度值

static float sfGy_Int_E[3]; // 角速度校正误差的积分，互补滤波器中使用

// 机体坐标系下,9轴数据
float fM[3] = {0, 0, 0};
static short ssGy[3], ssAcc[3], ssMag[3];          // 原始数据
static float sfGy[3], sfAcc[3], sfMag[3];          // 真实数据
static float sfGy_D1[3], sfAcc_D1[3], sfMag_D1[3]; // 上一刻输出
static float sfGy_D2[3], sfAcc_D2[3], sfMag_D2[3]; // 上两刻输出
static float sfAcc_Bias[3], sfGy_Bias[3];          // 零点偏差数据,全局变量默认值为0

static float sfBF_P[5]; // 二阶Butterworth滤波器参数

// 互补滤波器控制参数
static QUAV_CF_P Q_Cf = {
    .fKp = 1.0f,
    .fKi = 0.05f,
    .fDt = 1.0f / RATE_200_HZ

};

/**
 * @brief  获取机体坐标系下9轴数据(三轴加速度，角速度，磁力计)和气压计数据
 *          解算得到旋转矩阵、欧拉角和世界坐标系下的加速度
 *
 */
void vGetSensorData(void)
{
    // IMU读数
    if (Q_Alt.sensor.MPU6050)
    {
        // IIC读取6轴数据
        uMPU6050_Get_Acc(ssAcc);
        uMPU6050_Get_Gyro(ssGy);

        // 将6轴数据转换成真实值，度，m/s²
        vGet_Gy_Acc(ssAcc, ssGy, sfAcc, sfGy);

        // 六轴数据_校准
        vData_Bias_Movf(sfAcc, sfAcc_Bias, 3);
        vData_Bias_Movf(sfGy, sfGy_Bias, 3);

        // 六轴滤波
        vBut_LPF_O(sfAcc, sfAcc_D1, sfAcc_D2, sfBF_P, 3, Q_Alt.fAc);
        vBut_LPF_O(sfGy, sfGy_D1, sfGy_D2, sfBF_P, 3, Q_Alt.fGy);
    }

    // 磁力计读取数据
    if (Q_Alt.sensor.QMC5883L)
    {
        // 通过IIC读取三轴磁力计数据
        vQMC5883L_Get_Mag(ssMag);
        vGet_Mag(ssMag, sfMag);
        vBut_LPF_O(sfMag, sfMag_D1, sfMag_D2, sfBF_P, 3, Q_Alt.fMa); // 磁力计滤波
    }

    // 气压计读取数据，频率25Hz
    if (Q_Alt.sensor.SPL06)
    {
        uSPL06_Cnt++;
        if (uSPL06_Cnt % (RATE_200_HZ / RATE_25_HZ) == 0)
        {
            // 通过IIC读取气压计原始数据
            vSPL06_Get_PT(&fPre_Read, &fTemp_Read);
            vSPL06_Task(RATE_25_HZ); // 气压计获取数据
        }
    }

    // 互补滤波输出四元数
    if (Q_Alt.sensor.QMC5883L)
        vMahony_Comp_F(Q_Alt.fGy, Q_Alt.fAc, Q_Alt.fMa, Q_Cf, sfGy_Int_E, Q_Alt.fQ);
    else
    {
        // 无磁力计，则小偏航视为0
        if (fabs(Q_Alt.fGy[2]) < 0.1)
            Q_Alt.fGy[2] = 0;

        vMahony_Comp_F(Q_Alt.fGy, Q_Alt.fAc, fM, Q_Cf, sfGy_Int_E, Q_Alt.fQ);
    }

    // 四元数规范化，方便计算
    if (Q_Alt.fQ[3] < 0.0f)
    {
        Q_Alt.fQ[0] = -Q_Alt.fQ[0];
        Q_Alt.fQ[1] = -Q_Alt.fQ[1];
        Q_Alt.fQ[2] = -Q_Alt.fQ[2];
        Q_Alt.fQ[3] = -Q_Alt.fQ[3];
    }

    vQuatToEBDCM(Q_Alt.fQ, fEBDCM);   // 通过四元数计算旋转矩阵
    vEBDCMToEuler(fEBDCM, Q_Alt.fEu); // 旋转矩阵求欧拉角RPY

    vBodyToWorld(fEBDCM, Q_Alt.fAc, EstData.Est_Acc); // 世界坐标系下三轴加速度,单位m/s²
}

/**************************************************************************
    vSPL06_Task
    获取气压计数据，温度，气压，解算高度(m)及z向速度(m/s)
    获取Z向速度位置进行位置估计
    此任务以25hz运行
**************************************************************************/
void vSPL06_Task(u16 uHz)
{

    static float A = 75.6961; // 温度补偿系数
    SPL06.dt = (1.0f / (float)uHz);

    // 读取数据
    xSPL06_Get_Data(fPre_Read, fTemp_Read, &SPL06, 0);

    // 温度补偿高度cm,最小二乘线性拟合数据
    SPL06.fSPL_Temp_Pos = (A * (SPL06.fTe - SPL06.fBias_Te));
    SPL06.fHeight = (SPL06.fHe - SPL06.fBias_He - SPL06.fSPL_Temp_Pos); // 获得相对高度m

    vBut_LPF_First(&SPL06.fHeight, 0.7, 1, &SPL06.fHeight_LPF); // 低通滤波获得气压计高度

    // 获得速度m/s
    SPL06.fVel = (SPL06.fHeight_LPF - SPL06.fOld_Height) / SPL06.dt;
    vBut_LPF_First(&SPL06.fVel, 0.2, 1, &SPL06.fSPL_Vel_LPF); // 低通滤波获得速度

    SPL06.fOld_Height = SPL06.fHeight_LPF; // 前一次高度测量

    // 气压计最终输出的速度m/s和位置m
    SPL06.fSPL_Pos = SPL06.fHeight_LPF;
    SPL06.fSPL_Vel = SPL06.fSPL_Vel_LPF;

    // 温度补偿高度m,最小二乘线性拟合数据，打印数据
    // SPL06.fSPL_Temp_Pos = (A * (Q_Alt.fTe));
    // SPL06.fHeight = (SPL06.fRead_Height - SPL06.fBias_Offset);// 获得相对高度m
    // printf("%f %f\r\n", Q_Alt.fTe, SPL06.fHeight);
}

/**************************************************************************
 * vIMU_Offset_Init
 * IMU传感器偏置计算初始化 200Hz
 **************************************************************************/
void vIMU_Offset_Init(void)
{
    u16 Offset_Cnt = 0; // 控制启动时间前计数,用于姿态校正

    while (!xOffset_Ready())
    {
        uMPU6050_Get_Acc(ssAcc); // 通过IIC读取加速度信息
        uMPU6050_Get_Gyro(ssGy); // 通过IIC读取角速度信息
        if (Q_Alt.sensor.QMC5883L)
        {
            vQMC5883L_Get_Mag(ssMag); // 通过IIC读取磁力计数据
            vGet_Mag(ssMag, sfMag);
        }

        // 将读取加速度及角速度转换成真实值
        vGet_Gy_Acc(ssAcc, ssGy, sfAcc, sfGy);
        // 开机前,读取陀螺仪零点,求初始时刻姿态的偏差，用于对测量值进行校正
        Offset_Cnt++;

        // 统计平均求测量偏差g在机体坐标下的投影，理想情况下sfAcc[2] = g;
        vLarge_Num_F(sfAcc_Bias, sfAcc, 1.0f / Offset_Cnt, 3); // 统计平均求测量偏差
        vLarge_Num_F(sfGy_Bias, sfGy, 1.0f / Offset_Cnt, 3);   // 统计平均求测量偏差

        // 测量500次
        if (Offset_Cnt == CONTROL_DELAY)
        {
            sfAcc_Bias[2] -= CONSTANT_G;
            // 初始化四元数
            Q_Alt.sensor.QMC5883L ? vQuat_Init(sfAcc, sfMag, Q_Alt.fQ) : vQuat_Init(sfAcc, fM, Q_Alt.fQ);

            vQuatToEuler(Q_Alt.fQ, Q_Alt.fEu);

            printf("Ground UAV Attitude [%4.2f,%4.2f,%4.2f]\r\n", Q_Alt.fEu[0], Q_Alt.fEu[1], Q_Alt.fEu[2]);
            if (Q_Alt.sensor.SPL06)
                vReset_SPL06();

            Q_Alt.uFly_F = 1;
            printf("uFly_F ready\r\n");
        }
        vDelay_ms(5);
    }
}

/**
 * @brief 重置气压计，起飞前重置
 *
 */
void vReset_SPL06(void)
{
    // 初始化
    if (Q_Alt.Mode == LOCK)
    {
        vSPL06_Get_PT(&fPre_Read, &fTemp_Read); // 通过IIC读取气压计原始数据
        SPL06.fBias_He = xSPL06_Get_Data(fPre_Read, fTemp_Read, &SPL06, 0);
        SPL06.fBias_Te = SPL06.fTe;
    }
    else
        return;
}
/**************************************************************************
 * vALT_Init
 * 初始化无人机参数
 **************************************************************************/
void vALT_Init(void)
{
    // 起飞标志
    Q_Alt.uFly_F = 0;
    Q_Alt.Mode = LOCK;
    vRemote_Lock();
    // 得到二阶滤波器的参数
    vBut_LPF_Par_Set(MPU6050_SMP_RATE, BLPF_CUT_F, sfBF_P);
}

/**************************************************************************
 * xOffset_Ready
 * 若静止状态下传感器校验完成返回1，否则返回0
 **************************************************************************/
bool xOffset_Ready(void)
{
    if (Q_Alt.uFly_F)
        return true;
    else
        return false;
}

/*************************************************************
 * vLED_LOOP
 * 无人机接收到PID参数后指示灯显示
 **************************************************************/
void vLED_Task(void)
{
    static int j = 0, last_j = 0;

    // 若接收到PID1-6的数据，4灯闪烁2次
    if (Get_PID[0] == 1 && Get_PID[1] == 1)
    {
        if (LED_flag != 2 && LED_flag != 1)
        {
            LED_flag = 1;
            LED1_ON();
            LED2_ON();
            LED3_OFF();
            LED4_OFF();
            LED_cnt = 0;
        }
        if (LED_cnt == 3)
        {
            LED_cnt = 0;
            j++;
            if (j == 4)
            {
                j = 0;
                LED_flag = 0;
                Get_PID[0] = 0;
                Get_PID[1] = 0;
                LED_ON();
            }
        }
    }
    // 若接收到PID7-12的数据，不同色灯轮流闪烁2次
    else if (Get_PID[2] == 1 && Get_PID[3] == 1)
    {
        if (LED_flag != 2 && LED_flag != 1)
        {
            LED_flag = 2;
            LED1_OFF();
            LED2_ON();
            LED3_ON();
            LED4_OFF();
            LED_cnt = 0;
        }
        if (LED_cnt == 3)
        {
            LED_cnt = 0;
            j++;
            if (j == 4)
            {
                j = 0;
                LED_flag = 0;
                Get_PID[2] = 0;
                Get_PID[3] = 0;
                LED_ON();
            }
        }
    }
    // 若处于锁定状态，流水灯
    else if (Q_Alt.Mode == LOCK)
    {
        LED_flag = 0;

        LED_ON();
        if (LED_cnt == 1)
            LED1_Toggle();
        else if (LED_cnt == 2)
            LED2_Toggle();
        else if (LED_cnt == 3)
            LED3_Toggle();
        else if (LED_cnt == 4)
            LED4_Toggle();
        else
            LED_cnt = 0;
    }
    // 若解锁姿态模式，四灯常亮
    else if (Q_Alt.Mode == NORMAL)
    {
        if (LED_flag != 2 && LED_flag != 1 && LED_flag != 3)
        {
            LED_flag = 3;
            LED_OFF();
            LED_cnt = 0;
        }
    }
    // 若解锁定高模式，四灯闪烁
    else if (Q_Alt.Mode == HEIGHT)
    {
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
