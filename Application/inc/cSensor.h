#ifndef __CSENSOR_H__
#define __CSENSOR_H__

#include "stm32f10x.h"
#include "wSystem.h"

// 速度及加速度Buf缓存大小
#define BUF_SIZE 10

// 互补滤波器的参数结构体
typedef struct
{
    float fKp;
    float fKi;
    float fDt; // 步长
} QUAV_CF_P;

// 飞行模式切换命令
enum FlightMode
{
    LOCK = 0x00,     // 锁定模式
    NORMAL = 1000,   // 基本模式
    HEIGHT = 1500,   // 定高模式
    TRACKING = 2000, // 轨迹跟踪模式
    // Flow_POSITION,   //GPS定点模式
};

// 传感器初始化结构体
typedef struct
{
    bool QMC5883L;
    bool MPU6050;
    bool UWB;
    bool NRF24L01;
    bool SPL06;
    bool OpticFlow;

} _sensor_init_;

// 无人机姿态等参数结构体
typedef struct
{
    float fCtrl[3]; // 无人机姿态环参考期望

    float fEu_init[3]; // 初始化三轴地面角度°
    float fQ[4];       // 四元数
    float fAc[3];      // 机体IMU加速度 xyz m/s²
    float fGy[3];      // 机体角速度 xyz °/s
    float fMa[3];      // 磁力计输出,默认为0
    float fEu[3];      // 无人机姿态角Roll,Pitch,Yaw.°

    float fPo[3]; // 位移xyz（相对高度）m
    float fVe[3]; // 绝对速度xyz，m/s
    float fTe;    // 温度
    float fPr;    // 气压
    float fHe;    // 海拔m

    enum FlightMode Mode; // 飞行模式

    uint8_t uFly_F; // 姿态完成初始化标志，起飞标志
    float fVoltage; // 电池电量
    float fKeep_Yaw;
    _sensor_init_ sensor;

} QUAV_ALT_P;

// 气压计数据结构体
typedef struct
{
    float fTe; // 原始温度
    float fPr; // 原始气压
    float fHe; // 原始海拔

    float fBias_Te; // base海拔m
    float fBias_He; // base温度°

    float fSPL_Temp_Pos; // 温度补偿高度
    float fOld_Height;   // 上一次相对高度

    float fHeight;     // 相对高度
    float fHeight_LPF; // 低通滤波高度

    float fVel;         // 相对速度
    float fSPL_Vel_LPF; // 低通滤波速度

    float dt;
    float fA;
    float fSPL_Acc;     // Z轴加速度m/s²
    float fSPL_Acc_LPF; // Z轴滤波加速度m/s²

    float fSPL_Pos;     // Z轴高度m
    float fSPL_Vel;     // Z轴速度m/s
    float fSPL_Pos_Fus; // 融合高度m
    float fSPL_Vel_Fus; // 融合速度m/s

} _SPL06_;

extern QUAV_ALT_P Q_Alt;    // 无人机姿态参数
extern _SPL06_ SPL06;       // 气压计结构体
extern float sfEBDCM[3][3]; // 旋转矩阵，从机体坐标系到世界坐标系

void vGetSensorData(void);
void vSPL06_Task(u16 uHz);
void vALT_Init(void);
bool vIMU_Offset_Init(void);
void vReset_SPL06(void);
bool xOffset_Ready(void);
void vLED_Task(void);

#endif /*__CSENSOR_H__*/
