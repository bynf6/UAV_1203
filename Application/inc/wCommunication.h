#ifndef __WCOMMUNICATION_H__
#define __WCOMMUNICATION_H__

#include "stm32f10x.h"
#include "wsystem.h"

#define COM_TX_WIDTH 50

// 上位机数据转无人机物理数据变换参数
typedef struct
{
    float fB_PidS;  // BtoFpid变换因子0.001
    float fB_EuS;   // BtoF欧拉角变换因子60
    float fB_PwS;   // BtoF动力变换因子900
    u8 uLim;        // 整数型输入门限60
    u16 uBias;      // 整数型输入偏置2048
    u16 uRange;     // 整数型输入范围4096
    float fB_QuatS; // 四元数PID变换因子100
} QUAV_BTOF_P;

// 无人机物理数据转上位机数据变换参数
typedef struct
{

    float fF_PidS;  // FtoBPid变换因子
    float fF_PwS;   // FtoBPid变换因子
    float fF_AcS;   // FtoB加速度变换因子
    float fF_GyS;   // FtoB角速度变换因子
    float fF_MaS;   // FtoB磁力计变换因子
    float fF_EuS;   // FtoB欧拉角变换因子
    float fF_PoS;   // FtoB位置变换因子
    float fF_VeS;   // FtoB绝对速度变换因子
    float fF_TeS;   // FtoB温度变换因子
    float fF_PrS;   // FtoB气压变换因子
    float fF_HeS;   // FtoB海拔m变换因子
    float fF_QuatS; // 四元数PID变换因子0.01
} QUAV_FTOB_P;

/**************************************************************************
 * 配置发送接收功能关键字
 **************************************************************************/
typedef enum
{
    FUC_VER = 0x00,       // 版本信息
    FUC_STATUS = 0x01,    // 飞机姿态等基本信息
    FUC_SENSOR = 0x02,    // 飞机传感器数据
    FUC_RCDATA = 0x03,    // 飞机收到的控制数据
    FUC_GPSDATA = 0x04,   // 机载GPS 信息
    FUC_POWER = 0x05,     // 飞机电压电流信息
    FUC_MOTO = 0x06,      //"马达PWM(范围0-1000)"
    FUC_ALT = 0x07,       // 飞机高度信息
    FUC_FLYMODE = 0x0A,   // 飞行模式
    FUC_PID1 = 0x10,      // PID数据帧1,PID1 2 3
    FUC_PID2 = 0x11,      // PID数据帧2,PID4 5 6
    FUC_PID3 = 0x12,      // PID数据帧3,PID7 8 9
    FUC_PID4 = 0x13,      // PID数据帧4,PID10 11 12
    FUC_PID5 = 0x14,      // PID数据帧5,PID13 14 15
    FUC_PID6 = 0x15,      // PID数据帧6,PID16 17 18
    Self_Define1 = 0xF1,  // 用户自定义数据
    Self_Define2 = 0xF2,  // 用户自定义数据
    Self_Define3 = 0xF3,  // 用户自定义数据
    Self_Define4 = 0xF4,  // 用户自定义数据
    Self_Define5 = 0xF5,  // 用户自定义数据
    Self_Define6 = 0xF6,  // 用户自定义数据
    Self_Define7 = 0xF7,  // 用户自定义数据
    Self_Define8 = 0xF8,  // 用户自定义数据
    Self_Define9 = 0xF9,  // 用户自定义数据
    Self_Define10 = 0xFA, // 用户自定义数据

    /*---------------------以上全为飞控与上位机之间的功能字----------------------*/

    NRF_PID = 0x17,      // 发送RPY角度PID参数
    NRF_GPID = 0x18,     // 发送RPY角速度PID参数
    CONTROL_ADC = 0x16,  // 发送RPY和油门值
    FUC_TX_OPEN = 0xAA,  // 遥控器进入发送模式，无人机进入接受模式(默认)
    FUC_TX_CLOSE = 0xBB, // 遥控器进入接收模式，无人机进入发送模式
    /*---------------------以上全为飞控与遥控器之间的功能字----------------------*/
    // 发送方功能字
    FUC_LEADER1,
    FUC_LEADER2,
    FUC_FOLLOWER1,
    FUC_FOLLOWER2,
    FUC_FOLLOWER3,
    FUC_GROUND,

    // 广播权传递 校验功能字
    Connect_Build1,
    Connect_Build2,

    // 以下未使用
    Send,
    Send_Info,
    CHANGE,
    Require_Rsp, // 返回一次数据
    MODE = 0xFF,

} E_FUC_MODE;

/**************************************************************************
 * 帧校验方式
 **************************************************************************/
typedef enum
{
    FCHECK_SUM = 1,
    FCHECK_ODD,
    FCHECK_EVEN
} E_FCHECK_MODE;

extern QUAV_BTOF_P Q_Btof;
extern QUAV_FTOB_P Q_Ftob;
extern u8 FHead[2];
extern u8 Get_PID[4]; // 修改PID参数标志位，调试用，可以用信号量代替

void vANO_Communication(void);

static u8 sxANO_RX_Frame_Decode(void);
static void svANO_TX_Frame_Encode_DMA(void);
static void svANO_TX_Frame_Encode(void);

u8 uTx_FtoS32(u8 *uHead, u8 uH_Len, E_FUC_MODE uFuc, E_FCHECK_MODE uFrameCheck, u8 *uData, float *fData, u8 uLen, float fScale);
u8 uTx_FtoS16(u8 *uHead, u8 uH_Len, E_FUC_MODE uFuc, E_FCHECK_MODE uFrameCheck, u8 *uData, float *fData, u8 uLen, float fScale);

#endif /* __WCOMMUNICATION_H__ */
