#ifndef __WSENSOR_H__
#define __WTASK_H__

#include "stm32f10x.h"
#include "wAlgrithm.h"
#include "wSystem.h"

/******************************wTask.c需要用的宏*******************************/
#define vAccel_Rate         RATE_100_HZ
#define vGyro_Rate          RATE_100_HZ
#define vBMP280_Rate        RATE_25_HZ
#define vGL9306_Rate        RATE_20_HZ
#define vAG_Task_Rate       RATE_100_HZ
#define vGL_Task_Rate       RATE_20_HZ
#define vHT_Task_Rate       RATE_25_HZ


#ifndef MPU6050_SMP_RATE
#define MPU6050_SMP_RATE 	200		//MPU采样率200hz
#endif 

#ifndef AL_BUT_LPF_CUTOFF_FREQ
#define AL_BUT_LPF_CUTOFF_FREQ 	30.0f		//低通滤波器截止频率
#endif 

#ifndef	CONSTANT_G
#define CONSTANT_G      9.80665f
#endif


/******************************结构体定义******************************/

//互补滤波器的参数结构体
typedef struct
{
    float fKp;
    float fKi;
    float fDt;//步长
} ALT_PI_P;

//无人机姿态等参数结构体
typedef struct
{
    float fAc[3];//加速度对应xyz m/s²
    float fGy[3];//角速度对应xyz 弧度
    float fMa[3];//磁力计输出，没有磁力计，默认为0
    float fEu[3];//欧拉角对应Roll,Pitch,Yaw.  度
    float fPo[3];//位移xyz（相对高度）cm
    float fVe[3];//绝对速度xyz，cm/s
    float fQuat[4];//四元数
    float fTe;//温度
    float fPr;//气压
    float fHe;//海拔cm
    uint8_t uFly_F;//姿态完成初始化标志，起飞标志
} QUAV_ALT_P;


/******************************全局变量的声明*******************************/
#define VXYZ_BUFFER_SIZE 10
extern QUAV_ALT_P Quav_Alt_Par;//无人机姿态参数
extern ALT_PI_P Alt_PI_Par; //互补滤波器中的控制参数

void vSensor_Task(void* pvParameters);
/**************************************************************************
    vAttitude_AG_Task函数，获取加速度输出，角速度，输出，欧拉角
**************************************************************************/
void vAttitude_AG_Task(void* pvParameters);

/**************************************************************************
    vAltitude_HT__Task函数，获取温度，气压，高度
**************************************************************************/
void vAltitude_HT_Task(void* pvParameters);

/**************************************************************************
    vAltitude_XY_Task任务，获取xy轴位移及速度m/s
**************************************************************************/
void vAltitude_XY_Task(void* pvParameters);
void vtest(void);

/**************************************************************************
  初始化姿态融合中二阶Butterworth滤波器初始化，完成滤波器参数求解,输入采样频率，截止频率，输出滤波器参数
**************************************************************************/
void vAttitude_Init(void);


#endif/*__WTASK_H__ */
