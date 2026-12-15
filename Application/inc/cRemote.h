#ifndef __CREMOTEH__
#define __CREMOTEH__

#include "cNrf_mode.h"
#include "wCommunication.h"
#include "wMotor.h"

#include "FreeRTOS.h"
#include "task.h"

// 遥控Z轴最大/小高度
#define Remote_Max_Height 150
#define Remote_Min_Height 100
#define Remote_Limit_Height 200

typedef struct // 接收遥控的控制数据，在0~4096间
{
    float fRoll;  // 遥控横滚角值
    float fPitch; // 遥控俯仰角值
    float fYaw;   // 遥控偏航角值
    float fThr;   // 遥控油门值

    u16 AUX1;
    u16 AUX2;
    u16 AUX3;
    u16 AUX4;
    u16 AUX5;
    u16 AUX6;
    u8  MissionTrig; /* CH8 上升沿事件：触发/取消自主任务模式 */

    float fVelZ; // 遥控Z轴速度
    float fPosZ; // 遥控Z轴位置

} Remote_Struct;

typedef enum // 遥控解锁状态机
{
    WAITING_1 = 0,
    WAITING_2,
    WAITING_3,
    WAITING_4,
    EXIT = 0xf1,
    WORK = 255,
} Machine;

// 遥控数据结构体
extern Remote_Struct Remote;

int xRC_Data_Anl(u16 uHz);
static void svReset_State(void);
static void svRemote_Unlock(Machine *Status);
static void svRemote_Data(void);
static float sxUint_To_Float(u16 uData, u8 uLim, u16 uBias, u16 uRange, float fScale);
#endif /*__CH__*/
