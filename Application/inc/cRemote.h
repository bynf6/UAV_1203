#ifndef __CREMOTE_H__
#define __CREMOTE_H__

#include "stm32f10x.h"
#include "wCommunication.h"
#include "wsystem.h"

typedef struct // 接收遥控的控制数据，在0~4096间
{
    int16_t roll;
    int16_t pitch;
    int16_t thr;
    int16_t yaw;
    int16_t AUX1;
    int16_t AUX2;
    int16_t AUX3;
    int16_t AUX4;
    int16_t AUX5;
    int16_t AUX6;
    int16_t Mode;
} _Remote;

typedef enum // 遥控解锁状态机
{
    WAITING_1 = 0,
    WAITING_2,
    WAITING_3,
    WAITING_4,
    EXIT = 0xf1,
    WORK = 255,
} Remote_Machine;

// 遥控数据结构体
extern _Remote Remote;
#define Remote_Max_Height 150
#define Remote_Min_Height 100
#define Remote_Limit_Height 170

/**
 * @brief 遥控数据解析，控制无人机
 *
 * @param uHz
 * @return int
 */
int xRC_Data_Anl(u16 uHz);

/**
 * @brief 遥控解锁无人机
 *
 * @param Status
 */
void vRemote_Unlock(Remote_Machine *Status);

/**
 * @brief 解析遥控器数据，转化为控制值
 *
 */
static void svRemote_Data(void);
/**
 * @brief 锁定无人机
 *
 */
void vRemote_Lock(void);

/**
 * @brief 初始化控制数据
 *
 */
void vReset_State(void);

/**
 * @brief 油门值转速度
 *
 * @param fThr
 * @return float
 */
static float sxThr_to_Vel(float fThr);

#endif /*__CREMOTE_H__*/
