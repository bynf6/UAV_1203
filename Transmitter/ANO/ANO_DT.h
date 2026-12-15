#ifndef _DATA_TRANSFER_H
#define _DATA_TRANSFER_H

#include "stm32f10x.h"

/*
 * ANO / MAVLink 数据传输接口
 *
 * 当前文件同时保留两部分接口：
 *
 * 1. 原工程 ANO 协议接口
 *    这些函数仍使用 ANO_ 前缀，因为它们本身仍然是 ANO 协议代码。
 *
 * 2. 当前遥控器 MAVLink 接口
 *    两个摇杆 + 六个按键使用 RC_CHANNELS_OVERRIDE 发送。
 *
 * 注意：
 * 原 ANO_DT_Send_ADC() 已改名为 MAVLink_Send_RC_Override()，
 * 需要与 ANO_DT.c 中的函数名保持一致。
 */


/* ANO 数据发送标志 */
typedef struct
{
    u8 send_version;
    u8 send_status;
    u8 send_senser;
    u8 send_pid1;
    u8 send_pid2;
    u8 send_pid3;
    u8 send_pid4;
    u8 send_pid5;
    u8 send_pid6;
    u8 send_rcdata;
    u8 send_offset;
    u8 send_motopwm;
    u8 send_power;

} dt_flag_t;


/* 原 ANO 协议发送标志 */
extern dt_flag_t f;


/* ======================== 原 ANO 协议接口 ======================== */

/* ANO 数据发送调度 */
void ANO_DT_Data_Exchange(void);

/* ANO 数据接收预解析 */
void ANO_nRF_Data_Receive_Prepare(u8 data);
void ANO_DT_Data_Receive_Prepare(u8 data);

/* ANO 数据帧校验与解析 */
void ANO_DT_Data_Receive_Anl(u8 *data_buf, u8 num);

/* ANO 数据发送接口 */
void ANO_DT_Send_Data(u8 *dataToSend, u8 length);

void ANO_DT_Send_Version(u8 hardware_type,
                         u16 hardware_ver,
                         u16 software_ver,
                         u16 protocol_ver,
                         u16 bootloader_ver);

void ANO_DT_Send_Status(float angle_rol,
                        float angle_pit,
                        float angle_yaw,
                        s32 alt,
                        u8 fly_model,
                        u8 armed);

void ANO_DT_Send_Senser(s16 a_x,
                        s16 a_y,
                        s16 a_z,
                        s16 g_x,
                        s16 g_y,
                        s16 g_z,
                        s16 m_x,
                        s16 m_y,
                        s16 m_z,
                        s32 bar);

void ANO_DT_Send_RCData(u16 thr,
                        u16 yaw,
                        u16 rol,
                        u16 pit,
                        u16 aux1,
                        u16 aux2,
                        u16 aux3,
                        u16 aux4,
                        u16 aux5,
                        u16 aux6);

void ANO_DT_Send_Power(u16 votage, u16 current);

void ANO_DT_Send_MotoPWM(u16 m_1,
                         u16 m_2,
                         u16 m_3,
                         u16 m_4,
                         u16 m_5,
                         u16 m_6,
                         u16 m_7,
                         u16 m_8);

void ANO_DT_Send_PID(u8 group,
                     float p1_p,
                     float p1_i,
                     float p1_d,
                     float p2_p,
                     float p2_i,
                     float p2_d,
                     float p3_p,
                     float p3_i,
                     float p3_d);

void ANO_DT_Send_OF(float m1,
                    float m2,
                    float m3,
                    float m4,
                    float m5,
                    float m6,
                    float m7,
                    float m8);

void ANO_DT_Send_PV(float m1,
                    float m2,
                    float m3,
                    float m4,
                    float m5,
                    float m6,
                    float m7,
                    float m8);


/* ======================== 当前 MAVLink 遥控接口 ======================== */

/**
 * @brief  发送 MAVLink RC_CHANNELS_OVERRIDE 遥控数据
 *
 * 当前映射：
 *   CH1：摇杆1
 *   CH2：摇杆2
 *   CH3~CH8：六个按键
 *
 * Yaw 和 Roll 参数当前保留，是为了维持现有任务调用结构，
 * 实际发送函数内部目前主要使用 thr 和 Pitch 对应的两个真实摇杆。
 */
void MAVLink_Send_RC_Override(uint16_t Yaw,
                              uint16_t thr,
                              uint16_t Roll,
                              uint16_t Pitch);


/* ======================== FreeRTOS 数据交换任务 ======================== */

/* 500Hz 数据交换任务 */
void vData_Exchange(void);


#endif /* _DATA_TRANSFER_H */
