#ifndef __CFLASH_CAL_H__
#define __CFLASH_CAL_H__

/* 供本文件调用的函数声明 */
#include "FreeRTOSConfig.h"
#include "FreeRTOS.h"
#include "cFlash.h"

// 传感器三轴顺序枚举
typedef enum
{
    Axis_X = 0x1,
    Axis_Y = 0x2,
    Axis_Z = 0x4,
    Positive = 0x0,
    Negative = 0x8,
} Sensor_Axis;

typedef struct
{
    uint8_t Axis[3];
    uint8_t Sign[3];
    int32_t Offset[3];
    /* data */
} Sensor_Axis_Struct;

typedef struct
{
    uint8_t Axis[3];
    uint8_t Sign[3];
    int32_t Offset[3];
    /* data */
} Sensor_Read_Struct;

// 传感器三轴顺序枚举
typedef enum
{
    Acc_Data = 0x000,
    Gy_Data = 0x004,
    Mag_Data = 0x008,

    PID_Roll = 0x00C,
    PID_Pitch = 0x011,
    PID_Yaw = 0x016,

    PID_Roll_Gy = 0x01B,
    PID_Pitch_Gy = 0x020,
    PID_Yaw_Gy = 0x025,

    PID_PosX = 0x02A,
    PID_PosY = 0x02F,
    PID_PosZ = 0x034,

    PID_VelX = 0x039,
    PID_VelY = 0x03E,
    PID_VelZ = 0x043,

    //    Header = 0x12345678,
    //    Trailer = 0xffffffff,
} Flash_Data_Type;

// 用于存储的flash起始位置
#define ADDR_FLASH ((uint32_t)ADDR_FLASH_PAGE_62)      /* Flash: 62KB~63KB */
#define TEST_ADDR_FLASH ((uint32_t)ADDR_FLASH_PAGE_61) /* Flash: 61KB~62KB */
#define DATA_ADDR_FLASH ((uint32_t)ADDR_FLASH_PAGE_63) /* Flash: 61KB~62KB */

// #define lowbit(x) ((x) & (~x+1))

void vFlash_Write(void);
uint32_t vSensor_Axis_Encode(Sensor_Axis_Struct xData);
Sensor_Axis_Struct vSensor_Axis_Decode(uint32_t uData_Buf[]);
void vGetCali_FromFlash(void);
void vTrans_Data(u32 *uData, Sensor_Axis_Struct xSensor);

#endif /* __CFLASH_H__ */
