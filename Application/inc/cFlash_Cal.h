#ifndef __CFLASH_CAL_H__
#define __CFLASH_CAL_H__

/* 供本文件调用的函数声明 */
#include "cFlash.h"
#include "cPID.h"

#define TEST_ADDR_FLASH ((uint32_t)ADDR_FLASH_PAGE_61) /* Flash: 61KB~62KB */
// 用于存储数据的flash起始位置
#define DATA_ADDR_FLASH ((uint32_t)ADDR_FLASH_PAGE_60) /* Flash: 60KB~61KB */
#define ADDR_FLASH ((uint32_t)ADDR_FLASH_PAGE_62)      /* Flash: 62KB~63KB */

typedef float PID_Param_Type;
typedef int16_t Sensor_Param_Type;
typedef uint32_t Encode_Type;

#define PID_num 12                                     // 写入Flash的PID结构体数量
#define PID_Length 5                                   // PID 的参数数量(float 32位)
#define PID_Encode_Length 5                            // PID 编码后的参数数量(uint32_t 32位)
#define PID_Size (PID_num * PID_Encode_Length)         // PID参数写入Flash的数据长度(uint32_t 32位)
#define PID_Byte_Size (PID_Size * sizeof(Encode_Type)) // PID参数存储在Flash地址的数据长度(uint8_t 8位)

#define Sensor_num 3                                      // 写入Flash的传感器结构体的数量
#define Sensor_Length 6                                   // 传感器 参数的数量(int16_t 16位)
#define Sensor_Encode_Length 4                            // 传感器 编码后的数据长度(uint32_t 32位)
#define Sensor_Size (Sensor_num * Sensor_Encode_Length)   // 传感器参数写入Flash的数据长度(uint32_t 32位)
#define Sensor_Byte_Size (PID_Size * sizeof(Encode_Type)) // 传感器存储在Flash地址的数据长度(uint8_t 8位)

// 总写入的数据长度(uint8_t 8位)
#define Flash_Byte_Size (Sensor_Byte_Size + Sensor_Byte_Size) // Flash写入的字节大小(uint8_t 8位)
#define Buf_Size (PID_Size + Sensor_Size)                     // 写入flash的数组大小(uint32_t 32位)

#define Buf_addr(X) X / sizeof(Encode_Type) // 数据从flash地址转为buf存储地址

// 传感器三轴数据顺序枚举,一共6种
typedef enum
{
    Axis_ZXY = 0x000, // 012 -> {2, 0, 1}
    Axis_YXZ = 0x012, // 012 -> {0, 1, 2}
    Axis_XYZ = 0x021, // 012 -> {1, 0, 2}
    Axis_XZY = 0x102, // 012 -> {2, 0, 1}
    Axis_ZYX = 0x201, // 012 -> {1, 2, 0}
    Axis_YZX = 0x210, // 012 -> {2, 1, 0}

} XYZ_Axes;

// 传感器参数,三轴输出顺序,三轴偏置,三轴输出符号
typedef struct
{
    XYZ_Axes Axes;        // 三轴顺序输出
    int16_t xOffset[3];   // 三轴偏置
    int16_t Axes_Sign[3]; // 三轴符号 1或-1
} Sensor_Type;

// Flash存储数据地址,每个地址存储1字节,传感器参数存储16字节,PID参数存储20字节
// 暂3传感器,12PID数据
typedef enum
{
    Flash_Acc_Addr = 0x000,
    Flash_Gy_Addr = 0x010,
    Flash_Mag_Addr = 0x020,

    Flash_PID_Roll_Addr = 0x030,
    Flash_PID_Pitch_Addr = 0x044,
    Flash_PID_Yaw_Addr = 0x058,

    Flash_PID_Roll_Gy_Addr = 0x06C,
    Flash_PID_Pitch_Gy_Addr = 0x080,
    Flash_PID_Yaw_Gy_Addr = 0x094,

    Flash_PID_PosX_Addr = 0x0A8,
    Flash_PID_PosY_Addr = 0x0BC,
    Flash_PID_PosZ_Addr = 0x0D0,

    Flash_PID_VelX_Addr = 0x0E4,
    Flash_PID_VelY_Addr = 0x0F8,
    Flash_PID_VelZ_Addr = 0x10C,
    test = 0x400,
    //    Header = 0x12345678,
    //    Trailer = 0xffffffff,
} Flash_Data_Addr;

// #define lowbit(x) ((x) & (~x+1))

void vData_Process(s32 *xData, Sensor_Type Sensor);
void vSensor_Axes(int32_t arr[], XYZ_Axes rule);

void vFlash_Write(void);
void vFlash_Read(void);

void vFlash_Test(void);

void vGetSensorParam_FromFlash(void);
void vGetALLPID_FromFlash(void);
void vGetSensor_FromFlash(Sensor_Type *pSensor, Flash_Data_Addr xAddr);
void vGetPID_FromFlash(CTRL_PID_P *pPid, Flash_Data_Addr xAddr);

void vSensor_Encode(Sensor_Type Sensor, u32 *pOutput_Buf);
void vSensor_Decode(Sensor_Type *pSensor, u32 *pInput_Buf);

void vBuf_Debug(u32 const *pBuf, u8 num);
void vPID_Debug(CTRL_PID_P xPid);
void vSensor_Debug(Sensor_Type xSensor);

bool xCompare_Sensor(Sensor_Type const *pxSensor1, Sensor_Type const *pxSensor2);
bool xCompare_PID(CTRL_PID_P const *pxPid1, CTRL_PID_P const *pxPid2);

void vS16ToU32(s16 *pxInput_Buf, u8 uNum, u32 *pxOuput_Buf);
void vU32ToS16(u32 *pxInput_Buf, u8 uNum, s16 *pxOuput_Buf);
#endif /* __CFLASH_H__ */
