#include "cFlash_Cal.h"
#include "cInterface.h"
/**
 * @brief Flash读写，读写数据长度都为32字节数据
 * 首先帧头数据代表数据类型和读取的数据长度，高16位代表数据类型，低16位代表之后要读取的数据长度(未添加)
 * 校验位为该校验位前数据帧的所有数据和作为校验位(未添加)
 * 帧尾 采用0xffff结尾(未添加)
 * 传感器数据类型用其地址代替，读取的数据包含传感器三轴顺序、正负号和偏置，共4个32位无符号整型数据
 * PID数据类型用枚举变量PID_Data代替，读取数据包含比例、积分和微分项的值，共3个float型数据
 * 传感器：陀螺仪，加速度计，磁力计，总共数据长度：4 * 3
 * PID数据：数据长度：5 * 12
 */

void vFlash_Write(void)
{
}

void vFlash_Test(void)
{
    float uData_Buf[] = {
        Q_Rpid.fKp, Q_Rpid.fKi, Q_Rpid.fKd, Q_Rpid.fDt, Q_Rpid.fInt_Lim,
        Q_Ppid.fKp, Q_Ppid.fKi, Q_Ppid.fKd, Q_Ppid.fDt, Q_Ppid.fInt_Lim,
        Q_Ypid.fKp, Q_Ypid.fKi, Q_Ypid.fKd, Q_Ypid.fDt, Q_Ypid.fInt_Lim,
        Q_GRpid.fKp, Q_GRpid.fKi, Q_GRpid.fKd, Q_Ypid.fDt, Q_Ypid.fInt_Lim,
        Q_GPpid.fKp, Q_GPpid.fKi, Q_GPpid.fKd, Q_Ypid.fDt, Q_Ypid.fInt_Lim,
        Q_GYpid.fKp, Q_GYpid.fKi, Q_GYpid.fKd, Q_GYpid.fDt, Q_GYpid.fInt_Lim,
        xPosX_Pid.fKp, xPosX_Pid.fKi, xPosX_Pid.fKd, xPosX_Pid.fDt, xPosX_Pid.fInt_Lim,
        xPosY_Pid.fKp, xPosY_Pid.fKi, xPosY_Pid.fKd, xPosY_Pid.fDt, xPosY_Pid.fInt_Lim,
        xPosZ_Pid.fKp, xPosZ_Pid.fKi, xPosZ_Pid.fKd, xPosZ_Pid.fDt, xPosZ_Pid.fInt_Lim,
        xVelX_Pid.fKp, xVelX_Pid.fKi, xVelX_Pid.fKd, xVelX_Pid.fDt, xVelX_Pid.fInt_Lim,
        xVelY_Pid.fKp, xVelY_Pid.fKi, xVelY_Pid.fKd, xVelY_Pid.fDt, xVelY_Pid.fInt_Lim,
        xVelZ_Pid.fKp, xVelZ_Pid.fKi, xVelZ_Pid.fKd, xVelZ_Pid.fDt, xVelZ_Pid.fInt_Lim};
    u8 len = sizeof(uData_Buf) / sizeof(uData_Buf[0]);

    PRINT_INFO("PID param num : %d\n", len);

    xFlashWriteWord(TEST_ADDR_FLASH, (uint32_t *)&uData_Buf[0], len);
    float uData_Rx_Buf[60];
    xFlashReadWord(TEST_ADDR_FLASH, (uint32_t *)&uData_Rx_Buf[0], len);
    for (int i = 0; i < 60; i++)
    {
        if (uData_Rx_Buf[i] != uData_Buf[i])
        {
            PRINT_INFO("Err\n");
            break;
        }
    }
    PRINT_INFO("FLASH R/W SUCCEED\n");
}

void vGetCali_FromFlash(void)
{
    // Sensor_Axis_Struct Acc_Struct, Gy_struct, Mag_struct;
    float uReadBuf[80];

    xFlashReadWord(DATA_ADDR_FLASH, (uint32_t *)&uReadBuf[0], 60);

    // vSensor_Axis_Decode(&uReadBuf[Acc_Data]);
    // vSensor_Axis_Decode(&uReadBuf[Gy_Data]);
    // vSensor_Axis_Decode(&uReadBuf[Mag_Data]);

    Q_Rpid.fKp = (float)uReadBuf[PID_Roll];
    Q_Rpid.fKi = (float)uReadBuf[PID_Roll + 1];
    Q_Rpid.fKd = (float)uReadBuf[PID_Roll + 2];
    Q_Rpid.fDt = (float)uReadBuf[PID_Roll + 3];
    Q_Rpid.fInt_Lim = (float)uReadBuf[PID_Roll + 4];

    Q_Ppid.fKp = (float)uReadBuf[PID_Pitch];
    Q_Ppid.fKi = (float)uReadBuf[PID_Pitch + 1];
    Q_Ppid.fKd = (float)uReadBuf[PID_Pitch + 2];
    Q_Ppid.fDt = (float)uReadBuf[PID_Pitch + 3];
    Q_Ppid.fInt_Lim = (float)uReadBuf[PID_Pitch + 4];

    Q_Ypid.fKp = (float)uReadBuf[PID_Yaw];
    Q_Ypid.fKi = (float)uReadBuf[PID_Yaw + 1];
    Q_Ypid.fKd = (float)uReadBuf[PID_Yaw + 2];
    Q_Ypid.fDt = (float)uReadBuf[PID_Yaw + 3];
    Q_Ypid.fInt_Lim = (float)uReadBuf[PID_Yaw + 4];

    Q_GRpid.fKp = (float)uReadBuf[PID_Roll_Gy];
    Q_GRpid.fKi = (float)uReadBuf[PID_Roll_Gy + 1];
    Q_GRpid.fKd = (float)uReadBuf[PID_Roll_Gy + 2];
    Q_Ypid.fDt = (float)uReadBuf[PID_Yaw + 3];
    Q_Ypid.fInt_Lim = (float)uReadBuf[PID_Yaw + 4];

    Q_GPpid.fKp = (float)uReadBuf[PID_Pitch_Gy];
    Q_GPpid.fKi = (float)uReadBuf[PID_Pitch_Gy + 1];
    Q_GPpid.fKd = (float)uReadBuf[PID_Pitch_Gy + 2];
    Q_Ypid.fDt = (float)uReadBuf[PID_Yaw + 3];
    Q_Ypid.fInt_Lim = (float)uReadBuf[PID_Yaw + 4];

    Q_GYpid.fKp = (float)uReadBuf[PID_Yaw_Gy];
    Q_GYpid.fKi = (float)uReadBuf[PID_Yaw_Gy + 1];
    Q_GYpid.fKd = (float)uReadBuf[PID_Yaw_Gy + 2];
    Q_GYpid.fDt = (float)uReadBuf[PID_Yaw + 3];
    Q_GYpid.fInt_Lim = (float)uReadBuf[PID_Yaw + 4];

    xPosX_Pid.fKp = (float)uReadBuf[PID_PosX];
    xPosX_Pid.fKi = (float)uReadBuf[PID_PosX + 1];
    xPosX_Pid.fKd = (float)uReadBuf[PID_PosX + 2];
    xPosX_Pid.fDt = (float)uReadBuf[PID_PosX + 3];
    xPosX_Pid.fInt_Lim = (float)uReadBuf[PID_PosX + 4];

    xPosY_Pid.fKp = (float)uReadBuf[PID_PosY];
    xPosY_Pid.fKi = (float)uReadBuf[PID_PosY + 1];
    xPosY_Pid.fKd = (float)uReadBuf[PID_PosY + 2];
    xPosY_Pid.fDt = (float)uReadBuf[PID_PosY + 3];
    xPosY_Pid.fInt_Lim = (float)uReadBuf[PID_PosY + 4];

    xPosZ_Pid.fKp = (float)uReadBuf[PID_PosZ];
    xPosZ_Pid.fKi = (float)uReadBuf[PID_PosZ + 1];
    xPosZ_Pid.fKd = (float)uReadBuf[PID_PosZ + 2];
    xPosZ_Pid.fDt = (float)uReadBuf[PID_PosZ + 3];
    xPosZ_Pid.fInt_Lim = (float)uReadBuf[PID_PosZ + 4];

    xVelX_Pid.fKp = (float)uReadBuf[PID_VelX];
    xVelX_Pid.fKi = (float)uReadBuf[PID_VelX + 1];
    xVelX_Pid.fKd = (float)uReadBuf[PID_VelX + 2];
    xVelX_Pid.fDt = (float)uReadBuf[PID_VelX + 3];
    xVelX_Pid.fInt_Lim = (float)uReadBuf[PID_VelX + 4];

    xVelY_Pid.fKp = (float)uReadBuf[PID_VelY];
    xVelY_Pid.fKi = (float)uReadBuf[PID_VelY + 1];
    xVelY_Pid.fKd = (float)uReadBuf[PID_VelY + 2];
    xVelY_Pid.fDt = (float)uReadBuf[PID_VelY + 3];
    xVelY_Pid.fInt_Lim = (float)uReadBuf[PID_VelY + 4];

    xVelZ_Pid.fKp = (float)uReadBuf[PID_VelZ];
    xVelZ_Pid.fKi = (float)uReadBuf[PID_VelZ + 1];
    xVelZ_Pid.fKd = (float)uReadBuf[PID_VelZ + 2];
    xVelZ_Pid.fDt = (float)uReadBuf[PID_VelZ + 3];
    xVelZ_Pid.fInt_Lim = (float)uReadBuf[PID_VelZ + 4];
}
/**
 * @brief 加密传感器三轴顺序和正负号
 * 32位整型数据代表一个传感器的三轴顺序和读取数据的正负号
 * 从低到高3个字节解码，每个字节的低4位，代表某一轴和其正负号，其中低三位代表轴，第四位代表正负号
 * 轴号和正负号表示
 * Axis_X = 0x01,
 * Axis_Y = 0x02,
 * Axis_Z = 0x04,
 * Positive = 0x00,
 * Negative = 0x08,
 * @param uData 输入32位无符号整型数据
 * @return Sensor_Axis_Struct
 */
uint32_t vSensor_Axis_Encode(Sensor_Axis_Struct xData)
{
    uint32_t uData;
    for (int i = 0; i < 3; i++)
    {
        uData |= ((xData.Axis[i] | xData.Sign[i]) << 8 * i);
    }
    return uData;
}
/**
 * @brief 解码传感器三轴顺序和正负号
 * 32位整型数据代表一个传感器的三轴顺序和读取数据的正负号
 * 从低到高3个字节解码，每个字节的低4位，代表某一轴和其正负号，其中低三位代表轴，第四位代表正负号
 * 轴号和正负号表示
 * Axis_X = 0x01,
 * Axis_Y = 0x02,
 * Axis_Z = 0x04,
 * Positive = 0x00,
 * Negative = 0x08,
 * @param uData 输入32位无符号整型数据
 * @return Sensor_Axis_Struct
 */
Sensor_Axis_Struct vSensor_Axis_Decode(uint32_t uData_Buf[])
{
    Sensor_Axis_Struct Axis;
    u32 uData = (uint32_t)uData_Buf[0];
    for (int i = 0; i < 3; i++)
    {
        // 取低8位中的低4位
        uint8_t data = uData & 0x0f;
        switch (data & 0x07)
        {
        case Axis_X:
            Axis.Axis[i] = Axis_X;
            break;
        case Axis_Y:
            Axis.Axis[i] = Axis_Y;
            break;
        case Axis_Z:
            Axis.Axis[i] = Axis_Z;
            break;
        default:
            PRINT_INFO("Sensor_Axis Err decode\n");
            break;
        }
        switch (data & 0x08)
        {
        case Positive:
            Axis.Sign[i] = Positive;
            break;
        case Negative:
            Axis.Sign[i] = Negative;
            break;

        default:
            PRINT_INFO("Sensor_Axis Err decode\n");
            break;
        }
        uData = uData >> 8;
    }

    Axis.Offset[0] = (int32_t)uData_Buf[1];
    Axis.Offset[1] = (int32_t)uData_Buf[2];
    Axis.Offset[2] = (int32_t)uData_Buf[3];

    return Axis;
}

// 读取的原始数据根据结构体变换
void vTrans_Data(u32 *uData, Sensor_Axis_Struct xSensor)
{
    u32 uData_origin[3] = {uData[0], uData[1], uData[2]};
    for (int i = 0; i < 3; i++)
    {
        switch (xSensor.Axis[i])
        {
        case Axis_X:
            uData[i] = uData_origin[0];
            break;
        case Axis_Y:
            uData[i] = uData_origin[1];
            break;
        case Axis_Z:
            uData[i] = uData_origin[2];
            break;

        default:
            PRINT_INFO("Sensor Struct Err Axis type");
            break;
        }

        switch (xSensor.Sign[i])
        {
        case Positive:
            uData[i] *= 1;
            break;
        case Negative:
            uData[i] *= -1;
            break;

        default:
            PRINT_INFO("Sensor Struct Err Sign type");
            break;
        }
        uData[i] -= xSensor.Offset[i];
    }
}
