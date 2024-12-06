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

// 测试传感器结构体,后续加入数据读取,IMU,Qmc等传感器
Sensor_Type Sensor1 = {Axis_ZYX, 123, 321, -333, -1, -1, 1};
Sensor_Type Sensor2 = {Axis_ZYX, 444, 555, -666, -1, -1, 1};
Sensor_Type Sensor3 = {Axis_YXZ, 444, 555, -666, 1, 1, 1};

// 测试程序
void vFlash_Test(void)
{

    vFlash_Write();

    vFlash_Read();

    while (1)
    {
        /* code */
    }
}
/**
 * @brief 矫正传感器读取的原始数据，根据结构体，修改数据输出顺序偏置和符号
 *
 * @param xData 传感器读取的原始数据
 * @param Sensor 传感器结构体
 */
void vData_Process(s32 *xData, Sensor_Type Sensor)
{
    int Data_copy[3];
    for (int i = 0; i < 3; i++)
        Data_copy[i] = xData[i]; // 复制原始数组

    // 改变数据顺序
    vSensor_Axes(Data_copy, Sensor.Axes);
    // 修正数据偏置和符号
    for (int i = 0; i < 3; i++)
        xData[i] = Sensor.Axes_Sign[i] * (Data_copy[i] - Sensor.xOffset[i]);
}

/**
 * @brief 根据XYZ_Axes规则重新排列传感器数据的顺序，顺序改变方式如枚举类型后缀
 *
 * @param arr 数据
 * @param rule
 */
void vSensor_Axes(int32_t arr[], XYZ_Axes rule)
{
    int32_t temp;
    // 根据规则重新排列数组
    temp = arr[(rule >> 0) & 0x3]; // 获取规则中的第一个元素
    arr[(rule >> 0) & 0x3] = arr[0];
    arr[0] = temp;

    temp = arr[(rule >> 2) & 0x3]; // 获取规则中的第二个元素
    arr[(rule >> 2) & 0x3] = arr[1];
    arr[1] = temp;

    temp = arr[(rule >> 4) & 0x3]; // 获取规则中的第三个元素
    arr[(rule >> 4) & 0x3] = arr[2];
    arr[2] = temp;
}

/**
 * @brief 将传感器参数写入Flash地址
 *
 */
void vFlash_Write(void)
{
    // PID参数
    const float fData_Buf[] = {
        Q_Rpid.fKp, Q_Rpid.fKi, Q_Rpid.fKd, Q_Rpid.fDt, Q_Rpid.fInt_Lim,
        Q_Ppid.fKp, Q_Ppid.fKi, Q_Ppid.fKd, Q_Ppid.fDt, Q_Ppid.fInt_Lim,
        Q_Ypid.fKp, Q_Ypid.fKi, Q_Ypid.fKd, Q_Ypid.fDt, Q_Ypid.fInt_Lim,
        Q_GRpid.fKp, Q_GRpid.fKi, Q_GRpid.fKd, Q_GRpid.fDt, Q_GRpid.fInt_Lim,
        Q_GPpid.fKp, Q_GPpid.fKi, Q_GPpid.fKd, Q_GPpid.fDt, Q_GPpid.fInt_Lim,
        Q_GYpid.fKp, Q_GYpid.fKi, Q_GYpid.fKd, Q_GYpid.fDt, Q_GYpid.fInt_Lim,
        xPosX_Pid.fKp, xPosX_Pid.fKi, xPosX_Pid.fKd, xPosX_Pid.fDt, xPosX_Pid.fInt_Lim,
        xPosY_Pid.fKp, xPosY_Pid.fKi, xPosY_Pid.fKd, xPosY_Pid.fDt, xPosY_Pid.fInt_Lim,
        xPosZ_Pid.fKp, xPosZ_Pid.fKi, xPosZ_Pid.fKd, xPosZ_Pid.fDt, xPosZ_Pid.fInt_Lim,
        xVelX_Pid.fKp, xVelX_Pid.fKi, xVelX_Pid.fKd, xVelX_Pid.fDt, xVelX_Pid.fInt_Lim,
        xVelY_Pid.fKp, xVelY_Pid.fKi, xVelY_Pid.fKd, xVelY_Pid.fDt, xVelY_Pid.fInt_Lim,
        xVelZ_Pid.fKp, xVelZ_Pid.fKi, xVelZ_Pid.fKd, xVelZ_Pid.fDt, xVelZ_Pid.fInt_Lim};

    // 写入读取flash的地址,必须指定72
    u32 u32TxBuf[Buf_Size] = {0};
    // 传感器结构体编码
    vSensor_Encode(Sensor1, &u32TxBuf[Buf_addr(Flash_Acc_Addr)]);
    vSensor_Encode(Sensor2, &u32TxBuf[Buf_addr(Flash_Gy_Addr)]);
    vSensor_Encode(Sensor3, &u32TxBuf[Buf_addr(Flash_Mag_Addr)]);

    vPID_Debug(xVelZ_Pid);
    memcpy(&u32TxBuf[Buf_addr(Flash_PID_Roll_Addr)], &fData_Buf[0], PID_Byte_Size);

    PRINT_INFO("PID param copy %d\n", memcmp(&u32TxBuf[Buf_addr(Flash_PID_Roll_Addr)], &fData_Buf[0], PID_Byte_Size) == 0 ? true : false);

    // 打印拷贝地址和被拷贝地址的数据
    // PRINT_INFO("float Buf\n");
    // vBuf_Debug((u32 *)&fData_Buf[0], 60);
    // PRINT_INFO("\nu32 Buf\n");
    // vBuf_Debug(&u32TxBuf[PID_Roll / sizeof(u32)], 60);

    // 写入数据到Flash内
    xFlashWriteWord(DATA_ADDR_FLASH, (uint32_t *)&u32TxBuf[0], (sizeof(u32TxBuf) / sizeof(u32TxBuf[0])));
}

void vFlash_Read(void)
{
    Sensor_Type Sensor1_Flash, Sensor2_Flash, Sensor3_Flash;
    // 数据解码
    vGetSensor_FromFlash(&Sensor1_Flash, Flash_Acc_Addr);
    vGetSensor_FromFlash(&Sensor2_Flash, Flash_Gy_Addr);
    vGetSensor_FromFlash(&Sensor3_Flash, Flash_Mag_Addr);

    // 对比
    if (xCompare_Sensor(&Sensor1_Flash, &Sensor1) && xCompare_Sensor(&Sensor2_Flash, &Sensor2) && xCompare_Sensor(&Sensor3_Flash, &Sensor3))
        printf("Sensor same.\n");
    else
        printf("Sensor different.\n");

    // 初始化读取PID数组
    CTRL_PID_P Test_PID[PID_num] = {0};

    vGetPID_FromFlash(&Test_PID[0], Flash_PID_Roll_Addr);
    vGetPID_FromFlash(&Test_PID[1], Flash_PID_Pitch_Addr);
    vGetPID_FromFlash(&Test_PID[2], Flash_PID_Yaw_Addr);
    vGetPID_FromFlash(&Test_PID[3], Flash_PID_Roll_Gy_Addr);
    vGetPID_FromFlash(&Test_PID[4], Flash_PID_Pitch_Gy_Addr);
    vGetPID_FromFlash(&Test_PID[5], Flash_PID_Yaw_Gy_Addr);

    vGetPID_FromFlash(&Test_PID[6], Flash_PID_PosX_Addr);
    vGetPID_FromFlash(&Test_PID[7], Flash_PID_PosY_Addr);
    vGetPID_FromFlash(&Test_PID[8], Flash_PID_PosZ_Addr);
    vGetPID_FromFlash(&Test_PID[9], Flash_PID_VelX_Addr);
    vGetPID_FromFlash(&Test_PID[10], Flash_PID_VelY_Addr);
    vGetPID_FromFlash(&Test_PID[11], Flash_PID_VelZ_Addr);

    if (xCompare_PID(&Test_PID[0], &Q_Rpid) && xCompare_PID(&Test_PID[1], &Q_Ppid) && xCompare_PID(&Test_PID[2], &Q_Ypid))
        PRINT_INFO("PID1 same.\n");
    else
        PRINT_INFO("PID1 different.\n");

    if (xCompare_PID(&Test_PID[3], &Q_GRpid) && xCompare_PID(&Test_PID[4], &Q_GPpid) && xCompare_PID(&Test_PID[5], &Q_GYpid))
        PRINT_INFO("PID2 same.\n");
    else
        PRINT_INFO("PID2 different.\n");

    if (xCompare_PID(&Test_PID[6], &xPosX_Pid) && xCompare_PID(&Test_PID[7], &xPosY_Pid) && xCompare_PID(&Test_PID[8], &xPosZ_Pid))
        PRINT_INFO("PID3 same.\n");
    else
        PRINT_INFO("PID3 different.\n");

    if (xCompare_PID(&Test_PID[9], &xVelX_Pid) && xCompare_PID(&Test_PID[10], &xVelY_Pid) && xCompare_PID(&Test_PID[11], &xVelZ_Pid))
        PRINT_INFO("PID4 same.\n");
    else
        PRINT_INFO("PID4 different.\n");

    PRINT_INFO("FLASH R/W SUCCEED\n");
}

/**
 * @brief 从flash内获取获取所有传感器参数
 *
 */
void vGetSensorParam_FromFlash(void)
{
    Sensor_Type Sensor1, Sensor2, Sensor3;

    // 传感器数据读取
    vGetSensor_FromFlash(&Sensor1, Flash_Acc_Addr);
    vGetSensor_FromFlash(&Sensor2, Flash_Gy_Addr);
    vGetSensor_FromFlash(&Sensor3, Flash_Mag_Addr);
}

/**
 * @brief 从flash内获取获取所有PID参数
 *
 */
void vGetALLPID_FromFlash(void)
{
    vGetPID_FromFlash(&Q_Rpid, Flash_PID_Roll_Addr);
    vGetPID_FromFlash(&Q_Ppid, Flash_PID_Pitch_Addr);
    vGetPID_FromFlash(&Q_Ypid, Flash_PID_Yaw_Addr);
    vGetPID_FromFlash(&Q_GRpid, Flash_PID_Roll_Gy_Addr);
    vGetPID_FromFlash(&Q_GPpid, Flash_PID_Pitch_Gy_Addr);
    vGetPID_FromFlash(&Q_Ypid, Flash_PID_Yaw_Gy_Addr);

    vGetPID_FromFlash(&xPosX_Pid, Flash_PID_PosX_Addr);
    vGetPID_FromFlash(&xPosY_Pid, Flash_PID_PosY_Addr);
    vGetPID_FromFlash(&xPosZ_Pid, Flash_PID_PosZ_Addr);
    vGetPID_FromFlash(&xVelX_Pid, Flash_PID_VelX_Addr);
    vGetPID_FromFlash(&xVelY_Pid, Flash_PID_VelY_Addr);
    vGetPID_FromFlash(&xVelZ_Pid, Flash_PID_VelZ_Addr);
}

/**
 * @brief 从FLash获取单个传感器结构体参数
 *
 * @param pPid 写入的传感器结构体
 * @param xAddr 从flash的哪个地址开始读取
 */
void vGetSensor_FromFlash(Sensor_Type *pSensor, Flash_Data_Addr xAddr)
{
    u32 uReadBuf[4];

    // PRINT_INFO("Encode %x %x %x :\n", DATA_ADDR_FLASH, DATA_ADDR_FLASH | xAddr, DATA_ADDR_FLASH + xAddr);
    xFlashReadWord(DATA_ADDR_FLASH | xAddr, (uint32_t *)&uReadBuf[0], 4);
    // vBuf_Debug(&uReadBuf[0], 4);
    vSensor_Decode(pSensor, uReadBuf);
}

/**
 * @brief 从FLash获取单个PID结构体参数
 *
 * @param pPid 写入的PID结构体
 * @param xAddr 从flash的哪个地址开始读取
 */
void vGetPID_FromFlash(CTRL_PID_P *pPid, Flash_Data_Addr xAddr)
{
    float fReadBuf[5];
    // PRINT_INFO("Encode %x %x %x :\n", DATA_ADDR_FLASH, DATA_ADDR_FLASH | xAddr, DATA_ADDR_FLASH + xAddr);
    xFlashReadWord(DATA_ADDR_FLASH | xAddr, (uint32_t *)&fReadBuf[0], 5);
    // vBuf_Debug((u32 *)&fReadBuf[0], 5);
    pPid->fKp = fReadBuf[0];
    pPid->fKi = fReadBuf[1];
    pPid->fKd = fReadBuf[2];
    pPid->fDt = fReadBuf[3];
    pPid->fInt_Lim = fReadBuf[4];
    // vPID_Debug(*pPid);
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

/**
 * @brief 数据打印
 *
 * @param pBuf 数据数组
 * @param num 数据长度
 */
void vBuf_Debug(u32 const *pBuf, u8 num)
{
    for (int i = 0; i < num; i++)
    {
        PRINT_INFO("%20d", pBuf[i]);
    }
    PRINT_INFO("\n");
}

/**
 * @brief PID参数打印
 *
 * @param xPid
 */
void vPID_Debug(CTRL_PID_P xPid)
{
    PRINT_INFO("%4.2f %4.2f %4.2f %4.2f %4.2f ", xPid.fKp, xPid.fKi, xPid.fKd, xPid.fDt, xPid.fInt_Lim);
    // PRINT_INFO("%4.2f %4.2f %4.2f %4.2f %4.2f %4.2f %4.2f %4.2f %4.2f %4.2f\n", xPid.fEx,
    //            xPid.fRef,
    //            xPid.fErr,
    //            xPid.fOut,
    //            xPid.fErr_last,
    //            xPid.fD_err,
    //            xPid.fE_Int,
    //            xPid.fKP_Out,
    //            xPid.fKI_Out,
    //            xPid.fKD_Out);
}
/**
 * @brief Sensor参数打印
 *
 * @param xPid
 */
void vSensor_Debug(Sensor_Type xSensor)
{
    PRINT_INFO("%10d ", xSensor.Axes);
    for (int i = 0; i < 3; i++)
        PRINT_INFO("%10d ", xSensor.xOffset[i]);
    for (int i = 0; i < 3; i++)
        PRINT_INFO("%10d ", xSensor.Axes_Sign[i]);
    PRINT_INFO("\n");
}
/**
 * @brief s16结合为u32,2n个s16结合为n个u32，必须为偶数
 *
 * @param pxInput_Buf 输入数组
 * @param uNum 数组长度
 * @param pxOuput_Buf 输出数组
 */
void vS16ToU32(s16 *pxInput_Buf, u8 uNum, u32 *pxOuput_Buf)
{
    for (int i = 0; i < uNum; i += 2)
    {
        pxOuput_Buf[i / 2] = (u32)((pxInput_Buf[i] << 16) | (pxInput_Buf[i + 1] & 0xffff));
    }
}

/**
 * @brief u32拆解为两个s16,n个u32拆解为2n个s16
 *
 * @param pxInput_Buf 输入数组
 * @param uNum 数组长度
 * @param pxOuput_Buf 输出数组
 */
void vU32ToS16(u32 *pxInput_Buf, u8 uNum, s16 *pxOuput_Buf)
{

    for (int i = 0; i < uNum; i++)
    {
        pxOuput_Buf[i * 2] = (s16)(pxInput_Buf[i] >> 16);
        pxOuput_Buf[i * 2 + 1] = (s16)(pxInput_Buf[i] & 0xffff);
    }
}

/**
 * @brief 传感器参数编码，将传感器参数编码为4个32位数据
 *
 * @param Sensor 传感器结构体
 * @param pOutput_Buf 数组
 */
void vSensor_Encode(Sensor_Type Sensor, u32 *pOutput_Buf)
{
    s16 sBuf[6] = {Sensor.xOffset[0], Sensor.xOffset[1], Sensor.xOffset[2],
                   Sensor.Axes_Sign[0], Sensor.Axes_Sign[1], Sensor.Axes_Sign[2]};
    pOutput_Buf[0] = Sensor.Axes;
    vS16ToU32(sBuf, 6, &pOutput_Buf[1]);
}

/**
 * @brief Flash数据解码，将4个32位数据解码成传感器参数
 *
 * @param Sensor 传感器结构体
 * @param pOutput_Buf 数组
 */
void vSensor_Decode(Sensor_Type *pSensor, u32 *pInput_Buf)
{
    s16 sBuf[6];
    vU32ToS16(&pInput_Buf[1], 3, sBuf);

    pSensor->Axes = pInput_Buf[0];

    pSensor->xOffset[0] = sBuf[0];
    pSensor->xOffset[1] = sBuf[1];
    pSensor->xOffset[2] = sBuf[2];

    pSensor->Axes_Sign[0] = sBuf[3];
    pSensor->Axes_Sign[1] = sBuf[4];
    pSensor->Axes_Sign[2] = sBuf[5];
}
/**
 * @brief 比较两个结构体是否一致
 *
 * @param Sensor1 结构体1
 * @param Sensor2 结构体2
 * @return true 结构体一致
 * @return false 结构体不一致
 */
bool xCompare_Sensor(Sensor_Type const *pxSensor1, Sensor_Type const *pxSensor2)
{
    return (memcmp(pxSensor1, pxSensor2, sizeof(Sensor_Type)) == 0) ? true : false;
}
/**
 * @brief 比较两个结构体是否一致
 *
 * @param Sensor1 结构体1
 * @param Sensor2 结构体2
 * @return true 结构体一致
 * @return false 结构体不一致
 */
bool xCompare_PID(CTRL_PID_P const *pxPid1, CTRL_PID_P const *pxPid2)
{
    return (memcmp(pxPid1, pxPid2, sizeof(CTRL_PID_P)) == 0) ? true : false;
}