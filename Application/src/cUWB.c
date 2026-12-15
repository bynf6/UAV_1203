#include "cUWB.h"

// 滤波结构体
UWB_EKF_State UWB_EKF;
UWB_Rx_Struct UWB_Rx;
void vUWB_test(void *pvParameters)
{
    u32 uLastWakeTime = uGetSysTickCnt();
    u32 t0;
    while (1)
    {

        // t0 = time;
        if (xUWB_Status()) // 等待接收UWB数据50ms
        {
            // UWB_EKF.uTof_t1 = time - t0;
            // t0 = time;

            MatSetVal(&UWB_EKF.Input_Data, &UWB_EKF.fData[0]); // 测量数据赋值矩阵
            Mat_DotSelf(&UWB_EKF.Input_Data, 2);               // EKF更新值为测量数据的平方

            vEKF(&UWB_EKF.Anchors, &UWB_EKF.Input_Data, &UWB_EKF.Pplus, &UWB_EKF.Xplus); // 三维5基站26ms 4基站8ms
            // UWB_EKF.uTof_t2 = time - t0;
            // UWB_EKF.cnt++;
        }

        // if (xGet_Pos(X) >= 1e5 || xGet_Pos(Y) >= 1e5 || xGet_Pos(Z) >= 1e5 || xGet_Vel(X) >= 1e5 || xGet_Vel(Y) >= 1e5 || xGet_Vel(Z) >= 1e5)
        // {
        //     MatZeros(&UWB_EKF.Xplus);
        // }
        vTaskDelayUntil(&uLastWakeTime, F2T(RATE_20_HZ));
    }
}

/**************************************************************************
 * vUWB_Task任务
 * 获取UWB定位数据,并通过EKF滤波获得当前位置
 **************************************************************************/
void vUWB_Task(void *pvParameters)
{
    u32 uLastWakeTime = uGetSysTickCnt();

    while (1)
    {

        if (xUWB_Status()) // 等待接收UWB数据45ms
        {
            MatSetVal(&UWB_EKF.Input_Data, &UWB_EKF.fData[0]);                           // 测量数据赋值矩阵
            Mat_DotSelf(&UWB_EKF.Input_Data, 2);                                         // EKF更新值为测量数据的平方
            vEKF(&UWB_EKF.Anchors, &UWB_EKF.Input_Data, &UWB_EKF.Pplus, &UWB_EKF.Xplus); // 三维5基站26ms 4基站8ms
        }
        //   此任务以10Hz的频率运行
        vTaskDelayUntil(&uLastWakeTime, F2T(RATE_10_HZ));
    }
}

/**************************************************************************
 * xUWB_UART_Decode
 * 解码UWB数据流，获取测距信息，并通过线性拟合补偿原始数据
 * 一次只解码一个UWB数据，需要解码4次才能实现一次定位
 **************************************************************************/
int xUWB_UART_Decode(void)
{
    // // 线性拟合Ax+B=y
    // static float A[4] = {0.9776, 1.0009, 0.9941, 0.9707};
    // static float B[4] = {-0.0312, -0.0320, -0.0210, 0.1217};
    // static int flag1, flag2, flag3, flag4; // 标志位
    // int j = 12;
    // float data = 0;

    // while (j < 16)
    // {
    //     if (uUWB_RX_BUF[j] >= '0' && uUWB_RX_BUF[j] <= '9')
    //     {
    //         if (j == 12)
    //             data += (uUWB_RX_BUF[j] - 0x30) * 1;
    //         if (j == 14)
    //             data += (uUWB_RX_BUF[j] - 0x30) * 0.1;
    //         if (j == 15)
    //             data += (uUWB_RX_BUF[j] - 0x30) * 0.01;
    //     }
    //     j++;
    // }

    // // 数据放入数组
    // if (uUWB_RX_BUF[10] == '1')
    // {
    //     flag1 = 1;
    //     UWB_EKF.fData[0] = data * A[0] + B[0];
    //     // printf("%4.3f\r\n", UWB_EKF.fData[0]);
    //     //  vBut_LPF_First(&data, 0.5, 1, &UWB_EKF.fData[0]);
    // }
    // else if (uUWB_RX_BUF[10] == '2')
    // {
    //     flag2 = 1;
    //     UWB_EKF.fData[1] = data * A[1] + B[1];

    //     // printf("%4.3f\r\n", UWB_EKF.fData[1]);
    //     //  vBut_LPF_First(&data, 0.5, 1, &UWB_EKF.fData[1]);
    // }
    // else if (uUWB_RX_BUF[10] == '3')
    // {
    //     flag3 = 1;
    //     UWB_EKF.fData[2] = data * A[2] + B[2];
    //     // printf("%4.3f\r\n", UWB_EKF.fData[2]);
    //     //  vBut_LPF_First(&data, 0.5, 1, &UWB_EKF.fData[2]);
    // }
    // else if (uUWB_RX_BUF[10] == '4')
    // {
    //     flag4 = 1;
    //     UWB_EKF.fData[3] = data * A[3] + B[3];
    //     // printf("%4.3f\r\n", UWB_EKF.fData[3]);
    //     //  vBut_LPF_First(&data, 0.5, 1, &UWB_EKF.fData[3]);
    // }
    // // if (flag1 || flag2 || flag3 || flag4)
    // // {
    // //     flag1 = 0;
    // //     flag2 = 0;
    // //     flag3 = 0;
    // //     flag4 = 0;
    // //     uwb_num++;
    // //     return 1;
    // // }
    // if (flag1 && flag2 && flag3 && flag4)
    // {
    //     flag1 = 0;
    //     flag2 = 0;
    //     flag3 = 0;
    //     flag4 = 0;

    //     return 1;
    // }
    return 0;
}

/**
 * @brief  解码UWB数据流，获取测距信息，并通过线性拟合补偿原始数据
 * 一次只解码一个UWB数据，需要解码4次才能实现一次定位（需要debug）
 *
 * @param pxBuf 数据地址
 * @return false
 */
bool xUWB_Decode(u8 *pxBuf)
{
    if (pxBuf[0] != 'm' || pxBuf[1] != 'c')
        return false;
    UWB_Rx.uMask = pxBuf[3] << 8 | pxBuf[4];

    int base = 6;

    for (int i = 0; i < 4; i++)
    {
        UWB_Rx.uRange[i] = strtol((char *)&pxBuf[base + i * 9], NULL, 16);
        UWB_EKF.fData[i] = UWB_Rx.uRange[i] * 0.001f;
    }

    return true;
}
