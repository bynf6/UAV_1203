#include "BSP.h"

#include "cInterface.h"

void vBPS_Init(void)
{
    // 系统相关
    {
        NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4); // 中断优先级分组设置

        vSysTick_Init();     // 心跳时钟与延时函数初始化
        vDelay_ms(100);      // 延时等待系统初始化
        vCOUNTER_TIM_Init(); // 初始化定时器，1KHz计算代码运行时间
    }

    /*总线初始化*/
    vSoftI2C_Bus_Init();
    vUSARTx_Init();
    PRINT_INFO("UAV Start Init\r\n");

    /*驱动初始化*/
    Q_Alt.sensor.NRF24L01 = xNRF2_SPI_Init(); // 设置频率信道，则将NRF初始化为发送模式，信道50
    Q_Alt.sensor.MPU6050 = uMPU6050_Init();   // MPU6050初始化,用于读取小车三轴姿态、三轴角速度、三轴加速度信息
    if (FLASH_SUCCESS == xFlash_Test())
        Q_Alt.sensor.QMC5883L = uQMC5883L_Init(false); // 磁力计初始化
    Q_Alt.sensor.SPL06 = uSPL06_Init();                // SPL06初始化,用于读取温度和高度

    vTsM_PWM_Init();        // 电机PWM配置
    vLED_Init();            // LED初始化
    vVoltage_Driver_Init(); // 电量检测ADC初始化

    /* 外接模块 */
    // HC_SR04_Init(); // 超声波初始化
    // Q_Alt.sensor.OpticFlow = xLC306_OF_Init(19200); // 配置光流串口并对其初始化

    if (!Q_Alt.sensor.MPU6050)
    {
        PRINT_INFO("IMU Init Failed\n");
        vDelay_ms(1000); // 延时
        return 0;
    }
    else
        PRINT_INFO("IMU Init SUCCEED\n");

#ifdef UWB_FLAG
    Q_Alt.sensor.UWB = true;
    vUWB_Init();                  // UWB串口初始化
    vEKF_Init(4, 3, 1.0f / 10.f); // EKF滤波矩阵初始化
#endif
}

/**
 * @brief 获取当前电压值
 *
 * @return float
 */
float xGet_Voltage(void)
{
    float fVoltage;
    vVoltage_Read(&fVoltage);
    return fVoltage;
}