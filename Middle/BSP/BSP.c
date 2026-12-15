#include "BSP.h"

/**
 * @brief 硬件驱动初始化
 *
 * @return true
 * @return false
 */
bool xBPS_Init(void)
{
    /* 系统相关 */
    {
        NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4); // 中断优先级分组设置

        vSysTick_Init();     // 心跳时钟与延时函数初始化
        vDelay_ms(100);      // 延时等待系统初始化
        vCOUNTER_TIM_Init(); // 初始化定时器，1KHz计算代码运行时间
    }

    /* 总线初始化 */
    vSoftI2C_Bus_Init();
    vUSARTx_Init();

    PRINT_INFO("UAV start Init\n");

    /* 硬件驱动初始化 */
    Q_Alt.sensor.NRF24L01 = xNRF2_SPI_Init();     // 设置频率信道，则将NRF初始化为发送模式，信道50
    Q_Alt.sensor.MPU6050 = uMPU6050_Init();       // MPU6050初始化,用于读取小车三轴姿态、三轴角速度、三轴加速度信息
    //Q_Alt.sensor.QMC5883L = uQMC5883L_Init(false); // 磁力计初始化
    Q_Alt.sensor.SPL06 = uSPL06_Init();           // SPL06初始化,用于读取温度和高度

    /* 外接模块 */
    // HC_SR04_Init(); // 超声波初始化
    xMTF02P_UART_Init(); // USART3 receiver; data validity is set by vOF_Task
    Q_Alt.sensor.OpticFlow = false;

    vMotor_Init();          // 电机PWM配置
    vVoltage_Driver_Init(); // 电量检测ADC初始化
    vLED_Init();            // LED初始化

    if (!Q_Alt.sensor.MPU6050)
    {
        PRINT_INFO("IMU Init Failed\n");
        vDelay_ms(1000); // 延时
        return false;
    }
    else
        PRINT_INFO("IMU Init SUCCEED\n");

    return true;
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

/************************************************************************************
 * vM_test
 * 测试电机是否正常，指示灯和电机顺次点亮和旋转
 ************************************************************************************/
void vM_test(void)
{
#define Settime 100
    u16 uPWM1[4] = {MOTOR_PWM_MIN + Settime, MOTOR_PWM_MIN, MOTOR_PWM_MIN, MOTOR_PWM_MIN};
    u16 uPWM2[4] = {MOTOR_PWM_MIN, MOTOR_PWM_MIN + Settime, MOTOR_PWM_MIN, MOTOR_PWM_MIN};
    u16 uPWM3[4] = {MOTOR_PWM_MIN, MOTOR_PWM_MIN, MOTOR_PWM_MIN + Settime, MOTOR_PWM_MIN};
    u16 uPWM4[4] = {MOTOR_PWM_MIN, MOTOR_PWM_MIN, MOTOR_PWM_MIN, MOTOR_PWM_MIN + Settime};
    u16 uPWM5[4] = {MOTOR_PWM_MIN, MOTOR_PWM_MIN, MOTOR_PWM_MIN, MOTOR_PWM_MIN};
    vSet_PWM(uPWM5);
    vDelay_ms(1500);
    LED1_ON();
    vSet_PWM(uPWM1);
    vDelay_ms(Settime);

    LED2_ON();
    vSet_PWM(uPWM2);
    vDelay_ms(Settime);

    LED3_ON();
    vSet_PWM(uPWM3);
    vDelay_ms(Settime);

    LED4_ON();
    vSet_PWM(uPWM4);
    vDelay_ms(Settime);
    LED1_OFF();
    LED2_OFF();
    LED3_OFF();
    LED4_OFF();
    vSet_PWM(uPWM5);
}
