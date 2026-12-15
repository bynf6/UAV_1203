/*
*************************************************************************
    @file    main.c
    @version V1.0
    @date    2022.10.17

    FreeRTOS程序入口：
    1. 创建数据交换使用的二值信号量；
    2. 完成系统硬件初始化；
    3. 创建启动任务 vStart_Task；
    4. 启动 FreeRTOS 调度器；
    5. 启动任务创建 vData_Exchange 后删除自身。

    本次整理只删除没有参与当前运行流程的旧调试任务和注释代码，
    不修改当前实际任务创建顺序、优先级、栈大小和系统初始化流程。
*************************************************************************
*/

#include "wSystem.h"

#define START_STK_SIZE    256    /* 启动任务和数据交换任务栈深度 */

TaskHandle_t StartTask_Handler;

/*
 * hEx_Data_Ready 在 ANO_DT.c 中定义。
 * main() 启动阶段先创建二值信号量，供后续数据交换逻辑使用。
 */
extern SemaphoreHandle_t hEx_Data_Ready;


/* 启动任务 */
void vStart_Task(void *pvParameters);


/**
 * @brief  程序入口
 */
int main(void)
{
    /* 创建数据交换相关二值信号量 */
    hEx_Data_Ready = xSemaphoreCreateBinary();

    /* 初始化系统时基、串口、nRF24L01、遥控器输入等硬件 */
    vSystem_Init();

    /*
     * 创建启动任务：
     * 栈深度：START_STK_SIZE
     * 优先级：2
     */
    xTaskCreate((TaskFunction_t)vStart_Task,
                (const char*)"vStart_Task",
                (uint16_t)START_STK_SIZE,
                (void*)NULL,
                (UBaseType_t)2,
                (TaskHandle_t*)&StartTask_Handler);

    /* 启动FreeRTOS任务调度 */
    vTaskStartScheduler();

    /*
     * 正常情况下调度器启动后不会返回到这里。
     * 保留死循环作为异常返回保护。
     */
    while(1);
}


/**
 * @brief  FreeRTOS启动任务
 *
 * 该任务只负责创建正式运行的数据交换任务，
 * 创建完成后删除自身。
 */
void vStart_Task(void *pvParameters)
{
    taskENTER_CRITICAL();

    /*
     * 数据交换任务：
     * 栈深度：START_STK_SIZE
     * 优先级：4
     *
     * 当前遥控器ADC、按键和MAVLink发送均在该任务流程中运行。
     */
    xTaskCreate((TaskFunction_t)vData_Exchange,
                (const char*)"vData_Exchange",
                (uint16_t)START_STK_SIZE,
                (void*)NULL,
                (UBaseType_t)4,
                (TaskHandle_t*)NULL);

    /* 启动任务完成使命后删除自身 */
    vTaskDelete(StartTask_Handler);

    taskEXIT_CRITICAL();
	}
