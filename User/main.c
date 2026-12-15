/*******************************************************************************
 * @file    main.c
 * @brief   DIY270 飞控系统入口与 FreeRTOS 核心任务调度初始化
 ******************************************************************************/
#include "wSystem.h"

#define START_TASK_PRIO 4   /* 启动任务优先级 */
#define START_STK_SIZE  128 /* 启动任务栈深(字) */

TaskHandle_t StartTask_Handler;
TaskHandle_t vOF_Task_Handler, v200_Task_Handler, v100_Task_Handler;
TaskHandle_t v50_Task_Handler, v25_Task_Handler, v10_Task_Handler;
TaskHandle_t v1_Task_Handler, vRX_Task_Handler, vUWB_Handler, CPU;

void vStart_Task(void *pvParameters);

int main(void)
{
    /* 1. 板级外设、传感器与 IMU 静止零偏初始化 */
    if (!xSystem_Init())
    {
        printf("[ERROR] System Init Failed!\r\n");
        while (1);
    }

    /* 2. 创建系统启动任务，负责按优先级拉起各飞行控制任务 */
    if (xTaskCreate((TaskFunction_t)vStart_Task,
                    "vStart_Task",
                    START_STK_SIZE,
                    NULL,
                    START_TASK_PRIO,
                    &StartTask_Handler) != pdPASS)
    {
        printf("[ERROR] Start Task Create Failed!\r\n");
        while (1);
    }

    /* 3. 启动 FreeRTOS 调度器（正常情况下不会返回） */
    vTaskStartScheduler();

    printf("[ERROR] Scheduler Start Failed!\r\n");
    while (1);
}

/**
 * @brief 启动任务：在临界区内依次创建飞控各周期任务后自行删除
 */
void vStart_Task(void *pvParameters)
{
    BaseType_t taskOK = pdPASS;

    (void)pvParameters;

    taskENTER_CRITICAL();

    /* 10Hz：LED 状态指示与极端倾角备份保护 */
    if (taskOK == pdPASS &&
        xTaskCreate(vLoop_10Hz_Task, "vLoop_10Hz_Task", 64, NULL, 5, &v10_Task_Handler) != pdPASS)
    {
        taskOK = pdFAIL;
    }

    /* 1Hz：电池采样、遥控断链备份与串口诊断打印 */
    if (taskOK == pdPASS &&
        xTaskCreate(vLoop_1Hz_Task, "vLoop_1Hz_Task", 256, NULL, 7, &v1_Task_Handler) != pdPASS)
    {
        taskOK = pdFAIL;
    }

    /* 遥控接收：nRF24L01 + MAVLink RC_CHANNELS_OVERRIDE 解析 */
    if (taskOK == pdPASS &&
        xTaskCreate(vRemote_MAVLink_Test_Task, "vRemote_RX", 384, NULL, 8, &vRX_Task_Handler) != pdPASS)
    {
        taskOK = pdFAIL;
    }

    /* 50Hz：MTF-02P 光流与激光测距 MAVLink 帧解析 */
    if (taskOK == pdPASS &&
        xTaskCreate(vOF_Task, "vOF_Task", 256, NULL, 8, &vOF_Task_Handler) != pdPASS)
    {
        taskOK = pdFAIL;
    }

    /* 200Hz：最高优先级主飞控闭环（传感器融合、模式机、安全保护、PID 与混控输出） */
    if (taskOK == pdPASS &&
        xTaskCreate(vLoop_200Hz_Task, "vLoop_200Hz_Task", 256, NULL, 9, &v200_Task_Handler) != pdPASS)
    {
        taskOK = pdFAIL;
    }

    taskEXIT_CRITICAL();

    if (taskOK != pdPASS)
    {
        vUAV_Lock();
        printf("[ERROR] FreeRTOS Task Create Failed!\r\n");
        while (1)
        {
            vTaskDelay(1000);
        }
    }

    printf("\r\nFreeHeap = %u\r\n", (unsigned int)xPortGetFreeHeapSize());
    vTaskDelete(NULL);
}
