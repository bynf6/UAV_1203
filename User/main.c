/**************************************************************************
	@file    main.c
	@version V1.0
	@date    2023.03.20
**************************************************************************/
#include "wSystem.h"

#define START_TASK_PRIO 4  // 任务优先级
#define START_STK_SIZE 128 // 任务堆栈大小

static void CPU_Task(void *parameter);
TaskHandle_t StartTask_Handler; // 任务句柄

TaskHandle_t vOF_Task_Handler, v200_Task_Handler, v100_Task_Handler, v50_Task_Handler, v25_Task_Handler, v10_Task_Handler, v1_Task_Handler, vRX_Task_Handler, vUWB_Handler, CPU; // 任务句柄

void vStart_Task(void *pvParameters); // 任务函数

int main(void)
{
	// 硬件初始化
	xSystem_Init();

	xTaskCreate((TaskFunction_t)vStart_Task,		 // 任务函数
				(const char *)"vStart_Task",		 // 任务名称
				(uint16_t)START_STK_SIZE,			 // 任务堆栈大小
				(void *)NULL,						 // 传递给任务函数的参数
				(UBaseType_t)START_TASK_PRIO,		 // 任务优先级
				(TaskHandle_t *)&StartTask_Handler); // 任务句柄

	vTaskStartScheduler(); // 开启任务调度
}

// Start task task function //开始任务函数
void vStart_Task(void *pvParameters)
{

	taskENTER_CRITICAL(); // Enter the critical area //进入临界区

	// Create the task //创建任务
	xTaskCreate(vLoop_200Hz_Task, "vLoop_200Hz_Task", 128, NULL, 9, &v200_Task_Handler); // 获取六轴数据,互补滤波,高度融合,电机控制,模式控制
	// xTaskCreate(vLoop_100Hz_Task, "vLoop_100Hz_Task", 128, NULL, 8, &v100_Task_Handler); //
	// xTaskCreate(vLoop_50Hz_Task, "vLoop_50Hz_Task", 256, NULL, 3, &v50_Task_Handler); // Debug Func
	xTaskCreate(vLoop_25Hz_Task, "vLoop_25Hz_Task", 128, NULL, 3, &v25_Task_Handler); // 与上位机交互通信
	xTaskCreate(vLoop_10Hz_Task, "vLoop_10Hz_Task", 128, NULL, 5, &v10_Task_Handler); // 指示灯
	xTaskCreate(vLoop_1Hz_Task, "vLoop_1Hz_Task", 128, NULL, 7, &v1_Task_Handler);	  // 检测电压，失控保护

	xTaskCreate(vRemote_Anl_Task, "vRemote_Task", 128, NULL, 8, &vRX_Task_Handler); // 遥控器接收与解析
	xTaskCreate(vOF_Task, "vOF_Task", 256, NULL, 6, &vOF_Task_Handler);				// 光流数据解算

	// xTaskCreate(vRx_Task, "vRx_Task", 80, NULL, 4, &vRX_Task_Handler); // 集群通讯
	// xTaskCreate(CPU_Task, "CPU_Task", 512, NULL, 10, &CPU);			  // 检验系统使用率

#ifdef UWB_FLAG
	xTaskCreate(vUWB_test, "vUWB_Task", 256, NULL, 6, &vUWB_Handler); // UWB定位
#endif

	printf("\r\n last FreeHeap = %d\r\n", xPortGetFreeHeapSize());

	vTaskDelete(StartTask_Handler); // 删除开始任务
	taskEXIT_CRITICAL();			// 退出临界区
}

static void CPU_Task(void *parameter)
{
	uint8_t CPU_RunInfo[400]; // 保存任务运行时间信息

	while (1)
	{
		memset(CPU_RunInfo, 0, 400); // 信息缓冲区清零

		vTaskList((char *)&CPU_RunInfo); // 获取任务运行时间信息

		printf("------------------------------------------------------------------\r\n");
		printf("Task name              State        Prio          Stack        Number\r\n");
		printf("%s", CPU_RunInfo);
		printf("------------------------------------------------------------------\r\n");

		memset(CPU_RunInfo, 0, 400); // 信息缓冲区清零

		vTaskGetRunTimeStats((char *)&CPU_RunInfo);

		printf("Task name               Time                        Use\r\n");
		printf("%s", CPU_RunInfo);
		vTaskDelay(1000); /* 延时500个tick */
	}
}
