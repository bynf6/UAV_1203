/**
 ******************************************************************************
 * @file    bsp_exti.c
 * @author  fire
 * @version V1.0
 * @date    2013-xx-xx
 * @brief   I/O线中断应用bsp
 ******************************************************************************
 * @attention
 *
 * 实验平台:野火 F103-指南者 STM32 开发板
 * 论坛    :http://www.firebbs.cn
 * 淘宝    :https://fire-stm32.taobao.com
 *
 ******************************************************************************
 */

#include "cHC-SR04.h"
#include "stm32f10x.h"

static SemaphoreHandle_t sxHC_SR04_Handle = NULL;
static int siFlag = 0;        // 超声波测距开始标志位
static uint32_t Dis_time = 0; // 超声波测距时间Dis_time

extern volatile uint32_t time;

/******************************************************************************
 * @brief  配置嵌套向量中断控制器NVIC
 * @param  无
 * @retval 无
 ******************************************************************************/
static void svNVIC_Configuration(void)
{
  NVIC_InitTypeDef NVIC_InitStructure;

  /* 配置中断源：超声波 */
  NVIC_InitStructure.NVIC_IRQChannel = HC_SR04_Echo_EXTI_IRQ;
  /* 配置抢占优先级 */
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 7;
  /* 配置子优先级 */
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
  /* 使能中断通道 */
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  NVIC_Init(&NVIC_InitStructure);
}

/******************************************************************************
 * @brief  配置 IO为EXTI中断口，并设置中断优先级
 * @param  无
 * @retval 无
 ******************************************************************************/
void HC_SR04_Init(void)
{
  // 初始化超声波信号量
  sxHC_SR04_Handle = xSemaphoreCreateBinary();

  GPIO_InitTypeDef GPIO_InitStructure;
  EXTI_InitTypeDef EXTI_InitStructure;

  /*开启按键GPIO口的时钟*/
  RCC_APB2PeriphClockCmd(HC_SR04_Echo_GPIO_CLK | HC_SR04_Trig_GPIO_CLK, ENABLE);

  /* 配置 NVIC 中断*/
  svNVIC_Configuration();

  /*--------------------------超声波Echo引脚配置-----------------------------*/
  /* 选择按键用到的GPIO */
  GPIO_InitStructure.GPIO_Pin = HC_SR04_Echo_GPIO_PIN;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING; /* 配置为浮空输入 */
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_Init(HC_SR04_Echo_GPIO_PORT, &GPIO_InitStructure);

  /* 选择EXTI的信号源 */
  GPIO_EXTILineConfig(HC_SR04_Echo_EXTI_PORTSOURCE, HC_SR04_Echo_EXTI_PINSOURCE);
  EXTI_InitStructure.EXTI_Line = HC_SR04_Echo_EXTI_LINE;

  /* EXTI为中断模式 */
  EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
  EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising_Falling; /* 上升下降沿中断 */
  /* 使能中断 */
  EXTI_InitStructure.EXTI_LineCmd = ENABLE;
  EXTI_Init(&EXTI_InitStructure);

  /*--------------------------超声波Trig引脚配置-----------------------------*/
  /* 选择按键用到的GPIO */
  GPIO_InitStructure.GPIO_Pin = HC_SR04_Trig_GPIO_PIN;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP; /* 配置为推挽输出 */
  GPIO_Init(HC_SR04_Trig_GPIO_PORT, &GPIO_InitStructure);
  printf("HC-SR04 Init\r\n");
}

void HC_SR04_Echo_IRQHandler(void)
{
  static uint32_t First_time = 0;
  // 确保是否产生了EXTI Line中断
  if (EXTI_GetITStatus(HC_SR04_Echo_EXTI_LINE) != RESET)
  {
    // printf("in");
    siFlag++;
    // 第一次上升沿
    if (siFlag == 1)
    {
      First_time = time;
    }
    // 第二次下降沿，测距结束
    else if (siFlag == 2)
    {
      siFlag = 0;
      Dis_time = time - First_time; // 10e-5s
      xSemaphoreGiveFromISR(sxHC_SR04_Handle, NULL);
    }

    //  清除中断标志位
    EXTI_ClearITPendingBit(HC_SR04_Echo_EXTI_LINE);
  }
}

/******************************************************************************
 * @brief 获取超声波返回的距离10Hz
 *
 * @return float 返回厘米单位的测距
 ******************************************************************************/
float fRead_SR04_Dis(void)
{

  float Dis;
  vDelay_ms(20);
  // 控制端输出一个高电平
  GPIO_SetBits(HC_SR04_Trig_GPIO_PORT, HC_SR04_Trig_GPIO_PIN);
  siFlag = 0;
  vDelay_us(40);
  GPIO_ResetBits(HC_SR04_Trig_GPIO_PORT, HC_SR04_Trig_GPIO_PIN);

  svGet_Semaphore(); // 获取信号量

  // 计算距离(time/Hz * 传播速度)/2，25°C空气中的音速为346m/s
  Dis = ((float)Dis_time / COUNTER_TIM_Hz * 346 * 1e2) / 2;
  // 若测距距离大于400cm则归400cm
  if (Dis > 400.0f)
    Dis = 400;

  //  计算距离cm
  return Dis;
}

// 获取信号量
static void svGet_Semaphore(void)
{
  if (!xSemaphoreTake(sxHC_SR04_Handle, 1000))
    printf("HC-SR04 test Out\n");
}
/*********************************************END OF FILE**********************/
