/**
  **************************************************************************
  * @file     MyDriver.c
  * @brief    驱动层总入口实现
  * @details  属于 MyDriver 驱动层：统一汇总各硬件驱动的初始化与周期任务接口，
  *           上层（main）只需调用 MyDriver_Init() 和 MyDriver_Loop()，
  *           不直接接触任何硬件寄存器与具体驱动文件。
  **************************************************************************
  */

/* includes ------------------------------------------------------------------*/
#include <stdio.h>                  /* 提供 printf 函数声明，避免隐式声明警告 */
#include "MyDriver.h"               /* 本层总入口接口声明 */
#include "Drv_ledSign.h"            /* 指示灯驱动：GPIO + TMR6 1ms 时基 */
#include "Drv_dataDisplay.h"        /* 数据显示驱动：USART1 + DMA1 */
uint8_t i = 0;
/**
  * @brief  驱动层总初始化
  * @note   内部依次调用指示灯驱动、数据显示驱动（USART1 + DMA1）的初始化，
  *         顺序不可颠倒：DMA 依赖串口已配置并使能。
  * @param  none
  * @retval none
  */
void MyDriver_Init(void)
{
    
  Drv_ledSign_Init();               /* 初始化指示灯引脚和 TMR6 1ms 时基 */
  Drv_datadisplay_Init();           /* 初始化串口1和 DMA1 */
}

/**
  * @brief  驱动层周期任务（在主循环中反复调用）
  * @note   所有处理均为非阻塞方式：LED 闪烁基于 TMR6 毫秒计数判断，
  *         串口发送为单字符阻塞等待（1 字符约 87us @115200）。
  * @param  none
  * @retval none
  */
void MyDriver_Loop(void)
{
  /* 蓝灯每隔 100ms 翻转一次电平（内部读取 TMR6 毫秒计数，不阻塞） */
  Drv_LedSign_Blink(100);

  /* 发送字符到串口1，可在串口助手中观察（直接传值，不是传地址） */
  //Drv_Usart1_SendData(i);
  printf("Hello\r\n");

}

