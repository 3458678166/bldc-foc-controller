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
#include "Drv_PwmMotor.h"           /* 电机 PWM 驱动：TMR1/TMR8 三相 20kHz */
#include "Drv_ReadEncoder.h"        /* 磁编码器驱动：SPI1/SPI2 读取 AS5047P 角度 */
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
  Drv_dataDisplay_Init();           /* 初始化串口1和 DMA1 */
  Drv_PwmMotor_Left_Init();         /* 初始化左电机三路 PWM（TMR1：PA8/PA9/PA10，0% 占空比） */
  Drv_PwmMotor_Right_Init();        /* 初始化右电机三路 PWM（TMR8：PC6/PC7/PC8，0% 占空比） */

  Drv_PwmMotor_Left_SetDuty(3600, 3600, 3600);   /* ≈49.99% 高电平 */
  Drv_PwmMotor_Right_SetDuty(3601, 3601, 3601);   /* ≈50.01% 高电平 */

  Drv_ReadEncoder_Left_Init();      /* 初始化左编码器（SPI1：PB3/PB4/PB5，CS=PC12） */
  Drv_ReadEncoder_Right_Init();     /* 初始化右编码器（SPI2：PB13/PB14/PB15，CS=PB0） */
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
  uint16_t right_angle = 0U;  /* 右编码器角度原始值（0..16383） */
  uint8_t ret;                /* 读取状态码，0 表示成功 */

  /* 蓝灯每隔 100ms 翻转一次电平（内部读取 TMR6 毫秒计数，不阻塞） */
  Drv_LedSign_Blink(100);

  /* 上一包没发完就跳过本次打印（只读状态变量，绝不等待，保证不卡主循环） */
  if(Drv_Usart1_TxBusy() == 0U)
  {
    /* 1. 读取右编码器角度（SPI2：PB13/PB14/PB15，CS=PB0） */
    ret = Drv_ReadEncoder_Right_ReadAngle(&right_angle);

    /* 2. 打印角度 + 状态码：ret=0 且角度随磁铁转动变化即为成功（第 1 列是角度，第 2 列是状态码） */
    printf("%u,%u\r\n", right_angle, ret);
  }

}

