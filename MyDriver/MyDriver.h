/**
  **************************************************************************
  * @file     MyDriver.h
  * @brief    驱动层总入口接口
  * @details  属于 MyDriver 驱动层：统一汇总各硬件驱动的初始化入口和周期任务，
  *           上层只需调用 MyDriver_Init() 与 MyDriver_Loop() 即可，
  *           无需关心具体外设的初始化顺序。
  **************************************************************************
  */

/* define to prevent recursive inclusion -------------------------------------*/
#ifndef __MYDRIVER_H
#define __MYDRIVER_H

#ifdef __cplusplus
extern "C" {
#endif

/* includes ------------------------------------------------------------------*/
#include "at32f435_437.h"           /* 提供 uint8_t 等标准类型 */

/* exported functions ------------------------------------------------------- */

/**
  * @brief  驱动层总初始化
  * @note   内部依次调用指示灯驱动、数据显示驱动（USART1 + DMA1）的初始化，
  *         顺序不可颠倒：DMA 依赖串口已配置并使能。
  * @param  none
  * @retval none
  */
void MyDriver_Init(void);

/**
  * @brief  驱动层周期任务，需在主循环中反复调用
  * @note   LED 闪烁基于 TMR6 毫秒计数判断，不阻塞主循环。
  * @param  none
  * @retval none
  */
void MyDriver_Loop(void);

#ifdef __cplusplus
}
#endif

#endif /* __MYDRIVER_H */

