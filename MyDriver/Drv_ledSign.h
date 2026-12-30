/**
  **************************************************************************
  * @file     Drv_ledSign.h
  * @brief    header file of led sign driver
  * @details  指示灯接 PC14，高电平点亮，推挽输出。
  *           本文件属于 MyDriver 驱动层，仅对外暴露指示灯控制接口，
  *           端口/引脚/有效电平等硬件细节封装在 Drv_ledSign.c 中。
  **************************************************************************
  */

/* define to prevent recursive inclusion -------------------------------------*/
#ifndef __DRV_LEDSIGN_H
#define __DRV_LEDSIGN_H

#ifdef __cplusplus
extern "C" {
#endif

/* includes ------------------------------------------------------------------*/
#include "at32f435_437.h"

/* exported types ------------------------------------------------------------*/
/* exported constants --------------------------------------------------------*/
/* exported macro ------------------------------------------------------------*/
/* exported functions ------------------------------------------------------- */

/**
  * @brief  指示灯引脚初始化
  * @note   配置 PC14 为推挽输出，高电平点亮，初始化完成后默认熄灭；
  *         函数内部已完成端口时钟开启，调用前无需手动开时钟。
  * @param  none
  * @retval none
  */
void Drv_ledSign_Init(void);

/**
  * @brief  点亮指示灯
  * @param  none
  * @retval none
  */
void Drv_ledSign_ON(void);

/**
  * @brief  熄灭指示灯
  * @param  none
  * @retval none
  */
void Drv_ledSign_OFF(void);

/**
  * @brief  非阻塞闪烁（以 ms 为半周期翻转一次）
  * @note   基于 SysTick 1ms 时基计数，函数不阻塞；需在主循环中反复调用，
  *         例如 while(1) { Drv_ledSign_Blink(500U); } 每 500ms 翻转一次。
  *         ms 为 0 时关闭闪烁并熄灭指示灯。
  * @param  ms 闪烁半周期，单位毫秒
  * @retval none
  */
void Drv_ledSign_Blink(uint16_t ms);

#ifdef __cplusplus
}
#endif

#endif /* __DRV_LEDSIGN_H */

