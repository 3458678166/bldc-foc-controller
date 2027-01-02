/**
  **************************************************************************
  * @file     Drv_dataDisplay.h
  * @brief    数据上位机显示驱动层接口
  * @details  属于 MyDriver 驱动层：USART1（PB6 TX / PB7 RX）配合 DMA1 通道1
  *           向串口助手等上位机发送数据，硬件细节封装在 Drv_dataDisplay.c 中。
  **************************************************************************
  */

/* define to prevent recursive inclusion -------------------------------------*/
#ifndef __DRV_DATADISPLAY_H
#define __DRV_DATADISPLAY_H

#ifdef __cplusplus
extern "C" {
#endif

/* includes ------------------------------------------------------------------*/
#include "at32f435_437.h"           /* 提供 uint8_t / uint16_t 等标准类型 */
#include <stdio.h>
/* exported functions ------------------------------------------------------- */

/**
  * @brief  数据显示模块总初始化（USART1 + DMA1）
  * @note   内部按“先串口、后 DMA”顺序调用，缺一不可。
  * @param  none
  * @retval none
  */
void Drv_dataDisplay_Init(void);

/**
  * @brief  USART1 初始化（PB6 TX，PB7 RX，115200 8N1 无校验）
  * @param  none
  * @retval none
  */
void Drv_Usart1_Init(void);

/**
  * @brief  DMA1 通道1 初始化，用于 USART1 发送数据搬运
  * @note   必须在 Drv_Usart1_Init() 之后调用。
  * @param  none
  * @retval none
  */
void Drv_DMA1_Init(void);

/**
  * @brief  阻塞式串口发送单个字符（while 等待发送缓冲空）
  * @note   每调用一次只发送 1 个字节；发送多个字符请在外部循环调用。
  * @param  data 待发送的单个字节
  * @retval none
  */
void Drv_Usart1_SendData(uint8_t data);


void Drv_Usart1_SendString(const char *str);

/**
  * @brief  DMA 发送完成中断回调，由 DMA1_Channel1_IRQHandler 调用
  * @param  none
  * @retval none
  */
void Drv_DMA1_TxIsr(void);

/**
  * @brief  查询串口发送是否仍在进行（非阻塞）
  * @note   只读内部状态变量，不访问硬件寄存器、不等待，
  *         适合在主循环里做“发送完再发下一包”的节流判断。
  * @param  none
  * @retval 0：双缓冲已全部发完，可以开始下一包
  * @retval 1：还有数据在排队或 DMA 正在搬运
  */
uint8_t Drv_Usart1_TxBusy(void);



#ifdef __cplusplus
}
#endif

#endif /* __DRV_DATADISPLAY_H */

