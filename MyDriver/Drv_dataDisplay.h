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

/* exported functions ------------------------------------------------------- */

/**
  * @brief  数据显示模块总初始化（USART1 + DMA1）
  * @note   内部按“先串口、后 DMA”顺序调用，缺一不可。
  * @param  none
  * @retval none
  */
void Drv_datadisplay_Init(void);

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
  * @brief  通过 DMA 发送一串数据（非阻塞）
  * @param  data 待发送数据首地址（搬运期间不可修改）
  * @param  len  待发送字节数
  * @retval none
  */
void Drv_Usart1_SendDma(const uint8_t *data, uint16_t len);

/**
  * @brief  DMA 发送完成中断回调，由 DMA1_Channel1_IRQHandler 调用
  * @param  none
  * @retval none
  */
void Drv_DMA1_TxIsr(void);

#ifdef __cplusplus
}
#endif

#endif /* __DRV_DATADISPLAY_H */

