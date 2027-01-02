/**
  **************************************************************************
  * @file     Drv_ReadEncoder.h
  * @brief    左右电机磁编码器 AS5047P 读取驱动层接口
  * @details  属于 MyDriver 驱动层（硬件相关层）：
  *           - 左编码器：SPI1（PB3=SCK、PB4=MISO、PB5=MOSI），片选 CS = PC12；
  *           - 右编码器：SPI2（PB13=SCK、PB14=MISO、PB15=MOSI），片选 CS = PB0；
  *           - 芯片 AS5047P，SPI 16 位帧、主机模式、软件片选；
  *           - 读取方式为“轮询 + 超时保护”，不占用 DMA（DMA 通道留给 ADC 电流采样）；
  *           - 引脚、复用、SPI 分频等硬件细节全部封装在 Drv_ReadEncoder.c 中。
  **************************************************************************
  */

/* define to prevent recursive inclusion -------------------------------------*/
#ifndef __DRV_READENCODER_H
#define __DRV_READENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

/* includes ------------------------------------------------------------------*/
#include "at32f435_437.h"           /* 提供 uint8_t / uint16_t 等标准类型 */

/* exported macros -----------------------------------------------------------*/
/* 读取返回状态码：0 表示成功，非 0 表示失败原因（FOC 据此判断角度是否有效） */
#define DRV_READENCODER_OK             0U    /* 读取成功，角度有效 */
#define DRV_READENCODER_ERR_PARAM      1U    /* 入参错误：角度出参指针为空 */
#define DRV_READENCODER_ERR_TIMEOUT    2U    /* SPI 等待标志超时：芯片未接或时钟异常 */
#define DRV_READENCODER_ERR_PARITY     3U    /* 回复帧偶校验失败：数据不可信 */
#define DRV_READENCODER_ERR_EF         4U    /* 芯片 EF 错误标志置位：磁场异常等 */

/* exported functions ------------------------------------------------------- */

/**
  * @brief  左编码器初始化（SPI1：PB3=SCK，PB4=MISO，PB5=MOSI，CS=PC12）
  * @note   内部顺序：GPIO（含片选先置高防假选中）-> SPI1 配置并使能。
  *         SPI 配置为 16 位帧、主机模式、软件片选、模式 1（空闲低电平、第 2 沿采样）。
  * @param  none
  * @retval none
  */
void Drv_ReadEncoder_Left_Init(void);

/**
  * @brief  右编码器初始化（SPI2：PB13=SCK，PB14=MISO，PB15=MOSI，CS=PB0）
  * @note   内部顺序：GPIO（含片选先置高防假选中）-> SPI2 配置并使能。
  *         SPI 配置为 16 位帧、主机模式、软件片选、模式 1（空闲低电平、第 2 沿采样）。
  * @param  none
  * @retval none
  */
void Drv_ReadEncoder_Right_Init(void);

/**
  * @brief  读取左编码器角度（AS5047P 原始 14 位角度值）
  * @note   采用 AS5047P 的流水线读法：连续两帧 16 位，第 2 帧回复即为本次角度，
  *         全程轮询（不占 DMA），带超时保护，可在 20kHz FOC 中断中调用。
  *         读取失败时不会修改 *angle，上层可保留上一次有效角度。
  * @param  angle 角度输出指针，成功时写入 0..16383（对应 0..360°）
  * @retval DRV_READENCODER_OK          读取成功
  * @retval DRV_READENCODER_ERR_PARAM   角度指针为空
  * @retval DRV_READENCODER_ERR_TIMEOUT SPI 等待超时
  * @retval DRV_READENCODER_ERR_PARITY  回复帧奇偶校验失败
  * @retval DRV_READENCODER_ERR_EF      芯片 EF 错误标志置位
  */
uint8_t Drv_ReadEncoder_Left_ReadAngle(uint16_t *angle);

/**
  * @brief  【调试用】读取左编码器原始 16 位回复帧，不做校验过滤
  * @note   用于排查通信问题：raw=0xFFFF 表示 MISO 悬空/未接；
  *         raw 为正常帧但返回 DRV_READENCODER_ERR_EF 表示芯片真的报磁场错误。
  * @param  raw   原始 16 位回复帧输出指针（必须非空）
  * @param  angle 角度输出指针（可为 NULL，不关心角度时传 0）
  * @retval 见 DRV_READENCODER_xxx 状态码
  */
uint8_t Drv_ReadEncoder_Left_ReadRaw(uint16_t *raw, uint16_t *angle);

/**
  * @brief  【调试用】读取左编码器两帧原始数据，第 2 帧故意发特征码 0x5555
  * @note   用于判别“回读自己发的数据”：若 rx2 == 0x5555 说明 MISO 没被芯片驱动
  *         （接线错、芯片没供电或 MISO/MOSI 短接）；若 rx2 是正常回复帧则芯片有响应。
  * @param  rx1 第 1 帧（读命令）收回的原始 16 位数据
  * @param  rx2 第 2 帧（0x5555）收回的原始 16 位数据
  * @retval 见 DRV_READENCODER_xxx 状态码
  */
uint8_t Drv_ReadEncoder_Left_ReadDiag(uint16_t *rx1, uint16_t *rx2);

/**
  * @brief  读取右编码器角度（AS5047P 原始 14 位角度值）
  * @note   与左编码器相同的流水线读法，全程轮询（不占 DMA），带超时保护。
  *         读取失败时不会修改 *angle，上层可保留上一次有效角度。
  * @param  angle 角度输出指针，成功时写入 0..16383（对应 0..360°）
  * @retval DRV_READENCODER_OK          读取成功
  * @retval DRV_READENCODER_ERR_PARAM   角度指针为空
  * @retval DRV_READENCODER_ERR_TIMEOUT SPI 等待超时
  * @retval DRV_READENCODER_ERR_PARITY  回复帧奇偶校验失败
  * @retval DRV_READENCODER_ERR_EF      芯片 EF 错误标志置位
  */
uint8_t Drv_ReadEncoder_Right_ReadAngle(uint16_t *angle);

#ifdef __cplusplus
}
#endif

#endif /* __DRV_READENCODER_H */
