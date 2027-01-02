/**
  **************************************************************************
  * @file     Drv_PwmMotor.h
  * @brief    左右无刷电机三相 PWM 驱动层接口
  * @details  属于 MyDriver 驱动层（硬件相关层）：
  *           - 左电机：TMR1 的 CH1/CH2/CH3 -> PA8/PA9/PA10（A/B/C 三相）；
  *           - 右电机：TMR8 的 CH1/CH2/CH3 -> PC6/PC7/PC8（A/B/C 三相）；
  *           - 三路均为普通 PWM 输出（无互补通道，栅极驱动 FD6287 只需 3 路输入），
  *             采用 PWM 模式 B：CNT >= CCR 时输出高电平，上电默认 0% 高电平；
  *           - 具体引脚、复用、频率等硬件细节全部封装在 Drv_PwmMotor.c 中。
  **************************************************************************
  */

/* define to prevent recursive inclusion -------------------------------------*/
#ifndef __DRV_PWMMOTOR_H
#define __DRV_PWMMOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

/* includes ------------------------------------------------------------------*/
#include "at32f435_437.h"           /* 提供 uint8_t / uint16_t 等标准类型 */

/* exported functions ------------------------------------------------------- */

/**
  * @brief  左电机初始化（TMR1：PA8=A 相，PA9=B 相，PA10=C 相）
  * @note   配置为三路 20kHz PWM 输出（PWM 模式 B，CNT >= CCR 输出高电平），
  *         中心对齐模式 1（0->PR->0 往返计数，FOC 用），初始 CCR 设为 PR + 1，
  *         保证上电 0% 高电平，初始化完成后定时器已启动。
  *         必须在系统时钟 system_clock_config() 之后调用（频率按当前 APB2 时钟动态计算）。
  * @param  none
  * @retval none
  */
void Drv_PwmMotor_Left_Init(void);

/**
  * @brief  右电机初始化（TMR8：PC6=A 相，PC7=B 相，PC8=C 相）
  * @note   配置为三路 20kHz PWM 输出（PWM 模式 B，CNT >= CCR 输出高电平），
  *         中心对齐模式 1（0->PR->0 往返计数，FOC 用），初始 CCR 设为 PR + 1，
  *         保证上电 0% 高电平，初始化完成后定时器已启动。
  *         必须在系统时钟 system_clock_config() 之后调用（频率按当前 APB2 时钟动态计算）。
  * @param  none
  * @retval none
  */
void Drv_PwmMotor_Right_Init(void);

/**
  * @brief  设置左电机 A/B/C 三相占空比（非阻塞，仅写 CCR）
  * @note   参数为“高电平占空比计数”，0 = 全低电平（关断），
  *         PR+1 = 全高电平（满占空比）。当前 288MHz 下 PR = 7200，即范围 0..7201。
  *         内部按 PWM 模式 B 换算（CCR = PR + 1 - duty）并带上限钳位。
  *         已开启 CCR 预装载，新值在下一个 PWM 周期边界生效，无半周期毛刺。
  * @param  a_duty A 相高电平计数（PA8 / CH1）
  * @param  b_duty B 相高电平计数（PA9 / CH2）
  * @param  c_duty C 相高电平计数（PA10 / CH3）
  * @retval none
  */
void Drv_PwmMotor_Left_SetDuty(uint16_t a_duty, uint16_t b_duty, uint16_t c_duty);

/**
  * @brief  设置右电机 A/B/C 三相占空比（非阻塞，仅写 CCR）
  * @note   参数为“高电平占空比计数”，0 = 全低电平（关断），
  *         PR+1 = 全高电平（满占空比）。当前 288MHz 下 PR = 7200，即范围 0..7201。
  *         内部按 PWM 模式 B 换算（CCR = PR + 1 - duty）并带上限钳位。
  *         已开启 CCR 预装载，新值在下一个 PWM 周期边界生效，无半周期毛刺。
  * @param  a_duty A 相高电平计数（PC6 / CH1）
  * @param  b_duty B 相高电平计数（PC7 / CH2）
  * @param  c_duty C 相高电平计数（PC8 / CH3）
  * @retval none
  */
void Drv_PwmMotor_Right_SetDuty(uint16_t a_duty, uint16_t b_duty, uint16_t c_duty);

#ifdef __cplusplus
}
#endif

#endif /* __DRV_PWMMOTOR_H */

