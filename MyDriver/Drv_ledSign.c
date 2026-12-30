/**
  **************************************************************************
  * @file     Drv_ledSign.c
  * @brief    指示灯（LED Sign）驱动层实现
  * @details  属于 MyDriver 驱动层（硬件相关层）：
  *           - 只依赖 AT32 标准外设库（GPIO / CRM），不依赖任何上层业务逻辑；
  *           - 硬件连接信息（端口、引脚、有效电平）集中在文件顶部的宏中，
  *             后续改板只需修改宏，不改动驱动接口；
  *           - 所有操作均为直接写寄存器（BSC/BC），无循环等待，耗时可忽略，
  *             可在主循环或低优先级任务中安全调用。
  **************************************************************************
  */

/* includes ------------------------------------------------------------------*/
#include "Drv_ledSign.h"            /* 本驱动接口声明 */

/* private macros ------------------------------------------------------------*/
/* 硬件连接定义：指示灯接 PC14，高电平点亮（推挽输出） */
#define LED_SIGN_GPIO_PORT          GPIOC                   /* 指示灯所在 GPIO 端口 */
#define LED_SIGN_GPIO_CLK           CRM_GPIOC_PERIPH_CLOCK  /* 指示灯所在端口的时钟 */
#define LED_SIGN_GPIO_PIN           GPIO_PINS_14            /* 指示灯引脚号：Pin 14 */

/* 有效电平定义：高电平点亮。改板为低电平点亮时只需交换下面两行 */
#define LED_SIGN_ON_LEVEL           TRUE                    /* 点亮时引脚输出的电平（confirm_state 类型） */
#define LED_SIGN_OFF_LEVEL          FALSE                   /* 熄灭时引脚输出的电平（confirm_state 类型） */

/* private functions ---------------------------------------------------------*/

/**
  * @brief  指示灯引脚初始化
  * @note   初始化顺序为“先开时钟 -> 预置熄灭电平 -> 再切输出模式”，
  *         避免引脚刚切换为输出时输出寄存器为随机值导致上电闪一下。
  * @param  none
  * @retval none
  */
void Drv_ledSign_Init(void)
{
  gpio_init_type gpio_init_struct;                              /* GPIO 初始化参数结构体 */

  /* 1. 开启 GPIOC 外设时钟，未开时钟时后续寄存器写入无效 */
  crm_periph_clock_enable(LED_SIGN_GPIO_CLK, TRUE);

  /* 2. 填充默认值，防止结构体中未赋值字段为栈上的随机值 */
  gpio_default_para_init(&gpio_init_struct);

  /* 3. 配置为推挽输出，无上下拉，中等驱动强度（指示灯负载小，无需强驱动） */
  gpio_init_struct.gpio_pins = LED_SIGN_GPIO_PIN;               /* 选择 PC14 */
  gpio_init_struct.gpio_mode = GPIO_MODE_OUTPUT;                /* 通用输出模式 */
  gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;       /* 推挽输出 */
  gpio_init_struct.gpio_pull = GPIO_PULL_NONE;                  /* 不使用内部上下拉 */
  gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_MODERATE; /* 中等驱动能力 */

  /* 4. 在切换为输出前预置熄灭电平，保证上电瞬间指示灯不误亮 */
  gpio_bits_write(LED_SIGN_GPIO_PORT, LED_SIGN_GPIO_PIN, LED_SIGN_OFF_LEVEL);

  /* 5. 写入 GPIO 配置寄存器，完成引脚初始化 */
  gpio_init(LED_SIGN_GPIO_PORT, &gpio_init_struct);
}

/**
  * @brief  点亮指示灯
  * @param  none
  * @retval none
  */
void Drv_ledSign_ON(void)
{
  /* 输出有效电平（高电平）点亮指示灯 */
  gpio_bits_write(LED_SIGN_GPIO_PORT, LED_SIGN_GPIO_PIN, LED_SIGN_ON_LEVEL);
}

/**
  * @brief  熄灭指示灯
  * @param  none
  * @retval none
  */
void Drv_ledSign_OFF(void)
{
  /* 输出无效电平（低电平）熄灭指示灯 */
  gpio_bits_write(LED_SIGN_GPIO_PORT, LED_SIGN_GPIO_PIN, LED_SIGN_OFF_LEVEL);
}

