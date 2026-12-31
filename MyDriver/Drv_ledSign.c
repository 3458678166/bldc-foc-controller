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

/* 1ms 时基定时器定义：TMR6 为 16 位基本定时器，只支持向上计数、无引脚输出 */
#define LED_SIGN_TMR6               TMR6                    /* 使用 TMR6 作为 1ms 时基 */
#define LED_SIGN_TMR6_CLK           CRM_TMR6_PERIPH_CLOCK   /* TMR6 外设时钟 */
#define LED_SIGN_TMR6_CNT_FREQ      1000000UL               /* 分频后计数频率 1MHz，即 1 tick = 1us */
#define LED_SIGN_TMR6_PERIOD_1MS    1000UL                  /* 1ms 对应的计数个数（1000 * 1us） */

static volatile uint32_t Now_ms = 0;    /* 1ms 节拍计数，在中断中自增，必须加 volatile */
static uint32_t Last_ms = 0;            /* 上一次翻转时的毫秒时间戳，仅主循环访问 */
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
  Drv_gpio_LedSign_Init();               /* 初始化 PC14 为推挽输出，默认熄灭 */
  Drv_Tmr6_LedSign_Init();               /* 初始化 TMR6，每 1ms 产生一次更新事件 */
}

void Drv_gpio_LedSign_Init(void)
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
  * @brief  TMR6 定时器初始化，每 1ms 产生一次更新事件（溢出中断）
  * @note   计数时钟由 APB1 定时器时钟分频得到：先分频到 1MHz（1 tick = 1us），
  *         再让计数器数满 1000 个 tick 溢出，即 1ms 产生一次更新事件。
  *         分频值按当前实际时钟动态计算，主频从 8MHz 切到 288MHz 后仍为 1ms。
  * @param  none
  * @retval none
  */
void Drv_Tmr6_LedSign_Init(void)
{
  crm_clocks_freq_type clocks_freq;   /* 读取当前总线时钟 */
  uint32_t tmr6_clk;                   /* TMR6 计数输入时钟 */
  uint32_t tmr6_div;                   /* 预分频寄存器值 */

  tmr_counter_enable(TMR6, FALSE);                         /* 先停计数器，防重复初始化产生误更新事件 */
  crm_periph_clock_enable(CRM_TMR6_PERIPH_CLOCK, TRUE);    /* 开 TMR6 时钟 */

  /* TMR6 挂 APB1：APB1 不分频时定时器时钟 = APB1 时钟，否则 = APB1 * 2 */
  crm_clocks_freq_get(&clocks_freq);
  if(CRM->cfg_bit.apb1div == CRM_APB1_DIV_1)
    tmr6_clk = clocks_freq.apb1_freq;
  else
    tmr6_clk = clocks_freq.apb1_freq * 2U;

  tmr6_div = (tmr6_clk / 1000000UL) - 1U;                  /* 分频到 1MHz，1 tick = 1us */

  tmr_base_init(TMR6, 1000UL - 1U, tmr6_div);              /* 计数 1000 次 = 1ms 溢出一次 */

  tmr_flag_clear(TMR6, TMR_OVF_FLAG);                      /* 清 tmr_base_init 软件触发留下的标志 */

  tmr_interrupt_enable(TMR6, TMR_OVF_INT, TRUE);           /* 使能更新中断 */
  nvic_irq_enable(TMR6_DAC_GLOBAL_IRQn, 15, 0);             /* 开 NVIC 通道，优先级 15 */

  tmr_counter_enable(TMR6, TRUE);                          /* 启动计数器 */
}

void Drv_Tmr6_LedSign_ISR(void)
{
  Now_ms++;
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
void Drv_LedSign_Blink(uint16_t ms)
{
    if(Now_ms - Last_ms >= ms)
    {
      Last_ms = Now_ms;
      gpio_bits_toggle(LED_SIGN_GPIO_PORT, LED_SIGN_GPIO_PIN);
    }
    else
    {
      return;
    }
}

