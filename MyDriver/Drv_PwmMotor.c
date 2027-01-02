/**
  **************************************************************************
  * @file     Drv_PwmMotor.c
  * @brief    左右无刷电机三相 PWM 驱动层实现
  * @details  属于 MyDriver 驱动层（硬件相关层）：
  *           - 左电机使用高级定时器 TMR1 的 CH1/CH2/CH3，引脚 PA8/PA9/PA10；
  *           - 右电机使用高级定时器 TMR8 的 CH1/CH2/CH3，引脚 PC6/PC7/PC8；
  *           - 两路定时器都挂在 APB2 上，计数时钟按 APB2 分频动态计算；
  *           - PWM 频率固定 20kHz（FOC 电流环常用频率），中心对齐模式 1，初始占空比 0%；
  *           - 初始化按“GPIO -> 时基 -> 通道（含开主输出和启动计数）”三步拆分；
  *           - 只依赖 AT32 标准外设库，不依赖上层业务逻辑。
  **************************************************************************
  */

/* includes ------------------------------------------------------------------*/
#include "Drv_PwmMotor.h"           /* 本驱动接口声明 */

/* private macros ------------------------------------------------------------*/
/* PWM 频率：20kHz，对应周期 50us，满足无刷电机 FOC 电流环常用频率 */
#define PWMMOTOR_PWM_FREQ_HZ        20000UL

/* 左电机硬件定义：TMR1 CH1/CH2/CH3 -> PA8/PA9/PA10（A/B/C 三相） */
#define PWMMOTOR_LEFT_TMR           TMR1                    /* 左电机使用 TMR1 */
#define PWMMOTOR_LEFT_TMR_CLK       CRM_TMR1_PERIPH_CLOCK   /* TMR1 外设时钟 */
#define PWMMOTOR_LEFT_GPIO_PORT     GPIOA                   /* 左电机引脚在 GPIOA */
#define PWMMOTOR_LEFT_GPIO_CLK      CRM_GPIOA_PERIPH_CLOCK  /* GPIOA 外设时钟 */
#define PWMMOTOR_LEFT_PIN_A         GPIO_PINS_8             /* PA8 -> TMR1_CH1（A 相） */
#define PWMMOTOR_LEFT_PIN_B         GPIO_PINS_9             /* PA9 -> TMR1_CH2（B 相） */
#define PWMMOTOR_LEFT_PIN_C         GPIO_PINS_10            /* PA10 -> TMR1_CH3（C 相） */
#define PWMMOTOR_LEFT_PIN_LIST      (PWMMOTOR_LEFT_PIN_A | PWMMOTOR_LEFT_PIN_B | PWMMOTOR_LEFT_PIN_C) /* 三相引脚合集 */
#define PWMMOTOR_LEFT_SRC_A         GPIO_PINS_SOURCE8       /* PA8 的引脚源编号 */
#define PWMMOTOR_LEFT_SRC_B         GPIO_PINS_SOURCE9       /* PA9 的引脚源编号 */
#define PWMMOTOR_LEFT_SRC_C         GPIO_PINS_SOURCE10      /* PA10 的引脚源编号 */
#define PWMMOTOR_LEFT_PIN_MUX       GPIO_MUX_1              /* PA8/PA9/PA10 复用功能 1 为 TMR1_CH1/2/3 */

/* 右电机硬件定义：TMR8 CH1/CH2/CH3 -> PC6/PC7/PC8（A/B/C 三相） */
#define PWMMOTOR_RIGHT_TMR          TMR8                    /* 右电机使用 TMR8 */
#define PWMMOTOR_RIGHT_TMR_CLK      CRM_TMR8_PERIPH_CLOCK   /* TMR8 外设时钟 */
#define PWMMOTOR_RIGHT_GPIO_PORT    GPIOC                   /* 右电机引脚在 GPIOC */
#define PWMMOTOR_RIGHT_GPIO_CLK     CRM_GPIOC_PERIPH_CLOCK  /* GPIOC 外设时钟 */
#define PWMMOTOR_RIGHT_PIN_A        GPIO_PINS_6             /* PC6 -> TMR8_CH1（A 相） */
#define PWMMOTOR_RIGHT_PIN_B        GPIO_PINS_7             /* PC7 -> TMR8_CH2（B 相） */
#define PWMMOTOR_RIGHT_PIN_C        GPIO_PINS_8             /* PC8 -> TMR8_CH3（C 相） */
#define PWMMOTOR_RIGHT_PIN_LIST     (PWMMOTOR_RIGHT_PIN_A | PWMMOTOR_RIGHT_PIN_B | PWMMOTOR_RIGHT_PIN_C) /* 三相引脚合集 */
#define PWMMOTOR_RIGHT_SRC_A        GPIO_PINS_SOURCE6       /* PC6 的引脚源编号 */
#define PWMMOTOR_RIGHT_SRC_B        GPIO_PINS_SOURCE7       /* PC7 的引脚源编号 */
#define PWMMOTOR_RIGHT_SRC_C        GPIO_PINS_SOURCE8       /* PC8 的引脚源编号 */
#define PWMMOTOR_RIGHT_PIN_MUX      GPIO_MUX_3              /* PC6/PC7/PC8 复用功能 3 为 TMR8_CH1/2/3 */

/* 引脚电气属性：复用推挽输出，强驱动，满足电机驱动栅极信号边沿要求 */
#define PWMMOTOR_GPIO_MODE          GPIO_MODE_MUX               /* 复用模式，引脚交给定时器控制 */
#define PWMMOTOR_GPIO_OUT_TYPE      GPIO_OUTPUT_PUSH_PULL       /* 推挽输出 */
#define PWMMOTOR_GPIO_PULL          GPIO_PULL_NONE              /* 不使用内部上下拉 */
#define PWMMOTOR_GPIO_DRIVE         GPIO_DRIVE_STRENGTH_STRONGER /* 较强驱动能力 */

/* private functions ---------------------------------------------------------*/
static void Drv_PwmMotor_Left_GPIO_Init(void);      /* 左电机 GPIO 与复用配置 */
static void Drv_PwmMotor_Right_GPIO_Init(void);     /* 右电机 GPIO 与复用配置 */
static void Drv_PwmMotor_Left_Timer_Init(void);     /* 左电机时基（TMR1）配置 */
static void Drv_PwmMotor_Right_Timer_Init(void);    /* 右电机时基（TMR8）配置 */
static void Drv_PwmMotor_Left_Channel_Init(void);   /* 左电机三路通道 + 主输出 + 启动计数 */
static void Drv_PwmMotor_Right_Channel_Init(void);  /* 右电机三路通道 + 主输出 + 启动计数 */

/* exported functions ------------------------------------------------------- */

/**
  * @brief  左电机初始化（TMR1：PA8=A 相，PA9=B 相，PA10=C 相）
  * @note   顺序固定为 GPIO -> 时基 -> 通道：先配引脚复用，再配时基，
  *         最后配通道并打开主输出、启动计数器，避免通道未配好就输出毛刺。
  *         初始化完成后三路输出 20kHz、0% 占空比。
  * @param  none
  * @retval none
  */
void Drv_PwmMotor_Left_Init(void)
{
  Drv_PwmMotor_Left_GPIO_Init();      /* 1. 开启时钟并绑定 PA8/PA9/PA10 到 TMR1 通道 */
  Drv_PwmMotor_Left_Timer_Init();     /* 2. 配置 TMR1 时基（20kHz），此时计数器仍停止 */
  Drv_PwmMotor_Left_Channel_Init();   /* 3. 配置三路 PWM 通道并启动计数输出 */
}

/**
  * @brief  右电机初始化（TMR8：PC6=A 相，PC7=B 相，PC8=C 相）
  * @note   顺序固定为 GPIO -> 时基 -> 通道：先配引脚复用，再配时基，
  *         最后配通道并打开主输出、启动计数器，避免通道未配好就输出毛刺。
  *         初始化完成后三路输出 20kHz、0% 占空比。
  * @param  none
  * @retval none
  */
void Drv_PwmMotor_Right_Init(void)
{
  Drv_PwmMotor_Right_GPIO_Init();     /* 1. 开启时钟并绑定 PC6/PC7/PC8 到 TMR8 通道 */
  Drv_PwmMotor_Right_Timer_Init();    /* 2. 配置 TMR8 时基（20kHz），此时计数器仍停止 */
  Drv_PwmMotor_Right_Channel_Init();  /* 3. 配置三路 PWM 通道并启动计数输出 */
}

/**
  * @brief  获取 APB2 定时器计数时钟频率（TMR1/TMR8 挂 APB2）
  * @note   AT32 与 STM32 类似：APB2 不分频时定时器时钟 = APB2 时钟，
  *         APB2 分频时定时器时钟 = APB2 时钟 * 2。
  *         当前 288MHz 系统时钟下 APB2 = 144MHz，定时器时钟 = 288MHz。
  * @param  none
  * @retval 定时器计数输入时钟频率（Hz）
  */
static uint32_t Drv_PwmMotor_GetApb2TmrClk(void)
{
  crm_clocks_freq_type clocks_freq;   /* 读取当前总线时钟 */

  crm_clocks_freq_get(&clocks_freq);  /* 读取 CRM 中的当前各总线频率 */

  /* APB2 不分频时定时器时钟等于 APB2 时钟，否则等于 APB2 时钟 * 2 */
  if(CRM->cfg_bit.apb2div == CRM_APB2_DIV_1)
  {
    return clocks_freq.apb2_freq;     /* APB2 不分频：直接返回 APB2 频率 */
  }

  return clocks_freq.apb2_freq * 2U;  /* APB2 有分频：定时器时钟为 APB2 频率的 2 倍 */
}

/**
  * @brief  计算中心对齐模式下 20kHz PWM 的周期寄存器值（PR）
  * @note   中心对齐时计数器 0->PR->0 往返一次为一个 PWM 周期，共计数 2*PR 次，
  *         因此 PR = 定时器时钟 / (2 * PWM 频率)。当前 288MHz 下返回 7200，
  *         对应一个周期 2*7200 = 14400 个时钟，即 20kHz。
  *         时基配置和通道初始化（0% 高电平需要 CCR 初值 = PR + 1）共用本函数。
  * @param  none
  * @retval 周期寄存器 PR 值（已做下限/上限保护，范围 1..65535）
  */
static uint32_t Drv_PwmMotor_GetPr(void)
{
  uint32_t pwm_pr;                    /* 周期寄存器 PR 值 */

  /* 中心对齐一个周期往返计数 2*PR 次，故 PR = 时钟 / (2 * 频率) */
  pwm_pr = Drv_PwmMotor_GetApb2TmrClk() / (PWMMOTOR_PWM_FREQ_HZ * 2UL);

  /* 保护：PR 至少为 1，防止极端时钟下算出 0，计数器无法正常往返 */
  if(pwm_pr == 0U)
  {
    pwm_pr = 1U;
  }

  /* 保护：高级定时器为 16 位，PR 超过 65535 会溢出，钳位到最大合法值 */
  if(pwm_pr > 65535UL)
  {
    pwm_pr = 65535UL;
  }

  return pwm_pr;
}

/**
  * @brief  将“高电平占空比计数”换算为 PWM 模式 B 的 CCR 值
  * @note   模式 B 下高电平占比 = (PR + 1 - CCR) / (PR + 1)，
  *         即对上层约定的 duty（高电平计数，0..PR+1，0=全低、PR+1=全高）
  *         需要换算成 CCR = (PR + 1) - duty。
  *         若直接写 duty 会在模式 B 下极性相反（duty=0 变满占空比）。
  * @param  duty 高电平占空比计数，0 = 全低电平，PR+1 = 全高电平
  * @retval 写入 CCR 寄存器的比较值（已做上限钳位）
  */
static uint32_t Drv_PwmMotor_DutyToCcr(uint16_t duty)
{
  uint32_t pwm_pr;                    /* 中心对齐周期寄存器 PR 值 */

  pwm_pr = Drv_PwmMotor_GetPr();      /* 取 PR 值，用于算出占空比上限 */

  /* 保护：duty 超出上限（PR+1）时钳位到 PR+1，对应 0% 高电平，避免 CCR 下溢/非法 */
  if((uint32_t)duty > (pwm_pr + 1U))
  {
    duty = (uint16_t)(pwm_pr + 1U);
  }

  return (pwm_pr + 1U) - (uint32_t)duty;  /* 模式 B：CCR = 周期计数 + 1 - 高电平计数 */
}

/**
  * @brief  左电机 GPIO 初始化（PA8/PA9/PA10 复用为 TMR1_CH1/CH2/CH3）
  * @note   开 GPIOA 和 TMR1 时钟 -> 引脚复用推挽 -> 绑定复用功能 1。
  * @param  none
  * @retval none
  */
static void Drv_PwmMotor_Left_GPIO_Init(void)
{
  gpio_init_type gpio_init_struct;    /* GPIO 初始化参数结构体 */

  /* 1. 开启 GPIOA 和 TMR1 外设时钟，未开时钟时寄存器写入无效 */
  crm_periph_clock_enable(PWMMOTOR_LEFT_GPIO_CLK, TRUE);
  crm_periph_clock_enable(PWMMOTOR_LEFT_TMR_CLK, TRUE);

  /* 2. 填充 GPIO 默认值，防止未赋值字段为栈上随机值 */
  gpio_default_para_init(&gpio_init_struct);

  /* 3. 配置 PA8/PA9/PA10 为复用推挽输出，交由 TMR1 外设控制 */
  gpio_init_struct.gpio_pins = PWMMOTOR_LEFT_PIN_LIST;          /* 选中 PA8、PA9、PA10 */
  gpio_init_struct.gpio_mode = PWMMOTOR_GPIO_MODE;              /* 复用模式 */
  gpio_init_struct.gpio_out_type = PWMMOTOR_GPIO_OUT_TYPE;      /* 推挽输出 */
  gpio_init_struct.gpio_pull = PWMMOTOR_GPIO_PULL;              /* 无上下拉 */
  gpio_init_struct.gpio_drive_strength = PWMMOTOR_GPIO_DRIVE;   /* 驱动强度 */
  gpio_init(PWMMOTOR_LEFT_GPIO_PORT, &gpio_init_struct);        /* 写入 GPIO 配置 */

  /* 4. 将 PA8/PA9/PA10 分别绑定到 TMR1_CH1/CH2/CH3（复用功能 1） */
  gpio_pin_mux_config(PWMMOTOR_LEFT_GPIO_PORT, PWMMOTOR_LEFT_SRC_A, PWMMOTOR_LEFT_PIN_MUX);
  gpio_pin_mux_config(PWMMOTOR_LEFT_GPIO_PORT, PWMMOTOR_LEFT_SRC_B, PWMMOTOR_LEFT_PIN_MUX);
  gpio_pin_mux_config(PWMMOTOR_LEFT_GPIO_PORT, PWMMOTOR_LEFT_SRC_C, PWMMOTOR_LEFT_PIN_MUX);
}

/**
  * @brief  右电机 GPIO 初始化（PC6/PC7/PC8 复用为 TMR8_CH1/CH2/CH3）
  * @note   开 GPIOC 和 TMR8 时钟 -> 引脚复用推挽 -> 绑定复用功能 3。
  * @param  none
  * @retval none
  */
static void Drv_PwmMotor_Right_GPIO_Init(void)
{
  gpio_init_type gpio_init_struct;    /* GPIO 初始化参数结构体 */

  /* 1. 开启 GPIOC 和 TMR8 外设时钟，未开时钟时寄存器写入无效 */
  crm_periph_clock_enable(PWMMOTOR_RIGHT_GPIO_CLK, TRUE);
  crm_periph_clock_enable(PWMMOTOR_RIGHT_TMR_CLK, TRUE);

  /* 2. 填充 GPIO 默认值，防止未赋值字段为栈上随机值 */
  gpio_default_para_init(&gpio_init_struct);

  /* 3. 配置 PC6/PC7/PC8 为复用推挽输出，交由 TMR8 外设控制 */
  gpio_init_struct.gpio_pins = PWMMOTOR_RIGHT_PIN_LIST;         /* 选中 PC6、PC7、PC8 */
  gpio_init_struct.gpio_mode = PWMMOTOR_GPIO_MODE;              /* 复用模式 */
  gpio_init_struct.gpio_out_type = PWMMOTOR_GPIO_OUT_TYPE;      /* 推挽输出 */
  gpio_init_struct.gpio_pull = PWMMOTOR_GPIO_PULL;              /* 无上下拉 */
  gpio_init_struct.gpio_drive_strength = PWMMOTOR_GPIO_DRIVE;   /* 驱动强度 */
  gpio_init(PWMMOTOR_RIGHT_GPIO_PORT, &gpio_init_struct);       /* 写入 GPIO 配置 */

  /* 4. 将 PC6/PC7/PC8 分别绑定到 TMR8_CH1/CH2/CH3（复用功能 3） */
  gpio_pin_mux_config(PWMMOTOR_RIGHT_GPIO_PORT, PWMMOTOR_RIGHT_SRC_A, PWMMOTOR_RIGHT_PIN_MUX);
  gpio_pin_mux_config(PWMMOTOR_RIGHT_GPIO_PORT, PWMMOTOR_RIGHT_SRC_B, PWMMOTOR_RIGHT_PIN_MUX);
  gpio_pin_mux_config(PWMMOTOR_RIGHT_GPIO_PORT, PWMMOTOR_RIGHT_SRC_C, PWMMOTOR_RIGHT_PIN_MUX);
}

/**
  * @brief  左电机时基配置（TMR1，20kHz 中心对齐）
  * @note   只配置时基，不启动计数器；计数器由 Channel_Init 最后统一启动。
  *         中心对齐模式 1：计数器 0->PR->0 往返计数，PWM 波形关于周期中心对称，
  *         FOC 可在计数到顶/底的时刻安全采样电流（避开开关噪声）。
  * @param  none
  * @retval none
  */
static void Drv_PwmMotor_Left_Timer_Init(void)
{
  uint32_t pwm_pr;                    /* 中心对齐周期寄存器 PR 值 */

  tmr_counter_enable(PWMMOTOR_LEFT_TMR, FALSE);   /* 先停计数器，防止初始化过程中产生误 PWM */

  /* 1. 设置为中心对齐模式 1（TWO_WAY_1）：0->PR 再 PR->0 往返计数 */
  tmr_cnt_dir_set(PWMMOTOR_LEFT_TMR, TMR_COUNT_TWO_WAY_1);

  pwm_pr = Drv_PwmMotor_GetPr();                  /* 动态读取 APB2 时钟并算出 20kHz 对应的 PR */

  /* 2. 重复计数器设为 1：中心对齐时上溢、下溢各会产生事件，RPR=1 使整周期只产生一次更新事件 */
  tmr_repetition_counter_set(PWMMOTOR_LEFT_TMR, 1U);

  tmr_base_init(PWMMOTOR_LEFT_TMR, pwm_pr, 0U);   /* 预分频 0，PR = pwm_pr */
  tmr_flag_clear(PWMMOTOR_LEFT_TMR, TMR_OVF_FLAG);/* 清软件触发更新留下的溢出标志 */

  /* 3. 使能 PR 预装载（ARPE）：运行中若改周期，新值在更新事件才生效，避免半周期毛刺 */
  tmr_period_buffer_enable(PWMMOTOR_LEFT_TMR, TRUE);
}

/**
  * @brief  右电机时基配置（TMR8，20kHz 中心对齐）
  * @note   只配置时基，不启动计数器；计数器由 Channel_Init 最后统一启动。
  *         中心对齐模式 1：计数器 0->PR->0 往返计数，PWM 波形关于周期中心对称，
  *         FOC 可在计数到顶/底的时刻安全采样电流（避开开关噪声）。
  * @param  none
  * @retval none
  */
static void Drv_PwmMotor_Right_Timer_Init(void)
{
  uint32_t pwm_pr;                    /* 中心对齐周期寄存器 PR 值 */

  tmr_counter_enable(PWMMOTOR_RIGHT_TMR, FALSE);  /* 先停计数器，防止初始化过程中产生误 PWM */

  /* 1. 设置为中心对齐模式 1（TWO_WAY_1）：0->PR 再 PR->0 往返计数 */
  tmr_cnt_dir_set(PWMMOTOR_RIGHT_TMR, TMR_COUNT_TWO_WAY_1);

  pwm_pr = Drv_PwmMotor_GetPr();                  /* 动态读取 APB2 时钟并算出 20kHz 对应的 PR */

  /* 2. 重复计数器设为 1：中心对齐时上溢、下溢各会产生事件，RPR=1 使整周期只产生一次更新事件 */
  tmr_repetition_counter_set(PWMMOTOR_RIGHT_TMR, 1U);

  tmr_base_init(PWMMOTOR_RIGHT_TMR, pwm_pr, 0U);  /* 预分频 0，PR = pwm_pr */
  tmr_flag_clear(PWMMOTOR_RIGHT_TMR, TMR_OVF_FLAG);/* 清软件触发更新留下的溢出标志 */

  /* 3. 使能 PR 预装载（ARPE）：运行中若改周期，新值在更新事件才生效，避免半周期毛刺 */
  tmr_period_buffer_enable(PWMMOTOR_RIGHT_TMR, TRUE);
}

/**
  * @brief  左电机三路 PWM 通道配置并启动输出（TMR1 CH1/CH2/CH3）
  * @note   栅极驱动器 FD6287 只需三路输入，因此不使用互补通道，由驱动芯片内部
  *         产生上下桥互补信号和死区。
  *         通道配置为 PWM 模式 B：CNT >= CCR 时输出高电平、高电平有效；
  *         高电平占比 = (PR + 1 - CCR) / (PR + 1)，CCR 越大高电平越少。
  *         初始 CCR 写“PR + 1”（即超过最大 CNT），保证初始 0% 高电平、
  *         电机不会上电误转；随后打开主输出并启动计数器。
  * @param  none
  * @retval none
  */
static void Drv_PwmMotor_Left_Channel_Init(void)
{
  tmr_output_config_type out_cfg;     /* 输出通道配置结构体 */
  uint32_t pwm_pr;                    /* 中心对齐周期寄存器 PR 值 */

  pwm_pr = Drv_PwmMotor_GetPr();      /* 取 PR 值，用于算出“0% 高电平”的 CCR 初值 */

  /* 1. 先填默认值，防止结构体中未赋值字段为随机值 */
  tmr_output_default_para_init(&out_cfg);
  out_cfg.oc_mode = TMR_OUTPUT_CONTROL_PWM_MODE_B;  /* PWM 模式 B：CNT >= CCR 时输出有效电平 */
  out_cfg.oc_polarity = TMR_OUTPUT_ACTIVE_HIGH;     /* 有效电平为高电平 */
  out_cfg.oc_idle_state = FALSE;                    /* 定时器空闲时输出低电平 */
  out_cfg.occ_output_state = FALSE;                 /* 不使用互补通道（FD6287 只需三路输入） */
  out_cfg.occ_idle_state = FALSE;                   /* 互补空闲电平保持低（未使用） */
  out_cfg.occ_polarity = TMR_OUTPUT_ACTIVE_HIGH;    /* 互补极性保持默认（未使用） */
  out_cfg.oc_output_state = TRUE;                   /* 使能当前通道输出 */

  /* 2. 依次配置 CH1（A 相）、CH2（B 相）、CH3（C 相） */
  tmr_output_channel_config(PWMMOTOR_LEFT_TMR, TMR_SELECT_CHANNEL_1, &out_cfg);
  tmr_output_channel_config(PWMMOTOR_LEFT_TMR, TMR_SELECT_CHANNEL_2, &out_cfg);
  tmr_output_channel_config(PWMMOTOR_LEFT_TMR, TMR_SELECT_CHANNEL_3, &out_cfg);

  /* 3. 模式 B 下 CCR 必须大于最大 CNT(PR) 才能保持 0% 高电平，因此初值写 PR + 1 */
  tmr_channel_value_set(PWMMOTOR_LEFT_TMR, TMR_SELECT_CHANNEL_1, pwm_pr + 1U);
  tmr_channel_value_set(PWMMOTOR_LEFT_TMR, TMR_SELECT_CHANNEL_2, pwm_pr + 1U);
  tmr_channel_value_set(PWMMOTOR_LEFT_TMR, TMR_SELECT_CHANNEL_3, pwm_pr + 1U);

  /* 3.1 使能 CCR 预装载（OCPE）：FOC 中断里改占空比时新值在周期边界生效，避免半周期毛刺 */
  tmr_output_channel_buffer_enable(PWMMOTOR_LEFT_TMR, TMR_SELECT_CHANNEL_1, TRUE);
  tmr_output_channel_buffer_enable(PWMMOTOR_LEFT_TMR, TMR_SELECT_CHANNEL_2, TRUE);
  tmr_output_channel_buffer_enable(PWMMOTOR_LEFT_TMR, TMR_SELECT_CHANNEL_3, TRUE);

  /* 4. 高级定时器必须打开主输出（MOE），否则引脚不会有 PWM 输出 */
  tmr_output_enable(PWMMOTOR_LEFT_TMR, TRUE);

  /* 5. 通道就绪后才启动计数器，避免输出未配置好时的毛刺 */
  tmr_counter_enable(PWMMOTOR_LEFT_TMR, TRUE);
}

/**
  * @brief  右电机三路 PWM 通道配置并启动输出（TMR8 CH1/CH2/CH3）
  * @note   栅极驱动器 FD6287 只需三路输入，因此不使用互补通道，由驱动芯片内部
  *         产生上下桥互补信号和死区。
  *         通道配置为 PWM 模式 B：CNT >= CCR 时输出高电平、高电平有效；
  *         高电平占比 = (PR + 1 - CCR) / (PR + 1)，CCR 越大高电平越少。
  *         初始 CCR 写“PR + 1”（即超过最大 CNT），保证初始 0% 高电平、
  *         电机不会上电误转；随后打开主输出并启动计数器。
  * @param  none
  * @retval none
  */
static void Drv_PwmMotor_Right_Channel_Init(void)
{
  tmr_output_config_type out_cfg;     /* 输出通道配置结构体 */
  uint32_t pwm_pr;                    /* 中心对齐周期寄存器 PR 值 */

  pwm_pr = Drv_PwmMotor_GetPr();      /* 取 PR 值，用于算出“0% 高电平”的 CCR 初值 */

  /* 1. 先填默认值，防止结构体中未赋值字段为随机值 */
  tmr_output_default_para_init(&out_cfg);
  out_cfg.oc_mode = TMR_OUTPUT_CONTROL_PWM_MODE_B;  /* PWM 模式 B：CNT >= CCR 时输出有效电平 */
  out_cfg.oc_polarity = TMR_OUTPUT_ACTIVE_HIGH;     /* 有效电平为高电平 */
  out_cfg.oc_idle_state = FALSE;                    /* 定时器空闲时输出低电平 */
  out_cfg.occ_output_state = FALSE;                 /* 不使用互补通道（FD6287 只需三路输入） */
  out_cfg.occ_idle_state = FALSE;                   /* 互补空闲电平保持低（未使用） */
  out_cfg.occ_polarity = TMR_OUTPUT_ACTIVE_HIGH;    /* 互补极性保持默认（未使用） */
  out_cfg.oc_output_state = TRUE;                   /* 使能当前通道输出 */

  /* 2. 依次配置 CH1（A 相）、CH2（B 相）、CH3（C 相） */
  tmr_output_channel_config(PWMMOTOR_RIGHT_TMR, TMR_SELECT_CHANNEL_1, &out_cfg);
  tmr_output_channel_config(PWMMOTOR_RIGHT_TMR, TMR_SELECT_CHANNEL_2, &out_cfg);
  tmr_output_channel_config(PWMMOTOR_RIGHT_TMR, TMR_SELECT_CHANNEL_3, &out_cfg);

  /* 3. 模式 B 下 CCR 必须大于最大 CNT(PR) 才能保持 0% 高电平，因此初值写 PR + 1 */
  tmr_channel_value_set(PWMMOTOR_RIGHT_TMR, TMR_SELECT_CHANNEL_1, pwm_pr + 1U);
  tmr_channel_value_set(PWMMOTOR_RIGHT_TMR, TMR_SELECT_CHANNEL_2, pwm_pr + 1U);
  tmr_channel_value_set(PWMMOTOR_RIGHT_TMR, TMR_SELECT_CHANNEL_3, pwm_pr + 1U);

  /* 3.1 使能 CCR 预装载（OCPE）：FOC 中断里改占空比时新值在周期边界生效，避免半周期毛刺 */
  tmr_output_channel_buffer_enable(PWMMOTOR_RIGHT_TMR, TMR_SELECT_CHANNEL_1, TRUE);
  tmr_output_channel_buffer_enable(PWMMOTOR_RIGHT_TMR, TMR_SELECT_CHANNEL_2, TRUE);
  tmr_output_channel_buffer_enable(PWMMOTOR_RIGHT_TMR, TMR_SELECT_CHANNEL_3, TRUE);

  /* 4. 高级定时器必须打开主输出（MOE），否则引脚不会有 PWM 输出 */
  tmr_output_enable(PWMMOTOR_RIGHT_TMR, TRUE);

  /* 5. 通道就绪后才启动计数器，避免输出未配置好时的毛刺 */
  tmr_counter_enable(PWMMOTOR_RIGHT_TMR, TRUE);
}

/**
  * @brief  设置左电机 A/B/C 三相占空比（非阻塞，仅写比较寄存器）
  * @note   参数为“高电平占空比计数”，范围 0..(PR+1)（当前 PR=7200 时为 0..7201），
  *         0 = 全低电平（关断）、PR+1 = 全高电平（满占空比）。
  *         内部按 PWM 模式 B 换算为 CCR 写入，已开启 CCR 预装载，
  *         新占空比会在下一个 PWM 周期边界生效，不会产生半周期毛刺。
  * @param  a_duty A 相高电平计数（PA8 / CH1）
  * @param  b_duty B 相高电平计数（PA9 / CH2）
  * @param  c_duty C 相高电平计数（PA10 / CH3）
  * @retval none
  */
void Drv_PwmMotor_Left_SetDuty(uint16_t a_duty, uint16_t b_duty, uint16_t c_duty)
{
  tmr_channel_value_set(PWMMOTOR_LEFT_TMR, TMR_SELECT_CHANNEL_1,
                        Drv_PwmMotor_DutyToCcr(a_duty));   /* A 相：高电平计数换算为 CCR1 */
  tmr_channel_value_set(PWMMOTOR_LEFT_TMR, TMR_SELECT_CHANNEL_2,
                        Drv_PwmMotor_DutyToCcr(b_duty));   /* B 相：高电平计数换算为 CCR2 */
  tmr_channel_value_set(PWMMOTOR_LEFT_TMR, TMR_SELECT_CHANNEL_3,
                        Drv_PwmMotor_DutyToCcr(c_duty));   /* C 相：高电平计数换算为 CCR3 */
}

/**
  * @brief  设置右电机 A/B/C 三相占空比（非阻塞，仅写比较寄存器）
  * @note   参数为“高电平占空比计数”，范围 0..(PR+1)（当前 PR=7200 时为 0..7201），
  *         0 = 全低电平（关断）、PR+1 = 全高电平（满占空比）。
  *         内部按 PWM 模式 B 换算为 CCR 写入，已开启 CCR 预装载，
  *         新占空比会在下一个 PWM 周期边界生效，不会产生半周期毛刺。
  * @param  a_duty A 相高电平计数（PC6 / CH1）
  * @param  b_duty B 相高电平计数（PC7 / CH2）
  * @param  c_duty C 相高电平计数（PC8 / CH3）
  * @retval none
  */
void Drv_PwmMotor_Right_SetDuty(uint16_t a_duty, uint16_t b_duty, uint16_t c_duty)
{
  tmr_channel_value_set(PWMMOTOR_RIGHT_TMR, TMR_SELECT_CHANNEL_1,
                        Drv_PwmMotor_DutyToCcr(a_duty));   /* A 相：高电平计数换算为 CCR1 */
  tmr_channel_value_set(PWMMOTOR_RIGHT_TMR, TMR_SELECT_CHANNEL_2,
                        Drv_PwmMotor_DutyToCcr(b_duty));   /* B 相：高电平计数换算为 CCR2 */
  tmr_channel_value_set(PWMMOTOR_RIGHT_TMR, TMR_SELECT_CHANNEL_3,
                        Drv_PwmMotor_DutyToCcr(c_duty));   /* C 相：高电平计数换算为 CCR3 */
}

