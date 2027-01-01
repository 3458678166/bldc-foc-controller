/**
  **************************************************************************
  * @file     Drv_datadisplay.c
  * @brief    数据上位机显示驱动层实现
  * @details  属于 MyDriver 驱动层（硬件相关层）：
  *           - 使用 USART1 与上位机通信，PB6 为 TX、PB7 为 RX；
  *           - 只依赖 AT32 标准外设库（GPIO / CRM / USART），不依赖上层业务逻辑；
  *           - 串口通信参数（端口、引脚、复用、波特率、数据位、停止位、校验）
  *             全部集中在文件顶部宏中，改板或改参数只需修改宏。
  **************************************************************************
  */

/* includes ------------------------------------------------------------------*/
#include <stdio.h>                  /* 提供 printf / fputc 所需声明 */
#include "at32f435_437.h"           /* AT32F435/437 设备头文件（含 GPIO/CRM/USART 库） */
#include "Drv_dataDisplay.h"        /* 本驱动接口声明 */

/* private macros ------------------------------------------------------------*/
/* 串口外设定义 */
#define DISPLAY_USART               USART1                  /* 使用 USART1 作为显示串口 */
#define DISPLAY_USART_CLK           CRM_USART1_PERIPH_CLOCK /* USART1 外设时钟 */

/* 串口引脚定义：PB6 = TX，PB7 = RX */
#define DISPLAY_USART_GPIO_PORT     GPIOB                   /* 串口引脚所在 GPIO 端口 */
#define DISPLAY_USART_GPIO_CLK      CRM_GPIOB_PERIPH_CLOCK  /* GPIOB 端口时钟 */
#define DISPLAY_USART_TX_PIN        GPIO_PINS_6             /* PB6 作为 USART1_TX */
#define DISPLAY_USART_RX_PIN        GPIO_PINS_7             /* PB7 作为 USART1_RX */
#define DISPLAY_USART_TX_SOURCE     GPIO_PINS_SOURCE6       /* PB6 的引脚源编号 */
#define DISPLAY_USART_RX_SOURCE     GPIO_PINS_SOURCE7       /* PB7 的引脚源编号 */
#define DISPLAY_USART_PIN_MUX       GPIO_MUX_7              /* PB6/PB7 复用功能 7 为 USART1 */

/* 串口引脚电气属性定义 */
#define DISPLAY_USART_PIN_LIST      (DISPLAY_USART_TX_PIN | DISPLAY_USART_RX_PIN) /* 同时选中 TX 和 RX 引脚 */
#define DISPLAY_USART_GPIO_MODE     GPIO_MODE_MUX               /* 复用模式，引脚交给 USART 外设控制 */
#define DISPLAY_USART_OUT_TYPE      GPIO_OUTPUT_PUSH_PULL       /* 推挽输出，TX 驱动能力更好 */
#define DISPLAY_USART_PULL          GPIO_PULL_NONE              /* 不使用内部上下拉 */
#define DISPLAY_USART_DRIVE         GPIO_DRIVE_STRENGTH_STRONGER /* 串口通信选较强驱动 */

/* 串口通信参数定义：默认 115200 8N1 无校验 */
#define DISPLAY_USART_BAUDRATE      115200UL                /* 波特率，需与上位机串口助手一致 */
#define DISPLAY_USART_DATA_BITS     USART_DATA_8BITS        /* 数据位 8 位 */
#define DISPLAY_USART_STOP_BITS     USART_STOP_1_BIT        /* 停止位 1 位 */
#define DISPLAY_USART_PARITY        USART_PARITY_NONE       /* 校验位：无 */

#define DISPLAY_DMA                 DMA1                        /* DMA 控制器 */
#define DISPLAY_DMA_CLK             CRM_DMA1_PERIPH_CLOCK       /* DMA1 外设时钟 */
#define DISPLAY_DMA_CHANNEL         DMA1_CHANNEL1               /* 使用 DMA1 通道1 搬运发送数据 */
#define DISPLAY_DMA_MUX_CHANNEL     DMA1MUX_CHANNEL1            /* 对应的 DMAMUX 通道（与通道号一致） */
#define DISPLAY_DMA_REQ_TX          DMAMUX_DMAREQ_ID_USART1_TX  /* 触发请求源：USART1 发送请求 */
#define DISPLAY_DMA_FDT_FLAG        DMA1_FDT1_FLAG              /* 通道1 传输完成标志 */
#define DISPLAY_DMA_GL_FLAG         DMA1_GL1_FLAG               /* 通道1 全局标志 */
#define DISPLAY_DMA_IRQn            DMA1_Channel1_IRQn          /* DMA1 通道1 中断号 */
#define DISPLAY_DMA_IRQ_PRIO        6                           /* 中断优先级：数字越大越低，低于 FOC，高于 TMR6 */

/* private variables ----------------------------------------------------------*/
static volatile uint8_t s_dma_tx_done = 1;  /* DMA 发送状态：1=空闲可发，0=正在搬运，volatile 供中断修改 */

/* private functions ---------------------------------------------------------*/

/**
  * @brief  数据上位机显示串口初始化（USART1：PB6 TX，PB7 RX）
  * @note   配置为 115200 8N1、无校验；初始化顺序为
  *         “开时钟 -> 配引脚复用 -> 配串口参数 -> 使能收发和串口”，
  *         全程无循环等待，不会阻塞主流程。
  * @param  none
  * @retval none
  */
void Drv_Usart1_Init(void)
{
  gpio_init_type gpio_init_struct;                  /* GPIO 初始化参数结构体 */

  /* 1. 开启 GPIOB 时钟，未开时钟时后续引脚寄存器写入无效 */
  crm_periph_clock_enable(DISPLAY_USART_GPIO_CLK, TRUE);

  /* 2. 开启 USART1 外设时钟，未开时钟时串口寄存器写入无效 */
  crm_periph_clock_enable(DISPLAY_USART_CLK, TRUE);

  /* 3. 填充 GPIO 默认值，防止结构体中未赋值字段为栈上随机值 */
  gpio_default_para_init(&gpio_init_struct);

  /* 4. 配置 PB6/PB7 为复用推挽模式，交由 USART1 外设控制引脚方向 */
  gpio_init_struct.gpio_pins = DISPLAY_USART_PIN_LIST;      /* 选择 PB6 和 PB7 */
  gpio_init_struct.gpio_mode = DISPLAY_USART_GPIO_MODE;     /* 复用功能模式 */
  gpio_init_struct.gpio_out_type = DISPLAY_USART_OUT_TYPE;  /* 推挽输出 */
  gpio_init_struct.gpio_pull = DISPLAY_USART_PULL;          /* 无上下拉 */
  gpio_init_struct.gpio_drive_strength = DISPLAY_USART_DRIVE; /* 驱动强度 */
  gpio_init(DISPLAY_USART_GPIO_PORT, &gpio_init_struct);    /* 写入 GPIO 配置寄存器 */

  /* 5. 将 PB6 复用为 USART1_TX，PB7 复用为 USART1_RX */
  gpio_pin_mux_config(DISPLAY_USART_GPIO_PORT, DISPLAY_USART_TX_SOURCE, DISPLAY_USART_PIN_MUX);
  gpio_pin_mux_config(DISPLAY_USART_GPIO_PORT, DISPLAY_USART_RX_SOURCE, DISPLAY_USART_PIN_MUX);

  /* 6. 配置串口参数：115200 波特率、8 位数据位、1 位停止位 */
  usart_init(DISPLAY_USART, DISPLAY_USART_BAUDRATE, DISPLAY_USART_DATA_BITS, DISPLAY_USART_STOP_BITS);

  /* 7. 配置无校验位，与 8 位数据位组成常见的 8N1 格式 */
  usart_parity_selection_config(DISPLAY_USART, DISPLAY_USART_PARITY);

  /* 8. 使能发送和接收功能，数据显示需要发送，保留接收便于后续双向通信 */
  usart_transmitter_enable(DISPLAY_USART, TRUE);            /* 使能发送 */
  usart_receiver_enable(DISPLAY_USART, TRUE);               /* 使能接收 */

  /* 9. 最后使能 USART1，使能前先配好参数，避免发出错误帧 */
  usart_enable(DISPLAY_USART, TRUE);
}

/**
  * @brief  DMA1 通道1 初始化，用于 USART1 发送数据自动搬运
  * @note   必须在 Drv_Usart1_Init() 之后调用（依赖串口已配置并使能）。
  *         配置为“内存 -> 外设”方向、8 位宽、内存地址递增、外设地址固定，
  *         并开启传输完成中断；DMAMUX 把通道1 绑定到 USART1_TX 请求。
  * @param  none
  * @retval none
  */
void Drv_DMA1_Init(void)
{
  dma_init_type dma_init_struct;                  /* DMA 初始化参数结构体 */

  /* 1. 开启 DMA1 时钟，未开时钟时后续 DMA 寄存器写入无效 */
  crm_periph_clock_enable(DISPLAY_DMA_CLK, TRUE);

  /* 2. 复位通道1，清掉上一次可能残留的配置 */
  dma_reset(DISPLAY_DMA_CHANNEL);

  /* 3. 通过 DMAMUX 把通道1 绑定到 USART1_TX 请求（发送缓冲空时硬件请求搬运） */
  dma_flexible_config(DISPLAY_DMA, DISPLAY_DMA_MUX_CHANNEL, DISPLAY_DMA_REQ_TX);

  /* 4. 配置通道参数：内存 -> 外设，单次模式，8 位数据宽 */
  dma_default_para_init(&dma_init_struct);                  /* 先填默认值，防止随机值 */
  dma_init_struct.peripheral_base_addr = (uint32_t)&DISPLAY_USART->dt; /* 目标：串口数据寄存器 */
  dma_init_struct.memory_base_addr = 0;                     /* 源地址在每次发送时填入缓冲区 */
  dma_init_struct.direction = DMA_DIR_MEMORY_TO_PERIPHERAL; /* 内存 -> 外设 */
  dma_init_struct.buffer_size = 0;                          /* 发送字节数在每次发送时填入 */
  dma_init_struct.peripheral_inc_enable = FALSE;            /* 外设地址固定为 dt 寄存器 */
  dma_init_struct.memory_inc_enable = TRUE;                 /* 内存地址每搬 1 字节加 1 */
  dma_init_struct.peripheral_data_width = DMA_PERIPHERAL_DATA_WIDTH_BYTE; /* 外设端 8 位 */
  dma_init_struct.memory_data_width = DMA_MEMORY_DATA_WIDTH_BYTE;         /* 内存端 8 位 */
  dma_init_struct.loop_mode_enable = FALSE;                 /* 单次发送，不循环搬运 */
  dma_init_struct.priority = DMA_PRIORITY_MEDIUM;           /* 中等优先级，兼顾其他外设 */
  dma_init(DISPLAY_DMA_CHANNEL, &dma_init_struct);          /* 写入通道配置寄存器 */

  /* 5. 清除通道1 残留标志，避免刚使能中断就误触发 */
  dma_flag_clear(DISPLAY_DMA_GL_FLAG);

  /* 6. 使能“传输完成中断”并打开 NVIC 通道，搬运完毕进入 DMA1_Channel1_IRQHandler */
  dma_interrupt_enable(DISPLAY_DMA_CHANNEL, DMA_FDT_INT, TRUE);
  nvic_irq_enable(DISPLAY_DMA_IRQn, DISPLAY_DMA_IRQ_PRIO, 0);

  /* 7. 使能 USART1 的 DMA 发送请求，否则串口不会向 DMA 发出搬运请求 */
  usart_dma_transmitter_enable(DISPLAY_USART, TRUE);

  /* 8. 标记为空闲，允许上层开始第一次 DMA 发送 */
  s_dma_tx_done = 1;
}

/**
  * @brief  数据显示模块总初始化（串口 + DMA）
  * @note   顺序不可颠倒：DMA 依赖串口已配置并使能。
  * @param  none
  * @retval none
  */
void Drv_datadisplay_Init(void)
{
  Drv_Usart1_Init();        /* 1. 先配好 USART1 引脚、参数并使能 */
  Drv_DMA1_Init();          /* 2. 再配 DMA1 通道1 绑定 USART1_TX 请求 */
}

/**
  * @brief  阻塞式串口发送单个字符（while 等待发送缓冲空）
  * @note   每调用一次只发送 1 个字节；连续发送多个字符请在外部循环调用。
  *         等待的是 TDBE（发送数据缓冲空）：置位表示上一个字节已从 dt
  *         寄存器搬进移位寄存器，此时才可以写入下一个字节。
  * @param  data 待发送的单个字节
  * @retval none
  */
void Drv_Usart1_SendData(uint8_t data)
{
  /* 1. 等待发送数据缓冲空：TDBE=1 说明可以写入新的字节 */
  while(usart_flag_get(DISPLAY_USART, USART_TDBE_FLAG) == RESET)
  {
    /* 标志没置位就一直轮询等待（阻塞式） */
  }

  /* 2. 把要发送的字节写入数据寄存器，硬件自动开始串行发送 */
  usart_data_transmit(DISPLAY_USART, data);
}

/**
  * @brief  阻塞式串口发送一串字符串（以 '\0' 结尾）
  * @note   内部循环调用 Drv_Usart1_SendData() 逐字节发送，直到遇到结束符。
  * @param  str 待发送字符串首地址（需以 '\0' 结尾）
  * @retval none
  */
void Drv_Usart1_SendString(const char *str)
{
  /* 保护：空指针直接返回，避免解引用非法地址 */
  if(str == 0)
  {
    return;
  }

  /* 逐字符发送，直到遇到字符串结束符 */
  while(*str != '\0')
  {
    Drv_Usart1_SendData((uint8_t)*str);   /* 发送当前字符 */
    str++;                                /* 指针后移，指向下一个字符 */
  }
}

/* ---------------------------------------------------------------------------
 * printf 重定向：MicroLIB 的 printf() 内部会逐字符调用 fputc()，
 * 在这里把它接到 USART1 的阻塞发送函数上，printf 输出即可从 PB6 发出。
 * 前提：Keil 工程 Options -> Target -> 勾选 "Use MicroLIB"（工程当前已勾选）。
 * ------------------------------------------------------------------------- */
int fputc(int ch, FILE *f)
{
  (void)f;                              /* 不使用 FILE 参数，仅屏蔽未用变量警告 */
  Drv_Usart1_SendData((uint8_t)ch);     /* 把要输出的字符从串口1发出去 */
  return ch;                            /* 返回成功发出的字符，printf 据此计数 */
}
