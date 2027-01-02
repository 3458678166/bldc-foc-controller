/**
  **************************************************************************
  * @file     Drv_ReadEncoder.c
  * @brief    左右电机磁编码器 AS5047P 读取驱动层实现
  * @details  属于 MyDriver 驱动层（硬件相关层）：
  *           - 左编码器：SPI1（PB3=SCK、PB4=MISO、PB5=MOSI），片选 CS = PC12；
  *           - 右编码器：SPI2（PB13=SCK、PB14=MISO、PB15=MOSI），片选 CS = PB0；
  *           - 芯片 AS5047P：SPI 16 位帧，命令帧带偶校验位（bit15），
  *             回复帧 bit15 为校验位、bit14 为 EF 错误标志、bit13..0 为数据；
  *           - 读取为“流水线”方式：连续两帧，第 2 帧回复才是本次命令的角度；
  *           - 采用轮询 + 超时保护，不占用 DMA 通道，可在 FOC 中断中调用；
  *           - 只依赖 AT32 标准外设库，不依赖上层业务逻辑。
  **************************************************************************
  */

/* includes ------------------------------------------------------------------*/
#include "Drv_ReadEncoder.h"        /* 本驱动接口声明 */

/* private macros ------------------------------------------------------------*/
/* AS5047P 通讯协议定义 */
#define ENC_AS5047P_ADDR_ANGLE_COM  0x3FFFU   /* ANGLECOM：带动态补偿的 14 位角度寄存器地址 */
#define ENC_AS5047P_READ_BIT        0x4000U   /* 命令帧 bit14：1 = 读，0 = 写 */
#define ENC_AS5047P_PARITY_BIT      0x8000U   /* 帧 bit15：偶校验位 */
/* 读角度命令 = 读位 | ANGLECOM 地址，补偶校验位后正好是 0xFFFF（与已验证可读的参考驱动一致） */
#define ENC_AS5047P_READ_CMD        (ENC_AS5047P_READ_BIT | ENC_AS5047P_ADDR_ANGLE_COM) /* 读角度命令（未含校验位） */
#define ENC_AS5047P_EF_BIT          0x4000U   /* 回复帧 bit14：EF 错误标志 */
#define ENC_AS5047P_DATA_MASK       0x3FFFU   /* 回复帧 bit13..0：14 位角度数据 */

/* SPI 等待标志的超时次数：正常 16 位帧不到 2us，这里给足余量避免误判，同时保证异常时能退出 */
#define ENC_SPI_TIMEOUT_CNT         10000U

/* SPI 公共参数：16 位帧、主机、软件片选、模式 1（空闲低电平、第 2 沿采样）
   APB1/APB2 均为 144MHz，16 分频后 SCK = 9MHz，满足 AS5047P 上限（10MHz） */
#define ENC_SPI_MCLK_DIV            SPI_MCLK_DIV_16
#define ENC_SPI_GPIO_MODE           GPIO_MODE_MUX                /* 通讯引脚：复用模式 */
#define ENC_SPI_GPIO_OUT_TYPE       GPIO_OUTPUT_PUSH_PULL        /* 推挽输出 */
#define ENC_SPI_GPIO_PULL           GPIO_PULL_UP                 /* 上拉：MISO 悬空时不读到随机电平 */

/* 片选时序（见数据手册 SPI Timing，一帧 = CS 一次低脉冲 + 16 个 SCK）：
   - tL   ：CS 下降沿到第一个 SCK 上升沿，>= 350ns；
   - tH   ：最后一个 SCK 下降沿到 CS 上升沿，>= tclk/2 = 50ns；
   - tCSn ：两帧之间 CS 高电平保持时间，>= 350ns（芯片在 CS 上升沿才执行命令）。
   用固定次数空操作凑时间，不依赖任何定时器 */
#define ENC_CS_SETUP_NOP            60U     /* CS 拉低后等待 tL（>=350ns） */
#define ENC_CS_HOLD_NOP             12U     /* CS 拉高前等待 tH（>=50ns） */
#define ENC_CS_GAP_NOP              60U     /* 两帧之间 CS 高电平保持 tCSn（>=350ns） */
#define ENC_SPI_GPIO_DRIVE          GPIO_DRIVE_STRENGTH_STRONGER /* 较强驱动，保证 9MHz 边沿 */

/* 左编码器硬件定义：SPI1 -> PB3/PB4/PB5，片选 PC12 */
#define ENC_LEFT_SPI                SPI1                        /* 左编码器使用 SPI1 */
#define ENC_LEFT_SPI_CLK            CRM_SPI1_PERIPH_CLOCK       /* SPI1 外设时钟 */
#define ENC_LEFT_GPIO_PORT          GPIOB                       /* SPI 引脚在 GPIOB */
#define ENC_LEFT_GPIO_CLK           CRM_GPIOB_PERIPH_CLOCK      /* GPIOB 外设时钟 */
#define ENC_LEFT_SCK_PIN            GPIO_PINS_3                 /* PB3 -> SPI1_SCK */
#define ENC_LEFT_MISO_PIN           GPIO_PINS_4                 /* PB4 -> SPI1_MISO */
#define ENC_LEFT_MOSI_PIN           GPIO_PINS_5                 /* PB5 -> SPI1_MOSI */
#define ENC_LEFT_PIN_LIST           (ENC_LEFT_SCK_PIN | ENC_LEFT_MISO_PIN | ENC_LEFT_MOSI_PIN) /* 三线合集 */
#define ENC_LEFT_SRC_SCK            GPIO_PINS_SOURCE3           /* PB3 引脚源编号 */
#define ENC_LEFT_SRC_MISO           GPIO_PINS_SOURCE4           /* PB4 引脚源编号 */
#define ENC_LEFT_SRC_MOSI           GPIO_PINS_SOURCE5           /* PB5 引脚源编号 */
#define ENC_LEFT_PIN_MUX            GPIO_MUX_5                  /* PB3/PB4/PB5 复用功能 5 为 SPI1 */
#define ENC_LEFT_CS_PORT            GPIOC                       /* 片选引脚在 GPIOC */
#define ENC_LEFT_CS_CLK             CRM_GPIOC_PERIPH_CLOCK      /* GPIOC 外设时钟 */
#define ENC_LEFT_CS_PIN             GPIO_PINS_12                /* PC12 作为 SPI1 片选（低有效） */

/* 右编码器硬件定义：SPI2 -> PB13/PB14/PB15，片选 PB0 */
#define ENC_RIGHT_SPI               SPI2                        /* 右编码器使用 SPI2 */
#define ENC_RIGHT_SPI_CLK           CRM_SPI2_PERIPH_CLOCK       /* SPI2 外设时钟 */
#define ENC_RIGHT_GPIO_PORT         GPIOB                       /* SPI 引脚在 GPIOB */
#define ENC_RIGHT_GPIO_CLK          CRM_GPIOB_PERIPH_CLOCK      /* GPIOB 外设时钟 */
#define ENC_RIGHT_SCK_PIN           GPIO_PINS_13                /* PB13 -> SPI2_SCK */
#define ENC_RIGHT_MISO_PIN          GPIO_PINS_14                /* PB14 -> SPI2_MISO */
#define ENC_RIGHT_MOSI_PIN          GPIO_PINS_15                /* PB15 -> SPI2_MOSI */
#define ENC_RIGHT_PIN_LIST          (ENC_RIGHT_SCK_PIN | ENC_RIGHT_MISO_PIN | ENC_RIGHT_MOSI_PIN) /* 三线合集 */
#define ENC_RIGHT_SRC_SCK           GPIO_PINS_SOURCE13          /* PB13 引脚源编号 */
#define ENC_RIGHT_SRC_MISO          GPIO_PINS_SOURCE14          /* PB14 引脚源编号 */
#define ENC_RIGHT_SRC_MOSI          GPIO_PINS_SOURCE15          /* PB15 引脚源编号 */
#define ENC_RIGHT_PIN_MUX           GPIO_MUX_5                  /* PB13/PB14/PB15 复用功能 5 为 SPI2 */
#define ENC_RIGHT_CS_PORT           GPIOB                       /* 片选引脚在 GPIOB */
#define ENC_RIGHT_CS_CLK            CRM_GPIOB_PERIPH_CLOCK      /* GPIOB 外设时钟 */
#define ENC_RIGHT_CS_PIN            GPIO_PINS_0                 /* PB0 作为 SPI2 片选（低有效） */

/* private functions ---------------------------------------------------------*/
static void Drv_ReadEncoder_Left_GPIO_Init(void);      /* 左编码器 GPIO 与复用配置 */
static void Drv_ReadEncoder_Left_SPI_Init(void);       /* 左编码器 SPI1 配置 */
static void Drv_ReadEncoder_Right_GPIO_Init(void);     /* 右编码器 GPIO 与复用配置 */
static void Drv_ReadEncoder_Right_SPI_Init(void);      /* 右编码器 SPI2 配置 */
static uint16_t Drv_ReadEncoder_AddParity(uint16_t frame);   /* 命令帧补偶校验位 */
static uint8_t Drv_ReadEncoder_ParityCheck(uint16_t frame);  /* 回复帧偶校验检查 */
static uint8_t Drv_ReadEncoder_SpiTransfer(spi_type *spi, uint16_t tx_data, uint16_t *rx_data); /* 收发一帧 */
static void Drv_ReadEncoder_DelayNop(uint16_t nop_cnt); /* 空操作延时 */
static void Drv_ReadEncoder_CsLow(gpio_type *cs_port, uint16_t cs_pin); /* 拉低片选并等待建立时间 */
static void Drv_ReadEncoder_CsHigh(gpio_type *cs_port, uint16_t cs_pin); /* 等保持时间后拉高片选 */
static uint8_t Drv_ReadEncoder_ReadAngleCommon(spi_type *spi, gpio_type *cs_port, uint16_t cs_pin, uint16_t *angle, uint16_t *raw_out); /* 读角度公共流程 */

/* exported functions ------------------------------------------------------- */

/**
  * @brief  左编码器初始化（SPI1：PB3=SCK，PB4=MISO，PB5=MOSI，CS=PC12）
  * @note   顺序固定为 GPIO -> SPI：先配引脚复用和片选，再配 SPI 并使其能。
  * @param  none
  * @retval none
  */
void Drv_ReadEncoder_Left_Init(void)
{
  Drv_ReadEncoder_Left_GPIO_Init();   /* 1. 开时钟、配引脚复用和片选 GPIO */
  Drv_ReadEncoder_Left_SPI_Init();    /* 2. 配 SPI1 为 16 位主机模式并使能 */
}

/**
  * @brief  右编码器初始化（SPI2：PB13=SCK，PB14=MISO，PB15=MOSI，CS=PB0）
  * @note   顺序固定为 GPIO -> SPI：先配引脚复用和片选，再配 SPI 并使其能。
  * @param  none
  * @retval none
  */
void Drv_ReadEncoder_Right_Init(void)
{
  Drv_ReadEncoder_Right_GPIO_Init();  /* 1. 开时钟、配引脚复用和片选 GPIO */
  Drv_ReadEncoder_Right_SPI_Init();   /* 2. 配 SPI2 为 16 位主机模式并使能 */
}

/**
  * @brief  读取左编码器角度（AS5047P 原始 14 位角度）
  * @note   内部复用公共读取流程，传入左编码器对应的 SPI 和片选引脚。
  * @param  angle 角度输出指针，成功时写入 0..16383
  * @retval 见 Drv_ReadEncoder.h 中的 DRV_READENCODER_xxx 状态码
  */
uint8_t Drv_ReadEncoder_Left_ReadAngle(uint16_t *angle)
{
  return Drv_ReadEncoder_ReadAngleCommon(ENC_LEFT_SPI, ENC_LEFT_CS_PORT, ENC_LEFT_CS_PIN, angle, 0);
}

/**
  * @brief  【调试用】读取左编码器原始 16 位回复帧，不做校验过滤
  * @note   目的：区分“真的 EF 错误”与“MISO 悬空被读成 0xFFFF”。
  *         若 raw=0xFFFF（65535）说明 MISO 没接/悬空；若 raw 为正常帧但返回 EF
  *         说明通信正常、是磁铁未装或磁场弱。
  *         若 raw 与发出的命令帧完全相同（如 0x7FFE），则是“回读自己发的数据”，
  *         说明 MISO 没有被芯片驱动（没接/接反/芯片没供电/线与线短接）。
  * @param  raw 原始 16 位回复帧输出指针
  * @param  angle 角度输出指针（可为 NULL）
  * @retval 见 Drv_ReadEncoder.h 中的 DRV_READENCODER_xxx 状态码
  */
uint8_t Drv_ReadEncoder_Left_ReadRaw(uint16_t *raw, uint16_t *angle)
{
  uint16_t tmp_angle = 0U;    /* 占位角度，避免上层传 NULL 时无法满足内部非空要求 */

  if(raw == 0)
  {
    return DRV_READENCODER_ERR_PARAM;   /* 保护：raw 出参为空直接返回 */
  }

  if(angle == 0)
  {
    angle = &tmp_angle;                 /* 上层不关心角度时用占位变量接收 */
  }

  return Drv_ReadEncoder_ReadAngleCommon(ENC_LEFT_SPI, ENC_LEFT_CS_PORT, ENC_LEFT_CS_PIN, angle, raw);
}

/**
  * @brief  【调试用】读取左编码器两帧原始数据，第 2 帧故意发特征码 0x5555
  * @note   判别“回读自己发的数据”：
  *         - 若 rx2 == 0x5555（我们第 2 帧发的特征码）→ 说明 MISO 上行被短路/回环，
  *           芯片根本没在驱动 MISO（接线错误、芯片未供电、MISO 与 MOSI 短接等）；
  *         - 若 rx2 不是 0x5555 而是正常的 AS5047P 回复帧 → 芯片有响应，
  *           此时可继续看 rx1（上一帧命令的迟延回复）是否正常。
  * @param  rx1 第 1 帧（发读命令时）收回的 16 位原始数据
  * @param  rx2 第 2 帧（发 0x5555 时）收回的 16 位原始数据
  * @retval DRV_READENCODER_OK 或超时/参数错误
  */
uint8_t Drv_ReadEncoder_Left_ReadDiag(uint16_t *rx1, uint16_t *rx2)
{
  uint16_t cmd_frame;     /* 补好校验位的读角度命令帧 */
  uint8_t ret;            /* 传输结果 */

  /* 保护 1：出参为空直接返回参数错误 */
  if((rx1 == 0) || (rx2 == 0))
  {
    return DRV_READENCODER_ERR_PARAM;
  }

  /* 保护 2：清掉可能残留的接收数据，防止首帧错位 */
  if(spi_i2s_flag_get(ENC_LEFT_SPI, SPI_I2S_RDBF_FLAG) != RESET)
  {
    (void)spi_i2s_data_receive(ENC_LEFT_SPI);
  }

  cmd_frame = Drv_ReadEncoder_AddParity(ENC_AS5047P_READ_CMD);   /* 读角度命令 + 偶校验位 */

  Drv_ReadEncoder_CsLow(ENC_LEFT_CS_PORT, ENC_LEFT_CS_PIN);   /* 第 1 帧：CS 拉低并等 tL */
  ret = Drv_ReadEncoder_SpiTransfer(ENC_LEFT_SPI, cmd_frame, rx1);    /* 第 1 帧：发读命令（回复为上一命令的数据） */
  Drv_ReadEncoder_CsHigh(ENC_LEFT_CS_PORT, ENC_LEFT_CS_PIN);  /* CS 拉高，芯片执行命令 */

  if(ret == DRV_READENCODER_OK)
  {
    Drv_ReadEncoder_DelayNop(ENC_CS_GAP_NOP);                 /* 两帧之间 CS 保持高电平 >= tCSn */
    Drv_ReadEncoder_CsLow(ENC_LEFT_CS_PORT, ENC_LEFT_CS_PIN); /* 第 2 帧：CS 拉低并等 tL */
    ret = Drv_ReadEncoder_SpiTransfer(ENC_LEFT_SPI, 0x5555U, rx2);    /* 第 2 帧：发特征码，看是否被回读 */
    Drv_ReadEncoder_CsHigh(ENC_LEFT_CS_PORT, ENC_LEFT_CS_PIN); /* CS 拉高结束本帧 */
  }

  return ret;
}

/**
  * @brief  读取右编码器角度（AS5047P 原始 14 位角度）
  * @note   内部复用公共读取流程，传入右编码器对应的 SPI 和片选引脚。
  * @param  angle 角度输出指针，成功时写入 0..16383
  * @retval 见 Drv_ReadEncoder.h 中的 DRV_READENCODER_xxx 状态码
  */
uint8_t Drv_ReadEncoder_Right_ReadAngle(uint16_t *angle)
{
  return Drv_ReadEncoder_ReadAngleCommon(ENC_RIGHT_SPI, ENC_RIGHT_CS_PORT, ENC_RIGHT_CS_PIN, angle, 0);
}

/* static functions ---------------------------------------------------------- */

/**
  * @brief  左编码器 GPIO 初始化（PB3/PB4/PB5 复用为 SPI1，PC12 普通输出作片选）
  * @note   片选先置高再配置为输出，避免上电瞬间出现低电平假选中脉冲。
  * @param  none
  * @retval none
  */
static void Drv_ReadEncoder_Left_GPIO_Init(void)
{
  gpio_init_type gpio_init_struct;    /* GPIO 初始化参数结构体 */

  /* 1. 开启 GPIOB（SPI 三线）和 GPIOC（片选）时钟，未开时钟寄存器写入无效 */
  crm_periph_clock_enable(ENC_LEFT_GPIO_CLK, TRUE);
  crm_periph_clock_enable(ENC_LEFT_CS_CLK, TRUE);

  /* 2. 先把片选输出数据置高（不选中芯片），再配成推挽输出，防止假选中 */
  gpio_bits_set(ENC_LEFT_CS_PORT, ENC_LEFT_CS_PIN);
  gpio_default_para_init(&gpio_init_struct);
  gpio_init_struct.gpio_pins = ENC_LEFT_CS_PIN;            /* 选中 PC12 */
  gpio_init_struct.gpio_mode = GPIO_MODE_OUTPUT;           /* 普通输出模式 */
  gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;  /* 推挽输出 */
  gpio_init_struct.gpio_pull = GPIO_PULL_UP;               /* 上拉：复位期间也保持不选中 */
  gpio_init_struct.gpio_drive_strength = ENC_SPI_GPIO_DRIVE; /* 驱动强度 */
  gpio_init(ENC_LEFT_CS_PORT, &gpio_init_struct);          /* 写入片选引脚配置 */

  /* 3. PB3/PB4/PB5 配置为复用推挽，交由 SPI1 控制 */
  gpio_default_para_init(&gpio_init_struct);
  gpio_init_struct.gpio_pins = ENC_LEFT_PIN_LIST;          /* 选中 PB3、PB4、PB5 */
  gpio_init_struct.gpio_mode = ENC_SPI_GPIO_MODE;          /* 复用模式 */
  gpio_init_struct.gpio_out_type = ENC_SPI_GPIO_OUT_TYPE;  /* 推挽输出 */
  gpio_init_struct.gpio_pull = ENC_SPI_GPIO_PULL;          /* 无上下拉 */
  gpio_init_struct.gpio_drive_strength = ENC_SPI_GPIO_DRIVE; /* 驱动强度 */
  gpio_init(ENC_LEFT_GPIO_PORT, &gpio_init_struct);        /* 写入 SPI 引脚配置 */

  /* 4. 绑定复用功能：PB3/PB4/PB5 复用功能 5 为 SPI1_SCK/MISO/MOSI */
  gpio_pin_mux_config(ENC_LEFT_GPIO_PORT, ENC_LEFT_SRC_SCK, ENC_LEFT_PIN_MUX);
  gpio_pin_mux_config(ENC_LEFT_GPIO_PORT, ENC_LEFT_SRC_MISO, ENC_LEFT_PIN_MUX);
  gpio_pin_mux_config(ENC_LEFT_GPIO_PORT, ENC_LEFT_SRC_MOSI, ENC_LEFT_PIN_MUX);
}

/**
  * @brief  右编码器 GPIO 初始化（PB13/PB14/PB15 复用为 SPI2，PB0 普通输出作片选）
  * @note   片选先置高再配置为输出，避免上电瞬间出现低电平假选中脉冲。
  * @param  none
  * @retval none
  */
static void Drv_ReadEncoder_Right_GPIO_Init(void)
{
  gpio_init_type gpio_init_struct;    /* GPIO 初始化参数结构体 */

  /* 1. 开启 GPIOB 时钟（SPI 三线和片选 PB0 都在 GPIOB） */
  crm_periph_clock_enable(ENC_RIGHT_GPIO_CLK, TRUE);

  /* 2. 先把片选输出数据置高（不选中芯片），再配成推挽输出，防止假选中 */
  gpio_bits_set(ENC_RIGHT_CS_PORT, ENC_RIGHT_CS_PIN);
  gpio_default_para_init(&gpio_init_struct);
  gpio_init_struct.gpio_pins = ENC_RIGHT_CS_PIN;           /* 选中 PB0 */
  gpio_init_struct.gpio_mode = GPIO_MODE_OUTPUT;           /* 普通输出模式 */
  gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;  /* 推挽输出 */
  gpio_init_struct.gpio_pull = GPIO_PULL_UP;               /* 上拉：复位期间也保持不选中 */
  gpio_init_struct.gpio_drive_strength = ENC_SPI_GPIO_DRIVE; /* 驱动强度 */
  gpio_init(ENC_RIGHT_CS_PORT, &gpio_init_struct);         /* 写入片选引脚配置 */

  /* 3. PB13/PB14/PB15 配置为复用推挽，交由 SPI2 控制 */
  gpio_default_para_init(&gpio_init_struct);
  gpio_init_struct.gpio_pins = ENC_RIGHT_PIN_LIST;         /* 选中 PB13、PB14、PB15 */
  gpio_init_struct.gpio_mode = ENC_SPI_GPIO_MODE;          /* 复用模式 */
  gpio_init_struct.gpio_out_type = ENC_SPI_GPIO_OUT_TYPE;  /* 推挽输出 */
  gpio_init_struct.gpio_pull = ENC_SPI_GPIO_PULL;          /* 无上下拉 */
  gpio_init_struct.gpio_drive_strength = ENC_SPI_GPIO_DRIVE; /* 驱动强度 */
  gpio_init(ENC_RIGHT_GPIO_PORT, &gpio_init_struct);       /* 写入 SPI 引脚配置 */

  /* 4. 绑定复用功能：PB13/PB14/PB15 复用功能 5 为 SPI2_SCK/MISO/MOSI */
  gpio_pin_mux_config(ENC_RIGHT_GPIO_PORT, ENC_RIGHT_SRC_SCK, ENC_RIGHT_PIN_MUX);
  gpio_pin_mux_config(ENC_RIGHT_GPIO_PORT, ENC_RIGHT_SRC_MISO, ENC_RIGHT_PIN_MUX);
  gpio_pin_mux_config(ENC_RIGHT_GPIO_PORT, ENC_RIGHT_SRC_MOSI, ENC_RIGHT_PIN_MUX);
}

/**
  * @brief  左编码器 SPI1 初始化（16 位帧、主机、软件片选、模式 1）
  * @note   时钟按 APB 144MHz / 16 = 9MHz；CPOL=0、CPHA=1（第 2 沿采样）。
  * @param  none
  * @retval none
  */
static void Drv_ReadEncoder_Left_SPI_Init(void)
{
  spi_init_type spi_init_struct;   /* SPI 初始化参数结构体 */

  /* 1. 开启 SPI1 外设时钟，未开时钟寄存器写入无效 */
  crm_periph_clock_enable(ENC_LEFT_SPI_CLK, TRUE);

  /* 2. 复位 SPI1，清掉可能残留的配置 */
  spi_i2s_reset(ENC_LEFT_SPI);

  /* 3. 配置 SPI 参数：全双工、主机、16 位帧、MSB 先行、软件片选、模式 1 */
  spi_default_para_init(&spi_init_struct);
  spi_init_struct.transmission_mode = SPI_TRANSMIT_FULL_DUPLEX;   /* 全双工：发命令的同时收数据 */
  spi_init_struct.master_slave_mode = SPI_MODE_MASTER;            /* 主机模式，由 MCU 产生 SCK */
  spi_init_struct.mclk_freq_division = ENC_SPI_MCLK_DIV;          /* 16 分频 -> SCK = 9MHz */
  spi_init_struct.first_bit_transmission = SPI_FIRST_BIT_MSB;     /* 高位先行（AS5047P 要求） */
  spi_init_struct.frame_bit_num = SPI_FRAME_16BIT;                /* 16 位数据帧 */
  spi_init_struct.clock_polarity = SPI_CLOCK_POLARITY_LOW;        /* 空闲时 SCK 低电平 */
  spi_init_struct.clock_phase = SPI_CLOCK_PHASE_2EDGE;            /* 第 2 个时钟沿采样（SPI 模式 1） */
  spi_init_struct.cs_mode_selection = SPI_CS_SOFTWARE_MODE;       /* 软件片选，由本驱动手动控制 CS */
  spi_init(ENC_LEFT_SPI, &spi_init_struct);                       /* 写入 SPI1 寄存器 */

  /* 4. 使能 SPI1 */
  spi_enable(ENC_LEFT_SPI, TRUE);
}

/**
  * @brief  右编码器 SPI2 初始化（16 位帧、主机、软件片选、模式 1）
  * @note   时钟按 APB 144MHz / 16 = 9MHz；CPOL=0、CPHA=1（第 2 沿采样）。
  * @param  none
  * @retval none
  */
static void Drv_ReadEncoder_Right_SPI_Init(void)
{
  spi_init_type spi_init_struct;   /* SPI 初始化参数结构体 */

  /* 1. 开启 SPI2 外设时钟，未开时钟寄存器写入无效 */
  crm_periph_clock_enable(ENC_RIGHT_SPI_CLK, TRUE);

  /* 2. 复位 SPI2，清掉可能残留的配置 */
  spi_i2s_reset(ENC_RIGHT_SPI);

  /* 3. 配置 SPI 参数：全双工、主机、16 位帧、MSB 先行、软件片选、模式 1 */
  spi_default_para_init(&spi_init_struct);
  spi_init_struct.transmission_mode = SPI_TRANSMIT_FULL_DUPLEX;   /* 全双工：发命令的同时收数据 */
  spi_init_struct.master_slave_mode = SPI_MODE_MASTER;            /* 主机模式，由 MCU 产生 SCK */
  spi_init_struct.mclk_freq_division = ENC_SPI_MCLK_DIV;          /* 16 分频 -> SCK = 9MHz */
  spi_init_struct.first_bit_transmission = SPI_FIRST_BIT_MSB;     /* 高位先行（AS5047P 要求） */
  spi_init_struct.frame_bit_num = SPI_FRAME_16BIT;                /* 16 位数据帧 */
  spi_init_struct.clock_polarity = SPI_CLOCK_POLARITY_LOW;        /* 空闲时 SCK 低电平 */
  spi_init_struct.clock_phase = SPI_CLOCK_PHASE_2EDGE;            /* 第 2 个时钟沿采样（SPI 模式 1） */
  spi_init_struct.cs_mode_selection = SPI_CS_SOFTWARE_MODE;       /* 软件片选，由本驱动手动控制 CS */
  spi_init(ENC_RIGHT_SPI, &spi_init_struct);                      /* 写入 SPI2 寄存器 */

  /* 4. 使能 SPI2 */
  spi_enable(ENC_RIGHT_SPI, TRUE);
}

/**
  * @brief  给 15 位命令帧补齐偶校验位（bit15）
  * @note   AS5047P 要求整帧 16 位中 1 的个数为偶数：
  *         低 15 位已有偶数个 1 则校验位为 0，奇数个则校验位为 1。
  * @param  frame 低 15 位为有效内容（bit14=R/W，bit13..0=地址）的命令帧
  * @retval 补好 bit15 校验位后的 16 位发送帧
  */
static uint16_t Drv_ReadEncoder_AddParity(uint16_t frame)
{
  uint16_t value = (uint16_t)(frame & 0x7FFFU);   /* 只看低 15 位的内容 */
  uint16_t parity = 0U;                           /* 低 15 位中 1 的个数的奇偶性 */

  /* 逐位异或：结果为 1 表示低 15 位中 1 的个数是奇数 */
  while(value != 0U)
  {
    parity ^= (uint16_t)(value & 1U);             /* 把当前最低位并入奇偶统计 */
    value >>= 1;                                  /* 右移，继续检查下一位 */
  }

  if(parity != 0U)
  {
    return (uint16_t)(frame | ENC_AS5047P_PARITY_BIT);   /* 奇数个 1 时补 1，凑成偶数 */
  }

  return frame;                                   /* 偶数个 1 时校验位为 0 */
}

/**
  * @brief  检查回复帧的偶校验是否正确
  * @note   整帧 16 位中 1 的个数为偶数说明校验通过。
  * @param  frame 芯片返回的 16 位回复帧
  * @retval 1：校验通过；0：校验失败
  */
static uint8_t Drv_ReadEncoder_ParityCheck(uint16_t frame)
{
  uint16_t value = frame;    /* 整帧 16 位都参与校验 */
  uint16_t parity = 0U;      /* 1 的个数的奇偶性 */

  /* 逐位异或统计整帧 1 的个数奇偶性 */
  while(value != 0U)
  {
    parity ^= (uint16_t)(value & 1U);             /* 并入当前最低位 */
    value >>= 1;                                  /* 右移检查下一位 */
  }

  if(parity == 0U)
  {
    return 1U;               /* 偶数个 1，校验通过 */
  }

  return 0U;                 /* 奇数个 1，校验失败 */
}

/**
  * @brief  空操作延时（用固定次数 __NOP 凑时间）
  * @note   用于满足 AS5047P 对片选建立/保持/帧间隔的纳秒级时序要求，
  *         比定时器开销小，也不会被编译器删掉。
  * @param  nop_cnt 空操作次数
  * @retval none
  */
static void Drv_ReadEncoder_DelayNop(uint16_t nop_cnt)
{
  uint16_t i;                             /* 空操作计数 */

  for(i = 0U; i < nop_cnt; i++)
  {
    __NOP();                              /* 空转一个指令周期 */
  }
}

/**
  * @brief  拉低片选并等待建立时间 tL（>=350ns），之后才允许出时钟
  * @note   若 CS 拉低后立刻发时钟，芯片来不及识别帧起始，回复帧会整体错位。
  * @param  cs_port 片选所在端口
  * @param  cs_pin  片选引脚
  * @retval none
  */
static void Drv_ReadEncoder_CsLow(gpio_type *cs_port, uint16_t cs_pin)
{
  gpio_bits_reset(cs_port, cs_pin);            /* CS = 0，选中从机 */
  Drv_ReadEncoder_DelayNop(ENC_CS_SETUP_NOP);  /* 等 tL，保证第一个 SCK 沿在 CS 拉低 350ns 之后 */
}

/**
  * @brief  等待保持时间 tH 后拉高片选，结束本帧
  * @note   AS5047P 在 CS 上升沿才执行本帧命令（见手册“SPI commands are executed at
  *         the end of the frame (rising edge of CSn)”），且要求最后一个 SCK 沿到
  *         CS 上升沿不少于 tclk/2，所以拉高前先等一小段。
  * @param  cs_port 片选所在端口
  * @param  cs_pin  片选引脚
  * @retval none
  */
static void Drv_ReadEncoder_CsHigh(gpio_type *cs_port, uint16_t cs_pin)
{
  Drv_ReadEncoder_DelayNop(ENC_CS_HOLD_NOP);   /* 等 tH，满足最后一沿到 CS 上升沿的间隔 */
  gpio_bits_set(cs_port, cs_pin);              /* CS = 1，芯片在此沿执行本帧命令并释放 MISO */
}

/**
  * @brief  通过指定 SPI 收发一帧 16 位数据（带超时保护）
  * @note   写收发寄存器后等待接收缓冲满；任何一步等待超时都立即返回，
  *         避免芯片未接或时钟异常时在 FOC 中断里死等。
  * @param  spi       SPI 外设（SPI1 或 SPI2）
  * @param  tx_data   要发送的 16 位数据
  * @param  rx_data   接收 16 位数据的输出指针（非空，由调用者保证）
  * @retval DRV_READENCODER_OK          成功
  * @retval DRV_READENCODER_ERR_TIMEOUT 等待标志超时
  */
static uint8_t Drv_ReadEncoder_SpiTransfer(spi_type *spi, uint16_t tx_data, uint16_t *rx_data)
{
  uint32_t timeout;   /* 超时计数，防止无限等待 */

  /* 1. 等发送缓冲空，才允许写入本帧数据 */
  timeout = ENC_SPI_TIMEOUT_CNT;
  while(spi_i2s_flag_get(spi, SPI_I2S_TDBE_FLAG) == RESET)
  {
    if(--timeout == 0U)
    {
      return DRV_READENCODER_ERR_TIMEOUT;   /* 保护：等待超时立即退出 */
    }
  }

  /* 2. 写入 16 位发送数据，硬件按 SCK 自动移出并移入 */
  spi_i2s_data_transmit(spi, tx_data);

  /* 3. 等接收缓冲满，此刻整帧 16 位已经收发完毕 */
  timeout = ENC_SPI_TIMEOUT_CNT;
  while(spi_i2s_flag_get(spi, SPI_I2S_RDBF_FLAG) == RESET)
  {
    if(--timeout == 0U)
    {
      return DRV_READENCODER_ERR_TIMEOUT;   /* 保护：等待超时立即退出 */
    }
  }

  /* 4. 取回本帧 16 位接收数据 */
  *rx_data = spi_i2s_data_receive(spi);

  return DRV_READENCODER_OK;
}

/**
  * @brief  读角度的公共流程（左右编码器共用，只差 SPI 实例和片选引脚）
  * @note   流程：清残留数据 -> CS 拉低 -> 第 1 帧发读命令（回复丢弃）->
  *         第 2 帧再发读命令（回复即本次角度）-> CS 拉高 -> 校验 -> 取低 14 位。
  *         读取失败时不会修改 *angle，上层可保留上一次有效角度。
  * @param  spi     编码器对应的 SPI（SPI1 或 SPI2）
  * @param  cs_port 片选引脚所在端口
  * @param  cs_pin  片选引脚
  * @param  angle   角度输出指针，成功时写入 0..16383
  * @param  raw_out 原始 16 位回复帧输出指针（可为 NULL；调试排查用，无论成功失败都会写）
  * @retval 见 Drv_ReadEncoder.h 中的 DRV_READENCODER_xxx 状态码
  */
static uint8_t Drv_ReadEncoder_ReadAngleCommon(spi_type *spi, gpio_type *cs_port, uint16_t cs_pin, uint16_t *angle, uint16_t *raw_out)
{
  uint16_t cmd_frame;             /* 补好校验位的读角度命令帧 */
  uint16_t rx_frame1 = 0U;        /* 第 1 帧回复：对应上一次命令，本次丢弃 */
  uint16_t rx_frame2 = 0U;        /* 第 2 帧回复：本次读角度的有效数据 */
  uint8_t ret;                    /* 传输结果 */

  /* 保护 1：出参为空直接返回参数错误，不解引用空指针 */
  if(angle == 0)
  {
    return DRV_READENCODER_ERR_PARAM;
  }

  /* 保护 2：丢弃上一次异常（如超时）残留的接收数据，防止本次读到错位的帧 */
  if(spi_i2s_flag_get(spi, SPI_I2S_RDBF_FLAG) != RESET)
  {
    (void)spi_i2s_data_receive(spi);
  }

  cmd_frame = Drv_ReadEncoder_AddParity(ENC_AS5047P_READ_CMD);   /* 读角度命令 + 偶校验位 */

  /* 关键：AS5047P 一帧 = CS 一个低脉冲 + 16 个 SCK；
     命令在 CS 上升沿才被芯片执行，且上一帧命令的数据要下一帧才从 MISO 出来。
     所以两帧各用一次独立的片选脉冲，绝不能把 CS 一直拉低连发 32 个时钟
     （那样是“不合规帧”，芯片会置 FRERR/INVCOMM，回复帧 EF 位也变 1）。 */

  /* 第 1 帧：CS 拉低 -> 发读命令 -> CS 拉高（芯片执行命令） */
  Drv_ReadEncoder_CsLow(cs_port, cs_pin);          /* CS 拉低并等 tL */
  ret = Drv_ReadEncoder_SpiTransfer(spi, cmd_frame, &rx_frame1);  /* 本帧 MISO 是上一次命令的数据，丢弃 */
  Drv_ReadEncoder_CsHigh(cs_port, cs_pin);         /* CS 拉高，此沿芯片执行读命令 */

  if(ret == DRV_READENCODER_OK)
  {
    /* 两帧之间 CS 必须保持高电平 >= tCSn(350ns)，芯片据此识别为新的一帧 */
    Drv_ReadEncoder_DelayNop(ENC_CS_GAP_NOP);

    /* 第 2 帧：再发一次读命令，这一帧的 MISO 才是第 1 帧命令对应的角度 */
    Drv_ReadEncoder_CsLow(cs_port, cs_pin);        /* CS 拉低并等 tL */
    ret = Drv_ReadEncoder_SpiTransfer(spi, cmd_frame, &rx_frame2);  /* 本帧 MISO = 第 1 帧命令的角度数据 */
    Drv_ReadEncoder_CsHigh(cs_port, cs_pin);       /* CS 拉高结束本帧，异常路径也会走到这里 */
  }

  /* 调试用：把芯片回复的原始 16 位帧输出给调用者（无论后面校验是否通过都写） */
  if(raw_out != 0)
  {
    *raw_out = rx_frame2;
  }

  /* 保护 3：传输超时，直接返回超时错误（*angle 保持原值不动） */
  if(ret != DRV_READENCODER_OK)
  {
    return ret;
  }

  /* 保护 4：奇偶校验失败，数据不可信，丢弃 */
  if(Drv_ReadEncoder_ParityCheck(rx_frame2) == 0U)
  {
    return DRV_READENCODER_ERR_PARITY;
  }

  /* 保护 5：芯片 EF 错误标志置位（磁场弱、无磁铁等），丢弃 */
  if((rx_frame2 & ENC_AS5047P_EF_BIT) != 0U)
  {
    return DRV_READENCODER_ERR_EF;
  }

  /* 取低 14 位作为角度原始值（0..16383 对应 0..360°） */
  *angle = (uint16_t)(rx_frame2 & ENC_AS5047P_DATA_MASK);

  return DRV_READENCODER_OK;
}
