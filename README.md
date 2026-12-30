# BLDC FOC Controller

基于 AT32F435RGT7 的无刷电机 FOC 三环控制学习项目。

## Hardware

- MCU: AT32F435RGT7（64 脚，1MB Flash，384KB SRAM）
- Motor: ZH3620-1（12 槽，14 极，500KV）
- Encoder: AS5047P（14 位磁编码器）
- Current sense: INA240A2，上桥臂采样
- Driver: 自制三相逆变/栅极驱动板
- Power: 12V，带限流

## Build

- Keil MDK
- Device: `AT32F435RGT7`
- IROM: `0x08000000`，大小 `0x100000`
- Flash algorithm: `AT32F435_1024.FLM`

> `project.uvoptx` 含本机调试器序列号，未提交；打开工程后请在
> `Options for Target → Debug → Settings → Flash Download` 选择
> `AT32F435_1024.FLM`。

## Project layout

```text
CMSIS/       CMSIS 与启动文件
Firmware/    AT32F435/437 标准外设库
User/        应用代码
docs/        文档与实验记录（后续添加）
```

## Progress

- [x] Keil 工程芯片配置修正为 AT32F435RGT7
- [x] 硬件平台参数与 Bring-up 计划
- [ ] Week 1: BSP + UART + 安全清单
- [ ] Week 2: 三相互补 PWM + 死区
- [ ] Week 3: AS5047P 角度/转速
- [ ] Week 4: 上桥臂电流采样验证
- [ ] Week 5-7: 开环建模与对象辨识
- [ ] Week 8-11: FOC 数学与电流环
- [ ] Week 12-15: 速度环与频域分析
- [ ] Week 16-19: 位置环、非线性、关节
- [ ] Week 20-24: 状态空间、观测器、三环联调

## Notes

- 教材：《自动控制原理（第八版）》，胡寿松等。
- 学习计划：`../控制理论学习计划_BLDC_FOC.md`
- 硬件说明：`硬件平台与Bring-up计划.md`
