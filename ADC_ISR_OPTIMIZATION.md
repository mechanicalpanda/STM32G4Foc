# STM32G474 电流环耗时对比与 IOEXT 优化顺序

## 实测基线

| 测量对象 | 主频 | 平均 | 实测峰值 |
| --- | ---: | ---: | ---: |
| 参考 FOC 计算诊断路径 | 170 MHz | 3.89 µs | 4.34 µs |
| 参考 FOC 原生 ADC ISR 主体 | 170 MHz | 8.51 µs | 8.56 µs |
| IOEXT ADC ISR 主体，历史板测 | 160 MHz | 未测 | 约 63 µs |

参考工程原生路径测了三轮，每轮 16,000 次。ADC 以约 62.49 µs 的间隔触发，ISR 主体峰值为 1,456 个 CPU 周期。以太网主站、带载工况、启动对齐和速度外环等运行条件需要在 IOEXT 工程另行覆盖。参考测试使用固定电流给定和名义采样偏置，覆盖了原生编码器角度更新、ADC 取样、FOC、动态采样点和 CCR1–CCR4 写入。CPU 异常进出和诊断统计在计时窗口之外。[参考计时位置](I:/STM32G4Serveo/FOC-adc-isr-timing/Src/stm32g4xx_mc_it.c:99) · [参考高频任务](I:/STM32G4Serveo/FOC-adc-isr-timing/Src/mc_tasks_foc.c:551) · [IOEXT 历史计时位置](I:/STM32G4Serveo/STM32CubeLearn/IOEXT/Core/Src/stm32g4xx_it.c:305)

## 参考工程为什么短

| 环节 | 参考工程做法 | IOEXT 当前路径 |
| --- | --- | --- |
| 电角度与三角函数 | 电角度沿用编码器输出的定点表示。Park 和反 Park 各向 CORDIC 请求一对正余弦，变换本身用整数乘法和移位。 | 编码器差值转成弧度后做一次 `fmod()`，进入 `setPhaseVoltage()` 又做一次。Park 调用一对 CMSIS 正余弦，反 Park 源码又分别调用两次正弦和两次余弦。 |
| 电流 PI 与电压限幅 | PI 输入和增益使用定点表示，缩放用二的幂。限幅需要平方根时走硬件 CORDIC。 | 浮点电流 PI 后还有前馈与电压低通。限幅公式中的 `VoltRatio` 是无后缀双精度常量，已有链接产物出现了双精度比较和除法辅助函数。 |
| SVPWM 与采样点 | 扇区分支在计算占空计数时就给出低、中、高顺序，随后据此选择采样点并写比较寄存器。 | 先计算三相占空，再用 `(1.0 - duty) * PWM_ARR` 单独生成三个采样窗口，之后调用 `Sort3()`。无后缀的 `1.0` 让这三组表达式进入双精度。 |
| 中断内调度 | ADC 入口清 JEOS，直接执行高频任务。位置任务有独立的 1 kHz 调度，高频任务只取本次所需的电流给定。 | `HAL_ADC_IRQHandler()` 分派回调，每次切换一次调试 GPIO。每第 8 次在同一个 ADC ISR 里叠加编码器 PLL 和速度 PI，形成一条需要单独测量的长路径。 |

IOEXT 的历史 Keil `.map` 已确认 `__hardfp_fmod`、`__aeabi_dmul` 和 `__aeabi_ddiv` 参与了对应调用链。G474 的 FPU 支持单精度，这些双精度辅助调用值得优先去掉。已知有额外工作量，仍需用分段数据确定各段对 63 µs 峰值的贡献。[参考数学实现](I:/STM32G4Serveo/FOC-adc-isr-timing/Src/mc_math.c:130) · [参考 SVPWM](I:/STM32G4Serveo/FOC-adc-isr-timing/Src/pwm_curr_fdbk.c:156) · [IOEXT 链接证据](I:/STM32G4Serveo/STM32CubeLearn/IOEXT/MDK-ARM/IOEXT/IOEXT.map:880) · [ST CORDIC 应用笔记](https://www.st.com/resource/en/application_note/an5325-how-to-use-the-cordic-to-perform-mathematical-functions-on-stm32-mcus-stmicroelectronics.pdf)

## IOEXT 的修改顺序

1. **先做可复测的基线。** 沿用 ISR 入口处的 DWT，在回调中记录 ADC 读数与电流重构、角度与 Clarke/Park、PLL 与速度 PI、d/q PI 与电压限幅、反 Park/SVPWM 与 CCR 更新。分别统计普通周期和每第 8 次的周期。记录次数、累计、峰值和峰值所处路径。采样期间只在 MCU 内存累积，采样结束后用 ST-Link 读。同步看 PE8/SYNC0 和 PWM 更新截止点。禁用态和偏置校准期的数据单独记录。
2. **让电流环关键路径保持单精度。** 将 PWM 采样窗口中的 `1.0` 和限幅相关的 `0.95` 改为单精度，检查编译产物里双精度调用是否从对应路径消失。整数形式的 PWM 比较值有截断边界，重点比较采样窗口刚好落到阈值附近时的 CCR4、采样类型和重构扇区。
3. **用编码器计数归一化一次，并共用正余弦。** 现有配置是机械圈 10,000 计数、5 对极，每电角周期为 2,000 计数。对带符号的相对零位计数按电角周期归约，再转为单精度弧度，负余数补一个周期。Park 与反 Park 使用同一对正余弦。保留公开的 `setPhaseVoltage()` 给对齐等已有调用，给 ADC 闭环提供复用计算结果的入口。覆盖正反转、机械计数回绕、零偏跨界及六个扇区边界。[IOEXT 电角度计算](I:/STM32G4Serveo/STM32CubeLearn/IOEXT/User/adc_injected.c:409) · [IOEXT PWM 与采样点计算](I:/STM32G4Serveo/STM32CubeLearn/IOEXT/User/FOC.c:121)
4. **按分段结果决定下一项。** 若采样点选取偏重，可以让有效的中点采样免排序，再评估按扇区复用相序。若三角函数仍重，再评估用 CORDIC 一次产生一对正余弦，单独核对角度缩放和精度。若长峰值集中在每第 8 次，先量 PLL 与速度 PI 各占多少，再决定是否把速度 PI 移到固定 2 kHz 调度。外环迁移要一起验证参考值交接、速度采样周期和停机行为。HAL 分派也可单独计时，只有确认它占比高、并且 JEOS、异常标志及共享 ADC IRQ 的处理方式都已明确，再评估直接使用 LL。

第一轮保留 16 kHz、当前 PI 参数、PWM/ADC 触发结构和中断优先级。每步对照记录 ISR 平均、峰值和发生分支，同时确认采样到 PWM 锁存的最短窗口内没有错过更新。在 EtherCAT 的 2 ms 周期下，还要复测 PE8、SYNC0、SM event missed 和状态回退。平均值下降、峰值仍超时，仍需继续排查对应分支。

