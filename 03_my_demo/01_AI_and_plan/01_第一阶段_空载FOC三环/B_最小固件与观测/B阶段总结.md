# B 阶段总结 · 最小固件与观测

2026-12-26，B01–B05 验收通过，B 阶段关闭。树智 V3.0 控制板已具备最小固件启动、烧录、串口观测及 CAN FD 双向通信基线。

## 任务验收

| 任务 | 验收结果 | 证据 |
| --- | --- | --- |
| B01 建立最小固件 | Keil 连续两次全量构建，均为 0 错误、0 警告，生成 AXF、HEX 和 map | [构建验收](B01_构建验收记录.md) |
| B02 烧录与复位 | ST-LINK V2-1 通过 SWD 确认设备系列与 128 KB Flash。烧录读回校验通过，复位后 PC 命中当时固件的主循环断点 | [烧录和复位验收](B02_烧录和复位验收记录.md) |
| B03 USART1 固定字节 | COM8 连续四帧均为 `55 AA 00 FF 0D 0A`，共 24 字节逐字节一致 | [串口验收](B03_USART1固定字节验收记录.md) |
| B04 JustFloat | 四路 `1.0、-2.5、0.0、4.25`，每帧 20 字节，帧尾 `00 00 80 7F`。COM8 连续八帧一致，FluxScope 在线读数一致 | [JustFloat 验收](B04_JustFloat验收记录.md) · [FluxScope 截图](B04_fluxscope.png) |
| B05 telemetry_tx | 1 ms SysTick 模拟采样，每 5 拍发布一次，主循环推进发送，USART1 完成中断释放帧缓冲。Service 重构后启动 10 帧和稳态 200 帧全匹配，实收约 200.45 帧/s | [原始验收](B05_telemetry_tx验收记录.md) · [最终复测](B05_service_retest.json) |

最终 B05 的一次 SWD 快照读取到 314 次发布、313 次发送完成和 1 次预置跳样，启动、传输、编码错误计数均为 0。B05 的 SysTick 周期用于验证发送链，正式控制环采样节拍在后续阶段确定。

## 随阶段建立的基线

- MCU 系统时钟配置为 170 MHz，已通过运行时 SystemCoreClock 读回核对。COM10 在 1 Mbit/s、标准 ID CAN FD、BRS=0 下完成双向收发。最终固件以 ID 0x321 接收 12 字节、ID 0x322 回显。板级 GPIO 与时序依据见 [板级基线记录](GPIO_CANFD与平台层初始化记录.md)。
- 参照 G474 `G4_Drive_Program_V20261122`，应用初始化独立放入 `01_application/Initialization`，遥测业务放入 `02_service/service_telemetry`。平台公共定义与 MCU 接口按外设归类，现有 UART、CAN FD、时基实现归入 `impl_mcu`。JustFloat 和 telemetry_tx 在 Keil 中直接引用共享源码。
- CubeMX 入口完成 HAL、时钟与现有外设初始化，再进入应用初始化。初始化成功后，主循环推进遥测和 CAN 回显。

## 关闭边界

B 阶段验证覆盖启动、调试通信和观测链路。PWM 波形、复位时预驱电平、主动停机与故障关断由 C 阶段验收。按本阶段结论，RTT 和 CmBacktrace 暂缓移植。后续入口见 [B 阶段交接记录](B阶段交接记录.md)。