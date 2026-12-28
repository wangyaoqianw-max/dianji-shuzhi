# 电机开发中间件

## 已有组件及适用范围

| 组件 | 适用场景 | 接入约束 |
| --- | --- | --- |
| [telemetry_tx](telemetry_tx/README.md) | 实时看目标值、反馈值和状态量，例如速度给定与反馈、Iq 给定与反馈。 | 单采样入口和单发送服务；忙时保留最新快照。要求样点连续的阶跃、频响和 FFT 实验应使用独立的定频采样缓存。 |
| [JustFloat](justfloat/README.md) | FluxScope 多通道连续观波，适合电流、转速、角度等浮点量。4 路固定为 20 字节/帧。 | 应用约定通道顺序、单位和周期，帧只携带数值。适用 `float` 为 IEEE-754 binary32 且字节排列与 `uint32_t` 一致的平台。 |
| [FireWater](firewater/README.md) | 低速联调、少量通道、需要同时读文本和看波形。 | 三位小数，帧长随数值变化。目标 C 库须支持浮点 `snprintf`，数值区域的小数点须为 `.`。 |
| [RawData](rawdata/README.md) | 用 FluxScope 终端查看文本日志、校准数据或已有的二进制报文。 | 应用提供字节边界，负责缓冲区生命周期和共用链路仲裁。发送回调接收原指针，直到传输结束才归还读取权。 |

`telemetry_tx` 可绑定 JustFloat 或 FireWater 编码器。RawData 直接走异步发送回调。四个组件均已做主机替身验证，实际 UART DMA 和 FluxScope 出波仍需在应用工程联调。

## 后续候选

| 需求 | 现成方案 | 推荐做法 |
| --- | --- | --- |
| 阶跃响应、带宽与频谱采样 | [Apache NuttX NxScope](https://github.com/apache/nuttx/blob/master/Documentation/applications/logging/nxscope/index.rst) 有缓冲、通道分频和 FOC 用例。 | 自研小型定频采样缓存。采样端只收固定数量的样点，采完再用现有编码器导出。采样周期和采样序号随实验保存。 |
| 运行日志和事件追踪 | [SEGGER RTT](https://github.com/SEGGERMicro/RTT) | 有调试探针并需要独立日志通道时复用 RTT。故障发生时要保留哪些状态、如何记录故障前后数据，按电机业务自定义。 |
| 滤波、FFT 与统计 | [Arm CMSIS-DSP](https://github.com/ARM-software/CMSIS-DSP) 提供 FIR、Biquad、FFT 和统计函数。 | Arm 目标优先复用成熟计算内核。滤波系数、采样周期、单位和启用条件由电机工程配置。 |
| 参数与标定数据持久化 | [littlefs](https://github.com/littlefs-project/littlefs) | 只有少量参数时，可自研带版本和掉电恢复的定长记录；需要管理多份标定文件或日志文件时，再考虑文件系统。两者都需要接入存储驱动并验证掉电恢复。 |
| 标准总线互操作 | [CANopenNode](https://github.com/CANopenNode/CANopenNode) | 需要与 CANopen 设备互通时复用协议栈，按项目配置对象字典和设备行为。先核对目标节点采用的 CANopen 版本及设备规范。 |
| 遥测、通信与后台任务调度 | [FreeRTOS Kernel](https://github.com/FreeRTOS/FreeRTOS-Kernel) | 项目确实需要任务调度、队列或跨任务同步时直接复用内核。控制环的触发和执行时间预算由目标工程单独验证。 |

当前最适合独立开发的是定频采样缓存。它补齐了实时遥测丢掉旧样本后无法重建完整实验记录的问题，可以延续主机测试方式验证采样顺序、记录边界和数据所有权。
