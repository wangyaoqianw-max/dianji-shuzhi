# CAL00-P：驱动供电、休眠与 nFAULT 诊断

## 当前状态

截至 2026-12-28，P01 已有 3 次有效重复，P02/P03 各有 3 次完整记录。P02 每次 nSLEEP 拉低都伴随 nFAULT EXTI；ISR 读 PB11 时已为高，软件 `g_driverFaultLatched=1` 保持。P04-r1、P05-r1/r2/r3、P06-r1/r2/r3 原始记录均保留，但因样本覆盖或事件溢出不计有效重复。P05 三次记录到 VM ADC 下降、nFAULT 高且无新 EXTI；P06 三次记录到 VM ADC 上升、nFAULT 高且无新 EXTI。新 event-window 版本已构建但未烧录，板上仍运行 32 条事件环的上一版固件。当前 24 V OUTPUT 用户确认关闭，nSLEEP 低，`g_busFault=3`、`g_driverFaultLatched=1`，PWM 停机锁保持。P04/P05/P06 还需补齐有效重复，CAL00-P 尚未验收。

Windows 当前枚举到 ST-Link USB Composite Device、`ST-Link Debug` 和 COM8 VCP。此前工程记录证明该 ST-Link 曾由 STM32CubeProgrammer CLI v2.23.0 以 SWD HOTPLUG 连到 STM32G431；本轮相同序列号及连接参数返回 `DEV_CONNECT_ERR`，OpenOCD 0.12.0 探测曾返回 `Error: open failed`。

改用 probe-rs 0.31.0 后，默认受限进程曾报 `No debug probes were found`，提升权限后可枚举同一 ST-Link。本次只读连接使用序列号 `0667FF495169695067233021`、SWD，设定 1000 kHz、实际 950 kHz；读到 DPv1、MemoryAP 和 ST Cortex-M4 CoreSight ROM 表。SWD 调试端口可达，但本次没有读 MCU device ID 或 Flash，也没有复位或写入。COM8 枚举与 SWD 访问权限是两件事。

第一版 HEX SHA-256 为 `538FDE60B684623C13F3010AD41D0107EC6DDEC4F48AE4A159592A873D8E5736`；它触发的 P01-r1 样本覆盖记录仍完整保留。修正版 HEX SHA-256 为 `13ACC543DA1BBE69F4C4C19FBB7CDD870714907A3F74A67587B4614379DE5A56`，已在用户确认并保存故障快照后烧录、校验并复位。

P01-r1 首次记录覆盖 9674 次，保留且不计有效；在 `raw/retry/P01_r01/`、`raw/P01_r02/`、`raw/P01_r03/` 得到三次完整重复，nFAULT 均高，无 EXTI。P02 三次都在 nSLEEP 下降同一 HAL 毫秒触发 nFAULT EXTI；EXTI 快照时 PB11 已高，DWT 与 nSLEEP 事件间隔 1477–1520 周期。P03 三次唤醒后 nFAULT 高，无新 EXTI；软件锁存仍为 1。断电后的快照与 P02 结果一致，但没有同步 VM 下降波形，根因还需 P04–P06 验证。

## 调查结论摘要

- V3.0 原理图标注 U5 为 MP6539B；实装芯片型号和板卡修订尚未现场核实。
- 原理图显示 PB11 接 nFAULT，并由 10 kΩ 上拉到 3.3 V；PB10 控制 nSLEEP，并有 10 kΩ 下拉。
- 固件将 PB11 配置为下降沿 EXTI。启动时若读到低电平会锁存故障；EXTI 处理先清 TIM1 MOE，再停机并拉低 PB10。驱动故障 RAM 锁存没有自动清除路径。
- 固件还会在驱动使能时因母线欠压主动停机并拉低 nSLEEP。现有欠压逻辑约在 VM < 20 V 时动作，因此 P04 不能把后续 nFAULT 直接归因于驱动芯片自身 UVLO。
- STM32 可以通过 PA5 读取 VM 分压；板上没有已核实的 U5 VDD MCU 采样通道。10 ms 诊断采样可以观察稳定电压变化，但短于采样周期的 nFAULT 脉冲只能由 EXTI 捕获事件，脉宽需要同步示波器证据。

## 文件

- [实验方案与前置调查](01_实验方案与前置调查.md)
- [现场连接与执行记录](02_现场连接与执行记录.md)
- [诊断代码变更说明](03_诊断代码变更说明.md)
- [数据文件约定](04_数据文件约定.md)
- [F06 工程进度与交接](../../F06_工程进度与交接.md)

## 结论边界

P02 支持 nSLEEP 拉低时出现短暂 nFAULT 低沿：三次均在同一 HAL 毫秒触发 EXTI，PB11 ISR 快照已为高，DWT 间隔为 1477–1520 周期。没有示波器脉宽记录，不能确认芯片内部原因。P04-r1 记录到软件母线欠压、固件自动拉低 nSLEEP、随后 nFAULT EXTI；约 903 DWT 周期的间隔来自已溢出的事件环，不能据此单独归因于芯片 UVLO。P05-r1/r2/r3 的 VM ADC 均下降到约 466–474，三次均为 nFAULT 高且无新 EXTI；事件溢出为 8/8/7，样本覆盖为 1766/1538/1650。P06-r1/r2/r3 的 VM ADC 均上升至约 1500，三次均无新 nFAULT EXTI，但样本覆盖 2420/1558/1486。各次软件 bus/driver latch 保持。event-window 构建把事件环扩为 64 条，并由主机 watcher 在首个 VM ADC 变化后等待 5 秒封存；新 HEX 尚未上板。根因仍未确认，需用该版本补齐有效 P04/P05/P06 重复，再评估是否恢复 F06。
