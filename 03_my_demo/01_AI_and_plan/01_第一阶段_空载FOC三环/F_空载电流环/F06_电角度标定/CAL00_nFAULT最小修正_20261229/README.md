# F06 主动休眠 nFAULT 最小修正归档

## 验证结论

2026-12-29，实板最小回归通过，F06 电角度标定仍未完成。修正版 HEX 独立 Flash 读回通过，复位后核对 PWM 禁能。两次复供尝试发生 COM8 设备读取中断，未发脉冲。正式回归从母线已稳定且 COM8 连续的状态开始。

| 验证 | 结果 | 证据 |
| --- | --- | --- |
| 0°、100 mA、500 ms 单脉冲 | 实板 10/10，快环相电流峰值 209.5–257.8 mA，正常停机，休眠事件增加 10，驱动锁存为 0 | [摘要和单轮索引](raw/pulse_regression/summary.json) |
| PWM GPIO 钳低下唤醒及主动休眠 | 实板各 10/10，休眠事件增加 10，唤醒期间计数不变，驱动锁存为 0；819 样本、32 事件，覆盖、丢期、ADC 错误和事件溢出均为 0 | [摘要和事件](raw/sleep_wake_regression/summary.json) |
| 运行故障和停机前挂起 | 主机模拟运行故障 3/3 正确关断并锁存；停机前已挂起的故障保留；另通过 F06 全套主机及历史回放 | [实现与主机用例](firmware-and-host-tests.patch) |
| 复供采集中断 | 两次均在发脉冲之前停止，保留原始串口流 | [首次](raw/powerup_interrupted_1/powerup.bin) · [重试](raw/powerup_interrupted_2/powerup.bin) |
| 修正前对照 | 0° 正常停机后，主动拉低 nSLEEP 附近的 nFAULT 事件导致驱动锁存 | [脉冲](raw/before_fix_pulse/summary.json) · [锁存快照](raw/before_fix_stop_trace/summary.json) |

## 产物与源码基线

- [板载 HEX](build/G431_FOC.hex) 的 SHA-256 为 `5FE1454626C37903E95D6491F703D45A0403F02727F91EF15B9747619D3E6C14`。
- Keil Target 为 `G431_FOC`，0 错误、0 警告，Flash 33564 bytes、RAM 21312 bytes。[构建日志](build/G431_FOC_nFAULT_min-G431_FOC-rebuild.log) · [MAP](build/G431_FOC.map)
- [固件与主机测试补丁](firmware-and-host-tests.patch) 的 Git 基线为 `ebd816c96b5a45688c84a0f1c774306ef1d68ddf`。补丁仅包含 G431_FOC 的受跟踪源码和主机测试改动，构建配置与板载 HEX 随档保存。[文件校验清单](SHA256SUMS.txt)

## 交接状态

用户确认 24 V OUTPUT OFF，逻辑供电保留。关断后 SWD 读回 TIM1 CR1/CCER/BDTR 为 `0xD0/0x00/0x21`，TIM2 CR1 为 0，PB10 低、PB11 高。PA7–PA10、PB0–PB1 保持 GPIO 输出低钳位。COM8 被动遥测 15 帧，VM 为 4.3758–4.4076 V、欠压、运行模式空闲、最近停机码 14、故障快照码 0。上电回归结束时读取驱动锁存 0、休眠事件计数 20。

恢复 F06 前，先在 OUTPUT OFF 状态单独授权复位，退出 CAL00-P 诊断钳位。复位后重新核对 TIM1/TIM2、MOE、CCER、nSLEEP 和 nFAULT，再单独确认上电。后续继续原定 100 mA 方向验证，再做转子跟随、方向、极对数、零偏及电流环验收。

CAL00-P 的 P04/P05/P06 历史矩阵仍有 7 次有效重复待补，复供 COM8 中断和 MCU 复位关系也尚未确定。硬件瞬态根因、最后挂起检查与 nSLEEP 实际下降之间的竞态窗口、完整驱动生命周期和故障保护管理保留在后续技术债务中。
