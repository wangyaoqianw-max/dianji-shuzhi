# CAL-00 S 组独立唤醒与休眠 · 2026-12-27 收工交接

**只完成设计、实现和离线验证，未批准带电运行。** 当前板载仍为首次事件诊断版 BF07DC88…，上次[0° 锁存](../CAL00_停机锁存复现_20261227/README.md)后未操作实板，24 V 断开尚未得到现场确认。不得按旧清单从烧录开始。新 HEX 2BD79CBC… 只在本地，[校验清单](SHA256.txt)含 HEX、AXF、MAP、测试和编译日志。

## 为什么不能只清 MOE

- [V3.0 原理图预览](V3_schematic_preview.png)来自 01_shuzhi/06_硬件资料/原理图与硬件手册-非699版看这个/驱控一体板.pdf。U5 MP6539BGV-Z 接 +12 V。PB10 经 DRV_EN 接 26 脚 nSLEEP，R11 10 kΩ 下拉。PB11 接 25 脚 nFAULT，R10 10 kΩ 上拉至 3V3。PA8/9/10 至 HSA/B/C，PA7、PB0/1 至 LSA/B/C。图中未见六路逻辑输入独立板级下拉，MOS 栅源电阻不能代替输入偏置。
- [MPS MP6539B Rev 1.0](https://www.monolithicpower.com/en/documentview/productdocument/index/version/2/document_type/Datasheet/lang/en/sku/MP6539B/document_id/5051/) 第 5、11 页，VIL 上限 0.8 V，VIH 下限 2 V，内部下拉典型 500 kΩ，唤醒约 70 µs。每相 HS/LS 均低时上下管均不驱动。不能依靠典型弱下拉保证开关瞬态。nFAULT 开漏，手册未保证进入休眠必然产生低脉冲。
- [RM0440](https://www.st.com/resource/en/reference_manual/rm0440-stm32g4-series-advanced-armbased-32bit-mcus-stmicroelectronics.pdf) TIM1 BDTR/CCER/CR2 与工程 HAL 的 TIM_OSSI_DISABLE 定义。platform_pwm_init 设六线 AF6 推挽、无拉，BDTR 只设 DTG=33，OSSI/OSSR、OIS 均 0。MOE=0、CCER 禁能不能证明 GPIO 正主动输出低。原有 AF 状态直接唤醒不予放行。
- [STM32G431 数据手册表 13](https://www.st.com/resource/en/datasheet/stm32g431cb.pdf) PB10 AF1 为 TIM2_CH3。S 组用它限制 nSLEEP 高电平，TIM1 不启动。该方式改变了 PB10 的驱动来源，且没有带流历史。即使 S 组未复现，也不能排除原 GPIO 停机切换问题。

## 隔离实现

01_application/app.c 仅 UART 0x1F 接受固定整数 0x530001，非 CAN，无可调脉宽。错误负载 -3、前置条件不满足 -2、0 只代表定时器已启动。正常有效母线且 22<V<26、空闲、无故障和停机锁存、无既有固定停机记录才移交。移交前置软件停机锁存，后续所有启动禁止到复位，包括硬件准备拒绝。该主动互锁与 0x1E 索引 13 驱动锁存要区分。

04_implementation/impl_mcu/impl_pwm/platform_pwm_g431.c 先核 MOE、CCER、两计数器、PB10、PB11、EXTI 和调试冻结。预置六路 ODR 低再切 GPIO 推挽，核对 MODER、OTYPER、ODR、IDR。PB10 切 AF 后再检查。TIM2 独占，关闭从模式，TRGO 取强制无效 OC1REF。170 MHz、PSC 169、ARR 599、CCR3 100，PWM2 单脉冲目标为前 100 µs 低、500 µs 高、更新后回低并停计数。无忙等，主循环及节拍检查，运行超过 1 ms 作为辅助中止。中止先把 PB10 切回 GPIO 低再停 TIM2。六路持续钳低，不原地恢复 FOC。正常 F06 的 0.4 A 阈值未改，**S 组不产生常规电流环 ADC 触发，不能依赖该软件过流保护**。

0x1E 索引 40 状态 0 未启动或首次平台预检未通过、1 正在执行、2 定时结束、3 切换自检拒绝、4 中止。41 位 0 为轮询见 PB10 高，位 1/2 为结束检查时 CC3IF/UIF。异步故障中止可能缺失结束标志。42/43 为启动前 DWT 低/高 16 位。13 和 34–38 仍保存首次驱动事件。S 不更新正常停机代次。用无符号差值换算短间隔，记录的是中断处理时间，不能当成物理边沿。状态 2 单独不足以确认唤醒，未见高或缺少波形视为证据不足。

## 验收与接手

[主机测试](sleep_probe_tests.log)覆盖实际平台 C 路径的模拟寄存器配置、输入异常、挂起、计数回绕、中止、超时、互斥、串口参数和旧回归。[Keil 全量重建](f06_sleep_probe_rebuild.log) 0 错误 0 警告。模拟手动置位计时器标志，未模拟电气波形、硬件更新或栅极。

1. 下次先确认现场断母线、逻辑供电和旧锁存，另获授权后抓本次现场。历史旧 RAM 不可替代。终止保全、刷写和上电均未在本次执行。
2. 经许可后断母线验新镜像、默认禁能、只读状态及欠压拒绝。断母线时不能触发 S 实际高脉冲。先在功率回路隔离、具备限能和安全测点的工装验证六路在切换前后均低、nSLEEP 时宽、各管 VGS 未导通以及中止回低。不能提供独立验证条件就暂停，不旁路母线检查。
3. 满足前述条件后另行评审实板试次。同步记录 PB10、PB11、预驱 VDD、上拉轨与栅极，区分上升、稳定、下降、恢复四段。任一锁存、异常电平、时宽超限、意外电流或运动立即结束并保全。启动前后分别读 13、34–38、40–43，不能只看 CH55。现有 --diag-only 不读取 40–43。禁止自动重发和自动复位。
