# 板级 GPIO、CAN FD 与软件架构初始化

## 板级基线

用户确认实板为树智 V3.0。该版《驱控一体板》原理图上，MCU 46 脚 PB9 经 CAN_STB 网络接 TCAN3413DR 的 STB，29 脚 PB15 经 SPI2_MOSI 网络接 CN4。本工程按原理图使用 PB9，接线判断依据为原理图和板版确认。

| 引脚 | 当前配置 |
| --- | --- |
| PA6 | LED2，推挽输出，上电初始化低 |
| PB10 | 预驱 nSLEEP，推挽输出，配置方向前先写低 |
| PB11 | nFAULT，普通输入，EXTI 和停机路径留待 C 阶段 |
| PB9 | CAN_STB，推挽输出，初始化低，收发器工作 |
| PA11 / PA12 | FDCAN1 RX/TX，AF9 |
| PB6 / PB7 | USART1 TX/RX，AF7 |

HSI 16 MHz 经 PLL M=4、N=85、R=2 得到 170 MHz，使用 Boost 和 Flash 4 WS。FDCAN1 取 PCLK1，名义位时序取预分频 2、TSEG1 67、TSEG2 17、SJW 17，因此为 1 Mbit/s、采样点 80%。帧为标准 ID CAN FD，BRS 关闭。此前 CANFD_Demo 的 1 Mbit/s、12 字节、无 BRS 记录是本次选取联调参数的依据。

## 项目层次

- 参照 G4_Drive_Program_V20261122 和 A06，应用按 app_init / app_poll 组织裸机任务。
- 03_platform 提供独立于 HAL 的 platform_time.h、platform_uart.h、platform_fdcan.h。接口使用直接绑定，适配当前单板工程。
- 04_implementation 内的三个 G431 源文件将各接口接到 HAL。CAN 接口的 ID、长度和缓冲区定义独立于 HAL，DLC 换算在实现层完成。
- Keil 的 05_vendor 分组容纳生成的板级启动、Core 和 Drivers 文件。实际目录保留 CubeMX 的路径约定。
- 02_service 随具体业务接入。ADC、PWM、编码器等接口随 C、D 阶段的硬件和时序证据细化。

## 最终固件验证

- [Keil 构建](Platform_build.log)为 0 错误、0 警告。Flash 使用 9,164 B，静态 RAM 使用 1,904 B。
- [烧录与复位](Platform_flash.log)读回校验通过。
- [寄存器和时钟值读取](Platform_registers.log)显示 SystemCoreClock 为 170,000,000，GPIOB MODER 中 PB9/PB10 为输出、PB11 为输入，GPIOB ODR 中 PB9/PB10 为低。
- [串口和 CAN 收发](Platform_COM8_COM10.log)显示 COM8 收到四组预期字节。COM10 发 0x321，板端以 0x322 回显，5/5 组均为 12 字节且逐字节一致。CANable 的 d 类型表示标准 CAN FD、BRS=0，适配器错误寄存器为 0。