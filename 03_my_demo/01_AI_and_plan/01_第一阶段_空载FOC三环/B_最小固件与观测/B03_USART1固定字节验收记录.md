# B03 USART1 固定字节验收记录

2026-12-26，B03 通过。USART1 改用 PB6/TX、PB7/RX，两脚均为 AF7，依据树智 1.Peripherals。原工程的 PA9、PA10 在 V3.0 参考板上接三相预驱输入，已移除其 USART1 复用。CubeMX 配置与 HAL 初始化、反初始化一致。

用户确认 PB6 接 ST-LINK VCP RX 且已共地。接收端为 COM8，115200 8N1，无硬件流控。固件在主循环中每次发送 55 AA 00 FF 0D 0A 后延时 500 ms。

- [构建日志](B03_build.log)，0 错误、0 警告。
- [烧录日志](B03_flash.log)，读回校验成功并复位。
- [串口原始字节](B03_uart_rx.log)，连续收到四组共 24 字节，逐字节一致。

本次验证覆盖板端发送路径。下一项为 B04 JustFloat 固定通道验证。