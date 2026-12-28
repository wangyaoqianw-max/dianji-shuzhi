# B03 USART1 固定字节发送计划

以 B02 已核对的目标板为基准。按树智 1.Peripherals 工程将 USART1 配置为 PB6 TX、PB7 RX，AF7，115200 8N1，无硬件流控。PA9、PA10 留给三相 PWM。

修改范围为 G431_FOC.ioc、Core/Src/usart.c 和 Core/Src/main.c。主循环以阻塞发送方式每 500 ms 发出 55 AA 00 FF 0D 0A。先构建固件。接线确认后烧录并校验，接收端以原始字节比较完整帧。