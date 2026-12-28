# B04 JustFloat 验收记录

2026-12-26，B04 通过。编译直接引用仓库 JustFloat 组件。烧录读回校验成功。COM8 在 115200 8N1 下连续 8 个完整帧均为 20 字节，帧尾 00 00 80 7F，CH0 至 CH3 依次为 1.0、-2.5、0.0、4.25。FluxScope 使用独立 WebView2 目录启动，桌面端已在线并接收同样的四路实时值。

- [串口原始帧](B04_uart_rx.log)
- [FluxScope 实时状态](B04_fluxscope_status.json)
- [FluxScope 示波截图](B04_fluxscope.png)