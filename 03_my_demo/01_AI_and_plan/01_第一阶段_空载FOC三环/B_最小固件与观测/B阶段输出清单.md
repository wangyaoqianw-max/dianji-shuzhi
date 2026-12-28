# B 阶段输出清单

本清单采用遥测 Service 层归位并完成 B05 复测后的固件作为收尾基线。

## 固件与构建入口

| 输出 | 路径或说明 |
| --- | --- |
| Keil 工程与 Target | [G431_FOC.uvprojx](../../../03_firmware/G431_FOC/MDK-ARM/G431_FOC.uvprojx)，Target 为 G431_FOC |
| CubeMX 配置 | [G431_FOC.ioc](../../../03_firmware/G431_FOC/G431_FOC.ioc) |
| 已验收固件快照 | [HEX](B阶段固件产物/G431_FOC.hex) · [AXF/ELF](B阶段固件产物/G431_FOC.axf) · [链接 map](B阶段固件产物/G431_FOC.map) |
| 编译器与结果 | ARM Compiler 5.06 update 7 build 960，0 错误、0 警告。[最终构建日志](B05_service_build.log) |
| 内存基线 | Flash 11,404 B（Code 10,636 + RO 732 + RW 36），静态 RAM 2,032 B（RW 36 + ZI 1,996） |
| 对应板上版本 | [最终烧录校验](B05_service_flash.log) · [最终 COM8、SWD 与 CAN 回归](B05_service_retest.json) |

归档 HEX 的 SHA-256 为 `2e53532728dd735ef1f4bfc730f1cd3eaed67e421403556ef4890cf876c83936`。后续构建输出位于 `MDK-ARM/G431_FOC`，B 阶段固件快照单独存放，便于回看与追溯。

从工作区根目录可复现全量构建。

```powershell
$project = (Resolve-Path '03_my_demo/03_firmware/G431_FOC/MDK-ARM/G431_FOC.uvprojx').Path
$buildLog = Join-Path ([IO.Path]::GetTempPath()) ('g431-build-' + [guid]::NewGuid() + '.log')
$run = Start-Process 'E:/APP/ProgramFile/MDK/Core/UV4/UV4.exe' `
    -ArgumentList "-r `"$project`" -t G431_FOC -o `"$buildLog`"" `
    -WindowStyle Hidden -Wait -PassThru
Get-Content -LiteralPath $buildLog -Tail 8
$run.ExitCode
```

## 代码入口与证据

| 内容 | 入口 |
| --- | --- |
| 应用初始化与轮询 | [app_init.c](../../../03_firmware/G431_FOC/01_application/Initialization/app_init.c) · [app.c](../../../03_firmware/G431_FOC/01_application/app.c) |
| 遥测业务与 G431 发送适配 | [service_telemetry.c](../../../03_firmware/G431_FOC/02_service/service_telemetry/service_telemetry.c) · [telemetry_tx_g431.c](../../../03_firmware/G431_FOC/04_implementation/impl_middleware/impl_telemetry/telemetry_tx_g431.c) |
| 通用组件 | [JustFloat](../../../../02_middleware_all/justfloat/README.md) · [telemetry_tx](../../../../02_middleware_all/telemetry_tx/README.md) |
| B01–B05 分项证据与现场资料 | [阶段总结](B阶段总结.md) · [板级配置](GPIO_CANFD与平台层初始化记录.md) · [交接记录](B阶段交接记录.md) |