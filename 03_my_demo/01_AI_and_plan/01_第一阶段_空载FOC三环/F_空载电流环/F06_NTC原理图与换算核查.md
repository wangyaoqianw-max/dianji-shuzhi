# F06 NTC 原理图与换算核查

## 图纸和资料

树智 V3.0 原理图的板载 NTC1 标为 NCP18XH103F03RB，R17 为 10 kΩ 上拉，NTC 接地，中点 ADC_NTC1 接 PA2、ADC1_IN3。村田 NCP18 系列规格书列出该型号 R25=10 kΩ、B25/50=3380 K。图纸对应的实际贴装型号及阻值尚未独立核验。

电机 NTC 输入 MOTOR_NTC 接 PA4、ADC2_IN17，R18 标注 10 kΩ 上拉，热敏元件位于外接电机侧。GIM6010-8 rev2.2 手册注明电机内部为 10 kΩ NTC，MOT_TEMP 和 GND 两线。用户确认电机内部为 MF52B 10 kΩ、B=3950 K。

板图：[驱控一体板](../../../../01_shuzhi/06_硬件资料/原理图与硬件手册-非699版看这个/驱控一体板.pdf)。[Murata NCP18 规格书](https://www.murata.com/-/media/webrenewal/products/thermistor/ntc/ncp/ncp18.ashx?cvid=20231225010000000000&la=en-sg)。[电机 NTC 接口说明](https://www.manualslib.com/manual/4611035/Steadywin-Gim6010-8.html?page=14)。

## 换算和实测边界

假设 ADC 满量程 4095、分压与 ADC 同参考电压，上拉电阻为 Rpull，NTC 下接地，计算 Rntc = Rpull × raw / (4095 − raw)。B 值近似式为 T(℃) = 1 / (1/298.15 + ln(Rntc/R25)/B) − 273.15。板载图纸参数取 Rpull=R25=10 kΩ、B=3380 K；0、25、50、75 ℃ 的模型反算分别对应 ADC 3023.7、2047.5、1203.1、671.9，正反算一致。这仅验证数学计算。

COM8 禁能被动记录 119 帧，板载通道 CH3 为 1843–1849、均值 1846.55，模型估算约 30.27 ℃；电机通道 CH4 为 1890–1895、均值 1891.20，按用户确认的 B=3950 K 估算约 28.48 ℃。母线 24.027–24.106 V，运行模式空闲，故障码 0。原始数据位于 scope_tools/query_logs/f06_ntc_verify_zz8iht9i/telemetry.bin。用户说明现场没有温度计，因此两路估算均未以独立参考温度验证。

## 后续门槛

温度采集原始通道已观测，温度换算实物验证尚未完成。板级实际保护与 1.25 A、1.5 A 资格测试和双向实验仍未开展。前述数据不能证明更高电流档的保护能力。
