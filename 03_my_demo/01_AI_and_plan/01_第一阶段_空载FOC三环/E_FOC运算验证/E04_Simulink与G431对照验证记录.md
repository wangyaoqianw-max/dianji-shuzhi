# E04 Simulink 与 G431 FOC 运算对照

**通过。** 13 组相同输入覆盖零矢量、正反电角度、六个 SVPWM 扇区、两组限幅和零母线。比较的是 G431 工程的纯 C 源码在 PC 上编译后的输出与 Simulink 模型输出，未烧录或操作板卡。

## 方法与口径

- 两端读取同一份 `inputs.csv`。G431 C 使用单精度。Simulink 先将输入量化为单精度，再转双精度计算，减少输入舍入差对算法误差的影响。
- Simulink 使用 Clarke 投影矩阵和 Park 旋转矩阵。SVPWM 用六扇区有效矢量作用时间求占空比，C 端用最大最小值共模注入；两端都在电压跨度超出母线时同比缩放。
- 相电流与 Clarke/Park 输出为 A。电角度输入为 rad，逆 Park 输出及母线电压为 V。占空比用 0–1 的比例，缩放系数无量纲。有效标志必须完全相等，其余输出最大绝对误差须小于 1e−5。

## 符号与误差

三相电流 (2, −1, −1) A 在电角 +90° 时得到 `Id≈0 A`、`Iq=−2 A`。同一电角下 `(Ud,Uq)=(3,4) V` 得到 `(Uα,Uβ)≈(−4,3) V`。母线 24 V、`(Uα,Uβ)=(8,0) V` 时两端的占空比均为 0.75、0.25、0.25。输入提高到 (20,0) V 后两端均缩放至约 0.8；零母线例两端均返回无效、三相占空比为 0.5。

| 输出组 | 最大绝对误差 |
| --- | ---: |
| Clarke α/β 电流 | 1.838e−8 A |
| Park d/q 电流 | 7.276e−8 A |
| 逆 Park α/β 电压 | 9.234e−7 V |
| 三相占空比 | 4.393e−8 |
| 电压缩放系数 | 1.200e−8 |
| SVPWM 有效标志 | 0 |

结果覆盖数学运算和算法限幅。输出占空比未接入定时器，本轮未验证实机 PWM 或相电流。

## 复现资料

[共享输入](../../../02_sumilink/E04_foc_comparison/inputs.csv) · [Simulink 模型](../../../02_sumilink/E04_foc_comparison/E04_FOC_Comparison.slx) · [逐项误差 CSV](../../../02_sumilink/E04_foc_comparison/comparison.csv) · [最大误差 CSV](../../../02_sumilink/E04_foc_comparison/max_error.csv)

主机侧将 [C 回放入口](../../../02_sumilink/E04_foc_comparison/run_firmware.c) 与 [固件算法源码](../../../03_firmware/G431_FOC/04_implementation/impl_middleware/impl_foc/foc_algorithm/foc_algorithm.c) 编译，使用 `inputs.csv` 和 `firmware.csv` 作为输入及输出路径参数。再从对照目录运行 [run_e04_simulink](../../../02_sumilink/E04_foc_comparison/run_e04_simulink.m)，生成模型并执行判定。
