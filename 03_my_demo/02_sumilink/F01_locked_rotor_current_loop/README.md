# F01 零转速电流闭环

在 MATLAB 中进入本目录，运行 `run_f01()`。需要 Simulink 和 MATLAB 可用的 C MEX 编译器。脚本将生成 `F01_Locked_Rotor_Current_Loop.slx`，也可打开模型后运行并查看 `Current scope`。

模型通过 S-Function 调用 P04 回放所用的同一份 `foc_control.c` 和 `foc_algorithm.c`。固定电角度为零，速度环和位置环关闭。模型将 RL 电流转成三相反馈送入 C 核心，再将核心返回的三相 duty 还原为平均 dq 电压。电压下一拍生效，RL 对象以精确零阶保持离散式推进电流。电压延迟取一拍是本轮仿真假设。

| 参数 | 取值 |
| --- | --- |
| 母线与控制节拍 | 24 V，100 µs |
| 等效相电阻与电感 | 0.22 Ω、115.385 µH。按 A04 指定线间参数做对称等效换算，待实测校核 |
| PI 初值 | 参考 MPS 的公式，以 333.33 Hz 作为增益设计频率，约为 Kp = 0.24166、Ki = 460.76 |
| 基本通路验证 | Id 给定为零，Iq 在 2 ms 从零变到 0.1 A，总时长 20 ms |

`results/trace.csv` 记录给定、反馈、PWM duty、指令与实际施加电压。`parameters.csv` 记录参数及离散系数。`current_loop.png` 为电流与电压轨迹。脚本检查采样网格、duty 范围、延迟、RL 方程和电流收敛。模型采用平均电压与固定转子，仿真结论限于该工况。
