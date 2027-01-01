# 第七组 · 作业 9 车身模型辨识

本目录包含 MATLAB R2025b 离线分析脚本、Simulink 模型、[作业模板](source/template.docx)和[实验前稿](output/)。复跑需要 Control System Toolbox 和 Simulink。报告和自检结果生成于实车采集前，后续测量见 [HW9.4 四频点实测记录](../bench-results/balance/hw94-four-frequencies/读取说明.md)。

[实验固件](../firmware/balance-hw9/README.md) · [ASSIST6 控制框图](ASSIST6/figures/3-1_ASSIST6.png) · [正弦入口图](ASSIST6/figures/1_sine_port.png) · [四频点数据包](HW9.4-four-frequencies-CN.zip)

公开版保留了绘图结果。重新运行 draw_assist6.py 需要原车的构建和烧录存档。

## 先看结果

- output 下的 Word 文件是按原作业三部分整理的实验前稿。PDF 供阅览。图 1 另存为 figure1.pdf 和 figure1.png。
- checks/source_check.txt 是原模型运行记录。原模型的 8.2 V、旧 PID、零参考和课件车身系数仅用于复核。3 s 共计 30 001 个时刻，状态为零，不能据此判断稳定。
- checks/wheel_z.csv 的两行是名义轮速闭环 W 的分子和分母系数，按 z 的降幂排列。W 对应未滤波轮速，Wfilter 对应 25 ms 滤波后的速度。带宽 172.92 rad/s 属于 Wfilter。W 在奈奎斯特频率以内未出现相同的 −3 dB 交点，MATLAB 返回 Inf。
- 课堂车身代入当前线性化控制及电机名义模型所得离散谱半径约 9.84，大于 1。这里包含理想化驱动、无负载电机近似、零阶保持和理想姿态测量等假设。不能将其作为装车后的控制效果或拟合结果。
- checks/verified.txt 只有软件自检结果。参数及输入为人为构造，算例只检查公式、列映射、时间对齐和绘图流程。自检输入会自动移除。它不构成试验记录。

## 复跑

将 MATLAB 当前目录设为本文件所在目录。每行命令可以单独执行。

```matlab
prepare_hw9       % 运行原 Simulink 副本，计算名义轮速环，调用原 p4_model
selftest_hw9      % 用临时合成数据检查计算，不向 data 写入任何数据
result = analyse_hw9;    % 仅在实测数据准备好后运行
```

原 p4_model 的固定反馈分支是旧算法。prepare_hw9 仅调用其结构核对部分。新模型由 hw9_plant 按 V4 ASSIST6 连接。P 的输入为 [实际双脉冲，外部速度给定]，输出为 [轮轴车速，作业倾角，控制器车速反馈，叠加后的共同轮速目标]。P(:,1) 用于双脉冲计算。仿真固定 T = 5 ms，真实时刻用于频率拟合和脉冲对齐。

## 采集与数据接口

现有固件尚未生成以下实验文件。离线版末尾 200 帧 C 记录只够约 1 s，且缺真实注入和原始轮速，不能直接改列名使用。输入必须来自同一次控制循环、同一时间戳。激励参数以获准的硬件实验方案为准。本包不连接串口、不产生电机指令。

复制 data/runs_template.csv 为 data/runs.csv。每次实验独立保存一个 UTF-8 CSV，首行与 data/channels_template.csv 一致。先有正弦记录时删除清单里最后 4 行 pulse，待验证时再加回。频率与起止时间按实测填写，不能留下空值。频点至少 4 个，每个至少 3 次。验证用另外 4 次记录，幅值需经批准，均在相同参数下完成。

| 字段 | 含义 |
|---|---|
| kind, file | sine 或 pulse，以及 data 下的单次文件名 |
| freq_Hz, start_s, end_s | 正弦频率及分析窗口起止秒数，脉冲频率列填 0 |
| t_s | 单次运行的单调时间戳，单位秒。微秒须先除以 10⁶ |
| vref_mps | 本拍实际进入速度环的外部给定，验证期间为 0 |
| domega_radps | 本拍共同叠加的轮速量，辨识期间为 0。保留真实波形 |
| wref_l_radps, wref_r_radps | 左右轮最终目标，单位机械 rad/s |
| w_l_radps, w_r_radps | 统一前进方向的两轮未滤波机械角速度。使用 −M1、+M2，勿重复反号 |
| pitch_rad, rate_radps | 固件 pitch 及投影到俯仰轴的 rate。脚本统一换算 θ = −pitch |
| valid | 1 表示采样可信、没有削顶、非线性增强、降额或保护事件。其他填 0，不能删除失效帧来拼接数据 |

正弦截取连续稳态区间，至少包含两个完整周期。四次验证都要保留双脉冲前的零输入基线和第二次脉冲后的响应。控制器、方向、机械零点、采样周期和载荷保持一致。检查带载轮径、方向和滚动补偿后再定稿。尤其要区分车身辨识用的 0.032 m 和固件车速反馈用的 0.03275 m。

## 回填报告

1. output/sine.png 为各频点回摆角曲线。frequency.csv 按单次给出频响复数、幅相和残差。fit.csv 中的 k、d1、d0 对应 B(s)=ks/(s²+d1s+d0)，tau_s 是装车同向轮速闭环的一阶拟合时间常数。与 p4_identify 原函数约定一致，传入的角度列已换成作业 θ。不得再次翻转。
2. 检查各次一致性、频率覆盖与轮速拟合残差。时间常数由正弦数据拟合，未借用验证数据。若模型不稳定或时间常数触及拟合边界，脚本保留辨识结果并停止预测。检查符号、单位、时间对齐和模型结构，不用课堂系数代填。
3. output/pulse.png 为图 2。average.csv 和 trial_1.csv 至 trial_4.csv 的列依次为时间、实际注入、实测车速、实测倾角、计算车速、计算倾角。各次文件无表头，单位 s、rad/s、m/s、rad、m/s、rad。保留原始文件。validation.mat 包含单次、平均、模型及 RMSE。result.rmse 按车速 m/s、倾角 rad 排列，绘图角度换算成度。
4. 将实测图表及结论补入 Word，核对各节待补内容后移除实验前稿标识。每批试验使用独立输出目录，避免误用前次文件，例如 analyse_hw9('data','batch01')。

三个原始 MATLAB 文件来自课程目录中的 CascadePIDControl_2208.slx、P4_Lab01/analysis/p4_identify.m 与 p4_model.m。控制参数来源为 2026-12-29 V4 ASSIST6 构建版的 control.c、cascade_config.h 与 wheel_math.c。
