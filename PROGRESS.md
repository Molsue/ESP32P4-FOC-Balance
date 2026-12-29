# ESP32-P4 双轮自平衡车｜项目进展与下一步任务

更新于 2026-12-29（北京时间） · [本次核查的代码版本](https://github.com/Molsue/ESP32P4-FOC-Balance/tree/1957abd1b7be3571f00e9ce07229d70c71d3b5c3) · [运行流程与源码对照](firmware/balance-offline/README.md)

**当前阶段为整车动态验证前的标定复核。** 已完成双轮禁能静态自检，原车离线固件已从 Flash 启动到待机。仓库还没有松手后持续直立的实测记录。下一次实车实验优先复核 M2 电角偏置，再采集一组可复现的 3 秒试立数据。

## 已经验证了什么

| 项目 | 当前结论 | 依据 |
|---|---|---|
| 双轮和 IMU 静态自检 | 通过。200 次禁能采样，最大间隔 5.007 ms，M1、M2 峰值相电流分别为 6.4、9.2 mA，结束时两路 EN 均为低。 | [自检条件与结果](bench-results/balance/20261225-015316-COM3/README.md) · [串口记录](bench-results/balance/20261225-015316-COM3/check-20261225-015316.log) |
| 车身安装方向 | 已从姿态记录复算俯仰轴和直立方向，俯仰轴接近 IMU 的 −Y。每次接管还会根据扶车姿态修正局部零点。 | [姿态记录](bench-results/balance/flash-20261225-COM3/axis-20261225-020842.log) · [零点修正](firmware/balance-offline/main/main.c#L95-L139) |
| 双轮电角标定 | 12 月 25 日扫场完成，M1 正反扫差 30.43°，M2 为 **42.10°**。M2 超过脚本的 38° 上限，整组结果未通过。 | [扫场记录](bench-results/balance/flash-20261225-COM3/align-20261225-021058.log) · [判定代码](tools/balance.py#L122-L141) |
| 离线启动 | 原车日志止于 `OFFLINE READY EN=0,0`。代码已实现长按确认、直立检测、接管和保护停机。尚无接管后的离线实测曲线。 | [上电日志](bench-results/balance/offline-20261225-COM3/boot.log#L28-L29) · [离线主循环](firmware/balance-offline/main/main.c#L142-L198) |
| 主机测试 | 本次复跑双轮控制、标定算法和设备测试均通过。标定单元测试使用模拟数据，实车扫场需单独判定。 | [控制器测试](tests/balance/test_control.py) · [标定测试](tests/balance/test_calibration.py) · [设备测试](tests/p4_devices/test_devices.py) |

公开仓库保留源码和脱敏实验记录。[离线参数模板](firmware/balance-offline/main/calibration.h) 默认禁能，实车配置保存在本地的 `calibration.local.h`。原车启动记录来自此前已配置的固件。

## 当前控制算法

[双轮控制器](firmware/balance/main/control.c#L38-L71) 以 5 ms 为目标周期（200 Hz），通过互补滤波估计俯仰角。直立环采用 **PD 加轮速反馈**，没有倾角误差积分项。两轮直接接收 q 轴电压调制比，相电流用于监测和保护。

| 控制量 | 当前设置 | 试立时要看什么 |
|---|---|---|
| 共同输出 | `3.6 × pitch + 0.115 × rate + 0.005 × speed + 0.002 × (speed + rate)` | 倾角与角速度用 rad 和 rad/s。观察车身开始倾斜时，车轮是否及时向支撑方向运动。 |
| 左右轮修正 | `trim = 0.002 × (速度1 − 速度2)`，限幅 ±0.008 | 对照两轮速度、位移差及输出，判断是否持续跑偏。 |
| 输出与停机 | 每轮调制比限幅 ±0.075，连续饱和达到 95 ms 返回 `saturation` | 区分持续饱和、姿态超限、过流和采样超时，保留首次触发原因。 |

假设俯仰角速度和两轮速度都为零，倾角约 **1.19°** 就会使倾角项达到输出上限。这个数值来自 `0.075 ÷ 3.6` 弧度。实际触发时刻还受速度反馈和差速修正影响，需要结合逐帧数据判断。

## 下一步任务与验收条件

以下为建议的实验顺序。标定复核和记录功能开发可以并行，实车试立安排在标定通过之后。

| 优先级 | 待办任务 | 完成标志 |
|---|---|---|
| P0 | 固定车身、双轮架空，按[台架说明](firmware/balance/README.md#L23-L35)复测 `align`。检查轮向、编码器安装和正反扫一致性。 | 保留重复扫场日志，双轮均通过脚本的行程、集中度和正反扫差检查。记录最终偏置及来源，未通过的数据不覆盖旧标定。 |
| P1 | 完善[离线采样与停机记录](firmware/balance-offline/main/main.c#L67-L91)。用定长缓冲区保留停机前的样本与触发当拍，禁能后导出。 | 记录时间戳、`dt`、角码差、原始与滤波轮速、倾角、角速度、`common`、`trim`、两轮 `q`、相电流、饱和时长及停机原因。能区分采样失败与控制保护。 |
| P2 | 在独立防摔支撑下，先用已有逐帧记录的 [`stand` 模式](firmware/balance/main/main.c#L193-L245)做 3 秒试立。保持现有保护和增益，记录松手时刻。 | 保存完整日志、标定版本和实测汇总。记录松手后独立直立时长、最大倾角、最大轮位移差、峰值电流及 `OFF` 原因。计时结束只能证明程序运行到时限，仍要核对是否有外力支撑。 |
| P3 | 根据停机前曲线定位问题。先排查零点、反馈方向、采样异常和饱和，再按相同条件每次只改变一个参数。 | 对比基线与改动后的正反向试验。短时试立可重复后，再验证持续平衡和离线接管，分别保存记录。 |
| P4 | 若数据表明电机低速响应受限，再推进[单电机建模与前馈实验](下一任务.md#L29)。 | 先对照 2 Hz 电流和 1 Hz 速度响应，比较幅值、相位、峰值电流和限幅次数，再决定整车是否需要电流内环。 |

## 并行任务：修复单电机台架测试

[首次 GitHub Actions 运行](https://github.com/Molsue/ESP32P4-FOC-Balance/actions/runs/52338990445) 中，单电机 `foc` 和 `sine-bench` [构建通过](https://github.com/Molsue/ESP32P4-FOC-Balance/actions/runs/52338990445/job/161877127954)，[状态机测试失败](https://github.com/Molsue/ESP32P4-FOC-Balance/actions/runs/52338990445/job/161877127259)。Windows 本地也复现了失败。该工作流没有编译双轮离线工程。

- [ ] **校正过流测试输入。** [测试用例](tests/sine_bench/state_machine.c#L153-L155)将 U、V 采样各偏移 100 mV。按[电流换算参数](firmware/foc/main/foc_parameters.h#L92-L94)计算，W 相约为 267 mA，低于[台架过流阈值 800 mA](firmware/sine-bench/main/bench.c#L19)。实际先报 `current_stuck`。临时副本仅将模拟偏移改为 375 mV 后，测试越过此项。正式修复应保留固件保护阈值，补测阈值两侧。
- [ ] **明确电流采样无响应时的标定行为。** 临时复测随后停在 [`FLAT_SHUNTS` 用例](tests/sine_bench/state_machine.c#L234-L237)。测试要求以 `current_polarity` 停机，[固件](firmware/sine-bench/main/bench.c#L214-L232)仅打印 `CALDIAG` 后继续。需分别明确采样无响应和极性异常的处理规则，再同步实现与断言。
- [ ] **复验。** 在 Windows 与 GitHub Actions 上重跑 `python tests/sine_bench/test_state_machine.py`，确认故障原因、禁能状态和 2000 行数据导出检查全部通过，附上结果链接。

## 下次实车记录模板

| 日期与代码版本 | 模式与标定日志 | 起始零点修正 | 松手后直立时长 | 最大绝对倾角 | 最大轮位移差 | 双轮峰值相电流 | 最长连续饱和 | 停机原因与日志 |
|---|---|---|---|---|---|---|---|---|
| 待测 | `stand` | ° | s | ° | rad | mA | ms | `OFF … EN=0,0` |
