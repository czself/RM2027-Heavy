# PID 通用组件

## 一、目录结构与调用逻辑

本组件只有三个文件。[Pid.h](Pid.h) 声明接口和状态，[Pid.c](Pid.c) 实现算法，本页说明如何接入。只依赖标准 C 和数学库。主机用 GCC 链接时加 `-lm`。

板1底盘的 [ChassisSpeed.c](../Extern/classic/ChassisSpeed.c) 是第一个调用者。在 [ChassisMotion.h](../Extern/classic/ChassisMotion.h) 找 `wheelSpeedPid` 可看到六项底盘标定，找 `SpeedCurrent` 可看到每拍调用。四轮共享只读标定，每个轮位各自持有一个 `PidState`。底盘决定死区、前馈、本拍电流上限和输出变化率。库只接收误差、时间及输出量，无需访问 CAN 或板级状态。

## 二、函数接口、作用与参数

### 按优化方法直接调用

引入 `Pid.h` 即可按需使用下表。单项函数不用创建 `PidOptions` 或运行完整 PID。每个需要保存历史的环使用独立状态。E 为误差单位，U 为输出单位，dt 为实际间隔（秒）。

| 方法 | 直接调用 | 返回值或副作用 |
| --- | --- | --- |
| 反馈低通 | `Pid_FilterFeedback(measured, previous, first, dt, tau)` | 滤波反馈 E，首拍传 true |
| 输出低通 | `Pid_FilterOutput(request, previous, dt, tau)` | 平滑输出 U |
| 微分先行 | `Pid_DerivativeOnMeasurement(&history, measured, dt, tau)` | 负测量变化率 E/s；每拍更新一次，之后乘 kd |
| 误差微分低通 | `Pid_UpdateDerivative(&history, error, dt, tau)` | 滤波误差变化率 E/s；与微分先行二选一 |
| 变速积分 | `Pid_VariableIntegralIncrement(error, ki, dt, low, high)` | 本拍新增积分 U；只需权重时用 `Pid_IntegralWeight` |
| 积分分离 | `Pid_SeparateIntegral(&integral, error, threshold, clear)` | 返回 true 时跳过本拍积分，clear 决定清零或冻结 |
| 反向积分衰减 | `Pid_DecayIntegral(integral, error, rate, dt)` | 衰减后的旧积分 U |
| 条件积分抗饱和 | `Pid_ConditionalIntegral(previous, next, base, error, limit)` | 接受或回退后的积分 U；next 应先做积分限幅 |
| 内部、外部回算 | `Pid_BackCalculate(integral, applied, requested, gain, dt, cap)` | 修正后的积分 U，每一级只回算本级输出差一次 |
| 积分或输出限幅 | `Pid_Clamp(value, cap)` | 对称限幅后的值 |
| 前馈叠加 | `Pid_AddFeedforward(feedbackOutput, ff)` | 同单位相加后的请求 U |
| 输出跟踪 | `Pid_TrackIntegral(applied, proportional, ff, cap)` | 切入闭环时的积分初值 U；需同时同步滤波历史可用 `Pid_TrackOutput` |

例如，仅对测量值做微分，无需配置完整控制环。

```c
static PidState history = {0};  // 此状态只供一个环使用
float d = kd * Pid_DerivativeOnMeasurement(&history, measured, dt, tau);
```

### 现有完整控制环


每个控制环首次使用时将状态初始化为 `{0}`。所有指针在调用期间须有效，数值输入须有限。下面的 E 指调用方的误差单位，U 指输出单位。底盘分别使用转子 rpm 和电流指令 raw。

| 接口 | 一拍内做什么 |
| --- | --- |
| `Pid_Step(state, cfg, error, dt, feedForward, limit)` | 传目标减反馈、实际间隔（秒）、前馈 U 和非负幅值上限 U。更新状态并返回夹在 ±limit 内的总输出 |
| `Pid_UpdateDerivative(state, error, dt, filterS)` | 只需微分滤波时调用。返回 E/s，时间常数为零时直接差分 |
| `Pid_UpdateIntegral(state, cfg, error, dt, base, limit)` | 只需积分优化时调用。base 为积分以外各项之和，含前馈。返回积分贡献 U |
| `Pid_Reset(state)` | 清空本实例历史。底盘进入死区时调用，重新起步首拍微分为零 |

完整速度环每拍只调用一次 `Pid_Step`。自行组合算法的模块可独立调用后两个更新接口，同一实例同一拍避免重复更新。例如底盘已有一轮的滤波反馈后调用如下。

```c
request = Pid_Step(&loop->pid, &wheelSpeedPid, ref - rpm, dt,
                   FeedForward(ref, rpm), limit);
```

## 三、各接口的实现

- **微分滤波**。首次只记误差，后续按实际间隔更新一阶低通差分。时间常数越大，微分响应越平缓。时间间隔为零时保留微分值、更新上次误差。
- **积分抗饱和**。误差和已有积分反向时先衰减旧积分，衰减系数最低为零。随后将候选积分限制在 ±integralLimit。加入候选积分后的总输出在范围内，或误差能将饱和输出拉回时，才接受这次积分。
- **合成与复位**。`Pid_Step` 先求比例、滤波微分与前馈之和，再更新积分并限制总输出。`Pid_Reset` 清除积分、上次误差、微分和首拍标记，其他实例保持原值。

从工程根目录运行 `bash HOST_BACK_TEST/Chassis_Speed/Python/run_host_tests.sh` 可检查组件接口和底盘原有的速度环断言。

### 可选接口与步兵工程的对应关系

参考步兵工程的 `PID/PID.c` 与 `Extern/Classic/Chassis_SpeedControl.c`。重装现有轮环继续使用 `Pid_Step`。多个优化需要库统一排序时，每环创建一份独立的 `PidControl`，每拍用目标和反馈调用 `Pid_StepWithOptions`。可选入口要求实际间隔大于零。默认选项 `{0}` 使用误差微分和条件积分。每个模块自己提供增益及限幅。

| 需要的功能 | 接口或配置 | 生效方式 |
| --- | --- | --- |
| 反馈、输出低通 | `feedbackFilterS`、`outputFilterS`；独立函数 `Pid_LowPass` | 两个时间常数均以秒计，零直通。首次反馈取测量值，输出从零或跟踪值开始 |
| 微分先行 | `derivativeOnMeasurement = true` | 对负反馈量作差分，沿用 `cfg.derivativeFilterS`。切换微分来源前复位或跟踪 |
| 变速积分 | `integralLow`、`integralHigh`；独立函数 `Pid_IntegralWeight` | 输入为误差幅值。低阈值及以下全量积分，高阈值及以上停止新增积分，中间线性过渡。高阈值为零关闭 |
| 积分分离 | `separation`、`clearOnSeparation` | 达到非零阈值就保持或清空积分；本库在分离期间暂停内外回算，确保冻结或清零有效 |
| 内部抗饱和 | `antiWindup` | 默认 `PID_CONDITIONAL`。选 `PID_BACK_CALCULATION` 时需提供正的 `backGain`（1/s），按滤波限幅输出与原始总请求之差修正积分。`PID_INTEGRAL_CLAMP_ONLY` 仅保留幅值限制 |
| 外部输出回算 | `Pid_ApplyOutputFeedback` | 计算后、最终给定提交成功时回传同单位的指令。最近一拍只接受一次，回算以 PID 已限幅输出为基准。需要正的 `backGain` 和非零积分增益 |
| 控制来源切换 | `Pid_TrackOutput` | 用给定减去比例项和前馈预置积分，同时同步反馈与输出历史。达到积分限幅时只能部分衔接 |

可选入口的典型调用顺序如下。状态和配置由调用方长期持有，输入及限幅沿用该模块的单位。

```c
// 初始化时，每个控制环各一份
static PidControl control = {0};
static const PidOptions options = {.derivativeOnMeasurement = true};

// 每个有效采样周期
float requested = Pid_StepWithOptions(&control, &cfg, &options, target, measured,
                                      dt, feedForward, outputLimit);
```

单独使用低通或积分权重时，遵守 [Pid.h](Pid.h) 的输入范围。整体复位用 `control = (PidControl){0}`。跟踪接口遇到无效输入会保留原状态；可选计算接口遇到无效输入会复位并返回零。下游还有输出分配且确实需要修正积分时，配置回算增益，并在下一次计算前调用 `Pid_ApplyOutputFeedback(&control, applied)`。其中 `applied` 为本周期已提交的最终给定。

**参考底盘实际启用的部分。** `Classic_TestInit` 将同一份默认配置交给四个独立轮环。默认 `Kd = 0`，启用条件积分，回算增益为零。四轮组帧提交成功后代码会回传整数电流给定，默认配置下这一步记录给定，不产生积分回算。此处“给定”是软件提交的命令，不能当作电调实测电流。指南中的逐项配置示例与这条默认调用链应分开看。

### 多种优化一起用时

- **每个轮子保留自己的历史。** 四轮可以共用只读参数，每轮各用一份 `PidState` 或 `PidControl`。一次采样选一个完整入口。若用 `Pid_StepWithOptions`，它已经更新积分和微分，同一拍再手动更新就会重复计算。
- **可以组合不同职责的方法。** 以“微分先行＋变速积分＋条件抗饱和”为例，先用同一拍的目标和反馈算误差，用负反馈差分求 D，再把 P、D 和前馈相加。根据误差大小求积分增量并限制候选积分，最后让条件抗饱和决定是否接受这个候选值。启用积分分离时先检查分离阈值，触发后跳过本拍积分更新。
- **一个 D 项只选一个来源。** 误差微分与微分先行共用差分历史，对同一实例连调两次会覆盖上一拍的值。切换来源时复位或跟踪一次。输出跟踪用于切入闭环的那一拍，每拍跟踪会反复预置积分。
- **先查上下游是否已经滤波。** 本车 `ChassisSpeed.c` 收到有效轮速帧时已经按 `RPM_ALPHA` 滤波。再开库内反馈低通会增加延迟。底盘输出端还有变化率限制，它与输出低通分别影响响应。
- **一段输出差只回算一次。** 内部回算处理 PID 原始请求到库输出之间的差。外部回算处理库输出到最终提交给定之间的差。需要外部回算时，在成功提交后、下一拍开始前调用一次 `Pid_ApplyOutputFeedback`。其中的给定是提交的命令值。

## 四、调参指南

底盘参数入口在 [ChassisMotion.h](../Extern/classic/ChassisMotion.h) 的 `wheelSpeedPid`。该底盘当前走 `Pid_Step`。新模块通过 `Pid_StepWithOptions` 启用的选项只作用于该实例。

1. **先留对照。** 保存现有参数和一段相同输入下的记录。逐轮对齐目标、原始及滤波反馈、PID 请求、最终提交给定和停车原因。若记录缺少某一项，先记为未知。
2. **按现象选一个参数。** 起步反应慢时先看目标本身是否还在爬升，再看 PID 请求和提交给定是否分开。若两者长时间有差，先定位限制发生在哪一级。若目标和给定均已稳定而反馈仍有持续偏差，再检查积分是否被限幅或冻结。
3. **每次只验证一种变化。** 针对目标阶跃时的 D 项尖峰，可比较误差微分与微分先行。针对反馈抖动，可比较调整单层滤波前后的波动和滞后。针对饱和后的过冲，可比较积分在退出限幅后回落的时间。保持其余参数、输入和采样间隔一致。
4. **决定保留还是回退。** 用相同条件比较响应延迟、超调和稳态误差。目标现象未改善、出现新的振荡或触发保护时，恢复已记录的原值。软件逻辑改动可运行 `bash HOST_BACK_TEST/Chassis_Speed/Python/run_host_tests.sh` 回归。底盘参数的单位与现有限幅见[底盘速度与起步参数调整指南](../Test/Chassis_Speed/底盘速度与起步参数调整指南.md)。
