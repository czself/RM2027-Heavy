# 恒温控制

## 一、目录结构与调用逻辑

[Temperature_Hold.h](Temperature_Hold.h) 定义调参值、样本、控制实例和两个公开接口。[Temperature_Hold.c](Temperature_Hold.c) 只依赖标准 C。板级 [ImuService](../BoardSupport/IMU/ImuService.c) 把 BMI088 温度换算为摄氏度后传入控制器，并按板级使能开关决定是否向 TIM3 写入建议值。每个恒温对象使用独立的控制实例。

## 二、函数接口、作用与参数

| 接口 | 调用方式 |
| --- | --- |
| `Temperature_Hold_Init(&heater, nowMs)` | 上电时调用一次，清空积分与建议输出，并记录毫秒时标。传感器重新探测时保留同一个控制实例，避免重置超温锁定。 |
| `Temperature_Hold_Poll(&heater, nowMs, sample)` | 新温度传入采样时标、摄氏温度和有效标志；采样出错传 valid=false；两次采样之间传 NULL，仍检查超时。返回建议 PWM 比较计数。 |

## 三、各接口的实现

有效新样本参与比例积分控制。重复样本不重复积分，输出饱和时暂停同方向积分。采样无效或超时会清空输出和积分。有效温度达到超温阈值时锁定，后续降温保持关断。用 `bash HOST_BACK_TEST/Imu_Heater/Python/run_host_tests.sh` 运行纯温控回归。

## 调参指南

直接编辑 [Temperature_Hold.h](Temperature_Hold.h)，以下参数均以 `TEMPERATURE_HOLD_` 开头。

| 参数后缀 | 当前值 | 修改效果 |
| --- | --- | --- |
| TARGET_C | 40 ℃ | 改变恒温目标，应低于 TRIP_C。 |
| KP_TICKS_PER_C | 110 计数/℃ | 增大后，相同温差产生更大的即时修正。 |
| KI_TICKS_PER_C_S | 8 计数/(℃·s) | 增大后，持续偏差补偿更快。 |
| MAX_TICKS | 500 计数 | 限制建议输出，当前板级周期 10000 计数，对应 5%。 |
| TRIP_C | 45 ℃ | 有效样本达到该温度立即锁定。 |
| TIMEOUT_MS | 3000 ms | 样本年龄达到该值时关断；应大于正常测温间隔。 |

上述数值沿用原 IMU 温控配置。板级实际加热默认关闭。
