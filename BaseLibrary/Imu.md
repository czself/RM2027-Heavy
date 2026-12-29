# IMU 身份与测温基础库

## 一、目录结构与调用逻辑

[Imu.h](Imu.h) 提供调参入口、采集状态和接口声明。[Imu.c](Imu.c) 实现 BMI088 双器件身份检查、电源回读、温度解码。与 PID 一样，每个实例单独保存历史。当前模块没有姿态解算或角速度输出。

板1的 [Bmi088.c](../BoardSupport/IMU/Bmi088.c) 提供 SPI2 片选、全双工事务和 HAL 毫秒时钟。[ImuService.c](../BoardSupport/IMU/ImuService.c) 连接采集、温控、串口和板级 PWM 开关。只读专项仅调用传感器接口。

## 二、函数接口、作用与参数

| 调用 | 用途与结果 |
| --- | --- |
| `Bmi088_InitWithBus(sensor, bus)` | 在外设就绪且片选已释放后调用一次。按值保存总线回调，两项回调及上下文须在实例运行期间有效。 |
| `Bmi088_Poll(sensor)` | 在任务中反复调用。返回 SAMPLE 才取得新的有效温度，milliC 单位为 0.001 ℃。RANGE_ERROR 保留本次读数供保护判断。 |
| `Bmi088_Reason(event)` | 将 SPI、器件身份、电源回读及温度范围故障转为诊断字符串。 |

## 三、各接口的实现

采集使用两个片选。首次读取身份后使能加速度计，等待电源切换，再核对两个器件 ID 与电源回读。温度按 11 位补码换算，每格 0.125 ℃。每次 SPI 操作结束后重新取时标，出错回到探测阶段。

## 调参指南

采样与故障重试周期在 [Imu.h](Imu.h) 的 `IMU_SAMPLE_PERIOD_MS`，当前为 1500 ms。配合恒温控制时，实际采样间隔须小于温控超时时间。目标温度、比例积分增益和输出限幅见 [Temperature_Hold.h](Temperature_Hold.h)。

采集回归入口为 `bash HOST_BACK_TEST/Imu_Readonly/Python/run_host_tests.sh`。
