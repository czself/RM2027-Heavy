/** @file Temperature_Hold.h @brief 基于带时标温度样本的恒温控制。 */
#ifndef RM2027_TEMPERATURE_HOLD_H
#define RM2027_TEMPERATURE_HOLD_H /*!< 恒温控制接口头文件保护。 */

#include <stdbool.h>
#include <stdint.h>

/* 调参入口：目标温度改 TARGET_C；温差的即时响应改 KP，持续偏差补偿改 KI。
 * 温控输出为 PWM 比较计数。板级负责 PWM 使能，测温间隔须短于 TIMEOUT_MS。 */
#define TEMPERATURE_HOLD_KP_TICKS_PER_C      110.0f  /*!< 仿真比例增益，PWM 计数/摄氏度。 */
#define TEMPERATURE_HOLD_KI_TICKS_PER_C_S      8.0f  /*!< 仿真积分增益，PWM 计数/(摄氏度·秒)。 */
#define TEMPERATURE_HOLD_TARGET_C     40.0f    /*!< 目标温度，摄氏度，沿用达妙恒温例程。 */
#define TEMPERATURE_HOLD_MAX_TICKS    500U     /*!< 每周期 10000 计数，最多输出 500 计数，即 5%。 */
#define TEMPERATURE_HOLD_TRIP_C       45.0f    /*!< 主机验证的锁定阈值，摄氏度，含边界。 */
#define TEMPERATURE_HOLD_TIMEOUT_MS   3000U    /*!< 从最后采样到关断的毫秒数，达到边界即失效。 */

typedef struct
{
  uint32_t timeMs;  /*!< 测温端取得样本的毫秒时标，不得用轮询时间刷新旧样本。 */
  float celsius;    /*!< 采样温度，摄氏度。 */
  bool valid;       /*!< 采集方确认该温度读数有效时为 true。 */
} Temperature_HoldSample;

typedef enum
{
  TEMPERATURE_HOLD_WAIT_SAMPLE,    /*!< 初始化后尚无新样本。 */
  TEMPERATURE_HOLD_REGULATING,     /*!< 有新鲜测温，建议值可以是零。 */
  TEMPERATURE_HOLD_SENSOR_FAULT,   /*!< 测温失败、越界、过期或时标异常。 */
  TEMPERATURE_HOLD_OVERTEMP        /*!< 已锁定，加热保持关闭，冷却后不会自动恢复。 */
} Temperature_HoldState;

typedef struct
{
  Temperature_HoldState state; /*!< 当前保护或调节状态，供诊断读取。 */
  uint32_t lastMs;      /*!< 最近样本时标，故障后为拒绝旧样本的截止时标。 */
  float integral;       /*!< 积分修正量，单位为 PWM 计数。 */
  uint16_t compare;     /*!< 最近一次建议输出，0 至 500 计数。 */
} Temperature_Hold;

/** @brief 上电或主机测试启动时初始化一份独立的控制状态，输出清零。
 * @param[out] heater 非空控制实例，生命周期覆盖整个运行期。
 * @param[in] nowMs 当前毫秒时标，启动后仅接受比该时刻更新的样本。
 */
void Temperature_Hold_Init(Temperature_Hold *heater, uint32_t nowMs);

/** @brief 主循环在测温事件到达时和两次测温之间持续调用，检查保护并计算输出。
 * @param[in,out] heater 已初始化实例，空指针返回零。
 * @param[in] nowMs 与样本共用的单调毫秒时钟，允许 32 位回绕，调用间隔须小于半圈。
 * @param[in] sample 最近一次新测温事件，仅在调用期间读取。NULL 表示本轮无新事件。
 * @return 建议的 PWM 比较值，范围 0 至 500 计数。保护和等待状态返回零。
 */
uint16_t Temperature_Hold_Poll(Temperature_Hold *heater, uint32_t nowMs, const Temperature_HoldSample *sample);

#endif
