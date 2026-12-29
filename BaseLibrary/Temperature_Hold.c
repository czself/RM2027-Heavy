/** @file Temperature_Hold.c @brief 根据温度计算恒温输出并检查样本有效性及超温锁定。 */
#include "Temperature_Hold.h"
#include <math.h>
#include <stddef.h>

#define SENSOR_MIN_C        (-40.0f) /*!< 接受的最低 BMI088 工作温度，摄氏度。 */
#define TIME_HALF_RANGE     0x80000000UL /*!< 毫秒时钟半圈，区分更新和倒退。 */

/** @brief 把 value 限制在可用 PWM 计数内，返回浮点计数，供积分和总输出共用。
 * @param[in] value 建议 PWM 计数。
 * @return 限幅后的非负计数。
 */
static float LimitTicks(float value)
{
  if (value < 0.0f) return 0.0f;
  if (value > (float)TEMPERATURE_HOLD_MAX_TICKS) return (float)TEMPERATURE_HOLD_MAX_TICKS;
  return value;
}


/** @brief 在 nowMs 清掉实例 heater 的残余积分和输出，记录关断原因 state。
 * @param[in,out] heater 恒温状态。
 * @param[in] state 关断后的状态。
 * @param[in] nowMs 当前毫秒时标。
 */
static void StopHeating(Temperature_Hold *heater, Temperature_HoldState state, uint32_t nowMs)
{
  heater->state = state;
  heater->lastMs = nowMs;
  heater->integral = 0.0f;
  heater->compare = 0U;
}


/** @brief 将实例 heater 置于等待测温状态，以 nowMs 作为新样本起点。
 * @param[out] heater 常驻的非空恒温实例。
 * @param[in] nowMs 初始毫秒时标。
 */
void Temperature_Hold_Init(Temperature_Hold *heater, uint32_t nowMs)
{
  StopHeating(heater, TEMPERATURE_HOLD_WAIT_SAMPLE, nowMs);
}


/** @brief 处理 sample 并以 nowMs 检查超时，更新 heater，返回有保护的 PWM 计数。
 * @param[in,out] heater 已初始化的恒温实例。
 * @param[in] nowMs 当前毫秒时标。
 * @param[in] sample 本次测温，NULL 表示仅检查超时。
 * @return 建议 PWM 计数，关断时为零。
 */
uint16_t Temperature_Hold_Poll(Temperature_Hold *heater, uint32_t nowMs, const Temperature_HoldSample *sample)
{
  if (heater == NULL || heater->state == TEMPERATURE_HOLD_OVERTEMP) return 0U;

  /* 不依赖新样本触发超时。清零后只接受关断时刻之后取得的测温。 */
  if (heater->state == TEMPERATURE_HOLD_REGULATING && nowMs - heater->lastMs >= TEMPERATURE_HOLD_TIMEOUT_MS)
    StopHeating(heater, TEMPERATURE_HOLD_SENSOR_FAULT, nowMs);

  if (sample == NULL) return heater->compare;

  if (!sample->valid || !isfinite(sample->celsius) || sample->celsius < SENSOR_MIN_C)
  {
    StopHeating(heater, TEMPERATURE_HOLD_SENSOR_FAULT, nowMs);
    return 0U;
  }
  /* 有效的高温报告优先锁定，包括超过传感器工作范围的有限高值。 */
  if (sample->celsius >= TEMPERATURE_HOLD_TRIP_C)
  {
    StopHeating(heater, TEMPERATURE_HOLD_OVERTEMP, nowMs);
    return 0U;
  }
  if (nowMs - sample->timeMs >= TEMPERATURE_HOLD_TIMEOUT_MS)
  {
    StopHeating(heater, TEMPERATURE_HOLD_SENSOR_FAULT, nowMs);
    return 0U;
  }

  uint32_t elapsedMs = sample->timeMs - heater->lastMs;
  if (elapsedMs == 0U) return heater->compare; /* 重复测温不刷新时标、不重复积分。 */
  if (elapsedMs >= TIME_HALF_RANGE)
  {
    StopHeating(heater, TEMPERATURE_HOLD_SENSOR_FAULT, nowMs);
    return 0U;
  }

  float error = TEMPERATURE_HOLD_TARGET_C - sample->celsius;
  float proportional = TEMPERATURE_HOLD_KP_TICKS_PER_C * error;
  if (heater->state == TEMPERATURE_HOLD_REGULATING)
  {
    float previous = proportional + heater->integral;
    /* 饱和时停止沿饱和方向积分，避免升温期间积累过大的余热指令。 */
    if (!((previous >= TEMPERATURE_HOLD_MAX_TICKS && error > 0.0f) ||
          (previous <= 0.0f && error < 0.0f)))
      heater->integral = LimitTicks(heater->integral +
                                     TEMPERATURE_HOLD_KI_TICKS_PER_C_S * error * ((float)elapsedMs / 1000.0f));
  }
  heater->compare = (uint16_t)(LimitTicks(proportional + heater->integral) + 0.5f);
  heater->state = TEMPERATURE_HOLD_REGULATING;
  heater->lastMs = sample->timeMs;
  return heater->compare;
}
