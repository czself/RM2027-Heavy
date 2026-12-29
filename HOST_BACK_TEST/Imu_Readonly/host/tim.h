#pragma once
#include "stm32h7xx_hal.h"
typedef struct
{
  unsigned Instance; /*!< 模拟定时器编号。 */
  unsigned period;   /*!< 当前自动重装值。 */
  unsigned compare;  /*!< 通道 4 最近下发值。 */
} TIM_HandleTypeDef;
extern TIM_HandleTypeDef htim3;
#define TIM3 3U  /*!< 模拟板载加热定时器。 */
#define TIM_CHANNEL_4 4U  /*!< 模拟加热通道。 */
#define __HAL_TIM_GET_AUTORELOAD(timer) ((timer)->period)  /*!< 读取模拟自动重装值。 */
#define __HAL_TIM_SET_COMPARE(timer, channel, value) HostSetCompare(timer, channel, value)  /*!< 记录下发值。 */
/** @brief 测试桩核对 timer 和 channel，记录 value 指定的 PWM 计数。 */
void HostSetCompare(TIM_HandleTypeDef *timer, unsigned channel, unsigned value);
/** @brief 模拟对 timer 的 channel 通道启动 PWM，返回注入的 HAL 状态。 */
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, unsigned channel);
