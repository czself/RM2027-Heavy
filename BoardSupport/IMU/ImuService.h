/** @file ImuService.h @brief 板1正式任务的 BMI088 采集、恒温与诊断接口。 */
#ifndef IMU_SERVICE_H
#define IMU_SERVICE_H  /*!< 防止重复包含板1 IMU 服务。 */

#include "Bmi088.h"
#include "Temperature_Hold.h"
#include "tim.h"

typedef struct
{
  Bmi088 sensor;            /*!< SPI2 采集状态，仅在测温事件到达时更新温度。 */
  Temperature_Hold heater;         /*!< 恒温建议值和保护状态，传感器重试时保留超温锁定。 */
  TIM_HandleTypeDef *timer; /*!< 板1常驻 TIM3，关闭加热时不操作定时器。 */
  uint16_t pwm;             /*!< 已下发的比较值，0 至 500 计数，未启用时为 0。 */
  bool started;             /*!< 正式镜像首次成功开启 PWM 后置位。 */
  bool pwmFault;            /*!< 定时器配置或启动失败后锁定，运行期间不再尝试加热。 */
} ImuService;

/** @brief 板1外设初始化完成后调用一次，建立采集状态并清零温控建议值。
 * @param[out] imu 非空服务实例，整个板级任务期间有效，运行中不可重复初始化。
 * @param[in,out] spi 已初始化的常驻 SPI2 句柄。
 * @param[in,out] timer 已初始化且初始比较值为零的常驻 TIM3 句柄。
 */
void ImuService_Init(ImuService *imu, SPI_HandleTypeDef *spi, TIM_HandleTypeDef *timer);

/** @brief 板1任务每个服务周期调用，推进测温、检查保护并按事件排入 USART1 诊断行。
 * @param[in,out] imu 已初始化的非空实例。加热开关关闭时只更新计算结果，不启动 PWM。
 */
void ImuService_Poll(ImuService *imu);

#endif
