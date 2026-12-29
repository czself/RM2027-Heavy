/** @file ImuService.c @brief 连接板1测温、恒温保护与可选 TIM3_CH4 输出。 */
#include "Board_Config.h"
#if RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
#include "ImuService.h"
#include "Uart1_Buffer.h"
#include <stdio.h>


/** @brief 上电清空服务实例，绑定外设。重新探测 BMI088 时不重复初始化控制器。 */
void ImuService_Init(ImuService *imu, SPI_HandleTypeDef *spi, TIM_HandleTypeDef *timer)
{
  *imu = (ImuService){.timer = timer};
  Bmi088_Init(&imu->sensor, spi);
  Temperature_Hold_Init(&imu->heater, HAL_GetTick());
}


#if IMU_HEATER_ENABLE
/** @brief 只在允许加热的板1镜像中执行。首次正请求先以零启动，启动失败保持零输出。 */
static void ApplyHeating(ImuService *imu)
{
  TIM_HandleTypeDef *timer = imu->timer;
  if (imu->pwmFault) return;
  if (timer->Instance != TIM3 || __HAL_TIM_GET_AUTORELOAD(timer) != 9999U)
  {
    if (timer->Instance == TIM3) __HAL_TIM_SET_COMPARE(timer, TIM_CHANNEL_4, 0U);
    imu->pwm = 0U;
    imu->pwmFault = true;
    return;
  }

  uint16_t request = imu->heater.compare;
  if (!imu->started)
  {
    if (request == 0U) return;
    __HAL_TIM_SET_COMPARE(timer, TIM_CHANNEL_4, 0U);
    if (HAL_TIM_PWM_Start(timer, TIM_CHANNEL_4) != HAL_OK)
    {
      imu->pwmFault = true;
      return;
    }
    imu->started = true;
  }

  if (request != imu->pwm)
  {
    __HAL_TIM_SET_COMPARE(timer, TIM_CHANNEL_4, request);
    imu->pwm = request;
  }
}
#endif


/** @brief 将当前恒温状态转换为诊断文字，锁定后仍允许继续观察传感器温度。 */
static const char *HeaterState(Temperature_HoldState state)
{
  switch (state)
  {
    case TEMPERATURE_HOLD_WAIT_SAMPLE: return "wait_sample";
    case TEMPERATURE_HOLD_REGULATING: return "regulating";
    case TEMPERATURE_HOLD_OVERTEMP: return "overtemp";
    default: return "sensor_fault";
  }
}


/** @brief 报告本轮事件，采集异常时省略温度。用整数输出三位小数，兼容 CubeIDE 精简库。 */
static void ReportImu(const ImuService *imu, Bmi088Event event)
{
  char temperature[32] = "";
  if (event == BMI088_SAMPLE)
  {
    long value = imu->sensor.milliC;
    long magnitude = value < 0 ? -value : value;
    snprintf(temperature, sizeof temperature, ",temp_c=%s%ld.%03ld",
             value < 0 ? "-" : "", magnitude / 1000L, magnitude % 1000L);
  }

  const char *reason = event == BMI088_READY ? "wait_sample" : Bmi088_Reason(event);
  if (event == BMI088_SAMPLE && imu->heater.state == TEMPERATURE_HOLD_SENSOR_FAULT) reason = "timeout";
  Uart1Buffer_Printf("IMU,acc=0x%02X,gyro=0x%02X,valid=%u%s,reason=%s,state=%s,"
                    "request=%u,heater=%s,pwm=%u\r\n",
                    (unsigned)imu->sensor.accId, (unsigned)imu->sensor.gyroId,
                    (unsigned)(event == BMI088_SAMPLE), temperature, reason,
                    HeaterState(imu->heater.state), (unsigned)imu->heater.compare,
                    imu->pwmFault ? "fault" : (IMU_HEATER_ENABLE ? "enabled" : "off"),
                    (unsigned)imu->pwm);
}


/** @brief 每轮检查超时，只在新测温或故障时传入事件。失败和超温先处理输出再排队报告。 */
void ImuService_Poll(ImuService *imu)
{
  Bmi088Event event = Bmi088_Poll(&imu->sensor);
  Temperature_HoldSample sample = {0};
  bool hasEvent = event != BMI088_IDLE && event != BMI088_READY;
  if (hasEvent)
  {
    sample.timeMs = imu->sensor.lastMs;
    /* 超出工作范围的原始高温仍交给控制器锁定。身份、电源或 SPI 失败不使用历史读数。 */
    sample.valid = event == BMI088_SAMPLE || event == BMI088_RANGE_ERROR;
    if (sample.valid) sample.celsius = imu->sensor.milliC / 1000.0f;
  }

  (void)Temperature_Hold_Poll(&imu->heater, HAL_GetTick(), hasEvent ? &sample : NULL);
#if IMU_HEATER_ENABLE
  ApplyHeating(imu);
#endif
  if (event != BMI088_IDLE) ReportImu(imu, event);
}
#endif
