/** @file Imu.c @brief BMI088 采集算法，外设操作由平台回调提供。 */
#include "Imu.h"
#include <stddef.h>
#include <string.h>

#define ACC_ID         0x1EU    /*!< 加速度计身份寄存器的期望值。 */
#define GYRO_ID        0x0FU    /*!< 陀螺仪身份寄存器的期望值。 */
#define TEMP_MSB       0x22U    /*!< 加速度计温度高字节地址，下一地址为低字节。 */
#define POWER_CONF     0x7CU    /*!< 加速度计电源配置，活动模式写 0。 */
#define POWER_CTRL     0x7DU    /*!< 加速度计电源控制，位 2 置位启用采样。 */
#define ACC_ENABLE     0x04U    /*!< 加速度计电源使能位。 */
#define POWER_WAIT_MS 6U    /*!< HAL 毫秒时钟多留一拍，保证电源切换至少等待 5 ms。 */
/** @brief 连续读一个或两个寄存器，加速度计在地址后多返回一个占位字节。
 * @param[in,out] sensor 已绑定总线的实例。
 * @param[in] accel true 读加速度计，false 读陀螺仪。
 * @param[in] reg 首个寄存器地址。
 * @param[out] data 至少 count 字节，仅在成功时改写。
 * @param[in] count 读取长度，1 或 2 字节。
 * @return true 表示有效载荷已复制。
 */
static bool ReadRegisters(Bmi088 *sensor, bool accel, uint8_t reg, uint8_t *data, uint8_t count)
{
  uint8_t tx[4] = {(uint8_t)(reg | 0x80U)};
  uint8_t rx[4];
  const uint8_t offset = accel ? 2U : 1U;
  if (!data || count == 0U || count > 2U) return false;
  if (!sensor->bus.transfer(sensor->bus.context, accel, tx, rx, offset + count)) return false;
  memcpy(data, rx + offset, count);
  return true;
}


/** @brief 初始化阶段写入加速度计采样电源寄存器。
 * @param[in,out] sensor 已绑定总线的实例。
 * @param[in] reg 电源寄存器地址。 @param[in] value 单字节配置值。
 * @return true 表示 SPI 传输完成，生效状态在采样时读回。
 */
static bool WritePower(Bmi088 *sensor, uint8_t reg, uint8_t value)
{
  uint8_t tx[2] = {reg, value}, rx[2];
  return sensor->bus.transfer(sensor->bus.context, true, tx, rx, sizeof tx);
}


/** @brief 绑定总线与时钟，记录首次探测的计时起点。
 * @param[out] sensor 非空采集实例。
 * @param[in] bus 初始化后持续有效的平台回调与上下文。
 */
void Bmi088_InitWithBus(Bmi088 *sensor, Bmi088Bus bus)
{
  *sensor = (Bmi088){.bus = bus, .phase = BMI088_PROBE, .lastMs = bus.millis(bus.context)};
}


/** @brief 对 sensor 执行当前到期步骤，返回事件。每次重新探测前先做一次 SPI 模式切换读。
 * @param[in,out] sensor 采集实例，按当前阶段更新状态、身份和温度。
 * @return 本次采集或故障事件。
 */
static Bmi088Event Advance(Bmi088 *sensor)
{
  if (sensor->phase == BMI088_POWER_WAIT)
  {
    if (!WritePower(sensor, POWER_CONF, 0U)) return BMI088_SPI_ERROR;
    sensor->phase = BMI088_SAMPLING;
    return BMI088_READY;
  }

  uint8_t discard, temp[2], power, conf;
  sensor->accId = 0U;
  sensor->gyroId = 0U;
  if (sensor->phase == BMI088_PROBE && !ReadRegisters(sensor, true, 0, &discard, 1))
    return BMI088_SPI_ERROR;
  if (!ReadRegisters(sensor, true, 0, &sensor->accId, 1) ||
      !ReadRegisters(sensor, false, 0, &sensor->gyroId, 1)) return BMI088_SPI_ERROR;
  if (sensor->accId != ACC_ID || sensor->gyroId != GYRO_ID) return BMI088_ID_ERROR;

  if (sensor->phase == BMI088_PROBE)
  {
    if (!WritePower(sensor, POWER_CTRL, ACC_ENABLE)) return BMI088_SPI_ERROR;
    sensor->phase = BMI088_POWER_WAIT;
    return BMI088_IDLE;
  }

  if (!ReadRegisters(sensor, true, POWER_CTRL, &power, 1) ||
      !ReadRegisters(sensor, true, POWER_CONF, &conf, 1)) return BMI088_SPI_ERROR;
  if (power != ACC_ENABLE || conf != 0U) return BMI088_POWER_ERROR;
  if (!ReadRegisters(sensor, true, TEMP_MSB, temp, 2)) return BMI088_SPI_ERROR;

  int raw = ((int)temp[0] << 3) | (temp[1] >> 5);
  if (raw >= 1024) raw -= 2048; /* 温度为 11 位补码，零点 23 ℃，每格 0.125 ℃。 */
  sensor->milliC = 23000 + raw * 125;
  if (sensor->milliC < -40000 || sensor->milliC > 85000) return BMI088_RANGE_ERROR;
  return BMI088_SAMPLE;
}


/** @brief 用操作结束时标安排下一步，电源写入间隔内直接返回，留给 CAN3 和遥控服务。
 * @param[in,out] sensor 已绑定总线与时钟的实例。
 * @return 时间未到返回 IDLE，其余返回本步采集事件。
 */
Bmi088Event Bmi088_Poll(Bmi088 *sensor)
{
  uint32_t waitMs = sensor->phase == BMI088_POWER_WAIT ? POWER_WAIT_MS : IMU_SAMPLE_PERIOD_MS;
  if (sensor->bus.millis(sensor->bus.context) - sensor->lastMs < waitMs) return BMI088_IDLE;

  Bmi088Event event = Advance(sensor);
  sensor->lastMs = sensor->bus.millis(sensor->bus.context);
  if (event != BMI088_IDLE && event != BMI088_READY && event != BMI088_SAMPLE)
    sensor->phase = BMI088_PROBE;
  return event;
}


/** @brief 把采集故障映射为串口字段，正常采集和等待阶段均无故障。
 * @param[in] event 采集事件。
 * @return 描述故障原因的静态字符串。
 */
const char *Bmi088_Reason(Bmi088Event event)
{
  switch (event)
  {
    case BMI088_SPI_ERROR: return "spi";
    case BMI088_ID_ERROR: return "chip_id";
    case BMI088_POWER_ERROR: return "power";
    case BMI088_RANGE_ERROR: return "range";
    default: return "none";
  }
}
