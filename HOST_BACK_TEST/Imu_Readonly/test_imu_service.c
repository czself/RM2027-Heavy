/** @file test_imu_service.c @brief 从模拟 SPI 读数到正式温控、串口和 PWM 开关的联合回归。 */
#include "IMU/ImuService.h"
#include "FakeImu.h"
#include "../Host_Trace/HostTrace.h"

TIM_HandleTypeDef htim3;
static ImuService imu;                /*!< 复用正式服务，只有模拟重新上电时才复位。 */
static unsigned starts, writes;       /*!< 统计硬件启动、写入调用，默认两者都应为零。 */
static HAL_StatusTypeDef startResult; /*!< 可注入 PWM 启动失败。 */


/** @brief 模拟比较寄存器，核对每次写入的通道及上限。 */
void HostSetCompare(TIM_HandleTypeDef *timer, unsigned channel, unsigned value)
{
  HOST_ASSERT(timer == &htim3 && channel == TIM_CHANNEL_4 && value <= 500U);
  timer->compare = value;
  writes++;
}


/** @brief 模拟 PWM 启动，检查已先写入零，返回本次指定的结果。 */
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, unsigned channel)
{
  HOST_ASSERT(timer == &htim3 && channel == TIM_CHANNEL_4 && timer->compare == 0U);
  starts++;
  return startResult;
}


/** @brief 推进 ms 毫秒并验证片选释放、软件记录与模拟定时器一致。 */
static void PollAfter(uint32_t ms)
{
  tick += ms;
  line[0] = 0;
  ImuService_Poll(&imu);
  HOST_ASSERT(!selected && htim3.compare == imu.pwm);
#ifndef TEST_PWM_ENABLED
  HOST_ASSERT(!starts && !writes && imu.pwm == 0U);
  if (line[0]) HOST_ASSERT(strstr(line, "heater=off,pwm=0"));
#endif
}


/** @brief 模拟板1启动，使首次探测跨越时标回绕，验证首份温度之前没有加热。 */
static void StartBoard(void)
{
  tick = UINT32_MAX - 700U;
  htim3 = (TIM_HandleTypeDef){.Instance = TIM3, .period = 9999U};
  starts = writes = fail = 0U;
  startResult = HAL_OK;
  accRegs[0] = 0x1EU;
  gyroRegs[0] = 0x0FU;
  accRegs[0x22] = 1U; /* 24 ℃。 */
  accRegs[0x23] = 0x20U; /* 低三位原始码为 1，合计 24.125 ℃。 */
  ImuService_Init(&imu, &hspi2, &htim3);
  PollAfter(1500U);
  HOST_ASSERT(!line[0] && imu.sensor.phase == BMI088_POWER_WAIT);
  PollAfter(6U);
  HOST_ASSERT(strstr(line, "wait_sample") && imu.heater.state == TEMPERATURE_HOLD_WAIT_SAMPLE);
  PollAfter(1499U);
  HOST_ASSERT(!line[0] && !starts && !writes && !imu.heater.compare);
}


/** @brief 验证同一组真实驱动和控制器在两种编译开关下的行为，成功返回 0。 */
int main(void)
{
#ifdef TEST_PWM_ENABLED
  HOST_STEP("模拟打开加热开关，收到有效温度后才以零启动");
#else
  HOST_STEP("工程默认关闭加热，低温仍计算建议值，禁止启动或写入 PWM");
#endif
  StartBoard();
  PollAfter(1U);
  HOST_ASSERT(strstr(line, "acc=0x1E,gyro=0x0F,valid=1,temp_c=24.125"));
  HOST_ASSERT(strstr(line, "state=regulating,request=500") && imu.heater.compare == 500U);
#ifdef TEST_PWM_ENABLED
  HOST_ASSERT(starts == 1U && writes == 2U && strstr(line, "heater=enabled,pwm=500"));
#endif

  HOST_STEP("未到期的轮询不刷新样本，验证负零点附近的定点输出");
  uint32_t stamp = imu.heater.lastMs;
  PollAfter(1499U);
  HOST_ASSERT(!line[0] && imu.heater.lastMs == stamp);
  accRegs[0x22] = 232U;
  accRegs[0x23] = 0xE0U;
  PollAfter(1U);
  HOST_ASSERT(strstr(line, "temp_c=-0.125"));

  HOST_STEP("采集失败立即清零，重新探测后恢复，超时边界不立即重启");
  fail = 1U;
  PollAfter(1500U);
  HOST_ASSERT(strstr(line, "reason=spi") && !strstr(line, "temp_c") && !imu.pwm);
  HOST_ASSERT(imu.heater.state == TEMPERATURE_HOLD_SENSOR_FAULT && !imu.heater.compare);
  fail = 0U;
  PollAfter(1500U);
  PollAfter(6U);
  HOST_ASSERT(!imu.pwm && !imu.heater.compare);
  PollAfter(1500U);
  HOST_ASSERT(imu.heater.compare == 500U);
  PollAfter(3000U);
  HOST_ASSERT(strstr(line, "reason=timeout") && !imu.heater.compare && !imu.pwm);
  PollAfter(1500U);
  HOST_ASSERT(imu.heater.compare == 500U);

  HOST_STEP("达到 45 ℃ 锁定，身份故障和冷却重探不会解除保护");
  accRegs[0x22] = 22U;
  accRegs[0x23] = 0U;
  PollAfter(1500U);
  HOST_ASSERT(strstr(line, "temp_c=45.000") && strstr(line, "state=overtemp") && !imu.pwm);
  gyroRegs[0] = 0U;
  PollAfter(1500U);
  HOST_ASSERT(strstr(line, "reason=chip_id") && !imu.pwm);
  gyroRegs[0] = 0x0FU;
  accRegs[0x22] = 0U;
  PollAfter(1500U);
  PollAfter(6U);
  PollAfter(1500U);
  HOST_ASSERT(strstr(line, "temp_c=23.000") && imu.heater.state == TEMPERATURE_HOLD_OVERTEMP);
  HOST_ASSERT(!imu.heater.compare && !imu.pwm);

  HOST_STEP("超过工作范围的高温原始码也锁定，不将越界值标为有效");
  StartBoard();
  accRegs[0x22] = 70U;
  PollAfter(1U);
  HOST_ASSERT(strstr(line, "valid=0,reason=range,state=overtemp") && !starts && !imu.pwm);
#ifdef TEST_PWM_ENABLED
  HOST_STEP("模拟启动失败，禁止下发非零值和自行重启");
  StartBoard();
  startResult = HAL_ERROR;
  PollAfter(1U);
  startResult = HAL_OK;
  PollAfter(1500U);
  HOST_ASSERT(starts == 1U && !imu.pwm && strstr(line, "heater=fault,pwm=0"));
  HOST_STEP("运行中发现周期错误，关断并锁定");
  StartBoard();
  PollAfter(1U);
  htim3.period = 499U;
  PollAfter(1U);
  HOST_ASSERT(imu.pwmFault && !imu.pwm);
#endif
  puts("BMI088 service host tests passed");
  return 0;
}
