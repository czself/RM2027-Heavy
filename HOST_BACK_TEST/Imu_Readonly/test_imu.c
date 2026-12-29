/** @file test_imu.c @brief 模拟 SPI 片选、寄存器与故障，调用实际板级专项入口。 */
#include "HeavyBoard.h"
#include "Uart1_Buffer.h"
#include "spi.h"
#include "FakeImu.h"
#include "../Host_Trace/HostTrace.h"
#include <stdio.h>
#include <string.h>

/** @brief 验证电源写入间隔中任务立即返回，第 6 ms 才写活动模式。 */
static void ExpectPowerWait(void)
{
  HOST_STEP("电源写入间隔内保持片选释放并让出任务");
  line[0] = 0;
  accRegs[0x7C] = 0xFFU;
  tick += 1500U;
  HeavyBoard_Poll();
  HOST_ASSERT(!selected && !line[0] && accRegs[0x7D] == 4U);
  tick += 5U;
  HeavyBoard_Poll();
  HOST_ASSERT(!selected && !line[0] && accRegs[0x7C] == 0xFFU);
  tick++;
  HeavyBoard_Poll();
  HOST_ASSERT(!selected && accRegs[0x7C] == 0U && strstr(line, "state=wait_sample"));
}

/** @brief 推进一个报告周期，检查输出包含 expected 且两路片选均已释放。 */
static void ExpectReport(const char *expected)
{
  HOST_STEP(expected);
  line[0] = '\0';
  tick += 1500U;
  HeavyBoard_Poll();
  HOST_ASSERT(strstr(line, expected) && strstr(line, "heater=off") && !selected);
}
/** @brief 验证正常采样、负温、两种器件身份、总线异常及重试，成功返回 0。 */
int main(void)
{
  HOST_STEP("初始化与回绕");
  tick = UINT32_MAX - 700U;
  HOST_ASSERT(HeavyBoard_Init(NULL, NULL, NULL) == HAL_OK);
  HOST_ASSERT(HeavyBoard_Init(NULL, NULL, NULL) == HAL_ERROR);
  accRegs[0] = 0x1E;
  ExpectReport("reason=chip_id");
  gyroRegs[0] = 0x0F;
  ExpectPowerWait();
  accRegs[0x22] = 17U; /* 原始值 136，对应 40 °C。 */
  ExpectReport("temp_c=40.000");
  accRegs[0x22] = 228U; accRegs[0x23] = 0xE0U;
  ExpectReport("temp_c=-4.125");
  fail = 1;
  ExpectReport("reason=spi");
  fail = 0;
  ExpectPowerWait();
  accRegs[0x7D] = 0U;
  ExpectReport("reason=power");
  ExpectPowerWait();
  accRegs[0x22] = 127U;
  ExpectReport("reason=range");
  puts("BMI088 readonly host tests passed");
  return 0;
}
