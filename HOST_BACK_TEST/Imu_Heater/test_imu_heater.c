/** @file test_imu_heater.c @brief 温控输入回放、保护边界与一阶热模型闭环验证。 */
#include "Temperature_Hold.h"
#include "../Host_Trace/HostTrace.h"
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

/** @brief 在毫秒时标 ms 给控制实例 h 输入一笔有效温度 c（°C），返回建议比较值。 */
static unsigned Feed(Temperature_Hold *h, uint32_t ms, float c)
{
  Temperature_HoldSample sample = {ms, c, true};
  return Temperature_Hold_Poll(h, ms, &sample);
}


/** @brief 从冷启动到重复、丢样、恢复和毫秒回绕，验证零输出与新鲜度边界。 */
static void TestFreshness(void)
{
  Temperature_Hold h;
  uint32_t t = UINT32_MAX - 100U;
  Temperature_Hold_Init(&h, t - 1U);
  HOST_ASSERT(Temperature_Hold_Poll(&h, t, NULL) == 0 && h.state == TEMPERATURE_HOLD_WAIT_SAMPLE);
  HOST_ASSERT(Feed(&h, t, 20) == TEMPERATURE_HOLD_MAX_TICKS && h.integral == 0);
  HOST_ASSERT(Feed(&h, t + 1500U, 20) == TEMPERATURE_HOLD_MAX_TICKS && h.integral == 0);
  t += 1500U;
  Temperature_HoldSample old = {t, 20, true};
  HOST_ASSERT(Temperature_Hold_Poll(&h, t + 2999U, &old) == TEMPERATURE_HOLD_MAX_TICKS && h.lastMs == t);
  HOST_ASSERT(Temperature_Hold_Poll(&h, t + 3000U, NULL) == 0 && h.state == TEMPERATURE_HOLD_SENSOR_FAULT);
  HOST_ASSERT(Temperature_Hold_Poll(&h, t + 3001U, &old) == 0);
  HOST_ASSERT(Feed(&h, t + 3500U, 39) == 110U);
  HOST_ASSERT(Feed(&h, t + 5000U, 39) == 122U);
  HOST_ASSERT(Feed(&h, t + 5000U, 39) == 122U && h.integral == 12);
  old = (Temperature_HoldSample){t + 4999U, 39, true};
  HOST_ASSERT(Temperature_Hold_Poll(&h, t + 5001U, &old) == 0 && h.integral == 0);
  old.timeMs = t + 5010U;
  HOST_ASSERT(Temperature_Hold_Poll(&h, t + 5002U, &old) == 0 && h.state == TEMPERATURE_HOLD_SENSOR_FAULT);
}


/** @brief 在原本有加热输出的条件下注入坏帧、非有限值、越界和锁定阈值。 */
static void TestFaults(void)
{
  Temperature_Hold h;
  uint32_t t = 100U;
  Temperature_Hold_Init(&h, 0U);
  Temperature_HoldSample bad[] = {{0, 39, false}, {0, NAN, true}, {0, INFINITY, true},
                          {0, -INFINITY, true}, {0, -40.125f, true}};
  for (size_t i = 0; i < sizeof bad / sizeof bad[0]; ++i)
  {
    HOST_ASSERT(Feed(&h, ++t, 39) > 0);
    bad[i].timeMs = ++t;
    HOST_ASSERT(Temperature_Hold_Poll(&h, t, &bad[i]) == 0 && h.state == TEMPERATURE_HOLD_SENSOR_FAULT);
    HOST_ASSERT(h.integral == 0 && h.compare == 0);
    HOST_ASSERT(Feed(&h, t, 39) == 0); /* 同一时标的读数不能解除故障。 */
  }
  HOST_ASSERT(Feed(&h, ++t, -40.0f) == 500);
  HOST_ASSERT(Feed(&h, ++t, 44.875f) == 0 && h.state == TEMPERATURE_HOLD_REGULATING);
  HOST_ASSERT(Feed(&h, ++t, 39) > 0);
  HOST_ASSERT(Feed(&h, ++t, 45.0f) == 0 && h.state == TEMPERATURE_HOLD_OVERTEMP);
  HOST_ASSERT(Feed(&h, ++t, 20) == 0 && h.state == TEMPERATURE_HOLD_OVERTEMP);
  HOST_ASSERT(Temperature_Hold_Poll(&h, t + 5000U, NULL) == 0 && h.state == TEMPERATURE_HOLD_OVERTEMP);
  Temperature_Hold_Init(&h, t);
  HOST_ASSERT(Feed(&h, ++t, 90.0f) == 0 && h.state == TEMPERATURE_HOLD_OVERTEMP);
}


/** @brief 每 1.5 秒反馈一次并检验限幅与温差。
 * @param[in] trace 可选输出流，记录测量时刻的模型温度、传感器量化读数及本拍控制输出。
 */
static void TestThermalModel(FILE *trace)
{
  Temperature_Hold h;
  Temperature_Hold_Init(&h, 0);
  float temperature = 25.0f, tailError = 0;
  unsigned maxTicks = 0;
  for (unsigned step = 1; step <= 400; ++step)
  {
    /* 模拟 BMI088 的 0.125 °C 分辨率，并把控制输出反馈给热模型。 */
    float measured = roundf(temperature * 8.0f) / 8.0f;
    unsigned output = Feed(&h, step * 1500U, measured);
    HOST_ASSERT(output <= 500 && h.state == TEMPERATURE_HOLD_REGULATING);
    if (output > maxTicks) maxTicks = output;
    if (trace) fprintf(trace, "heat,%.3f,%.4f,%.3f,%u,%d,采样并计算输出\n",
                       step * 1.5, (double)temperature, (double)measured, output, (int)h.state);
    temperature += (1.5f / 90.0f) * (25.0f + 24.0f * output / 500.0f - temperature);
    if (step > 360) tailError = fmaxf(tailError, fabsf(temperature - 40.0f));
  }
  HOST_ASSERT(maxTicks == 500 && tailError <= 0.25f);
  printf("thermal model: final %.3f C, last 60 s max error %.3f C, peak %u/10000\n",
         (double)temperature, (double)tailError, maxTicks);
}


/** @brief 回放一段故障注入并记录每次调用的真实输出和状态，trace 为已打开的 CSV 流。 */
static void TraceFaults(FILE *trace)
{
  const struct { uint32_t ms; float c; bool received; const char *event; } events[] = {
    {100, 25, true, "收到正常样本"}, {1600, 27, true, "最后一笔有效测温"},
    {3100, 0, false, "本轮无样本"}, {4599, 0, false, "样本年龄 2999 ms"},
    {4600, 0, false, "满 3000 ms，关断"}, {6100, 38, true, "新鲜测温恢复"},
    {7600, 45, true, "注入 45 °C，超温锁定"}, {9100, 25, true, "已冷却，仍锁定"}
  };
  Temperature_Hold h;
  Temperature_Hold_Init(&h, 0);
  for (size_t i = 0; i < sizeof events / sizeof events[0]; ++i)
  {
    Temperature_HoldSample sample = {events[i].ms, events[i].c, true};
    unsigned out = Temperature_Hold_Poll(&h, sample.timeMs, events[i].received ? &sample : NULL);
    fprintf(trace, "fault,%.3f,,", sample.timeMs / 1000.0);
    if (events[i].received) fprintf(trace, "%.3f", (double)sample.celsius);
    fprintf(trace, ",%u,%d,%s\n", out, (int)h.state, events[i].event);
  }
}


/** @brief 运行主机断言。可选参数 --trace 文件名会保存 CSV，打开或写入失败返回非零。 */
int main(int argc, char **argv)
{
  FILE *trace = NULL;
  if (argc != 1)
  {
    if (argc != 3 || strcmp(argv[1], "--trace") != 0) return 2;
    trace = fopen(argv[2], "w");
    if (!trace) { perror(argv[2]); return 1; }
    fputs("scene,s,model_c,sample_c,ticks,state,event\n", trace);
  }
  HOST_STEP("重复样本、超时与时钟回绕");
  TestFreshness();
  HOST_STEP("坏帧关断与超温锁定");
  TestFaults();
  HOST_STEP("热模型闭环、逐拍限幅与稳态误差");
  TestThermalModel(trace);
  if (trace)
  {
    TraceFaults(trace);
    int bad = ferror(trace);
    if (fclose(trace) != 0 || bad) return 1;
  }
  puts("IMU heater host tests passed");
  return 0;
}
