/** @file test_chassis_readonly.c @brief 使用确定性时钟及反馈队列，验证台架固件实际串口输出。 */
#include "HeavyBoard.h"
#include "Mc02CanBus.h"
#include "Uart1_Buffer.h"
#include "../Host_Trace/HostTrace.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static uint64_t nowUs;
static Mc02CanFrame queue[8];
static unsigned head, tail;
static char output[4096];

/** @brief 主机桩只绑定非空句柄，无物理设备。 */
HAL_StatusTypeDef Mc02Can_Init(FDCAN_HandleTypeDef *a, FDCAN_HandleTypeDef *b, FDCAN_HandleTypeDef *c)
{
  return a && b && c ? HAL_OK : HAL_ERROR;
}
/** @brief 测试程序显式推进微秒时钟。 */
uint64_t Mc02Can_TimeUs64(void) { return nowUs; }
/** @brief 主机桩的 CAN 周期处理不接触硬件。 */
void Mc02Can_Poll(void) {}
/** @brief 仅允许消费板1 CAN1，按插入顺序弹出模拟帧。 */
bool Mc02Can_TakeRxBus(uint8_t bus, Mc02CanFrame *frame)
{
  HOST_ASSERT(bus == 1 && frame);
  if (tail == head) return false;
  *frame = queue[tail++ % 8];
  return true;
}
/** @brief 清空捕获到的串口文本。 */
void Uart1Buffer_Init(void) { output[0] = '\0'; }
/** @brief 文本直接保存到内存，测试无须等待串口。 */
void Uart1Buffer_Poll(void) {}
/** @brief 按与固件相同的格式保存一轮报告，断言输出没有被截断。 */
void Uart1Buffer_Printf(const char *format, ...)
{
  const size_t used = strlen(output);
  va_list args;
  va_start(args, format);
  int length = vsnprintf(output + used, sizeof output - used, format, args);
  va_end(args);
  HOST_ASSERT(length >= 0 && (size_t)length < sizeof output - used);
}

/** @brief 模拟一帧 C620，角度、电流和温度使用固定值，转子 rpm 按大端写入。 */
static void Feed(unsigned id, int16_t rpm, uint64_t stamp, unsigned dlc)
{
  HOST_ASSERT(head - tail < 8);
  Mc02CanFrame frame = {.bus=1, .id=id, .dlc=dlc, .rx_us=stamp,
    .data={0x12, 0x34, (uint8_t)((uint16_t)rpm >> 8), (uint8_t)rpm, 0xff, 0xf6, 30, 0}};
  queue[head++ % 8] = frame;
}

/** @brief 推进一个报告节拍并采集驱动实际格式化后的文本。 */
static void ReportAt(uint64_t t)
{
  output[0] = '\0';
  nowUs = t;
  HeavyBoard_Poll();
}

/** @brief 验证未上线、缺轮、过期、不同步、恢复以及带方向的整组正解。 */
int main(void)
{
  FDCAN_HandleTypeDef a={1}, b={2}, c={3};
  HOST_ASSERT(HeavyBoard_Init(&a,&b,&c) == HAL_OK);
  HOST_ASSERT(strstr(output,"CHASSIS_RO,board=1"));
  HOST_STEP("无反馈");
  ReportAt(100000);
  HOST_ASSERT(strstr(output,"WHEEL,RF,id=1,state=missing"));
  HOST_ASSERT(strstr(output,"fresh=0x0,valid=0"));
  HOST_STEP("缺轮与错误帧");
  Feed(0x201,-183,200000,8); Feed(0x202,183,200000,8); Feed(0x203,183,200000,8);
  Feed(0x204,-183,200000,4); Feed(0x205,-183,200000,8);
  ReportAt(200000);
  HOST_ASSERT(strstr(output,"fresh=0x7,valid=0"));
  HOST_ASSERT(strstr(output,"WHEEL,RR,id=4,state=missing"));
  for (unsigned i=0;i<4;i++) Feed(0x201+i,(i==0||i==3)?-183:183,300000-i*1000,8);
  Feed(0x201,12345,299999,8); /* 倒退时标不得覆盖刚收到的右前样本。 */
  HOST_STEP("有效轮速与车速解算");
  ReportAt(300000);
  HOST_ASSERT(strstr(output,"WHEEL,RF,id=1,state=fresh,age_ms=0,n=2,angle=4660,rpm=-183,current=-10,temp=30"));
  HOST_ASSERT(strstr(output,"fresh=0xF,valid=1,vx_mps=0.0748"));
  HOST_STEP("反馈过期");
  ReportAt(400000);
  HOST_ASSERT(strstr(output,"state=stale,age_ms=100"));
  HOST_ASSERT(strstr(output,"fresh=0x0,valid=0") && !strstr(output,"vx_mps"));
  for (unsigned i=0;i<4;i++) Feed(0x201+i,0,i==3?480000:500000,8);
  HOST_STEP("四轮样本时间不一致");
  ReportAt(500000);
  HOST_ASSERT(strstr(output,"valid=0,reason=skew,skew_us=20000"));
  for (unsigned i=0;i<4;i++) Feed(0x201+i,0,i==3?590000:600000,8);
  HOST_STEP("静止反馈恢复");
  ReportAt(600000);
  HOST_ASSERT(strstr(output,"fresh=0xF,valid=1,vx_mps=0.0000"));
  puts("ok chassis readonly feedback, freshness, skew and kinematics");
  return 0;
}
