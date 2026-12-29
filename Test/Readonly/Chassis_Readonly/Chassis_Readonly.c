/**
  * @file    Chassis_Readonly.c
  * @brief   板1四麦轮只读专项，使用生成的 main 入口和现有 CAN、USART1 服务。
  */
#include "HeavyBoard.h"
#include "Board_Config.h"
#include "Mc02CanBus.h"
#include "Mc02CanProtocol.h"
#include "Uart1_Buffer.h"
#include "HeavyWheel.h"
#include <string.h>

#if RM2027_BOARD_ROLE != RM2027_ROLE_LOWER
#error "Chassis_Readonly requires the chassis board"
#endif

#define CHASSIS_FIRST_FB_ID       0x201U    /*!< 板1 CAN1 右前 C620 的标准反馈 ID，四轮按连续 ID 排列。 */
#define CHASSIS_FRESH_US          100000U   /*!< 只读显示的样本有效期，µs，到达此年龄视为过期。 */
#define CHASSIS_MAX_SKEW_US       10000U    /*!< 正解允许的四轮样本最大时间差，µs。 */
#define CHASSIS_REPORT_US         100000U   /*!< USART1 输出一组诊断的最小间隔，µs。 */
#define CHASSIS_DRAIN_LIMIT       64U       /*!< 每次轮询最多处理的 CAN1 帧数，帧。 */

/** @brief 板级任务维护的单轮最近一次反馈，物理轮位由数组下标确定。 */
typedef struct
{
  Mc02C620Feedback feedback;  /*!< C620 原始角度、电流、转子 rpm 与温度。 */
  uint64_t receivedUs;        /*!< 驱动读取反馈的 DWT 时标，µs。 */
  uint32_t samples;           /*!< 本轮位接受的反馈帧累计数。 */
  bool seen;                  /*!< 区分从未收到反馈与合法的静止零速。 */
} WheelSample;

static WheelSample wheels[WHEEL_COUNT];
static bool initialized;
static uint64_t lastReportUs;

/** @brief 从 CAN1 队列取四轮反馈，只让格式正确且时间未倒退的样本更新快照。 */
static void ReadWheelFrames(void)
{
  Mc02CanFrame frame;

  for (unsigned n = 0U; n < CHASSIS_DRAIN_LIMIT; ++n)
  {
    if (!Mc02Can_TakeRxBus(MC02_CAN_BUS1, &frame)) break;
    if (frame.bus != MC02_CAN_BUS1 || frame.id < CHASSIS_FIRST_FB_ID ||
        frame.id >= CHASSIS_FIRST_FB_ID + WHEEL_COUNT || frame.dlc != 8U) continue;

    WheelSample *sample = &wheels[frame.id - CHASSIS_FIRST_FB_ID];
    if (sample->seen && frame.rx_us < sample->receivedUs) continue;
    if (!Mc02Can_DecodeC620(frame.id, frame.data, &sample->feedback)) continue;

    sample->receivedUs = frame.rx_us;
    sample->seen = true;
    ++sample->samples;
  }
}

/** @brief 输出各轮最近反馈及年龄，仅在四轮新鲜且采样时间相近时计算车速。 */
static void ReportWheels(uint64_t nowUs)
{
  uint64_t oldestUs = UINT64_MAX;
  uint64_t newestUs = 0U;
  unsigned freshMask = 0U;
  int16_t rotorRPM[WHEEL_COUNT] = {0};
  static const char *const positions[WHEEL_COUNT] = {"RF", "LF", "LR", "RR"};

  for (unsigned i = 0U; i < WHEEL_COUNT; ++i)
  {
    const WheelSample *sample = &wheels[i];

    if (!sample->seen)
    {
      Uart1Buffer_Printf("WHEEL,%s,id=%u,state=missing,n=0\r\n", positions[i], i + 1U);
      continue;
    }

    /* nowUs 在排空队列后采样，使用驱动读取帧的时刻计算样本年龄。 */
    const uint64_t ageUs = nowUs - sample->receivedUs;
    const bool fresh = ageUs < CHASSIS_FRESH_US;
    uint64_t ageMs = ageUs / 1000U;

    if (ageMs > UINT32_MAX) ageMs = UINT32_MAX;
    if (fresh) freshMask |= 1U << i;
    if (sample->receivedUs < oldestUs) oldestUs = sample->receivedUs;
    if (sample->receivedUs > newestUs) newestUs = sample->receivedUs;
    rotorRPM[i] = sample->feedback.rpm;

    Uart1Buffer_Printf("WHEEL,%s,id=%u,state=%s,age_ms=%lu,n=%lu,angle=%u,rpm=%d,current=%d,temp=%u\r\n",
        positions[i], i + 1U, fresh ? "fresh" : "stale", (unsigned long)ageMs,
        (unsigned long)sample->samples, (unsigned)sample->feedback.angle_raw,
        (int)sample->feedback.rpm, (int)sample->feedback.current_raw,
        (unsigned)sample->feedback.temp_c);
  }

  ChassisVelocity_TypeDef velocity;
  if (freshMask != (1U << WHEEL_COUNT) - 1U)
  {
    Uart1Buffer_Printf("CHASSIS,fresh=0x%X,valid=0,reason=feedback\r\n", freshMask);
  }
  else if (newestUs - oldestUs > CHASSIS_MAX_SKEW_US)
  {
    Uart1Buffer_Printf("CHASSIS,fresh=0x%X,valid=0,reason=skew,skew_us=%lu\r\n",
        freshMask, (unsigned long)(newestUs - oldestUs));
  }
  else if (HeavyWheel_ForwardRPM(rotorRPM, &velocity))
  {
    Uart1Buffer_Printf("CHASSIS,fresh=0x%X,valid=1,vx_mps=%.4f,vy_mps=%.4f,wz_radps=%.4f\r\n",
        freshMask, (double)velocity.ForwardMps, (double)velocity.LeftMps, (double)velocity.YawRadps);
  }
  else
  {
    Uart1Buffer_Printf("CHASSIS,fresh=0x%X,valid=0,reason=kinematics\r\n", freshMask);
  }
}

/**
  * @brief   专项构建使用此板级入口，main 完成外设初始化后调用一次。
  * @param[in] can1 四麦轮所在的已初始化 FDCAN1。
  * @param[in] can2 已初始化 FDCAN2，共用驱动需要绑定三路句柄。
  * @param[in] can3 已初始化 FDCAN3。
  * @return 初始化成功为 HAL_OK，重复调用或驱动失败为 HAL_ERROR。
  */
HAL_StatusTypeDef HeavyBoard_Init(FDCAN_HandleTypeDef *can1, FDCAN_HandleTypeDef *can2,
                                  FDCAN_HandleTypeDef *can3)
{
  if (initialized || Mc02Can_Init(can1, can2, can3) != HAL_OK) return HAL_ERROR;

  memset(wheels, 0, sizeof wheels);
  Uart1Buffer_Init();
  lastReportUs = Mc02Can_TimeUs64();
  initialized = true;
  Uart1Buffer_Printf("CHASSIS_RO,board=1,bus=CAN1,order=RF/LF/LR/RR\r\n");
  return HAL_OK;
}

/** @brief 板级任务持续服务 CAN1 接收与 USART1 发送，报告节拍独立于反馈频率。 */
void HeavyBoard_Poll(void)
{
  if (!initialized) return;

  Mc02Can_Poll();
  ReadWheelFrames();

  const uint64_t nowUs = Mc02Can_TimeUs64();
  if (nowUs - lastReportUs >= CHASSIS_REPORT_US)
  {
    lastReportUs = nowUs;
    ReportWheels(nowUs);
  }
  Uart1Buffer_Poll();
}
