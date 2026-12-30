/** @file LegAssist.c @brief 将上下箭头请求接入板1 CAN2 双后腿与履带控制核心。 */
#include "LegAssist.h"
#include "LegAssistCore.h"
#include "Mc02CanBus.h"
#include "Mc02CanProtocol.h"
#include <math.h>
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#define LEG_LEFT_DEVICE 4u /*!< 左后腿 DM4340 地址，板1 CAN2。 */
#define LEG_RIGHT_DEVICE 3u /*!< 右后腿 DM4340 地址，板1 CAN2。 */
#define LEG_TX_PERIOD_US 2000u /*!< CAN2 单帧最小发送间隔，µs。 */
#define LEG_QUERY_RETRY_US 20000u /*!< 失能状态下查询同一腿反馈的最小间隔，µs。 */
#define LEG_REENABLE_RETRY_US 150000u /*!< 使能未确认时清错/使能重试间隔，µs。 */
#define LEG_DISABLE_RETRY_US 200000u /*!< 故障或正常收腿后的失能重试间隔，µs。 */
#define LEG_TORQUE_LIMIT_NM 20.0f /*!< 欠压排查档双后腿单侧短时力矩限幅，N·m。 */
#define LEG_MAX_GEAR_INDEX 6u /*!< 欠压排查档一次伸展的目标档，32°。 */
#define TRACK_TARGET_MAX_RADPS 1.5f /*!< 爬坡档履带单侧目标速度上限，rad/s。 */
#define TRACK_ACCEL_RADPS2 0.6f /*!< 爬坡档履带目标速度斜率上限，rad/s²。 */
#define TRACK_TORQUE_LIMIT_NM 4.5f /*!< 欠压排查档履带单侧短时力矩限幅，N·m。 */
#define TRACK_KI 0.50f /*!< 履带速度误差积分系数，N·m/rad。 */
#define TRACK_TORQUE_SLEW_NMPS 5.0f /*!< 履带 MIT 给定力矩斜率上限，N·m/s。 */
#define TRACK_FB_TIMEOUT_US 60000u /*!< 履带反馈超过此年龄时本拍给定归零，µs。 */

/** @brief 履带控制所需的最近达妙反馈和速度环状态。 */
typedef struct
{
  float velocityRadps; /*!< 已按底盘前进方向归一的实测履带角速度，rad/s。 */
  float filteredRadps; /*!< 一阶滤波后的履带角速度，rad/s。 */
  float referenceRadps; /*!< 限斜率后的履带速度给定，rad/s。 */
  float integralNm; /*!< 速度环积分项，N·m。 */
  float torqueStateNm; /*!< 限斜率后的 MIT 力矩状态，N·m。 */
  uint8_t status; /*!< 达妙状态，1=使能。 */
  uint8_t mosTemp; /*!< MOS 温度，°C。 */
  uint8_t rotorTemp; /*!< 转子温度，°C。 */
  uint32_t stampUs; /*!< 最近反馈的接收时刻，µs。 */
  uint32_t controlStampUs; /*!< 最近一次该侧履带控制计算时刻，µs。 */
  bool valid; /*!< 收到过可解码反馈时为 true。 */
} TrackControl;

typedef struct {
  LpCore core; /*!< 队友已测试的双腿位置、力矩和保护状态机。 */
  TrackControl track[2]; /*!< 左右履带反馈与独立速度环，side0=左ID2、side1=右ID1。 */
  Mc02CanTxRequest tx; /*!< CAN2 单在途请求对象，直到驱动完成回写。 */
  uint32_t lastTxUs; /*!< 最近提交 CAN2 帧的微秒时刻。 */
  uint32_t lastQueryUs; /*!< 最近发送反馈查询的微秒时刻。 */
  uint32_t lastReenableUs; /*!< 最近发送清错/使能重试帧的微秒时刻。 */
  uint32_t trackQueryUs[2]; /*!< 左右履带最近一次状态查询时刻，µs。 */
  uint32_t trackEnableUs[2]; /*!< 左右履带最近一次清错/使能请求时刻，µs。 */
  uint32_t disableRetryUs[LP_AXES]; /*!< 两侧最近一次失能请求的微秒时刻。 */
  uint8_t querySide; /*!< 轮询侧，0=左后腿，1=右后腿。 */
  uint8_t trackEnableSide; /*!< 履带启动调度侧，0=左ID2，1=右ID1。 */
  uint8_t mitSide; /*!< MIT 力矩帧轮询侧，0=左后腿，1=右后腿。 */
  uint8_t enableStep; /*!< 使能序列步骤，0..4。 */
  uint8_t reenKind[4]; /*!< 当前清错/补使能队列，2=清错，3=使能。 */
  uint8_t reenSide[4]; /*!< 当前清错/补使能队列对应侧，0=左，1=右。 */
  uint8_t reenLength; /*!< 当前清错/补使能队列有效项数。 */
  uint8_t reenIndex; /*!< 下一项清错/补使能序号。 */
  uint8_t pendingKind; /*!< 在途帧类型，1=查询，2=清错，3=使能，4=MIT，5=失能。 */
  uint8_t pendingSide; /*!< 在途帧对应侧，0=左后腿，1=右后腿。 */
  uint8_t disableQueuedMask; /*!< 已提交失能请求侧位图，bit0=左、bit1=右。 */
  uint8_t controlSlot; /*!< 活动态轮询槽，0/1=左/右腿，2/3=左/右履带。 */
  uint8_t trackStopSide; /*!< 收尾降力矩时下一个处理的履带侧，0=左、1=右。 */
  float trackTargetRadps[2]; /*!< 左右履带独立目标速度，rad/s，side0=左、side1=右。 */
  uint32_t enableStampUs; /*!< 最近使能序列时间，µs。 */
  bool initialized; /*!< 初始化后为 true。 */
  bool raiseHeld; /*!< 最近有效串口命令报告的抬腿保持状态。 */
} LegAssistState;

static LegAssistState state;
static const float trackKp[2] = {0.55f, 1.50f}; /*!< 左/右履带比例系数，N·m/(rad/s)。 */
static const float trackFeedforwardNm[2] = {0.70f, 0.60f}; /*!< 左/右履带恒速前馈力矩，N·m。 */

/** @brief 限制履带速度环中间量，避免目标和积分项越过明确限幅。 */
static float Clamp(float value, float minimum, float maximum)
{
  if (value < minimum) return minimum;
  if (value > maximum) return maximum;
  return value;
}

/** @brief 读取 CAN2 队列中的达妙共享反馈并更新两腿快照。 */
static void ReadFeedback(uint32_t nowUs)
{
  Mc02CanFrame frame;
  for (unsigned count = 0U; count < MC02_CAN_RXQ_SIZE; ++count)
  {
    if (!Mc02Can_TakeRxBus(MC02_CAN_BUS2, &frame)) break;
    if (frame.id != MC02_CAN3_MASTER_ID || frame.dlc != 8U) continue;
    Mc02DamiaoFeedback feedback;
    if (!Mc02Can_DecodeDamiaoFeedback(frame.data, &feedback)) continue;
    uint8_t side;
    float sign;
    if (feedback.device == 2U || feedback.device == 1U)
    {
      const uint8_t trackSide = feedback.device == 2U ? 0U : 1U;
      const float sign = trackSide == 0U ? -1.0f : 1.0f;
      TrackControl *track = &state.track[trackSide];
      track->velocityRadps = sign * feedback.velocity_radps;
      if (!track->valid) track->filteredRadps = track->velocityRadps;
      else track->filteredRadps += 0.12f * (track->velocityRadps - track->filteredRadps);
      track->status = feedback.status;
      track->mosTemp = feedback.mos_temp;
      track->rotorTemp = feedback.rotor_temp;
      track->stampUs = (uint32_t)frame.rx_us;
      track->valid = true;
      continue;
    }
    if (feedback.device == LEG_LEFT_DEVICE) { side = 0U; sign = 1.0f; }
    else if (feedback.device == LEG_RIGHT_DEVICE) { side = 1U; sign = -1.0f; }
    else continue;
    lp_feedback(&state.core, side, feedback.pos_raw, sign * feedback.velocity_radps,
                sign * feedback.torque_nm, feedback.status, feedback.mos_temp,
                feedback.rotor_temp, (uint32_t)frame.rx_us, nowUs);
  }
}

/** @brief 通过公共 CAN2 驱动提交一帧，并保存帧类型供完成事件处理。 */
static bool Submit(uint8_t kind, uint8_t side, uint16_t id, uint8_t dlc,
                   const uint8_t data[8], uint32_t nowUs)
{
  if (state.tx.Pending || (uint32_t)(nowUs - state.lastTxUs) < LEG_TX_PERIOD_US) return false;
  if (Mc02Can_SendRequest(MC02_CAN_BUS2, id, dlc, data, &state.tx) != HAL_OK) return false;
  state.pendingKind = kind;
  state.pendingSide = side;
  state.lastTxUs = nowUs;
  return true;
}

/** @brief 处理 CAN2 发送完成；失败直接锁住腿状态机。 */
static void CheckTransmit(uint32_t nowUs)
{
  if (!state.pendingKind || state.tx.Pending) return;
  const uint8_t kind = state.pendingKind;
  const uint8_t side = state.pendingSide;
  state.pendingKind = 0U;
  if (state.tx.Flags != FDCAN_TX_EVENT)
  {
    lp_request_estop(&state.core, nowUs);
    return;
  }
  if (kind == 5U)
  {
    lp_set_disable_sent(&state.core, (uint8_t)(1U << side), nowUs);
    state.disableQueuedMask |= (uint8_t)(1U << side);
  }
}

/** @brief 轮询一侧达妙状态，失能时主动查询才能保持反馈新鲜。 */
static void SendQuery(uint32_t nowUs)
{
  const uint8_t device = state.querySide == 0U ? LEG_LEFT_DEVICE : LEG_RIGHT_DEVICE;
  const uint8_t query[8] = {device, 0U, 0xCCU, 0U, 0U, 0U, 0U, 0U};
  if (Submit(1U, state.querySide, MC02_CAN3_REGISTER_ID, 8U, query, nowUs))
  {
    state.querySide ^= 1U;
    state.lastQueryUs = nowUs;
  }
}

/** @brief 判断左右履带反馈均新鲜且状态为已使能。 */
static bool TracksReady(uint32_t nowUs)
{
  for (uint8_t side = 0U; side < 2U; ++side)
  {
    const TrackControl *track = &state.track[side];
    if (!track->valid || (uint32_t)(nowUs - track->stampUs) > TRACK_FB_TIMEOUT_US ||
        track->status != 1U) return false;
  }
  return true;
}

/** @brief 查询或使能一侧履带，按交接流程清状态13故障并补使能。 */
static void ServiceTrackEnable(uint32_t nowUs)
{
  static const uint8_t clear[8] = {0xffU,0xffU,0xffU,0xffU,0xffU,0xffU,0xffU,0xfbU};
  static const uint8_t enable[8] = {0xffU,0xffU,0xffU,0xffU,0xffU,0xffU,0xffU,0xfcU};
  for (uint8_t attempt = 0U; attempt < 2U; ++attempt)
  {
    const uint8_t side = (uint8_t)((state.trackEnableSide + attempt) & 1U);
    const uint8_t device = side == 0U ? 2U : 1U;
    TrackControl *track = &state.track[side];
    const bool fresh = track->valid &&
                       (uint32_t)(nowUs - track->stampUs) <= TRACK_FB_TIMEOUT_US;
    if (!fresh)
    {
      if ((uint32_t)(nowUs - state.trackQueryUs[side]) >= LEG_QUERY_RETRY_US)
      {
        const uint8_t query[8] = {device, 0U, 0xCCU, 0U, 0U, 0U, 0U, 0U};
        if (Submit(1U, side, MC02_CAN3_REGISTER_ID, 8U, query, nowUs))
        {
          state.trackQueryUs[side] = nowUs;
          state.trackEnableSide = (uint8_t)(side ^ 1U);
          return;
        }
      }
      continue;
    }
    if (track->status == 1U ||
        (uint32_t)(nowUs - state.trackEnableUs[side]) < LEG_REENABLE_RETRY_US) continue;
    const uint8_t *data = track->status == 13U ? clear : enable;
    if (Submit(track->status == 13U ? 2U : 3U, side, device, 8U, data, nowUs))
    {
      state.trackEnableUs[side] = nowUs;
      state.trackEnableSide = (uint8_t)(side ^ 1U);
      return;
    }
  }
}

/** @brief 发送后腿单侧 MIT 外部力矩给定，右侧按安装方向反号。 */
static void SendMit(uint32_t nowUs)
{
  const uint8_t side = state.mitSide;
  const uint8_t device = side == 0U ? LEG_LEFT_DEVICE : LEG_RIGHT_DEVICE;
  const float torque = side == 0U ? state.core.torque_cmd[0] : -state.core.torque_cmd[1];
  uint8_t data[8];
  if (Mc02Can_EncodeDamiaoMITDevice(device, 0.0f, 0.0f, 0.0f, 0.0f, torque, data) &&
      Submit(4U, side, device, 8U, data, nowUs))
  {
    state.mitSide ^= 1U;
  }
}

/** @brief 将同一底盘速度请求转成一侧履带的限斜率速度环 MIT 力矩帧。 */
static bool SendTrack(uint8_t side, uint32_t nowUs)
{
  TrackControl *track = &state.track[side];
  const uint8_t device = side == 0U ? 2U : 1U;
  const float dt = track->controlStampUs == 0U ? 0.002f :
                   Clamp((float)(uint32_t)(nowUs - track->controlStampUs) * 1e-6f, 0.0005f, 0.020f);
  track->controlStampUs = nowUs;
  const float maxStep = TRACK_ACCEL_RADPS2 * dt;
  const float errorRef = state.trackTargetRadps[side] - track->referenceRadps;
  track->referenceRadps += Clamp(errorRef, -maxStep, maxStep);

  float torque = 0.0f;
  if (track->valid && (uint32_t)(nowUs - track->stampUs) <= TRACK_FB_TIMEOUT_US &&
      track->status == 1U && track->mosTemp < LP_TEMP_FAULT_C && track->rotorTemp < LP_TEMP_FAULT_C)
  {
    const float error = track->referenceRadps - track->filteredRadps;
    const float feedforward = fabsf(track->referenceRadps) > 0.05f ?
                              copysignf(trackFeedforwardNm[side], track->referenceRadps) : 0.0f;
    const float unsaturated = trackKp[side] * error + track->integralNm + feedforward;
    if (!((unsaturated >= TRACK_TORQUE_LIMIT_NM && error > 0.0f) ||
          (unsaturated <= -TRACK_TORQUE_LIMIT_NM && error < 0.0f)))
      track->integralNm = Clamp(track->integralNm + TRACK_KI * error * dt,
                                -TRACK_TORQUE_LIMIT_NM, TRACK_TORQUE_LIMIT_NM);
    torque = Clamp(trackKp[side] * error + track->integralNm + feedforward,
                   -TRACK_TORQUE_LIMIT_NM, TRACK_TORQUE_LIMIT_NM);
    torque = Clamp(torque, track->torqueStateNm - TRACK_TORQUE_SLEW_NMPS * dt,
                   track->torqueStateNm + TRACK_TORQUE_SLEW_NMPS * dt);
  }
  else
  {
    track->integralNm = 0.0f;
    track->referenceRadps = 0.0f;
    torque = Clamp(0.0f, track->torqueStateNm - TRACK_TORQUE_SLEW_NMPS * dt,
                   track->torqueStateNm + TRACK_TORQUE_SLEW_NMPS * dt);
  }
  const float wireTorque = side == 0U ? -torque : torque;
  uint8_t data[8];
  if (Mc02Can_EncodeDamiaoMITDevice(device, 0.0f, 0.0f, 0.0f, 0.0f, wireTorque, data))
  {
    if (Submit(6U, side, device, 8U, data, nowUs))
    {
      track->torqueStateNm = torque;
      return true;
    }
  }
  return false;
}

/** @brief 履带和后腿共用 CAN2 单在途队列时轮流发出各侧控制帧。 */
static void ServiceCombinedControl(uint32_t nowUs)
{
  for (uint8_t attempt = 0U; attempt < 4U; ++attempt)
  {
    const uint8_t slot = state.controlSlot;
    state.controlSlot = (uint8_t)((state.controlSlot + 1U) % 4U);
    if (slot < 2U)
    {
      if (!lp_active(&state.core)) continue;
      state.mitSide = slot;
      SendMit(nowUs);
      if (state.tx.Pending) return;
    }
    else
    {
      const uint8_t side = (uint8_t)(slot - 2U);
      if (state.core.state == LP_ST_IDLE || state.core.state == LP_ST_DONE ||
          state.core.state == LP_ST_FAULT) continue;
      if (TracksReady(nowUs)) SendTrack(side, nowUs);
      else ServiceTrackEnable(nowUs);
      if (state.tx.Pending) return;
    }
  }
}

/** @brief 处理使能阶段的交错清错、使能命令并等待新的状态反馈。 */
static void ServiceEnable(uint32_t nowUs)
{
  static const uint8_t clear[8] = {0xffU,0xffU,0xffU,0xffU,0xffU,0xffU,0xffU,0xfbU};
  static const uint8_t enable[8] = {0xffU,0xffU,0xffU,0xffU,0xffU,0xffU,0xffU,0xfcU};
  if (state.enableStep == 0U)
  {
    if (Submit(2U, 0U, LEG_LEFT_DEVICE, 8U, clear, nowUs)) { state.enableStep = 1U; state.enableStampUs = nowUs; }
  }
  else if (state.enableStep == 1U && (uint32_t)(nowUs - state.enableStampUs) >= LEG_TX_PERIOD_US)
  {
    if (Submit(2U, 1U, LEG_RIGHT_DEVICE, 8U, clear, nowUs)) { state.enableStep = 2U; state.enableStampUs = nowUs; }
  }
  else if (state.enableStep == 2U && (uint32_t)(nowUs - state.enableStampUs) >= 20000U)
  {
    if (Submit(3U, 0U, LEG_LEFT_DEVICE, 8U, enable, nowUs)) { state.enableStep = 3U; state.enableStampUs = nowUs; }
  }
  else if (state.enableStep == 3U && (uint32_t)(nowUs - state.enableStampUs) >= LEG_TX_PERIOD_US)
  {
    if (Submit(3U, 1U, LEG_RIGHT_DEVICE, 8U, enable, nowUs)) { state.enableStep = 4U; state.enableStampUs = nowUs; }
  }
  else if (state.enableStep == 4U && (uint32_t)(nowUs - state.enableStampUs) >= LEG_TX_PERIOD_US)
  {
    lp_on_enabled(&state.core, nowUs);
    state.enableStep = 5U;
  }
}

/** @brief 使能确认超时期间按 150 ms 节拍重试未使能侧。 */
static void ServiceReenable(uint32_t nowUs)
{
  static const uint8_t clear[8] = {0xffU,0xffU,0xffU,0xffU,0xffU,0xffU,0xffU,0xfbU};
  static const uint8_t enable[8] = {0xffU,0xffU,0xffU,0xffU,0xffU,0xffU,0xffU,0xfcU};
  if (state.reenIndex >= state.reenLength)
  {
    state.reenIndex = 0U;
    state.reenLength = 0U;
    if ((uint32_t)(nowUs - state.lastReenableUs) < LEG_REENABLE_RETRY_US) return;
    for (uint8_t side = 0U; side < LP_AXES; ++side)
    {
      const LpLeg *leg = &state.core.leg[side];
      if (leg->status >= 8U)
      {
        state.reenKind[state.reenLength] = 2U;
        state.reenSide[state.reenLength++] = side;
      }
      if (leg->status != 1U)
      {
        state.reenKind[state.reenLength] = 3U;
        state.reenSide[state.reenLength++] = side;
      }
    }
    state.lastReenableUs = nowUs;
  }
  if (state.reenLength == 0U) return;
  const uint8_t kind = state.reenKind[state.reenIndex];
  const uint8_t side = state.reenSide[state.reenIndex];
  const uint8_t *data = kind == 2U ? clear : enable;
  const uint8_t device = side == 0U ? LEG_LEFT_DEVICE : LEG_RIGHT_DEVICE;
  if (Submit(kind, side, device, 8U, data, nowUs)) state.reenIndex++;
}

/** @brief 故障和正常收腿后向未确认侧重发失能帧，等待新鲜 status=0。 */
static void ServiceDisable(uint32_t nowUs)
{
  static const uint8_t disable[8] = {0xffU,0xffU,0xffU,0xffU,0xffU,0xffU,0xffU,0xfdU};
  for (uint8_t attempt = 0U; attempt < 2U; ++attempt)
  {
    const uint8_t side = (uint8_t)((state.trackStopSide + attempt) & 1U);
    if (fabsf(state.track[side].torqueStateNm) > 0.001f)
    {
      state.trackTargetRadps[0] = state.trackTargetRadps[1] = 0.0f;
      if (SendTrack(side, nowUs))
      {
        state.trackStopSide = (uint8_t)(side ^ 1U);
        return;
      }
      if (state.tx.Pending) return;
    }
  }
  for (uint8_t side = 0U; side < LP_AXES; ++side)
  {
    if (state.core.disabled_ack[side] ||
        ((state.disableQueuedMask & (uint8_t)(1U << side)) != 0U &&
         (uint32_t)(nowUs - state.disableRetryUs[side]) < LEG_DISABLE_RETRY_US)) continue;
    const uint8_t device = side == 0U ? LEG_LEFT_DEVICE : LEG_RIGHT_DEVICE;
    if (Submit(5U, side, device, 8U, disable, nowUs))
    {
      state.disableRetryUs[side] = nowUs;
      return;
    }
  }

  /* 达妙在失能后可能停止主动回传，必须显式查询才能取得 status=0 确认。 */
  if ((uint32_t)(nowUs - state.lastQueryUs) >= LEG_QUERY_RETRY_US)
  {
    for (uint8_t attempt = 0U; attempt < LP_AXES; ++attempt)
    {
      const uint8_t side = (uint8_t)((state.querySide + attempt) & 1U);
      if (state.core.disabled_ack[side]) continue;
      const uint8_t device = side == 0U ? LEG_LEFT_DEVICE : LEG_RIGHT_DEVICE;
      const uint8_t query[8] = {device, 0U, 0xCCU, 0U, 0U, 0U, 0U, 0U};
      if (Submit(1U, side, MC02_CAN3_REGISTER_ID, 8U, query, nowUs))
      {
        state.querySide = (uint8_t)(side ^ 1U);
        state.lastQueryUs = nowUs;
        return;
      }
    }
  }
}

/** @brief 后腿完成回落后把履带剩余 MIT 力矩平滑降到零。 */
static void ServiceTrackStop(uint32_t nowUs)
{
  state.trackTargetRadps[0] = state.trackTargetRadps[1] = 0.0f;
  for (uint8_t attempt = 0U; attempt < 2U; ++attempt)
  {
    const uint8_t side = (uint8_t)((state.trackStopSide + attempt) & 1U);
    if (fabsf(state.track[side].torqueStateNm) > 0.001f)
    {
      if (SendTrack(side, nowUs)) state.trackStopSide = (uint8_t)(side ^ 1U);
      return;
    }
  }
  if ((uint32_t)(nowUs - state.lastQueryUs) >= LEG_QUERY_RETRY_US) SendQuery(nowUs);
}

/** @brief 初始化状态并将两侧设为失能，不能发送任何运动指令。 */
void LegAssist_Init(void)
{
  state = (LegAssistState){0};
  lp_init(&state.core);
  state.initialized = true;
}

/** @brief 导出控制状态与最近反馈，不访问 CAN 队列也不改变控制输出。
 * @param[in] nowUs 与 Mc02Can_TimeUs64 同源的低 32 位微秒时标。
 * @param[out] diagnostics 输出结构体，非 NULL 时完整覆盖。
 */
void LegAssist_GetDiagnostics(uint32_t nowUs, LegAssistDiagnostics *diagnostics)
{
  if (diagnostics == NULL) return;
  *diagnostics = (LegAssistDiagnostics){
    .coreState = state.core.state,
    .fault = state.core.fault,
  };
  for (uint8_t side = 0U; side < LP_AXES; ++side)
  {
    const LpLeg *leg = &state.core.leg[side];
    const TrackControl *track = &state.track[side];
    diagnostics->legStatus[side] = leg->status;
    diagnostics->legX_mrad[side] = (int16_t)lroundf(leg->x_rad * 1000.0f);
    diagnostics->legTorque_cNm[side] = (int16_t)lroundf(state.core.torque_cmd[side] * 100.0f);
    diagnostics->trackStatus[side] = track->status;
    if (leg->valid && (uint32_t)(nowUs - leg->last_fb_us) <= LP_FB_TIMEOUT_US)
      diagnostics->legFreshMask |= (uint8_t)(1U << side);
    if (track->valid && (uint32_t)(nowUs - track->stampUs) <= TRACK_FB_TIMEOUT_US)
      diagnostics->trackFreshMask |= (uint8_t)(1U << side);
  }
}

/** @brief 抬腿请求启动一次32°蹬腿并保持，收腿请求回到动作开始位置。 */
void LegAssist_Poll(bool raiseHeld, float leftTrackTargetRadps,
                    float rightTrackTargetRadps, uint32_t nowUs)
{
  if (!state.initialized) return;
  ReadFeedback(nowUs);
  CheckTransmit(nowUs);
  const bool trackDriveEnabled = state.core.state == LP_ST_HOLD;
  const float requested[2] = {leftTrackTargetRadps, rightTrackTargetRadps};
  for (uint8_t side = 0U; side < 2U; ++side)
    state.trackTargetRadps[side] = trackDriveEnabled ?
        Clamp(requested[side], -TRACK_TARGET_MAX_RADPS, TRACK_TARGET_MAX_RADPS) : 0.0f;
  if (state.core.state == LP_ST_DONE || state.core.state == LP_ST_FAULT)
    state.trackTargetRadps[0] = state.trackTargetRadps[1] = 0.0f;
  if (raiseHeld && !state.raiseHeld)
    (void)lp_resume_raise(&state.core, nowUs);
  if (raiseHeld &&
      (state.core.state == LP_ST_IDLE || state.core.state == LP_ST_DONE))
  {
    state.disableQueuedMask = 0U;
    state.enableStep = 0U;
    state.reenIndex = state.reenLength = 0U;
    (void)lp_start(&state.core, LEG_MAX_GEAR_INDEX, LEG_TORQUE_LIMIT_NM, nowUs);
  }
  if (!raiseHeld && state.raiseHeld) lp_request_stop(&state.core, nowUs);
  state.raiseHeld = raiseHeld;
  lp_set_hold_requested(&state.core, raiseHeld);
  lp_tick(&state.core, nowUs);

  if (state.tx.Pending) return;
  if (state.core.state == LP_ST_PRECHECK)
  {
    if ((uint32_t)(nowUs - state.lastQueryUs) >= LEG_QUERY_RETRY_US) SendQuery(nowUs);
  }
  else if (state.core.state == LP_ST_ENABLE) ServiceEnable(nowUs);
  else if (state.core.state == LP_ST_PRELOAD &&
           (state.core.leg[0].status != 1U || state.core.leg[1].status != 1U)) ServiceReenable(nowUs);
  else if (state.core.state == LP_ST_DISABLING || state.core.state == LP_ST_FAULT) ServiceDisable(nowUs);
  else if (lp_active(&state.core)) ServiceCombinedControl(nowUs);
  else if (state.core.state != LP_ST_IDLE && state.core.state != LP_ST_DONE &&
           state.core.state != LP_ST_FAULT) ServiceCombinedControl(nowUs);
  else if (state.core.state == LP_ST_DONE) ServiceTrackStop(nowUs);
  else if ((uint32_t)(nowUs - state.lastQueryUs) >= LEG_QUERY_RETRY_US) SendQuery(nowUs);
}

/** @brief 查询后腿动作是否仍在进行或保持故障锁定。 */
bool LegAssist_IsBusy(void)
{
  return state.initialized && state.core.state != LP_ST_IDLE && state.core.state != LP_ST_DONE;
}

/** @brief 清除按住状态并请求受控回落，失联、停机及急停处理共用。 */
void LegAssist_Release(uint32_t nowUs)
{
  if (!state.initialized) return;
  state.raiseHeld = false;
  lp_set_hold_requested(&state.core, false);
  lp_request_stop(&state.core, nowUs);
}

/** @brief 置后腿故障保持并要求控制器失能，避免急停路径继续执行回腿轨迹。 */
void LegAssist_EStop(uint32_t nowUs)
{
  if (!state.initialized) return;
  state.raiseHeld = false;
  lp_set_hold_requested(&state.core, false);
  lp_request_estop(&state.core, nowUs);
}
