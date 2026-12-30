/** @file ChassisSpeed.c @brief 板1独立驱动专项，电脑经 DAP 虚拟串口控制四轮转子速度。 */
#include "Board_Config.h"
#include "ChassisSpeed.h"
#include "ChassisMotion.h"
#include "ChassisProtection.h"
#include "LegAssist.h"
#include "HeavyWheel.h"
#include "Pid.h"
#include "Mc02CanBus.h"
#include "Uart1_Buffer.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#if RM2027_BOARD_ROLE != RM2027_ROLE_LOWER || !UART1_RX_ENABLE
#error "Chassis speed test requires board 1 and USART1 RX"
#endif

/* 遥测、命令帧和编码器格式。 */
#define REPORT_US       20000U   /*!< 发送一组诊断和新命令序号的周期，µs。 */
#define COMMAND_SIZE    8U       /*!< 帧头、操作、四字节报告序号和两字节校验的总长度。 */
#define STOP_FRAMES     3U       /*!< 退出后需要确认发送成功的零电流帧数。 */
#define COUNTS_PER_REV  8192     /*!< 电机转子单圈编码器计数。 */
#define TOKEN_SLOTS     4U       /*!< 保留四份近期报告序号，覆盖 60 ms 回包窗口内的异步串口延迟。 */
#define TRACK_ASSIST_MAX_RADPS 1.5f /*!< 爬坡档履带单侧速度上限，rad/s。 */
#define LEG_ACTION_NONE  0U /*!< 本帧不改变后腿动作。 */
#define LEG_ACTION_RAISE 1U /*!< ↓ 请求抬腿并保持。 */
#define LEG_ACTION_LOWER 2U /*!< ↑ 请求收腿。 */

/** @brief 一份近期报告的去重凭据，过期后仍保留到环形槽被覆盖以诊断旧回包。 */
typedef struct
{
  uint32_t token;       /*!< 报告序号，板端 DWT 微秒时标低 32 位。 */
  uint64_t stamp;       /*!< 生成该报告的板端微秒时刻。 */
  bool valid, available;/*!< 槽位有效及序号尚未消费标志。 */
} ReplyToken;

/** @brief 单轮驱动期间保存的 PID 和限斜率状态，锁定时整组复位。 */
typedef struct
{
  PidState pid;             /*!< 本轮速度 PID 历史。 */
  float output;             /*!< 限斜率后、整数量化前的电流指令，raw。 */
  bool dead;                /*!< 处于小目标、小误差死区。 */
} SpeedLoop;


/** @brief 每个轮位各自保留反馈、速度环和低速计时。 */
typedef struct
{
  Mc02C620Feedback sample;  /*!< 仅接受对应 ID 的最近反馈。 */
  uint16_t lastAngle;       /*!< 同轮上次有效的转子单圈编码器计数。 */
  uint64_t stamp;           /*!< 中断取帧时间，µs。 */
  uint64_t slowSince;       /*!< 连续低速起点，µs，零表示未计时。 */
  uint64_t reverseSince;    /*!< 连续滤波反向的首帧时标，µs，零表示未计时。 */
  uint64_t overSince;       /*!< 连续反馈过流首帧时标，µs。 */
  float filtered;           /*!< 每次收到有效 CAN 帧后更新的转子转速，rpm。 */
  SpeedLoop loop;           /*!< 当前轮独立的控制历史。 */
  bool seen;                /*!< 上电以来收到过有效反馈。 */
} SpeedWheel;

/** @brief 锁定时保留第一个触发保护的轮位，后续反馈与停止帧不覆盖。 */
typedef struct
{
  unsigned id;             /*!< CAN1 电机 ID 1 至 4，零表示本次没有单轮故障。 */
  float target;            /*!< 触发时的目标转子 rpm。 */
  int16_t previousCmd;     /*!< 该轮最近算出的电流指令 raw，不保证已送达电调。 */
  Mc02C620Feedback sample; /*!< 触发保护时使用的电调反馈。 */
} WheelFault;

/** @brief 首次因回包时序锁定时的板端快照，后续报告换号时保留。 */
typedef struct
{
  uint32_t received, expected; /*!< 回包携带的序号和处理时板端期望的序号，均为 µs 时标低 32 位。 */
  uint32_t ageUs;             /*!< 当前报告生成到处理命令的时间差，µs。 */
  uint8_t op, previousOp;     /*!< 被拒操作与本轮上一次通过校验并消费或撤销序号的操作，0 表示无前序操作。 */
  bool available, valid;      /*!< 拒收前的序号可用状态和快照有效标志。 */
} SequenceFault;


/** @brief 板级任务独占的驱动状态，所有时间均来自 CAN 驱动的 DWT 微秒时基。 */
typedef struct
{
  SpeedWheel wheel[WHEEL_COUNT];
  WheelFault fault;                /*!< 仅在下一次成功解锁时清空。 */
  SequenceFault sequence;          /*!< 回包故障保留至下次成功解锁。 */
  uint8_t previousOp;              /*!< 每次生成新报告清零，区分正常消费与松键撤销。 */
  bool lateral, rotating;          /*!< 当前运动是否包含横移或旋转，减速时沿用。 */
  int8_t forwardSign, leftSign, yawSign; /*!< 前后、左右和偏航方向分量，取 -1、0、+1，减速时保留。 */
  float rampMps;                   /*!< 当前平移斜坡给定，m/s，松键时从该值降至零。 */
  float target[WHEEL_COUNT];       /*!< 右前、左前、左后、右后目标转子 rpm。 */
  int16_t current[WHEEL_COUNT];    /*!< 准备发送的四路电流原始码。 */
  Mc02CanTxRequest tx;             /*!< 请求对象持续有效直到驱动回写。 */
  bool waiting, nonzero;           /*!< 有待核对的发送结果，及该次是否含运动指令。 */
  bool zeroConfirmed;              /*!< 本次解锁后，已确认至少一帧零电流发送完成。 */
  unsigned zeros;                  /*!< 停止后尚需确认的零帧数。 */
  uint64_t lastStep, lastReport;    /*!< 上次控制和串口报告时刻，µs。 */
  uint64_t lastCommand;             /*!< 最近有效回包的处理时刻，µs。 */
  uint64_t stillSince, start;       /*!< 静止计时起点和当前状态进入时刻，µs。 */
  uint32_t token, replies;         /*!< 本次报告序号、累计校验通过的电脑回包数。 */
  ReplyToken replyTokens[TOKEN_SLOTS]; /*!< 近期未消费回包序号环，支持串口报告延迟到达。 */
  unsigned nextReplyToken;         /*!< 下一份报告写入的序号槽位，范围 0 至 TOKEN_SLOTS-1。 */
  uint8_t packet[COMMAND_SIZE];       /*!< 当前 USART1 命令帧的 8 字节拼接区。 */
  unsigned used, fresh;            /*!< 待拼字节数、ID1 至 ID4 的新鲜位图。 */
  bool initialized, available;     /*!< 板级初始化成功、本次序号尚未使用。 */
  bool legHold;                    /*!< 最近一条有效串口帧中的抬腿保持位。 */
  char state;                      /*!< L 锁定、A 已解锁、运动单字母操作码或 1–8、D 减速。 */
  const char *reason;              /*!< 最近一次锁定原因，保留至下次解锁。 */
} SpeedTest;

static SpeedTest test;                  /*!< 由 defaultTask 独占更新的板1驱动状态。 */


/** @brief 判断状态或操作码是否为单轴或平移加旋转的组合运动。 */
static bool IsTranslation(char op)
{
  return op == 'F' || op == 'B' || op == 'J' || op == 'K' || op == 'Q' || op == 'E' ||
         (op >= '1' && op <= '8') || op == 'M' || op == 'N' || op == 'O' || op == 'T' ||
         (op >= 'a' && op <= 'h');
}

/** @brief 将方向操作码解码为前后、左右、偏航符号并返回活动轴数。 */
static uint8_t MotionAxes(char op, int8_t *forward, int8_t *left, int8_t *yaw)
{
  *forward = 0; *left = 0; *yaw = 0;
  switch (op)
  {
    case 'F': *forward = 1; break;
    case 'B': *forward = -1; break;
    case 'J': *left = 1; break;
    case 'K': *left = -1; break;
    case 'Q': *yaw = 1; break;
    case 'E': *yaw = -1; break;
    case '1': *forward = 1; *yaw = 1; break;
    case '2': *forward = 1; *yaw = -1; break;
    case '3': *forward = -1; *yaw = 1; break;
    case '4': *forward = -1; *yaw = -1; break;
    case '5': *left = 1; *yaw = 1; break;
    case '6': *left = 1; *yaw = -1; break;
    case '7': *left = -1; *yaw = 1; break;
    case '8': *left = -1; *yaw = -1; break;
    case 'M': *forward = 1; *left = 1; break;
    case 'N': *forward = 1; *left = -1; break;
    case 'O': *forward = -1; *left = 1; break;
    case 'T': *forward = -1; *left = -1; break;
    case 'a': *forward = 1; *left = 1; *yaw = 1; break;
    case 'b': *forward = 1; *left = -1; *yaw = 1; break;
    case 'c': *forward = -1; *left = 1; *yaw = 1; break;
    case 'd': *forward = -1; *left = -1; *yaw = 1; break;
    case 'e': *forward = 1; *left = 1; *yaw = -1; break;
    case 'f': *forward = 1; *left = -1; *yaw = -1; break;
    case 'g': *forward = -1; *left = 1; *yaw = -1; break;
    case 'h': *forward = -1; *left = -1; *yaw = -1; break;
    default: return 0U;
  }
  return (uint8_t)((*forward != 0) + (*left != 0) + (*yaw != 0));
}

/**
 * @brief 把底盘前后、横向和偏航轴映射为左右履带的前后速度与差速。
 * @param[in] s 当前底盘方向与速度斜坡状态。
 * @param[out] left 左履带目标转速，rad/s，按底盘前进方向为正。
 * @param[out] right 右履带目标转速，rad/s，按底盘前进方向为正。
 */
static void TrackTargets(const SpeedTest *s, float *left, float *right)
{
  *left = 0.0f;
  *right = 0.0f;
  if (!(IsTranslation(s->state) || s->state == 'D')) return;

  const float speedScale = fminf(1.0f, s->rampMps / fmaxf(TARGET_MPS, 0.01f));
  const float forward = (float)s->forwardSign * speedScale;
  float turn = 0.0f;
  if (s->forwardSign != 0)
    turn = 0.5f * (float)(s->leftSign + s->yawSign) * speedScale;
  else if (s->yawSign != 0)
    turn = 0.5f * (float)s->yawSign * speedScale;

  *left = TRACK_ASSIST_MAX_RADPS * (forward - turn);
  *right = TRACK_ASSIST_MAX_RADPS * (forward + turn);
  *left = fmaxf(-TRACK_ASSIST_MAX_RADPS, fminf(TRACK_ASSIST_MAX_RADPS, *left));
  *right = fmaxf(-TRACK_ASSIST_MAX_RADPS, fminf(TRACK_ASSIST_MAX_RADPS, *right));
}

/** @brief 只允许保持一个同向运动轴并增减其他轴，同轴反向或完全换轴需先停车。 */
static bool MotionCompatible(char from, char to)
{
  int8_t fromForward, fromLeft, fromYaw, toForward, toLeft, toYaw;
  if (!MotionAxes(from, &fromForward, &fromLeft, &fromYaw) ||
      !MotionAxes(to, &toForward, &toLeft, &toYaw)) return false;
  if ((fromForward && toForward && fromForward != toForward) ||
      (fromLeft && toLeft && fromLeft != toLeft) ||
      (fromYaw && toYaw && fromYaw != toYaw)) return false;
  /* 共享同向轴时允许加减轴，例如 F→M（W→W+A）；完全换轴仍要求先松键。 */
  return (fromForward && toForward) || (fromLeft && toLeft) || (fromYaw && toYaw);
}


/** @brief 退出运动时清除四轮控制历史，撤销尚在等待的运动帧，随后补发零电流。 */
static void Stop(SpeedTest *s, const char *reason)
{
  if (strcmp(reason, "stop") != 0 && (s->legHold || LegAssist_IsBusy()))
    LegAssist_EStop((uint32_t)Mc02Can_TimeUs64());
  if (strcmp(reason, "stop") != 0) s->legHold = false;
  s->available = false;
  if (s->state == 'L') return;
  s->state = 'L';
  s->reason = reason;
  s->stillSince = 0U;
  s->zeros = STOP_FRAMES;
  s->rampMps = 0.0f;
  if (s->tx.Pending && s->nonzero) Mc02Can_Abort(&s->tx);
  for (unsigned i = 0; i < WHEEL_COUNT; ++i)
  {
    s->wheel[i].loop = (SpeedLoop){0};
    s->wheel[i].slowSince = 0U;
    s->wheel[i].reverseSince = 0U;
    s->wheel[i].overSince = 0U;
    s->target[i] = 0.0f;
    s->current[i] = 0;
  }
}


/**
 * @brief 在清零前复制触发轮的数据，随即走原有停机路径，串口格式化留到报告周期。
 * @param[in,out] s 板级任务持有的驱动状态。
 * @param[in] index 触发轮下标，0 至 3。
 * @param[in] reason 锁定原因，指向常量字符串。
 */
static void StopWheel(SpeedTest *s, unsigned index, const char *reason)
{
  if (s->state != 'L')
  {
    s->fault = (WheelFault){.id = index + 1U, .target = s->target[index],
                            .previousCmd = s->current[index], .sample = s->wheel[index].sample};
  }
  LegAssist_EStop((uint32_t)Mc02Can_TimeUs64());
  Stop(s, reason);
}


/**
 * @brief 按 CAN 时标确认滤波转速连续反向且幅值超过目标的 50%。
 * @param[in,out] w 当前轮的反馈和反向计时，同一帧重复检查不延长计时。
 * @param[in] ref 带安装方向的目标转子转速，rpm。
 * @return 反向达到停机条件时返回 true。
 */
static bool ReverseTrip(SpeedWheel *w, float ref)
{
  if (fabsf(ref) <= REVERSE_REF_RPM || w->filtered * ref >= -REVERSE_RATIO * ref * ref)
  {
    w->reverseSince = 0U;
    return false;
  }
  if (!w->reverseSince) w->reverseSince = w->stamp;
  return w->stamp - w->reverseSince >= REVERSE_HOLD_US;
}


/**
 * @brief 检查相邻两帧编码器最短计数差。沿用归档 mh_core 的 1 ms 和 32 计数余量。
 * @param[in] w 已保存上帧计数和本帧样本的轮位。
 * @param[in] interval 同轮两帧的接收时间差，µs，已排除超时。
 * @return 同时标、正好半圈或超出变化上界时返回 false。
 */
static bool AngleContinuous(const SpeedWheel *w, uint64_t interval)
{
  int delta = (int)w->sample.angle_raw - (int)w->lastAngle;
  if (delta > COUNTS_PER_REV / 2) delta -= COUNTS_PER_REV;
  if (delta < -COUNTS_PER_REV / 2) delta += COUNTS_PER_REV;
  const float bound = ((float)interval * 1e-6f + 0.001f) * TARGET_BOUND_RPM * (COUNTS_PER_REV / 60.0f) + 32.0f;
  return interval > 0U && fabsf((float)delta) < COUNTS_PER_REV / 2 && fabsf((float)delta) <= bound;
}


/**
 * @brief 每帧解码成功后检查原始反馈，按帧更新速度低通，异常时立即锁定。
 * @param[in,out] s 已写入本帧 sample 的驱动状态。
 * @param[in] index 反馈轮位下标，0 至 3。
 * @param[in] stamp 本帧的 CAN 接收时标，µs，已排除倒序。
 */
static void UpdateFeedback(SpeedTest *s, unsigned index, uint64_t stamp)
{
  SpeedWheel *w = &s->wheel[index];
  /* 首帧和断流后重新起算，重复轮询同一帧不改变滤波结果。 */
  const uint64_t interval = stamp - w->stamp;
  const bool gap = w->seen && interval > FRESH_US;
  const bool restart = !w->seen || gap;
  w->stamp = stamp;
  if (w->sample.angle_raw >= COUNTS_PER_REV || (!restart && !AngleContinuous(w, interval)))
  {
    w->seen = false;
    s->stillSince = 0U;
    StopWheel(s, index, "continuity");
    return;
  }
  if (w->sample.temp_c >= MAX_TEMP_C ||
      w->sample.rpm >= MAX_RPM || w->sample.rpm <= -MAX_RPM)
  {
    w->seen = false;
    s->stillSince = 0U;
    StopWheel(s, index, "wheel_limit");
    return;
  }
  w->lastAngle = w->sample.angle_raw;
  w->seen = true;
  if (restart) w->filtered = w->sample.rpm;
  else w->filtered += RPM_ALPHA * ((float)w->sample.rpm - w->filtered);

  /* 一轮可能取到多帧，不能让后续正常帧掩盖反转，也不能跨断流累计。 */
  if (restart) w->reverseSince = w->overSince = 0U;
  /* 任务先收帧再检查年龄，避免刚到的反馈掩盖两次轮询之间的断流。 */
  if (gap)
  {
    s->stillSince = 0U;
    if (s->state != 'L') Stop(s, "feedback");
  }
  if (s->state == 'L' || stamp < s->start) return;
  const float limit = s->state == 'D' ? BRAKE_LIMIT : CURRENT_LIMIT;
  if (fabsf((float)w->sample.current_raw) > limit + CURRENT_MARGIN)
  {
    if (!w->overSince) w->overSince = stamp;
    if (stamp - w->overSince >= OVERCURRENT_US) { StopWheel(s, index, "overcurrent"); return; }
  }
  else w->overSince = 0U;
  if (IsTranslation(s->state) && ReverseTrip(w, s->target[index]))
    StopWheel(s, index, "reverse");
}


/** @brief 从 CAN1 取一批反馈，错误角度、过温和超速即使只出现一帧也中断驱动。 */
static void ReadWheels(SpeedTest *s)
{
  Mc02CanFrame frame;
  for (unsigned n = 0; n < MC02_CAN_RXQ_SIZE; ++n)
  {
    if (!Mc02Can_TakeRxBus(MC02_CAN_BUS1, &frame)) break;
    const unsigned index = frame.id - MC02_CAN1_FB_FIRST_ID;
    if (index >= WHEEL_COUNT || frame.dlc != 8U) continue;
    SpeedWheel *w = &s->wheel[index];
    if (frame.rx_us < w->stamp || !Mc02Can_DecodeC620(frame.id, frame.data, &w->sample)) continue;
    UpdateFeedback(s, index, frame.rx_us);
  }
}


/** @brief 判定四轮同步、总线状态和任务间隔，只有连续静止且停机零帧已发完才允许解锁。 */
static bool Ready(SpeedTest *s, uint64_t now)
{
  uint64_t oldest = UINT64_MAX, newest = 0U;
  bool still = true;
  s->fresh = 0U;
  for (unsigned i = 0; i < WHEEL_COUNT; ++i)
  {
    const SpeedWheel *w = &s->wheel[i];
    if (w->seen && now - w->stamp <= FRESH_US) s->fresh |= 1U << i;
    if (w->stamp < oldest) oldest = w->stamp;
    if (w->stamp > newest) newest = w->stamp;
    if (w->sample.rpm > STILL_RPM || w->sample.rpm < -STILL_RPM) still = false;
  }

  if (s->legHold && now - s->lastCommand >= COMMAND_US)
  {
    s->legHold = false;
    LegAssist_Release((uint32_t)now);
  }

  const char *fault = NULL;
  if (now - s->lastStep > MAX_STEP_US) fault = "timing";
  else if (g_mc02_can_stats.bus_off[0] || g_mc02_can_stats.error_passive_active[0] ||
           g_mc02_can_stats.error_warning_active[0]) fault = "can";
  else if (s->fresh != 15U ||
           ((s->state == 'L' || s->state == 'A') && newest - oldest > SKEW_US)) fault = "feedback";
  else if (s->state == 'A' && !still) fault = "moving";
  else if ((s->state != 'L' || s->legHold) && now - s->lastCommand >= COMMAND_US) fault = "timeout";
  else if (s->state == 'D' && now - s->start >= BRAKE_US) fault = "brake_limit";
  else if (s->state == 'A' && now - s->start >= ARM_US) fault = "limit";

  if (fault && s->state != 'L') Stop(s, fault);
  if (s->state == 'D') return false; /* 停车使用独立的滤波停稳判据，由 Calculate 更新计时。 */
  if (!still || s->state != 'L' || s->zeros || fault)
  {
    s->stillSince = 0U;
    return false;
  }
  if (!s->stillSince) s->stillSince = now;
  return now - s->stillSince >= STILL_US;
}


/** @brief 对帧头至序号的六字节计算 CRC16，初值 0xFFFF，高位先行。 */
static uint16_t CommandCRC(const uint8_t *data)
{
  uint16_t crc = 0xFFFFU;
  for (unsigned i = 0; i < COMMAND_SIZE - 2U; ++i)
  {
    crc ^= (uint16_t)data[i] << 8;
    for (unsigned bit = 0; bit < 8U; ++bit)
      crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
  }
  return crc;
}


/**
 * @brief 校验回包，首次因时序拒收而锁定时先保存现场，再撤销序号。
 * @param[in,out] s 板级状态，packet 已通过 CRC 校验。
 * @param[in] id 回包中的 32 位报告序号。
 * @param[in] now 本轮板级任务的微秒时标。
 * @return 当前序号可用、匹配且未过期时返回真，由调用方消费。
 */
static bool CheckSequence(SpeedTest *s, uint32_t id, uint64_t now, unsigned *matched)
{
  const uint64_t reportAge = now - s->lastReport;
  uint64_t tokenAge = 0U;
  const char *reason;
  ReplyToken *entry = NULL;
  for (unsigned i = 0; i < TOKEN_SLOTS; ++i)
    if (s->replyTokens[i].valid && s->replyTokens[i].token == id)
    {
      entry = &s->replyTokens[i];
      *matched = i;
      break;
    }
  if (!entry) reason = "seq_token";
  else
  {
    tokenAge = now - entry->stamp;
    if (tokenAge >= REPLY_US) reason = "seq_expired";
    else if (!entry->available) reason = "seq_used";
    else return true;
  }

  if (s->state != 'L')
  {
    s->sequence = (SequenceFault){
      .received = id, .expected = s->token, .ageUs = (uint32_t)reportAge,
      .op = (uint8_t)(s->packet[1] & 0x7FU), .previousOp = s->previousOp,
      .available = entry ? entry->available : s->available, .valid = true
    };
  }
  Stop(s, reason);
  return false;
}


/**
 * @brief 每份报告只接受一次回包，急停和松键直接撤销当轮序号。
 * @param[in,out] s 板级状态，packet 存放完整 8 字节命令。
 * @param[in] now 本轮板级任务的微秒时标。
 * @param[in] ready 四轮反馈和静止条件是否允许解锁。
 */
static void Command(SpeedTest *s, uint64_t now, bool ready)
{
  const uint8_t *p = s->packet;
  const uint32_t id = ((uint32_t)p[2] << 24) | ((uint32_t)p[3] << 16) | ((uint32_t)p[4] << 8) | p[5];
  const uint8_t legAction = p[0] == 0xA6U ? LEG_ACTION_RAISE :
                           (p[0] == 0xA7U ? LEG_ACTION_LOWER : LEG_ACTION_NONE);
  const bool modernLegKeep = p[0] == 0xA8U || p[0] == 0xA6U || p[0] == 0xA7U;
  const bool shiftHeld = (p[1] & 0x80U) != 0U || p[1] == (uint8_t)'U';
  const char op = (char)(p[1] & 0x7FU);
  if (CommandCRC(p) != (uint16_t)((p[6] << 8) | p[7])) { Stop(s, "crc"); return; }
  if (legAction == LEG_ACTION_RAISE) s->legHold = true;
  else if (legAction == LEG_ACTION_LOWER) {
    s->legHold = false;
    LegAssist_Release((uint32_t)now);
  }
  if (op == 'X')
  {
    s->available = false;
    LegAssist_EStop((uint32_t)now);
    Stop(s, "stop");
    return;
  }
  /* 松键立即退出驱动。松键帧不刷新通信超时，减速期间仍需有效的 H 回包。 */
  if (op == 'R')
  {
    s->previousOp = (uint8_t)op;
    s->available = false;
    if (!modernLegKeep) {
      s->legHold = shiftHeld;
      if (!shiftHeld) LegAssist_Release((uint32_t)now);
    }
    if (!IsTranslation(s->state)) { Stop(s, "stop"); return; }
    if (s->tx.Pending && s->nonzero) Mc02Can_Abort(&s->tx);
    s->state = 'D';
    s->start = now;
    s->stillSince = 0U;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) s->wheel[i].loop = (SpeedLoop){0};
    return;
  }
  /* 松键已撤销本轮序号；同轮在途帧不得重新驱动，也不应把减速升级成序号故障。 */
  if (!s->available && id == s->token && s->previousOp == 'R') return;
  unsigned tokenSlot = 0U;
  if (!CheckSequence(s, id, now, &tokenSlot)) return;
  s->replyTokens[tokenSlot].available = false;
  s->previousOp = (uint8_t)op;
  if (id == s->token) s->available = false;
  ++s->replies;
  s->lastCommand = now;

  /* 最高位携带 Shift，低 7 位保留底盘操作符；兼容旧版单字节 U 请求。 */
  if (legAction == LEG_ACTION_NONE && !modernLegKeep) s->legHold = shiftHeld;
  if (op == 'U')
  {
    return;
  }

  if (op == 'P' && shiftHeld) return;
  if (op == 'P')
  {
    if (!modernLegKeep && legAction != LEG_ACTION_RAISE) {
      s->legHold = false;
      LegAssist_Release((uint32_t)now);
    }
    Stop(s, "stop");
    return;
  }
  if (s->state == 'L')
  {
    if (op == 'V' && ready)
    {
      s->state = 'A';
      s->zeroConfirmed = false;
      s->start = now;
      s->reason = "none";
      s->fault = (WheelFault){0};
      s->sequence = (SequenceFault){0};
    }
    return;
  }
  if ((s->state == 'A' || s->state == 'D') && op == 'H') return;
  if (IsTranslation(op) && ((s->state == 'A' && s->zeroConfirmed) ||
      (IsTranslation(s->state) && MotionCompatible(s->state, op))))
  {
    if (s->state == 'A') s->start = now;
    s->state = op;
    return;
  }
  Stop(s, "command");
}


/** @brief 每轮最多处理一环字节，按固定长度拼包，丢字节或意外数据均停止输出。 */
static void ReadCommands(SpeedTest *s, uint64_t now, bool ready)
{
  for (unsigned n = 0; n < 64U; ++n)
  {
    const int byte = Uart1Buffer_ReadByte();
    if (byte == -1) break;
    if (byte < 0 || (!s->used && byte != 0xA5 && byte != 0xA6 && byte != 0xA7 && byte != 0xA8))
    {
      s->used = 0U;
      Stop(s, "uart");
      continue;
    }
    s->packet[s->used++] = (uint8_t)byte;
    if (s->used == COMMAND_SIZE)
    {
      s->used = 0U;
      Command(s, now, ready);
    }
  }
}


/** @brief 将渐入或撤除比例限制在 0 到 1，越界时采用相应端点。 */
static float UnitRatio(float value)
{
  return fminf(1.0f, fmaxf(0.0f, value));
}


/**
 * @brief 按目标方向计算前馈与起步助力，返回带符号的 C620 电流指令 raw。
 * @param[in] ref 已包含电机安装符号的目标转子 rpm。
 * @param[in] rpm 滤波后的实际转子 rpm。
 */
static float FeedForward(float ref, float rpm)
{
  const float target = fabsf(ref);
  const float lag = copysignf(1.0f, ref) * (ref - rpm);
  const float rise = UnitRatio((target - FF_START_RPM) / (FF_FULL_RPM - FF_START_RPM));
  const float retain = UnitRatio((FF_OFF_RPM + lag) / (FF_OFF_RPM - FF_FADE_RPM));
  float raw = FF_RAW * rise * retain;
  if (target > FF_FULL_RPM && lag > BOOST_ERROR_RPM && fabsf(rpm) < BOOST_END_RPM)
    raw += BOOST_RAW * (1.0f - fabsf(rpm) / BOOST_END_RPM);
  return copysignf(raw, ref);
}


/**
 * @brief 单轮速度 PID，输出经过幅值和变化率限制的电流指令 raw。
 * @param[in,out] loop 本轮独有的积分、微分、死区及输出状态。
 * @param[in] ref 目标转子 rpm，方向与电调反馈一致。
 * @param[in] rpm 低通后的转子 rpm。
 * @param[in] dt 本次控制间隔，s，任务已检查上限。
 * @param[in] limit 本拍允许的电流指令绝对值，raw。
 */
static int16_t SpeedCurrent(SpeedLoop *loop, float ref, float rpm, float dt, float limit)
{
  const float error = ref - rpm;
  if (loop->dead) loop->dead = fabsf(error) <= DEAD_OUT_RPM;
  else loop->dead = fabsf(ref) < DEAD_IN_RPM && fabsf(error) < DEAD_IN_RPM;

  float request = 0.0f;
  if (loop->dead)
    Pid_Reset(&loop->pid);
  else
    request = Pid_Step(&loop->pid, &wheelSpeedPid, error, dt, FeedForward(ref, rpm), limit);

  const float step = SLEW_RAW_PER_S * dt;
  loop->output += fmaxf(-step, fminf(step, request - loop->output));
  loop->output = fmaxf(-limit, fminf(limit, loop->output));
  return (int16_t)lroundf(loop->output);
}


/**
 * @brief 按本拍限斜率后的输出与同轮滤波速度累计高电流堵转时间。
 * @param[in,out] s 板级任务持有的驱动状态，故障时保存快照并清零。
 * @param[in] index 轮位下标，0 至 3。
 * @param[in] limit 本拍驱动电流上限，raw。
 * @param[in] now 本次控制时刻，µs。
 * @return 该轮已触发停机时返回 true。
 */
static bool StallTrip(SpeedTest *s, unsigned index, float limit, uint64_t now)
{
  SpeedWheel *w = &s->wheel[index];
  if (fabsf((float)s->current[index]) < STALL_RATIO * limit || fabsf(w->filtered) >= STALL_RPM)
  {
    w->slowSince = 0U;
    return false;
  }
  if (!w->slowSince) w->slowSince = now;
  if (now - w->slowSince < STALL_US) return false;
  StopWheel(s, index, "stall");
  return true;
}


/** @brief 按驱动经过时间生成直行斜坡。松键后仅允许反向制动，停稳或超时清零。 */
static void Calculate(SpeedTest *s, uint64_t now)
{
  const float dt = (float)(now - s->lastStep) * 1e-6f;
  const bool braking = s->state == 'D';
  const float maxMps = fminf(TARGET_MPS, RIM_MAX_MPS);
  const float limit = braking ? BRAKE_LIMIT : CURRENT_LIMIT;
  if (braking)
    s->rampMps = copysignf(fmaxf(0.0f, fabsf(s->rampMps) - DECEL_MPS2 * dt), s->rampMps);
  else
  {
    const float mps = fminf(maxMps, ACCEL_MPS2 * ((float)(now - s->start) * 1e-6f));
    const uint8_t activeAxes = MotionAxes(s->state, &s->forwardSign, &s->leftSign, &s->yawSign);
    if (!activeAxes) { Stop(s, "command"); return; }
    s->lateral = s->leftSign != 0;
    s->rotating = s->yawSign != 0;
    s->rampMps = mps;
  }
  const float turnRadius = 0.5f * (HeavyWheel_Geometry.WheelbaseM + HeavyWheel_Geometry.TrackWidthM);
  const uint8_t activeAxes = (uint8_t)((s->forwardSign != 0) + (s->leftSign != 0) + (s->yawSign != 0));
  const float axisMps = s->rampMps / (activeAxes ? activeAxes : 1U);
  const ChassisVelocity_TypeDef speed = {
    .ForwardMps = (float)s->forwardSign * axisMps,
    .LeftMps = (float)s->leftSign * axisMps,
    .YawRadps = (float)s->yawSign * axisMps / turnRadius
  };
  if (!HeavyWheel_InverseRPM(&speed, s->target)) { Stop(s, "kinematics"); return; }

  bool settled = s->rampMps == 0.0f;
  for (unsigned i = 0; i < WHEEL_COUNT; ++i)
  {
    SpeedWheel *w = &s->wheel[i];
    s->target[i] = fmaxf(-TARGET_BOUND_RPM, fminf(TARGET_BOUND_RPM, s->target[i]));
    if (w->sample.temp_c >= DERATE_TEMP_C) s->target[i] *= 0.5f;
    const float ref = s->target[i];
    if (braking)
    {
      if (fabsf(w->filtered) >= SETTLE_RPM) settled = false;
      /* 仅在实测超出减速给定时施加制动，不追赶给定，不带着积分越过零速。 */
      if (fabsf(w->filtered) < SETTLE_RPM || fabsf(w->filtered) <= fabsf(ref) ||
          w->filtered * w->sample.rpm <= 0.0f)
      {
        w->loop = (SpeedLoop){0};
        s->current[i] = 0;
        continue;
      }
      const float brakeRef = copysignf(fabsf(ref), w->filtered);
      s->current[i] = SpeedCurrent(&w->loop, brakeRef, w->filtered, dt, limit);
      if ((float)s->current[i] * w->sample.rpm >= 0.0f)
      {
        w->loop = (SpeedLoop){0};
        s->current[i] = 0;
      }
      continue;
    }
    if (ReverseTrip(w, ref)) { StopWheel(s, i, "reverse"); return; }
    s->current[i] = SpeedCurrent(&w->loop, ref, w->filtered, dt, limit);
    if (StallTrip(s, i, limit, now)) return;
  }
  if (!braking || !settled) s->stillSince = 0U;
  else if (!s->stillSince) s->stillSince = now;
  else if (now - s->stillSince >= SETTLE_US) Stop(s, "stop");
}


/** @brief 核对上一帧发送结果，失败撤销使能，停机零帧只按成功事件计数。 */
static void CheckTx(SpeedTest *s)
{
  if (!s->waiting || s->tx.Pending) return;
  s->waiting = false;
  if (s->tx.Flags != FDCAN_TX_EVENT) Stop(s, "tx");
  else if (!s->nonzero)
  {
    if (s->state == 'A') s->zeroConfirmed = true;
    if (s->zeros) --s->zeros;
  }
}


/** @brief 只向板1 CAN1 提交四轮组帧。上电锁定且没有驱动过时不发送。 */
static void SendWheels(SpeedTest *s)
{
  if (s->waiting || (s->state == 'L' && !s->zeros)) return;
  uint8_t data[8];
  Mc02Can_EncodeC620Group(s->current, data);
  if (Mc02Can_SendRequest(MC02_CAN_BUS1, MC02_CAN1_GROUP_1_4_ID, 8U, data, &s->tx) != HAL_OK)
  {
    Stop(s, "submit");
    return;
  }
  s->waiting = true;
  s->nonzero = IsTranslation(s->state) || s->state == 'D';
}


/**
 * @brief 每 20 ms 提交一行报告，仅序号故障锁定时追加拒收快照。
 * @param[in,out] s 板级状态，生成新序号并清除本轮操作记录。
 * @param[in] now 生成报告的板端时刻，µs。
 * @param[in] ready 当前是否满足解锁条件。
 */
static void Report(SpeedTest *s, uint64_t now, bool ready)
{
  char line[320];
  const WheelFault *fault = &s->fault;
  LegAssistDiagnostics legDiag;
  LegAssist_GetDiagnostics((uint32_t)now, &legDiag);
  s->lastReport = now;
  s->token = (uint32_t)now;
  s->previousOp = 0U;
  s->available = false;
  ReplyToken *entry = &s->replyTokens[s->nextReplyToken];
  *entry = (ReplyToken){.token = s->token, .stamp = now, .valid = true, .available = true};
  s->nextReplyToken = (s->nextReplyToken + 1U) % TOKEN_SLOTS;
  int n = snprintf(line, sizeof line, "SPEED5,%lu,%lu,%c,%s,%u,%u,%u",
      (unsigned long)s->token, (unsigned long)s->replies, s->state, s->reason,
      (unsigned)(ready && s->state == 'L'), s->fresh, s->zeros);
  if (n < 0 || (size_t)n >= sizeof line) return;
  size_t used = (size_t)n;
  for (unsigned i = 0; i < WHEEL_COUNT; ++i)
  {
    const Mc02C620Feedback *w = &s->wheel[i].sample;
    n = snprintf(line + used, sizeof line - used, ",%d,%d,%d,%d,%u",
        (int)lroundf(s->target[i]), (int)w->rpm, (int)s->current[i],
        (int)w->current_raw, (unsigned)w->temp_c);
    if (n < 0 || (size_t)n >= sizeof line - used) return;
    used += (size_t)n;
  }
  n = snprintf(line + used, sizeof line - used, ",%u,%d,%d,%d,%d,%u",
      fault->id, (int)lroundf(fault->target), (int)fault->sample.rpm, (int)fault->previousCmd,
      (int)fault->sample.current_raw, (unsigned)fault->sample.temp_c);
  if (n < 0 || (size_t)n >= sizeof line - used) return;
  used += (size_t)n;

  if (s->sequence.valid)
  {
    const SequenceFault *seq = &s->sequence;
    n = snprintf(line + used, sizeof line - used, ",%lu,%lu,%u,%lu,%u,%u",
        (unsigned long)seq->received, (unsigned long)seq->expected, (unsigned)seq->available,
        (unsigned long)seq->ageUs, (unsigned)seq->op, (unsigned)seq->previousOp);
    if (n < 0 || (size_t)n >= sizeof line - used) return;
    used += (size_t)n;
  }

  n = snprintf(line + used, sizeof line - used,
      ",%u,%u,%u,%u,%u,%d,%d,%d,%d,%u,%u,%u",
      (unsigned)legDiag.coreState, (unsigned)legDiag.fault, (unsigned)legDiag.legFreshMask,
      (unsigned)legDiag.legStatus[0], (unsigned)legDiag.legStatus[1],
      (int)legDiag.legX_mrad[0], (int)legDiag.legX_mrad[1],
      (int)legDiag.legTorque_cNm[0], (int)legDiag.legTorque_cNm[1],
      (unsigned)legDiag.trackFreshMask, (unsigned)legDiag.trackStatus[0],
      (unsigned)legDiag.trackStatus[1]);
  if (n < 0 || (size_t)n >= sizeof line - used) return;
  used += (size_t)n;

  /* 旧日志中 64 字节整行后回包计数停滞。计入 CRLF，整倍数时补一个尾随空格。 */
  const bool pad = (used + 2U) % 64U == 0U;
  Uart1Buffer_Printf("%s%s\r\n", line, pad ? " " : "");
  s->available = true;
}


/** @brief 生成的 main 传入三路句柄后绑定公共驱动，上电锁定，不启动遥控、IMU、加热或板间服务。 */
HAL_StatusTypeDef ChassisSpeed_Init(FDCAN_HandleTypeDef *can1, FDCAN_HandleTypeDef *can2,
                                  FDCAN_HandleTypeDef *can3)
{
  if (test.initialized || Mc02Can_Init(can1, can2, can3) != HAL_OK) return HAL_ERROR;
  Uart1Buffer_Init();
  LegAssist_Init();
  test = (SpeedTest){.initialized = true, .state = 'L', .reason = "boot"};
  return HAL_OK;
}


/** @brief defaultTask 每轮先取反馈并检查上一笔发送，再处理电脑命令、计算速度环和提交输出。 */
void ChassisSpeed_Poll(void)
{
  SpeedTest *s = &test;
  if (!s->initialized) return;
  Mc02Can_Poll();
  ReadWheels(s);
  const uint64_t now = Mc02Can_TimeUs64();
  CheckTx(s);
  const bool ready = Ready(s, now);
  ReadCommands(s, now, ready);
  float leftTrackTargetRadps, rightTrackTargetRadps;
  TrackTargets(s, &leftTrackTargetRadps, &rightTrackTargetRadps);
  LegAssist_Poll(s->legHold, leftTrackTargetRadps, rightTrackTargetRadps, (uint32_t)now);
  if (IsTranslation(s->state) || s->state == 'D') Calculate(s, now);
  SendWheels(s);
  s->lastStep = now;
  if (now - s->lastReport >= REPORT_US) Report(s, now, ready);
  Uart1Buffer_Poll();
}
