/** @file test_chassis_speed.c @brief 用正式速度环代码验证板1电脑驱动状态与控制保护。 */
#include "HostTrace.h"
#include "Mc02CanBus.h"
#include "HeavyWheel.h"
#include "classic/LegAssistCore.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static uint8_t commandBytes[8];
static unsigned commandCount;
static char uartText[2048];
static size_t uartUsed;

/** @brief 测试桩向正式解析入口提供一个电脑发来的完整命令字节。 */
int Uart1Buffer_ReadByte(void) { return commandCount ? commandBytes[8U - commandCount--] : -1; }
/** @brief 测试桩记录正式板级代码排入 USART1 的诊断文本。 */
void Uart1Buffer_Printf(const char *format, ...)
{
  va_list args;
  va_start(args, format);
  int n = vsnprintf(uartText + uartUsed, sizeof uartText - uartUsed, format, args);
  va_end(args);
  if (n > 0) uartUsed += (size_t)n < sizeof uartText - uartUsed ? (size_t)n : sizeof uartText - uartUsed - 1U;
}
/** @brief 测试桩清空串口发送状态。 */
void Uart1Buffer_Init(void) { uartUsed = 0U; }
/** @brief 测试桩不执行物理串口中断。 */
void Uart1Buffer_Poll(void) {}
/** @brief 测试桩忽略实际 USART 中断向量。 */
void USART1_IRQHandler(void) {}

/** @brief 按板端协议生成 CRC16，覆盖六字节操作和报告序号。 */
static uint16_t Crc(const uint8_t *p)
{
  uint16_t crc = 0xFFFFU;
  for (unsigned i = 0; i < 6U; ++i) {
    crc ^= (uint16_t)p[i] << 8;
    for (unsigned b = 0; b < 8U; ++b) crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
  }
  return crc;
}

#include "classic/ChassisSpeed.c"

/**
 * @brief 只填写 8 字节命令，不改写板端报告状态。
 * @param[out] s 写入测试实例的 packet。
 * @param[in] op 面板操作字符。
 * @param[in] token 回包所带的报告序号。
 */
static void PrepareCommand(SpeedTest *s, char op, uint32_t token)
{
  s->packet[0] = 0xA5U; s->packet[1] = (uint8_t)op;
  s->packet[2] = token >> 24; s->packet[3] = token >> 16; s->packet[4] = token >> 8; s->packet[5] = token;
  const uint16_t crc = Crc(s->packet);
  s->packet[6] = crc >> 8; s->packet[7] = crc;
}


/**
 * @brief 模拟新报告发出 1 ms 后处理电脑命令。
 * @param[in,out] s 被测驱动状态。
 * @param[in] now 处理时刻，µs。
 * @param[in] ready 解锁条件是否满足。
 * @param[in] op 电脑命令字符。
 * @param[in] token 新报告和回包共用的序号。
 */
static void SendCommand(SpeedTest *s, uint64_t now, bool ready, char op, uint32_t token)
{
  PrepareCommand(s, op, token);
  s->token = token; s->available = true; s->lastReport = now - 1000U;
  s->replyTokens[0] = (ReplyToken){.token = token, .stamp = s->lastReport, .valid = true, .available = true};
  s->nextReplyToken = 1U;
  s->previousOp = 0U;
  Command(s, now, ready);
}


/** @brief 三类回包拒绝保留现场，20 ms 报告周期与 60 ms 回包窗口分开测试。 */
static void TestSequenceDiagnostics(void)
{
  HOST_STEP("分别识别重复消费、序号错位及 20 ms 报告边界");
  SpeedTest used = {.state='F', .reason="none"};
  Report(&used, 1000000U, false);
  PrepareCommand(&used, 'F', used.token);
  Command(&used, 1001000U, false);
  PrepareCommand(&used, 'P', used.token);
  Command(&used, 1002000U, false);
  HOST_ASSERT(used.state == 'L' && !strcmp(used.reason, "seq_used"));
  HOST_ASSERT(!used.sequence.available && used.sequence.previousOp == 'F' && used.replies == 1U);
  Uart1Buffer_Init();
  Report(&used, 1040000U, false);
  fputs(uartText, stdout);

  HOST_STEP("报告换号后仍接受 60 ms 窗口内未消费的上一轮序号");
  SpeedTest mismatch = {.state='Q', .reason="none", .replies=582U};
  Uart1Buffer_Init();
  Report(&mismatch, 29144145U, false);
  const uint32_t olderToken = mismatch.token;
  Report(&mismatch, 29165144U, false);
  PrepareCommand(&mismatch, 'Q', olderToken);
  Command(&mismatch, 29166144U, false);
  HOST_ASSERT(mismatch.state == 'Q' && mismatch.replies == 583U);
  HOST_ASSERT(!mismatch.replyTokens[0].available && mismatch.available);
  PrepareCommand(&mismatch, 'Q', olderToken);
  Command(&mismatch, 29167144U, false);
  HOST_ASSERT(mismatch.state == 'L' && !strcmp(mismatch.reason, "seq_used"));
  HOST_ASSERT(mismatch.sequence.valid && !mismatch.sequence.available && mismatch.replies == 583U);
  Uart1Buffer_Init();
  Report(&mismatch, 29226138U, false);
  fputs(uartText, stdout);

  HOST_STEP("松键 R 撤销当轮序号，随后 P 被安全丢弃");
  SpeedTest released = {.state='F', .reason="none"};
  Report(&released, 9951151U, false);
  PrepareCommand(&released, 'R', 0U);
  Command(&released, 9952151U, false);
  HOST_ASSERT(released.state == 'D' && !released.available);
  PrepareCommand(&released, 'P', released.token);
  Command(&released, 9963351U, false);
  HOST_ASSERT(released.state == 'D' && !strcmp(released.reason, "none"));
  HOST_ASSERT(released.sequence.valid == false && !released.available);
  Uart1Buffer_Init();
  Report(&released, 9992138U, false);
  PrepareCommand(&released, 'H', released.token);
  Command(&released, 9993138U, false);
  HOST_ASSERT(released.state == 'D' && released.available == false);
  HOST_ASSERT(released.replies == 1U);

  SpeedTest boundary = {.state='F', .reason="none", .available=true, .token=1000U, .lastReport=1000U};
  boundary.replyTokens[0] = (ReplyToken){.token=1000U, .stamp=1000U, .valid=true, .available=true};
  PrepareCommand(&boundary, 'F', 1000U);
  Command(&boundary, 1000U + REPORT_US, false);
  HOST_ASSERT(boundary.state == 'F' && boundary.replies == 1U && !boundary.sequence.valid);
  SpeedTest expired = {.state='F', .reason="none", .available=true, .token=1000U, .lastReport=1000U};
  expired.replyTokens[0] = (ReplyToken){.token=1000U, .stamp=1000U, .valid=true, .available=true};
  PrepareCommand(&expired, 'F', 1000U);
  Command(&expired, 1000U + REPLY_US, false);
  HOST_ASSERT(expired.state == 'L' && !strcmp(expired.reason, "seq_expired"));
  HOST_ASSERT(expired.sequence.ageUs == REPLY_US && expired.replies == 0U);
  Uart1Buffer_Init();
}

/** @brief 验证独立腿部请求保留现有底盘运动，收腿请求不改变方向状态。 */
static void TestShiftLegAssist(void)
{
  HOST_STEP("下箭头抬腿与上箭头收腿保持麦轮方向状态");
  SpeedTest s = {.state='F', .reason="none"};
  SendCommand(&s, 2000000U, false, 'U', 10U);
  HOST_ASSERT(s.legHold && s.state == 'F');
  SendCommand(&s, 2020000U, false, 'F', 11U);
  HOST_ASSERT(!s.legHold && s.state == 'F');

  float leftTrack, rightTrack;
  SpeedTest straight = {.state='F', .forwardSign=1, .rampMps=TARGET_MPS};
  TrackTargets(&straight, &leftTrack, &rightTrack);
  HOST_ASSERT(fabsf(leftTrack - 1.5f) < 1e-5f && fabsf(rightTrack - 1.5f) < 1e-5f);
  straight.state = 'B'; straight.forwardSign = -1;
  TrackTargets(&straight, &leftTrack, &rightTrack);
  HOST_ASSERT(fabsf(leftTrack + 1.5f) < 1e-5f && fabsf(rightTrack + 1.5f) < 1e-5f);
  straight.state = 'Q'; straight.forwardSign = 0; straight.yawSign = 1;
  TrackTargets(&straight, &leftTrack, &rightTrack);
  HOST_ASSERT(fabsf(leftTrack + 0.75f) < 1e-5f && fabsf(rightTrack - 0.75f) < 1e-5f);
  straight.state = 'E'; straight.yawSign = -1;
  TrackTargets(&straight, &leftTrack, &rightTrack);
  HOST_ASSERT(fabsf(leftTrack - 0.75f) < 1e-5f && fabsf(rightTrack + 0.75f) < 1e-5f);
  straight.state = 'J'; straight.leftSign = 1; straight.yawSign = 0;
  TrackTargets(&straight, &leftTrack, &rightTrack);
  HOST_ASSERT(leftTrack == 0.0f && rightTrack == 0.0f);
  straight.state = 'K'; straight.leftSign = -1;
  TrackTargets(&straight, &leftTrack, &rightTrack);
  HOST_ASSERT(leftTrack == 0.0f && rightTrack == 0.0f);

  SpeedTest diagonal = {.state='M', .forwardSign=1, .leftSign=1, .rampMps=TARGET_MPS};
  TrackTargets(&diagonal, &leftTrack, &rightTrack);
  HOST_ASSERT(fabsf(leftTrack - 0.75f) < 1e-5f && fabsf(rightTrack - 1.5f) < 1e-5f);
  diagonal.state = 'N'; diagonal.leftSign = -1;
  TrackTargets(&diagonal, &leftTrack, &rightTrack);
  HOST_ASSERT(fabsf(leftTrack - 1.5f) < 1e-5f && fabsf(rightTrack - 0.75f) < 1e-5f);
  diagonal.state = 'O'; diagonal.forwardSign = -1; diagonal.leftSign = 1;
  TrackTargets(&diagonal, &leftTrack, &rightTrack);
  HOST_ASSERT(fabsf(leftTrack + 1.5f) < 1e-5f && fabsf(rightTrack + 0.75f) < 1e-5f);
  diagonal.state = 'T'; diagonal.leftSign = -1;
  TrackTargets(&diagonal, &leftTrack, &rightTrack);
  HOST_ASSERT(fabsf(leftTrack + 0.75f) < 1e-5f && fabsf(rightTrack + 1.5f) < 1e-5f);
  diagonal.state = 'J'; diagonal.forwardSign = 0; diagonal.leftSign = 1;
  TrackTargets(&diagonal, &leftTrack, &rightTrack);
  HOST_ASSERT(leftTrack == 0.0f && rightTrack == 0.0f);
  diagonal.state = 'Q'; diagonal.leftSign = 0; diagonal.yawSign = 1;
  TrackTargets(&diagonal, &leftTrack, &rightTrack);
  HOST_ASSERT(fabsf(leftTrack + 0.75f) < 1e-5f && fabsf(rightTrack - 0.75f) < 1e-5f);
  SpeedTest combined = {.state='F', .reason="none"};
  SendCommand(&combined, 2040000U, false, (char)(0x80U | (uint8_t)'M'), 12U);
  HOST_ASSERT(combined.legHold && combined.state == 'M');
  SendCommand(&combined, 2060000U, false, (char)(0x80U | (uint8_t)'R'), 13U);
  HOST_ASSERT(combined.legHold && combined.state == 'D');
  SpeedTest legOnly = {.state='L', .reason="boot"};
  SendCommand(&legOnly, 2080000U, false, (char)(0x80U | (uint8_t)'P'), 14U);
  HOST_ASSERT(legOnly.legHold && legOnly.state == 'L');
  SendCommand(&legOnly, 2100000U, false, 'P', 15U);
  HOST_ASSERT(!legOnly.legHold && legOnly.state == 'L');

  LpCore legs;
  lp_init(&legs);
  HOST_ASSERT(LP_TORQUE_LIMIT_DEFAULT_NM == 25.0f && LP_TORQUE_LIMIT_MAX_NM == 25.0f);
  HOST_ASSERT(lp_start(&legs, 7U, 25.0f, 2999000U) && legs.torque_limit_nm == 25.0f);
  legs.state = LP_ST_HOLD;
  legs.hold_requested = true;
  legs.x_ref = 0.2f;
  legs.x_target_rad = 0.6981317f;
  legs.torque_limit_nm = 25.0f;
  legs.last_tick_us = 3000000U;
  for (unsigned side = 0U; side < LP_AXES; ++side)
  {
    legs.leg[side].valid = true;
    legs.leg[side].x_rad = 0.2f;
    legs.leg[side].status = 1U;
    legs.leg[side].last_fb_us = 3000000U;
  }
  lp_tick(&legs, 3001000U);
  HOST_ASSERT(legs.state == LP_ST_HOLD);
  lp_request_stop(&legs, 3002000U);
  HOST_ASSERT(legs.state == LP_ST_LOWER && legs.lower_target == 0.0f);
  legs.leg[0].x_rad = 0.08f;
  legs.leg[1].x_rad = 0.10f;
  HOST_ASSERT(lp_resume_raise(&legs, 3003000U));
  HOST_ASSERT(legs.state == LP_ST_EXTEND && fabsf(legs.x_ref - 0.09f) < 1e-5f &&
              legs.hold_requested && legs.v_ref == 0.0f);

  LpCore alreadyEnabled;
  lp_init(&alreadyEnabled);
  HOST_ASSERT(lp_start(&alreadyEnabled, 7U, 25.0f, 4000000U));
  lp_feedback(&alreadyEnabled, 0U, LP_LEFT_HOME_RAW, 0.0f, 0.0f, 1U, 20U, 20U,
              4001000U, 4001000U);
  lp_feedback(&alreadyEnabled, 1U, LP_RIGHT_HOME_RAW, 0.0f, 0.0f, 1U, 20U, 20U,
              4001000U, 4001000U);
  lp_tick(&alreadyEnabled, 4002000U);
  HOST_ASSERT(alreadyEnabled.state == LP_ST_PRELOAD && alreadyEnabled.fault == LP_FAULT_NONE);
}

/** @brief 核对解锁等待零帧、方向许可、方向反转保护、命令失联和强制停止。 */
static void TestCommandFlow(void)
{
  HOST_STEP("电脑回包先确认零电流，再允许按住持续驱动");
  SpeedTest s = {.state='L', .reason="boot", .zeros=0U};
  const uint8_t crcVector[6] = {0xA5U, 'A', 0x12U, 0x34U, 0x56U, 0x78U};
  HOST_ASSERT(CommandCRC(crcVector) == 0xA32CU);
  SendCommand(&s, 960000U, true, 'A', 10U);
  HOST_ASSERT(s.state == 'L');
  SendCommand(&s, 1000000U, true, 'V', 11U);
  HOST_ASSERT(s.state == 'A' && !s.zeroConfirmed);
  SendCommand(&s, 1040000U, true, 'F', 12U);
  HOST_ASSERT(s.state == 'L' && strcmp(s.reason, "command") == 0);
  s.state = 'A'; s.zeroConfirmed = true;
  SendCommand(&s, 1080000U, true, 'F', 13U);
  HOST_ASSERT(s.state == 'F' && s.target[0] == 0.0f);
  SendCommand(&s, 1120000U, true, 'B', 14U);
  HOST_ASSERT(s.state == 'L' && strcmp(s.reason, "command") == 0 && s.zeros == STOP_FRAMES);
  HOST_STEP("持续按住超过 3 秒仍运行，串口停止立即锁定并请求补发零帧");
  s.state='F'; s.start=1000000U; s.lastCommand=3990000U; s.lastStep=3999000U;
  for (unsigned i=0;i<WHEEL_COUNT;++i) { s.wheel[i].seen=true; s.wheel[i].stamp=4000000U; }
  HOST_ASSERT(!Ready(&s, 4000000U));
  HOST_ASSERT(s.state == 'F');
  s.state='B'; s.lastCommand=1000000U; s.lastStep=1099000U;
  for (unsigned i=0;i<WHEEL_COUNT;++i) s.wheel[i].stamp=1100000U;
  HOST_ASSERT(!Ready(&s, 1100000U));
  HOST_ASSERT(s.state == 'L' && strcmp(s.reason, "timeout") == 0);
  s.state='F'; s.available=true;
  SendCommand(&s, 1200000U, false, 'X', 0U);
  HOST_ASSERT(s.state == 'L' && !s.available && strcmp(s.reason, "stop") == 0);
}

/** @brief 验证左右平移的独立轮向、限时和沿原轴减速。 */
static void TestTranslation(void)
{
  HOST_STEP("左右平移持续超过 3 秒，松开时沿原轴减速");
  for (unsigned i = 0; i < 2U; ++i)
  {
    SpeedTest s = {.state = 'A', .zeroConfirmed = true};
    char op = i ? 'K' : 'J';
    SendCommand(&s, 1000000U, false, op, 1U);
    HOST_ASSERT(s.state == op);
    s.lastStep = 2999000U;
    Calculate(&s, 3000000U);
    int sign = i ? -1 : 1;
    HOST_ASSERT(lroundf(s.target[0]) == -1027 * sign && lroundf(s.target[1]) == -1027 * sign);
    HOST_ASSERT(lroundf(s.target[2]) == 1027 * sign && lroundf(s.target[3]) == 1027 * sign);
    SpeedTest held = s;
    held.lastCommand = 3990000U;
    held.lastStep = 3999000U;
    for (unsigned n = 0; n < WHEEL_COUNT; ++n)
    {
      held.wheel[n].seen = true;
      held.wheel[n].stamp = 4000000U;
    }
    HOST_ASSERT(!Ready(&held, 4000000U) && held.state == op);
    SpeedTest conflict = s;
    SendCommand(&conflict, 3001000U, false, 'F', 2U);
    HOST_ASSERT(conflict.state == 'L');
    SendCommand(&s, 3001000U, false, 'R', 2U);
    s.lastStep = 3001000U;
    Calculate(&s, 3002000U);
    HOST_ASSERT(s.state == 'D' && s.lateral && s.target[0] == s.target[1]);
    HOST_ASSERT(s.target[0] * sign < 0 && fabsf(s.target[0]) < 1027.0f);
  }
  HOST_STEP("左旋和右旋使用纯偏航逆解，四轮符号相反且松键沿原轴制动");
  for (unsigned i = 0; i < 2U; ++i)
  {
    SpeedTest s = {.state = 'A', .zeroConfirmed = true};
    char op = i ? 'E' : 'Q';
    SendCommand(&s, 1000000U, false, op, 1U);
    HOST_ASSERT(s.state == op);
    s.lastStep = 2999000U;
    Calculate(&s, 3000000U);
    int sign = i ? 1 : -1;
    for (unsigned wheel = 0; wheel < WHEEL_COUNT; ++wheel)
      HOST_ASSERT(lroundf(s.target[wheel]) == sign * 1027);
    SendCommand(&s, 3001000U, false, 'R', 2U);
    s.lastStep = 3001000U;
    Calculate(&s, 3002000U);
    HOST_ASSERT(s.state == 'D' && s.rotating && !s.lateral);
  }
  HOST_STEP("平移键与旋转键可组合，八种方向轮速不超过单轴目标，松开单键保留另一轴");
  for (unsigned i = 0; i < 8U; ++i)
  {
    SpeedTest s = {.state = 'A', .zeroConfirmed = true};
    const char op = (char)('1' + i);
    SendCommand(&s, 1000000U, false, op, 1U);
    HOST_ASSERT(s.state == op);
    s.start = 1000000U;
    s.lastStep = 2999000U;
    Calculate(&s, 3000000U);
    HOST_ASSERT(s.rotating && s.lateral == (i >= 4U));
    bool nonzero = false;
    for (unsigned wheel = 0; wheel < WHEEL_COUNT; ++wheel)
    {
      if (fabsf(s.target[wheel]) > 0.1f) nonzero = true;
      HOST_ASSERT(fabsf(s.target[wheel]) <= 2079.0f);
    }
    HOST_ASSERT(nonzero);
    const char singleAxis = i < 2U ? 'F' : i < 4U ? 'B' : i < 6U ? 'J' : 'K';
    SendCommand(&s, 3001000U, false, singleAxis, 2U);
    HOST_ASSERT(s.state == singleAxis);
    SendCommand(&s, 3041000U, false, (char)('1' + (i ^ 2U)), 3U);
    HOST_ASSERT(s.state == 'L' && !strcmp(s.reason, "command"));
  }
  HOST_STEP("直行可平滑增加同向横移分量，四种斜向操作码正确映射轴向");
  static const char diagonalOps[4] = {'M', 'N', 'O', 'T'};
  static const int8_t forwardSigns[4] = {1, 1, -1, -1};
  static const int8_t leftSigns[4] = {1, -1, 1, -1};
  for (unsigned i = 0; i < 4U; ++i)
  {
    SpeedTest diagonal = {.state = i < 2U ? 'F' : 'B', .start = 1000000U};
    SendCommand(&diagonal, 3001000U, false, diagonalOps[i], 2U);
    HOST_ASSERT(diagonal.state == diagonalOps[i]);
    diagonal.lastStep = 3001000U;
    Calculate(&diagonal, 3002000U);
    HOST_ASSERT(diagonal.forwardSign == forwardSigns[i] && diagonal.leftSign == leftSigns[i]);
    HOST_ASSERT(diagonal.yawSign == 0 && diagonal.lateral && !diagonal.rotating);
    bool diagonalTarget = false;
    for (unsigned wheel = 0; wheel < WHEEL_COUNT; ++wheel)
      if (fabsf(diagonal.target[wheel]) > 0.1f) diagonalTarget = true;
    HOST_ASSERT(diagonalTarget);
  }
  HOST_STEP("斜向平移同时叠加左右旋，八种三轴操作码正确解码");
  static const char diagonalYawOps[8] = {'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h'};
  static const int8_t diagonalForward[8] = {1, 1, -1, -1, 1, 1, -1, -1};
  static const int8_t diagonalLeft[8] = {1, -1, 1, -1, 1, -1, 1, -1};
  static const int8_t diagonalYaw[8] = {1, 1, 1, 1, -1, -1, -1, -1};
  for (unsigned i = 0; i < 8U; ++i)
  {
    SpeedTest combined = {.state = 'A', .zeroConfirmed = true, .start = 1000000U};
    SendCommand(&combined, 1000000U, false, diagonalYawOps[i], 1U);
    HOST_ASSERT(combined.state == diagonalYawOps[i]);
    combined.lastStep = 2999000U;
    Calculate(&combined, 3000000U);
    HOST_ASSERT(combined.forwardSign == diagonalForward[i]);
    HOST_ASSERT(combined.leftSign == diagonalLeft[i]);
    HOST_ASSERT(combined.yawSign == diagonalYaw[i]);
    HOST_ASSERT(combined.lateral && combined.rotating);
    for (unsigned wheel = 0; wheel < WHEEL_COUNT; ++wheel)
      HOST_ASSERT(fabsf(combined.target[wheel]) <= 2079.0f);
  }
  HOST_STEP("前进时左旋切右旋必须经直行桥接，并由状态确认后切换");
  SpeedTest turn = {.state = '1'};
  SendCommand(&turn, 4001000U, false, 'F', 2U);
  HOST_ASSERT(turn.state == 'F');
  SendCommand(&turn, 4021000U, false, '2', 3U);
  HOST_ASSERT(turn.state == '2');
}


/** @brief 验证零电流 TX Event 才能解锁，以及发送失败重新锁定。 */
static void TestTxResult(void)
{
  HOST_STEP("解锁前必须收到零电流帧 TX Event");
  SpeedTest s = {.state='A', .waiting=true, .nonzero=false, .zeros=3U};
  s.tx.Pending = 0U; s.tx.Flags = FDCAN_TX_EVENT;
  CheckTx(&s);
  HOST_ASSERT(s.zeroConfirmed && s.zeros == 2U && s.state == 'A');
  HOST_STEP("CAN 发送失败后退出驱动并重新请求停止帧");
  s.state='F'; s.waiting=true; s.nonzero=true; s.zeros=0U;
  s.tx.Pending=0U; s.tx.Flags=0U;
  CheckTx(&s);
  HOST_ASSERT(s.state == 'L' && s.zeros == STOP_FRAMES && strcmp(s.reason, "tx") == 0);
}

/** @brief 通过正式 CAN 接收队列检查转速低通、断流重置和瞬时硬保护。 */
static void TestFeedback(void)
{
  HOST_STEP("CAN1 首帧直接采信，每个新反馈滤波一次，断流后首帧重新起算");
  static HostCanPort ports[3];
  for (unsigned i = 0; i < 3; ++i)
  {
    FDCAN_HandleTypeDef *handle = &ports[i].handle;
    handle->Instance = &ports[i].regs;
    handle->msgRam.StandardFilterSA = SRAMCAN_BASE + 4U * 853U * i;
    handle->msgRam.EndAddress = handle->msgRam.StandardFilterSA + 4U * 128U;
  }
  HOST_ASSERT(Mc02Can_Init(&ports[0].handle, &ports[1].handle, &ports[2].handle) == HAL_OK);
  SpeedTest s = {.state='F'};
  const int16_t samples[] = {20, 120, 40, 2299, 2300, -2299, -2300, 0};
  HostCanPort *bus = &ports[0];
  for (unsigned i = 0; i < sizeof(samples) / sizeof(samples[0]); ++i)
  {
    hostDwt.CYCCNT += (i == 2 ? FRESH_US + 1U : 1000U) * 480U;
    HostRxSlot *slot = &bus->fifo[bus->readIndex];
    slot->header = (FDCAN_RxHeaderTypeDef){.Identifier=0x202U, .DataLength=FDCAN_DLC_BYTES_8,
      .IdType=FDCAN_STANDARD_ID, .RxFrameType=FDCAN_DATA_FRAME, .FDFormat=FDCAN_CLASSIC_CAN};
    slot->data[2] = (uint8_t)((uint16_t)samples[i] >> 8);
    slot->data[3] = (uint8_t)samples[i];
    slot->data[6] = i == 7 ? 80U : 18U;
    bus->fill = 1;
    HAL_FDCAN_RxFifo0Callback(&bus->handle, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    ReadWheels(&s);
    if (i == 0) HOST_ASSERT(s.wheel[1].filtered == 20.0f);
    if (i == 1)
    {
      ReadWheels(&s);
      HOST_ASSERT(s.wheel[1].filtered == 35.0f && s.wheel[1].sample.rpm == 120);
    }
    if (i == 2)
    {
      HOST_STEP("同轮间隔超过 30 ms 即使新帧已补到也锁定，恢复反馈不能续跑");
      HOST_ASSERT(s.wheel[1].filtered == 40.0f && s.state == 'L' && !strcmp(s.reason, "feedback"));
      s.state = 'F';
    }
    if (i == 3 || i == 5) HOST_ASSERT(s.state == 'F' && s.wheel[1].seen);
    if (i == 4 || i == 6)
    {
      HOST_STEP("正反转 2299 rpm 可通过，达到 2300 rpm 单帧立即锁定");
      HOST_ASSERT(s.state == 'L' && !strcmp(s.reason, "wheel_limit") && s.fault.id == 2 && s.fault.sample.rpm == samples[i]);
      s.state = 'F';
    }
  }
  HOST_ASSERT(s.state == 'L' && s.fault.sample.temp_c == 80 && !s.wheel[1].seen);
}


/** @brief 正反转对称地验证前馈渐入、超调撤除、静摩擦助力及其撤出条件。 */
static void TestCompensation(void)
{
  HOST_STEP("正反向前馈在 3 到 15 rpm 渐入，超调 10 到 40 rpm 渐退");
  for (int sign = -1; sign <= 1; sign += 2)
  {
    HOST_ASSERT(FeedForward(sign * 5, 0) == 0);
    HOST_ASSERT(FeedForward(sign * 10, 0) == sign * 225);
    HOST_ASSERT(FeedForward(sign * 15, 0) == sign * 450);
    HOST_ASSERT(FeedForward(sign * 50, sign * 60) == sign * 450);
    HOST_ASSERT(FeedForward(sign * 50, sign * 75) == sign * 225);
    HOST_ASSERT(FeedForward(sign * 50, sign * 90) == 0);
    HOST_ASSERT(FeedForward(sign * 50, 0) == sign * 800);
    HOST_ASSERT(FeedForward(sign * 50, sign * 15) == sign * 625);
    HOST_ASSERT(FeedForward(sign * 60, sign * 30) == sign * 450);
    HOST_ASSERT(FeedForward(sign * 35, sign * 15) == sign * 450);
  }
}


/** @brief 各单项接口直接调用，独立于组合控制器及选项结构。 */
static void TestPidDirectMethods(void)
{
  HOST_STEP("逐项调用反馈与输出低通、微分先行，核对首拍与时间常数");
  HOST_ASSERT(Pid_FilterFeedback(8,0,true,1,1) == 8);
  HOST_ASSERT(Pid_FilterFeedback(8,4,false,1,1) == 6);
  HOST_ASSERT(Pid_FilterOutput(8,4,1,1) == 6 && Pid_FilterOutput(8,4,1,0) == 8);
  PidState d = {0};
  HOST_ASSERT(Pid_DerivativeOnMeasurement(&d,10,1,1) == 0);
  HOST_ASSERT(Pid_DerivativeOnMeasurement(&d,14,1,1) == -2);
  HOST_STEP("逐项调用变速积分、积分分离、衰减与抗饱和");
  float i = 3;
  HOST_ASSERT(Pid_VariableIntegralIncrement(-4,2,1,2,6) == -4);
  HOST_ASSERT(Pid_VariableIntegralIncrement(6,2,1,2,6) == 0);
  HOST_ASSERT(!Pid_SeparateIntegral(&i,9,0,true) && i == 3);
  HOST_ASSERT(Pid_SeparateIntegral(&i,-8,8,false) && i == 3);
  HOST_ASSERT(Pid_SeparateIntegral(&i,8,8,true) && i == 0);
  HOST_ASSERT(Pid_DecayIntegral(8,-1,0.5f,1) == 4);
  HOST_ASSERT(Pid_ConditionalIntegral(1,2,9,2,10) == 1);
  HOST_ASSERT(Pid_ConditionalIntegral(3,2,9,-2,10) == 2);
  HOST_ASSERT(Pid_BackCalculate(3,2,6,0.5f,1,10) == 1);
  HOST_ASSERT(Pid_BackCalculate(1,-8,8,4,1,4) == -4);
  HOST_ASSERT(Pid_TrackIntegral(5,2,-1,10) == 4);
  HOST_ASSERT(Pid_AddFeedforward(5,-2) == 3 && Pid_Clamp(-12,10) == -10);
}


/** @brief 用已知逐拍输出覆盖可选 PID 的滤波、积分、外部回算与跟踪。 */
static void TestPidOptions(void)
{
  PidControl s = {0};
  PidConfig c = {.kd=1, .integralLimit=100};
  PidOptions o = {.derivativeOnMeasurement=true};
  HOST_STEP("测量微分忽略目标阶跃，反馈上升时产生负微分");
  HOST_ASSERT(Pid_StepWithOptions(&s,&c,&o,0,0,1,0,100) == 0);
  HOST_ASSERT(Pid_StepWithOptions(&s,&c,&o,10,0,1,0,100) == 0);
  HOST_ASSERT(Pid_StepWithOptions(&s,&c,&o,10,3,1,0,100) == -3);

  HOST_STEP("反馈和输出可独立滤波，首次反馈从当前测量开始");
  s = (PidControl){0}; c = (PidConfig){.kp=1}; o = (PidOptions){.feedbackFilterS=1,.outputFilterS=1};
  HOST_ASSERT(Pid_StepWithOptions(&s,&c,&o,10,2,1,0,100) == 4);
  HOST_ASSERT(Pid_StepWithOptions(&s,&c,&o,10,6,1,0,100) == 5 && s.feedback == 4);

  HOST_STEP("变速积分按区间线性衰减，达到分离门槛时可冻结或清零");
  s = (PidControl){0}; c = (PidConfig){.ki=1,.integralLimit=100};
  o = (PidOptions){.integralLow=2,.integralHigh=6,.separation=8};
  HOST_ASSERT(Pid_IntegralWeight(-2,2,6) == 1 && Pid_IntegralWeight(-6,2,6) == 0);
  HOST_ASSERT(Pid_StepWithOptions(&s,&c,&o,4,0,1,0,100) == 2);
  HOST_ASSERT(Pid_StepWithOptions(&s,&c,&o,-8,0,1,0,100) == 2);
  o.clearOnSeparation = true;
  HOST_ASSERT(Pid_StepWithOptions(&s,&c,&o,8,0,1,0,100) == 0);

  HOST_STEP("内部回算按未限幅请求修正，外部回算每拍只接受一次");
  o = (PidOptions){.antiWindup=PID_BACK_CALCULATION,.backGain=0.5f};
  HOST_ASSERT(Pid_StepWithOptions(&s,&c,&o,4,0,1,10,6) == 6 && s.pid.integral == 0);
  HOST_ASSERT(!Pid_ApplyOutputFeedback(&s,7) && s.pending);
  HOST_ASSERT(Pid_ApplyOutputFeedback(&s,2) && s.pid.integral == -2);
  HOST_ASSERT(!Pid_ApplyOutputFeedback(&s,2) && s.pid.integral == -2);
  o.antiWindup = PID_INTEGRAL_CLAMP_ONLY;
  s = (PidControl){0};
  HOST_ASSERT(Pid_StepWithOptions(&s,&c,&o,4,0,1,10,6) == 6 && s.pid.integral == 4);

  HOST_STEP("跟踪纳入前馈，首拍衔接已有输出，非法参数复位计算状态");
  c.kp = 2; o = (PidOptions){.derivativeOnMeasurement=true,.outputFilterS=1};
  HOST_ASSERT(Pid_TrackOutput(&s,&c,&o,6,6,1,5,10) && s.pid.integral == 4);
  HOST_ASSERT(!Pid_TrackOutput(&s,&c,&o,6,NAN,1,5,10) && s.output == 5);
  HOST_ASSERT(!Pid_ApplyOutputFeedback(&s,3));
  HOST_ASSERT(Pid_StepWithOptions(&s,&c,&o,6,6,1,1,10) == 5);
  o.integralLow = o.integralHigh = 1;
  HOST_ASSERT(Pid_StepWithOptions(&s,&c,&o,6,6,1,1,10) == 0 && !s.started && !s.pending);

  HOST_STEP("零选项与原入口在正步长下产生相同输出");
  c = (PidConfig){.kp=2,.ki=1,.kd=0.1f,.derivativeFilterS=0.03f,.integralLimit=4,.reverseDecayPerS=2};
  o = (PidOptions){0};
  PidState legacy = {0};
  const float errors[] = {2,3,-4,-1,0,1};
  for (unsigned n=0; n<sizeof errors/sizeof errors[0]; ++n) {
    float expected = Pid_Step(&legacy,&c,errors[n],0.01f,1,5);
    HOST_ASSERT(Pid_StepWithOptions(&s,&c,&o,errors[n],0,0.01f,1,5) == expected);
  }
}


/** @brief 直接调用基础库，验证不同实例的差分历史、饱和方向与复位。 */
static void TestPidComponents(void)
{
  const PidConfig cfg = {.ki=1, .integralLimit=10, .reverseDecayPerS=2};
  PidState a = {0}, b = {0};
  HOST_STEP("独立 PID 实例的微分历史隔离，零时间步保持微分");
  HOST_ASSERT(Pid_UpdateDerivative(&a, 2, 1, 0) == 0);
  HOST_ASSERT(Pid_UpdateDerivative(&a, 8, 2, 0) == 3);
  HOST_ASSERT(Pid_UpdateDerivative(&a, 9, 0, 0) == 3);
  HOST_ASSERT(Pid_UpdateDerivative(&b, 9, 1, 0) == 0);
  HOST_STEP("总输出含前馈，饱和时冻结同向积分，允许反向积分");
  HOST_ASSERT(Pid_Step(&b, &cfg, 2, 1, 12, 10) == 10 && b.integral == 0);
  HOST_ASSERT(Pid_UpdateIntegral(&b, &cfg, -1, 1, 12, 10) == -1);
  HOST_ASSERT(Pid_UpdateIntegral(&b, &cfg, 1, 1, 0, 10) == 1);
  Pid_Reset(&b);
  HOST_ASSERT(!b.haveError && b.integral == 0 && b.derivative == 0 && a.derivative == 3);
}


/** @brief 核对 PID 各项实际数值、积分饱和回退、步长换算和停机绕过斜率。 */
static void TestSpeedLoop(void)
{
  HOST_STEP("2/3 rpm 滞回死区清除历史，退出时首拍不产生微分冲击");
  SpeedLoop loop = {.pid={.integral=50, .derivative=30, .haveError=true}};
  HOST_ASSERT(SpeedCurrent(&loop, 1, 0, 0.001f, CURRENT_LIMIT) == 0 && loop.dead);
  HOST_ASSERT(loop.pid.integral == 0 && loop.pid.derivative == 0 && !loop.pid.haveError);
  HOST_ASSERT(SpeedCurrent(&loop, 3, 0, 0.001f, CURRENT_LIMIT) == 0 && loop.dead);
  HOST_ASSERT(SpeedCurrent(&loop, 4, 0, 0.001f, CURRENT_LIMIT) == 10 && !loop.dead && loop.pid.derivative == 0);
  HOST_STEP("4 ms 内误差增加 4 rpm，微分低通后为 250 rpm/s");
  HOST_ASSERT(SpeedCurrent(&loop, 4, -4, 0.004f, CURRENT_LIMIT) == 24);
  HOST_ASSERT(fabsf(loop.pid.derivative - 250) < 0.001f && fabsf(loop.pid.integral - 0.144f) < 0.001f);
  HOST_STEP("反向误差加速积分回退，积分和总电流分别限幅");
  loop = (SpeedLoop){.pid={.integral = 100}};
  SpeedCurrent(&loop, 30, 40, 0.004f, CURRENT_LIMIT);
  HOST_ASSERT(fabsf(loop.pid.integral - 95.84f) < 0.001f);
  loop = (SpeedLoop){.pid={.integral = 699.99f}};
  SpeedCurrent(&loop, 4, 0, 0.004f, CURRENT_LIMIT);
  HOST_ASSERT(loop.pid.integral == 700);
  loop = (SpeedLoop){0};
  for (unsigned n = 0; n < 100; ++n) SpeedCurrent(&loop, 1500, 0, 0.001f, CURRENT_LIMIT);
  HOST_ASSERT(loop.pid.integral > 0.0f && loop.pid.integral <= wheelSpeedPid.integralLimit && loop.output > 4000.0f && loop.output <= CURRENT_LIMIT);
  HOST_STEP("按实际周期限制运动电流变化，停止命令立即清除全部控制历史");
  loop = (SpeedLoop){0};
  HOST_ASSERT(SpeedCurrent(&loop, 100, 0, 0.001f, CURRENT_LIMIT) == 75);
  HOST_ASSERT(SpeedCurrent(&loop, 100, 0, 0.004f, CURRENT_LIMIT) == 375);
  HOST_ASSERT(SpeedCurrent(&loop, -100, 0, 0.002f, CURRENT_LIMIT) == 225);
  SpeedTest s = {.state='B', .current={45}};
  s.wheel[0].loop = loop;
  Stop(&s, "stop");
  const SpeedLoop *reset = &s.wheel[0].loop;
  HOST_ASSERT(!s.current[0] && !reset->pid.haveError && !reset->dead && reset->output == 0);
  HOST_ASSERT(reset->pid.integral == 0 && reset->pid.derivative == 0 && reset->pid.previousError == 0);
}


/** @brief 按真实控制间隔核对双向起步、名义档位和低速计时的两条触发路径。 */
static void TestWheelControl(void)
{
  HOST_STEP("欠压排查档名义约 1027 rpm，实际 250 ms 约 171 rpm，前后符号相反");
  const ChassisVelocity_TypeDef nominal = {.ForwardMps=TARGET_MPS};
  float targets[WHEEL_COUNT];
  HOST_ASSERT(HeavyWheel_InverseRPM(&nominal, targets) && lroundf(targets[1]) == 1027);
  for (int sign = -1; sign <= 1; sign += 2)
  {
    SpeedTest s = {.state=sign > 0 ? 'F' : 'B', .start=1000000U, .lastStep=1249000U};
    Calculate(&s, 1250000U);
    HOST_ASSERT(lroundf(s.target[0]) == -171 * sign && lroundf(s.target[1]) == 171 * sign);
    HOST_ASSERT(s.target[0] == s.target[3] && s.target[1] == s.target[2]);
    HOST_ASSERT(s.current[0] == -75 * sign && s.current[1] == 75 * sign);
    HOST_ASSERT(!s.wheel[0].slowSince);
    /* 上面单独测限斜率首拍。完整起步要从零开始，保留前 250 ms 的积分。 */
    s = (SpeedTest){.state=sign > 0 ? 'F' : 'B', .start=1000000U, .lastStep=1000000U};
    for (unsigned ms = 1; ms <= 2000; ++ms)
    {
      const uint64_t now = s.start + ms * 1000U;
      for (unsigned i = 0; i < WHEEL_COUNT; ++i)
      {
        s.wheel[i].sample.rpm = ms <= 800 ? 0 : (int16_t)lroundf(s.target[i]);
        UpdateFeedback(&s, i, now);
      }
      s.lastStep = now - 1000U;
      Calculate(&s, now);
      if (ms == 650 || ms == 800)
      {
        fprintf(stderr, "模拟四轮尚未起转，%u ms 左前指令 %d raw。\n", ms, s.current[1]);
        HOST_ASSERT(s.state != 'L' && !s.wheel[1].slowSince);
        if (ms == 800) HOST_ASSERT(sign * s.current[1] > 1000);
      }
    }
    HOST_ASSERT(s.state == (sign > 0 ? 'F' : 'B') && lroundf(s.target[1]) == sign * 1027);
  }
  HOST_STEP("四轮静止时输出仍受 6000 raw 限幅，连续心跳不触发运行时限");
  SpeedTest s = {.state='F', .start=1000000U, .lastStep=1000000U};
  for (unsigned ms = 1; ms <= 5000; ++ms)
  {
    const uint64_t now = s.start + ms * 1000U;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) UpdateFeedback(&s, i, now);
    s.lastCommand = now;
    Ready(&s, now);
    if (s.state == 'F') Calculate(&s, now);
    s.lastStep = now;
    if (ms == 2999 || ms == 3000 || ms == 5000)
    {
      fprintf(stderr, "四轮静止 %u ms，左前指令 %d raw。\n", ms, s.current[1]);
      HOST_ASSERT(s.state == 'F' && abs(s.current[1]) <= CURRENT_LIMIT && !s.wheel[1].slowSince);
    }
  }
  HOST_ASSERT(s.state == 'F' && s.current[1] != 0);
}


/** @brief 注入限斜率后指令，验证高电流堵转、快照和下一次解锁清除。 */
static void TestWheelFault(void)
{
  HOST_STEP("指令不足 95% 或滤波速度达到 5 rpm 时不累计，连续满 2 秒才锁定");
  SpeedTest s = {.state='F', .reason="none", .start=1U, .fresh=15U};
  s.wheel[3].sample.rpm = -3;
  s.wheel[3].filtered = -3.0f;
  s.wheel[3].sample.current_raw = -487;
  s.wheel[3].sample.temp_c = 18U;
  s.target[3] = -330;
  s.current[3] = -2849;
  HOST_ASSERT(!StallTrip(&s, 3, CURRENT_LIMIT, 100000U) && !s.wheel[3].slowSince);
  const int16_t cmd = -7200;
  s.current[3] = cmd;
  HOST_ASSERT(!StallTrip(&s, 3, CURRENT_LIMIT, 200000U) && s.wheel[3].slowSince);
  s.wheel[3].filtered = -5.0f;
  HOST_ASSERT(!StallTrip(&s, 3, CURRENT_LIMIT, 300000U) && !s.wheel[3].slowSince);
  s.wheel[3].filtered = -3.0f;
  HOST_ASSERT(!StallTrip(&s, 3, CURRENT_LIMIT, 900000U));
  HOST_ASSERT(!StallTrip(&s, 3, CURRENT_LIMIT, 2899999U));
  HOST_ASSERT(StallTrip(&s, 3, CURRENT_LIMIT, 2900000U));
  HOST_ASSERT(s.state == 'L' && !strcmp(s.reason, "stall") && s.zeros == STOP_FRAMES);
  HOST_ASSERT(s.fault.id == 4U && lroundf(s.fault.target) == -330 && s.fault.previousCmd == cmd);
  for (unsigned i = 0; i < WHEEL_COUNT; ++i)
    HOST_ASSERT(s.current[i] == 0 && s.target[i] == 0.0f && s.wheel[i].loop.pid.integral == 0.0f);

  s.wheel[3].sample.rpm = 0;
  s.wheel[3].sample.current_raw = 0;
  StopWheel(&s, 1U, "wheel_limit");
  SendCommand(&s, 2990000U, false, 'P', 99U);
  HOST_ASSERT(s.fault.id == 4U && !strcmp(s.reason, "stall") && s.fault.sample.rpm == -3);
  HOST_ASSERT(s.fault.sample.current_raw == -487 && s.fault.sample.temp_c == 18U);
  Uart1Buffer_Init();
  Report(&s, 3000000U, false);
  HOST_ASSERT(strstr(uartText, "SPEED5,3000000,1,L,stall,0,15,3,") == uartText);
  HOST_ASSERT(strstr(uartText, ",0,0,0,0,18,4,-330,-3,") && strstr(uartText, ",-487,18"));
  HOST_ASSERT(uartUsed < 256U && uartUsed % 64U != 0U);
  /* 标准输出交给 Python 面板解析，回归断言仍从标准错误流采集。 */
  fputs(uartText, stdout);
  HOST_STEP("构造新的序号和腿/履带诊断报告，避免整倍数串口报文长度");
  for (unsigned i = 0; i < WHEEL_COUNT; ++i)
  {
    s.wheel[i].sample.current_raw = -1234;
    s.wheel[i].sample.temp_c = 18U;
  }
  s.wheel[0].sample.rpm = -45;
  s.wheel[1].sample.rpm = 50;
  s.wheel[2].sample.rpm = 48;
  s.replies = 10000U;
  Uart1Buffer_Init();
  Report(&s, 1000000000U, false);
  HOST_ASSERT(uartUsed < 256U && uartUsed % 64U != 0U && uartUsed >= 2U &&
              !strcmp(uartText + uartUsed - 2U, "\r\n"));
  fputs(uartText, stdout);

  HOST_STEP("解锁清除旧快照，后退中左后轮持续反转按当时反馈锁定");
  s.zeros = 0U;
  SendCommand(&s, 1000350000U, true, 'V', 100U);
  HOST_ASSERT(s.state == 'A' && s.fault.id == 0U && s.fault.sample.current_raw == 0);
  s.zeroConfirmed = true;
  SendCommand(&s, 1000390000U, false, 'B', 101U);
  s.wheel[2].sample.rpm = 300;
  s.lastStep = 1000789000U;
  Calculate(&s, 1000790000U);
  for (uint64_t t = 1000790000U; t <= 1001190000U; t += 1000U) UpdateFeedback(&s, 2U, t);
  HOST_ASSERT(s.state == 'L' && !strcmp(s.reason, "reverse") && s.fault.id == 3U);
  HOST_ASSERT(s.fault.target < 0 && s.fault.sample.rpm == 300 && s.zeros == STOP_FRAMES);
}


/** @brief 复现五次起步反号读数，验证按同一轮的连续滤波反馈判断反向。 */
static void TestStartupReverse(void)
{
  HOST_STEP("实车快照只模拟单帧，目标尚小时反号不触发反向保护");
  const unsigned index[] = {3U, 0U, 0U, 1U, 0U};
  const char direction[] = {'F', 'B', 'F', 'F', 'B'};
  const int target[] = {-81, 98, -84, 116, 144};
  const int rpm[] = {12, -11, 12, -24, -11};
  const uint64_t elapsed[] = {118000U, 143000U, 123000U, 169000U, 210000U};
  for (unsigned n = 0; n < 5U; ++n)
  {
    SpeedTest s = {.state=direction[n], .start=1000000U};
    const uint64_t t = s.start + elapsed[n];
    const unsigned i = index[n];
    s.lastStep = t - 1000U;
    s.wheel[i].sample.rpm = rpm[n];
    UpdateFeedback(&s, i, t);
    Calculate(&s, t);
    HOST_ASSERT(lroundf(s.target[i]) == target[n] && s.state == direction[n]);
    HOST_ASSERT(!s.wheel[i].reverseSince && !s.fault.id);
  }

  HOST_STEP("反向速度必须严格超过目标幅值一半，且目标严格超过 60 rpm");
  for (int sign = -1; sign <= 1; sign += 2)
  {
    SpeedWheel w = {.stamp=1000000U, .filtered=-200 * sign};
    HOST_ASSERT(!ReverseTrip(&w, 60 * sign) && !w.reverseSince);
    w.filtered = -165 * sign;
    HOST_ASSERT(!ReverseTrip(&w, 330 * sign) && !w.reverseSince);
    w.filtered = -166 * sign;
    HOST_ASSERT(!ReverseTrip(&w, 330 * sign) && w.reverseSince == 1000000U);
    w.filtered = 10 * sign;
    HOST_ASSERT(!ReverseTrip(&w, 330 * sign) && !w.reverseSince);
  }
  HOST_STEP("目标超过 60 rpm 后按单轮滤波反馈计时，400 ms 持续反向即停，重复检查不推进");
  SpeedTest s = {.state='F', .start=1000000U, .lastStep=1399000U};
  Calculate(&s, 1400000U);
  s.wheel[0].sample.rpm = 300;
  for (uint64_t t = 1400000U; t < 1800000U; t += 1000U) UpdateFeedback(&s, 0U, t);
  HOST_ASSERT(s.state == 'F' && s.wheel[0].reverseSince == 1400000U);
  HOST_ASSERT(!ReverseTrip(&s.wheel[0], s.target[0]));
  s.wheel[1].sample.rpm = -300;
  UpdateFeedback(&s, 1U, 1799000U);
  HOST_ASSERT(s.wheel[1].reverseSince == 1799000U);
  UpdateFeedback(&s, 0U, 1800000U);
  HOST_ASSERT(s.state == 'L' && !strcmp(s.reason, "reverse") && s.fault.id == 1U);
  for (unsigned i = 0; i < WHEEL_COUNT; ++i)
    HOST_ASSERT(!s.current[i] && !s.wheel[i].reverseSince && !s.target[i]);
}


/** @brief 验证温度降额、原始反馈连续性和反馈帧龄边界。 */
static void TestWheelLimits(void)
{
  HOST_STEP("55 ℃ 至 79 ℃ 单轮降额，不影响其他轮，达到 80 ℃ 全组停机");
  SpeedTest s = {.state='F', .start=1000000U, .lastStep=2999000U, .lastCommand=3000000U};
  const uint8_t temp[] = {54,55,79,54};
  for (unsigned i = 0; i < WHEEL_COUNT; ++i)
  {
    s.wheel[i].sample.temp_c = temp[i];
    UpdateFeedback(&s, i, i == 0 ? 2970000U : 3000000U);
  }
  Ready(&s, 3000000U);
  Calculate(&s, 3000000U);
  HOST_ASSERT(s.state == 'F' && s.fresh == 15);
  HOST_ASSERT(lroundf(s.target[0]) == -1027 && lroundf(s.target[1]) == 513);
  HOST_ASSERT(lroundf(s.target[2]) == 513 && lroundf(s.target[3]) == -1027);
  HOST_STEP("起步前同组时差最多 4 ms，运动中改按单轮 30 ms 检查");
  SpeedTest armed = s;
  armed.state = 'A';
  armed.wheel[0].stamp = 2996000U;
  Ready(&armed, 3000000U);
  HOST_ASSERT(armed.state == 'A');
  armed.wheel[0].stamp--;
  Ready(&armed, 3000000U);
  HOST_ASSERT(armed.state == 'L' && !strcmp(armed.reason, "feedback"));
  SpeedTest expired = s;
  Ready(&expired, 3000001U);
  HOST_ASSERT(expired.state == 'L' && !strcmp(expired.reason, "feedback") && expired.fresh == 14);
  s.wheel[1].sample.temp_c = 80;
  UpdateFeedback(&s, 1, 3001000U);
  HOST_ASSERT(s.state == 'L' && s.fault.id == 2 && !strcmp(s.reason, "wheel_limit"));

  HOST_STEP("编码器允许双向跨零，拒绝越界、同时标、半圈歧义和不合理跳变");
  s = (SpeedTest){.state='F'};
  s.wheel[0].sample.angle_raw = 8190;
  UpdateFeedback(&s, 0, 1000000U);
  s.wheel[0].sample.angle_raw = 2;
  UpdateFeedback(&s, 0, 1001000U);
  s.wheel[0].sample.angle_raw = 8190;
  UpdateFeedback(&s, 0, 1002000U);
  HOST_ASSERT(s.state == 'F' && s.wheel[0].seen);
  const uint16_t bad[] = {8192, 8190, 4094, 1100};
  for (unsigned i = 0; i < 4; ++i)
  {
    SpeedTest broken = s;
    broken.wheel[0].sample.angle_raw = bad[i];
    UpdateFeedback(&broken, 0, i == 1 ? 1002000U : 1003000U);
    HOST_ASSERT(broken.state == 'L' && broken.fault.id == 1 && !strcmp(broken.reason, "continuity"));
  }
}


/** @brief 核对驱动电流限幅、持续过流故障和正反向松键后只制动不驱动。 */
static void TestWalk(void)
{
  HOST_STEP("驱动电流限幅与反馈过流");
  HOST_ASSERT(CURRENT_LIMIT == 6000 && BRAKE_LIMIT == 750);
  SpeedTest s = {.state='F', .start=1000000U};
  s.wheel[2].sample.current_raw = -8001;
  for (uint64_t t = 1000000U; t < 1100000U; t += 1000U) UpdateFeedback(&s, 2, t);
  HOST_ASSERT(s.state == 'F');
  UpdateFeedback(&s, 2, 1100000U);
  HOST_ASSERT(s.state == 'L' && s.fault.id == 3 && !strcmp(s.reason, "overcurrent"));

  HOST_STEP("制动改用 750 raw 限幅，反馈恰好 1250 raw 不累计，超出满 100 ms 清零");
  s = (SpeedTest){.state='D', .start=1000000U};
  s.wheel[2].sample.current_raw = 1250;
  UpdateFeedback(&s, 2, 1000000U);
  HOST_ASSERT(!s.wheel[2].overSince);
  s.wheel[2].sample.current_raw++;
  for (uint64_t t = 1001000U; t < 1101000U; t += 1000U) UpdateFeedback(&s, 2, t);
  HOST_ASSERT(s.state == 'D');
  UpdateFeedback(&s, 2, 1101000U);
  HOST_ASSERT(s.state == 'L' && !strcmp(s.reason, "overcurrent") && s.fault.sample.current_raw == 1251);

  HOST_STEP("减速超时、通信超时或急停均清零，不允许恢复驱动");
  for (unsigned n = 0; n < 4; ++n)
  {
    s = (SpeedTest){.state='D', .current={-450}, .start=1000000U, .lastStep=2499000U,
                    .lastCommand=n == 0 ? 2400000U : 2499000U};
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) UpdateFeedback(&s, i, 2500000U);
    if (n < 2) Ready(&s, 2500000U);
    else SendCommand(&s, 2500000U, false, n == 2 ? 'X' : 'F', n);
    const char *reasons[] = {"timeout", "brake_limit", "stop", "command"};
    HOST_ASSERT(s.state == 'L' && !strcmp(s.reason, reasons[n]) && !s.current[0] && s.zeros == 3);
  }

  HOST_STEP("松键按 0.75 m/s² 减速，制动只反向且不超过 750 raw，四轮停稳 150 ms 后清零");
  for (int sign = -1; sign <= 1; sign += 2)
  {
    s = (SpeedTest){.state=sign > 0 ? 'F' : 'B', .start=2600000U, .lastStep=2999000U, .lastCommand=3000000U};
    Calculate(&s, 3000000U);
    SendCommand(&s, 3000000U, false, 'R', 0);
    HOST_ASSERT(s.state == 'D');
    bool safe = true;
    for (unsigned ms = 1; ms <= 350; ++ms)
    {
      const uint64_t now = 3000000U + ms * 1000U;
      s.lastStep = now - 1000U;
      for (unsigned i = 0; i < WHEEL_COUNT; ++i)
      {
        s.wheel[i].sample.rpm = ms < 151 ? (i == 0 || i == 3 ? -sign : sign) * 330 : 0;
        UpdateFeedback(&s, i, now);
      }
      Ready(&s, now);
      if (s.state == 'L') break;
      if (ms % 40U == 0) SendCommand(&s, now, false, 'H', ms);
      Calculate(&s, now);
      if (ms == 100) HOST_ASSERT(fabsf(s.rampMps - 0.037f) < 0.0001f);
      if (ms == 140) HOST_ASSERT(sign * s.current[1] < 0 && fabsf(s.rampMps - 0.007f) < 0.0001f);
      if (ms == 161) HOST_ASSERT(s.rampMps == 0);
      if (ms == 300) HOST_ASSERT(s.state == 'D');
      for (unsigned i = 0; i < WHEEL_COUNT; ++i)
        if (abs(s.current[i]) > 750 || s.current[i] * s.wheel[i].sample.rpm > 0) safe = false;
    }
    HOST_ASSERT(safe && s.state == 'L' && !strcmp(s.reason, "stop") && s.zeros == 3);
  }
}


/** @brief 写入包含目标、实测 rpm 和电流指令的板端报告并落盘供回归播放器使用。 */
static void TestReplay(FILE *trace)
{
  HOST_STEP("输出一次 4 轮目标转速、模拟反馈和电流控制轨迹");
  SpeedTest s = {.state='F', .reason="none", .start=1000000U, .lastStep=1000000U, .fresh=15U};
  float rpm[WHEEL_COUNT]={0};
  fputs("ms,event,RF_target,RF_rpm,RF_cmd,LF_target,LF_rpm,LF_cmd,LR_target,LR_rpm,LR_cmd,RR_target,RR_rpm,RR_cmd\n", trace);
  bool bounded = true;
  for (unsigned ms = 0; ms <= 5200; ++ms) {
    const uint64_t now = s.start + (uint64_t)ms * 1000U;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
      SpeedWheel *w = &s.wheel[i];
      /* 一阶模型时间常数约 0.4 s，按 1 ms 积分，每 10 ms 记录一次。 */
      rpm[i] += ((float)s.current[i] * 0.48f - rpm[i]) * 0.0025f;
      w->sample.rpm = (int16_t)lroundf(rpm[i]);
      UpdateFeedback(&s, i, now);
    }
    if (ms % 40U == 0) s.lastCommand = now;
    Ready(&s, now);
    if (s.state == 'F') Calculate(&s, now);
    s.lastStep = now;
    if (ms == 2999) HOST_ASSERT(s.state == 'F' && lroundf(s.target[1]) == 1027 && rpm[1] > 10);
    if (ms == 3000 || ms == 5000) HOST_ASSERT(s.state == 'F' && s.current[1]);
    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
      if (fabsf(rpm[i]) >= MAX_RPM || abs(s.current[i]) > CURRENT_LIMIT) bounded = false;
    if (ms % 10U) continue;
    fprintf(trace,"%u,%s",ms,"按住前进");
    for (unsigned i=0;i<WHEEL_COUNT;++i) fprintf(trace,",%.0f,%.1f,%d",s.target[i],rpm[i],s.current[i]);
    fputc('\n',trace);
  }
  HOST_ASSERT(bounded);
  HOST_ASSERT(s.state == 'F' && s.current[0] != 0 && s.current[3] != 0);
}

/** @brief 运行电脑端状态和控制算法回归，可选写出可播放的四轮仿真轨迹。 */
int main(int argc, char **argv)
{
  FILE *trace = argc > 1 ? fopen(argv[1], "w") : tmpfile();
  HOST_ASSERT(trace != NULL);
  TestSequenceDiagnostics();
  TestShiftLegAssist();
  TestCommandFlow();
  TestTranslation();
  TestTxResult();
  TestFeedback();
  TestCompensation();
  TestPidDirectMethods();
  TestPidOptions();
  TestPidComponents();
  TestSpeedLoop();
  TestWheelControl();
  TestWheelFault();
  TestStartupReverse();
  TestWheelLimits();
  TestWalk();
  TestReplay(trace);
  fclose(trace);
  return 0;
}
