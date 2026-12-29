/**
  * @file    test_rc_dma.c
  * @brief   步兵用例适配 UART5，模拟 DMA 事件驱动实际接收、解码和保护。
  */
#include "RC_Control.h"
#include "../Host_Trace/HostTrace.h"
#include <stdio.h>
#include <string.h>

static DMA_HandleTypeDef dma;
static UART_HandleTypeDef uart = {.hdmarx = &dma};
static uint8_t *rx;
static uint16_t capacity, pos;
static uint32_t tick;
static unsigned armCalls, abortCalls, counterCalls;
static bool failArm, holdTc, advanceDuringCopy;
static unsigned pendingFull;


/** @brief 返回测试可控的毫秒时标。 */
uint32_t HAL_GetTick(void) { return tick; }


/** @brief 模拟启动接收并记录缓冲区和长度。 */
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *handle, uint8_t *data, uint16_t size)
{
  HOST_ASSERT(handle == &uart && uart.RxState == HAL_UART_STATE_READY && dma.State == HAL_DMA_STATE_READY);
  armCalls++;
  if (failArm) return HAL_ERROR;
  rx = data;
  capacity = size;
  pos = 0U;
  pendingFull = 0U;
  dma.Remaining = size;
  dma.HalfEnabled = true;
  dma.TcPending = false;
  uart.RxState = HAL_UART_STATE_BUSY_RX;
  dma.State = HAL_DMA_STATE_BUSY;
  return HAL_OK;
}


/** @brief 模拟异步终止接收且禁止重复终止。 */
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *handle)
{
  HOST_ASSERT(handle == &uart && dma.State != HAL_DMA_STATE_ABORT);
  abortCalls++;
  if (dma.State == HAL_DMA_STATE_BUSY) dma.State = HAL_DMA_STATE_ABORT;
  else uart.RxState = HAL_UART_STATE_READY;
  return HAL_OK;
}


/** @brief 读取UART5当前中断类型。 */
HAL_UART_RxEventTypeTypeDef HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *handle)
{
  return handle->Event;
}


/** @brief 模拟硬件完成并调用驱动接收回调。 */
static void Event(HAL_UART_RxEventTypeTypeDef type, uint16_t size)
{
  uart.Event = type;
  if (dma.Init.Mode == DMA_NORMAL && type != HAL_UART_RXEVENT_HT)
  {
    uart.RxState = HAL_UART_STATE_READY;
    dma.State = HAL_DMA_STATE_READY;
  }
  HAL_UARTEx_RxEventCallback(&uart, size);
}


/** @brief 分发延后的全满事件。 */
static void ServiceTc(void)
{
  HOST_ASSERT(dma.TcPending && pendingFull == 1U);
  dma.TcPending = false;
  pendingFull = 0U;
  Event(HAL_UART_RXEVENT_TC, capacity);
}


/** @brief 将字节送入模拟缓冲区并在边界触发中断。 */
static void Feed(const uint8_t *data, unsigned length)
{
  HOST_ASSERT(dma.State == HAL_DMA_STATE_BUSY);
  for (unsigned i = 0; i < length; i++)
  {
    rx[pos++] = data[i];
    dma.Remaining = capacity - pos;
    if (pos == capacity / 2U && dma.HalfEnabled) Event(HAL_UART_RXEVENT_HT, pos);
    if (pos == capacity)
    {
      if (dma.Init.Mode == DMA_NORMAL)
      {
        HOST_ASSERT(i + 1U == length);
        Event(HAL_UART_RXEVENT_TC, capacity);
        return;
      }
      pos = 0U;
      dma.Remaining = capacity;
      dma.TcPending = true;
      pendingFull++;
      if (!holdTc) ServiceTc();
    }
  }
}


/** @brief 模拟剩余字节计数和复制期间的写入。 */
uint16_t TestReadDmaCounter(DMA_HandleTypeDef *handle)
{
  HOST_ASSERT(handle == &dma);
  counterCalls++;
  if (advanceDuringCopy && counterCalls == 2U)
  {
    /* 复制后首次读取 NDTR 时，模拟 DMA 已追上被复制的区间。 */
    advanceDuringCopy = false;
    holdTc = true; /* 模拟短临界区内 TC 待处理。 */
    for (unsigned i = 0; i < 232U; i++)
    {
      rx[pos++] = 0xAAU;
      if (pos == capacity)
      {
        pos = 0U;
        dma.TcPending = true;
        pendingFull++;
      }
    }
    dma.Remaining = capacity - pos;
  }
  return dma.Remaining;
}


/** @brief 产生串口空闲事件。 */
static void Idle(void)
{
  Event(HAL_UART_RXEVENT_IDLE, pos == 0U ? capacity : pos);
}


/** @brief 按通道位序独立构造一帧标准SBUS。 */
static void Et08Frame(uint8_t *data, unsigned leftY, uint8_t flags)
{
  memset(data, 0, ET08_FRAME_BYTES);
  data[0] = 0x0FU;
  uint16_t channels[16];
  for (unsigned i = 0U; i < 16U; i++) channels[i] = 1024U;
  channels[2] = (uint16_t)leftY;
  channels[4] = 1896U;
  channels[5] = 1493U;
  for (unsigned channel = 0U; channel < 16U; channel++)
    for (unsigned bit = 0U; bit < 11U; bit++)
      if (channels[channel] & (1U << bit))
      {
        unsigned offset = channel * 11U + bit;
        data[1U + offset / 8U] |= (uint8_t)(1U << (offset % 8U));
      }
  data[23] = flags;
}


/** @brief 构造一帧DBUS。 */
static void Dt7Frame(uint8_t *data, unsigned leftY)
{
  memset(data, 0, DT7_FRAME_BYTES);
  uint64_t channels = 1024ULL | (1024ULL << 11U) | (1024ULL << 22U) |
      ((uint64_t)leftY << 33U) | (5ULL << 44U);
  for (unsigned i = 0U; i < 6U; i++) data[i] = (uint8_t)(channels >> (i * 8U));
  data[17] = 4U;
}


/** @brief 读取快照并核对在线状态。 */
static RC_StateTypeDef Read(bool online)
{
  RC_StateTypeDef state;
  HOST_ASSERT(RC_Read(&state) == online);
  HOST_ASSERT(state.Online == online);
  return state;
}


/** @brief 模拟生成的串口和DMA配置并检查错误参数。 */
static void Init(uint32_t mode, RC_Protocol protocol)
{
  dma.Init.Mode = mode;
  tick = 1U;
  RC_InitTypeDef config;
  RC_StructInit(&config);
  HOST_ASSERT(!config.UART && config.Protocol == RC_ET08 && config.TimeoutMs == 200U);
  HOST_ASSERT(!RC_Read(NULL) && RC_Init(&config) == HAL_ERROR);
  config.Protocol = protocol;
  config.UART = &uart;
  uart.Instance = UART5;
  uart.Init.WordLength = UART_WORDLENGTH_9B;
  uart.Init.Parity = UART_PARITY_EVEN;
  uart.Init.StopBits = protocol == RC_ET08 ? UART_STOPBITS_2 : UART_STOPBITS_1;
  uart.Init.Mode = UART_MODE_RX;
  dma.Init.MemInc = DMA_MINC_ENABLE;
  HOST_ASSERT(RC_Init(&config) == HAL_ERROR && !armCalls);
  uart.Init.BaudRate = 100000U;
  HOST_ASSERT(RC_Init(&config) == HAL_OK);
  HOST_ASSERT(RC_Init(&config) == HAL_ERROR && armCalls == 1U);
  HOST_ASSERT(((uintptr_t)rx & 31U) == 0U);
  HOST_ASSERT(uart.Init.StopBits == (protocol == RC_ET08 ? UART_STOPBITS_2 : UART_STOPBITS_1));
  HOST_ASSERT(capacity == (mode == DMA_CIRCULAR ? 256U : 51U));
  HOST_ASSERT(dma.HalfEnabled == (mode == DMA_CIRCULAR));
  HOST_ASSERT(Read(false).DmaCircular == (mode == DMA_CIRCULAR));
}


/** @brief 验证循环接收和失控处理。 */
static void TestCircularEt08(void)
{
  HOST_STEP("循环 DMA 先收到空闲事件再处理延迟的全满中断");
  Init(DMA_CIRCULAR, RC_ET08);
  uint8_t frame[ET08_FRAME_BYTES], noise[6] = {1U, 2U, 3U, 4U, 5U, 6U};
  Et08Frame(frame, 1500U, 0U);
  Feed(noise, sizeof(noise));
  /* 第十帧恰好结束于 DMA 环尾。模拟 UART 的 IDLE 先于 DMA TC 分发。 */
  for (unsigned i = 0U; i < 10U; i++)
  {
    tick += 14U;
    holdTc = i == 9U;
    Feed(frame, sizeof(frame));
    Idle();
    HOST_ASSERT(Read(i != 0U).GoodFrames == i); /* IRQ 只登记，任务才发布。 */
    RC_Poll();
    HOST_ASSERT(Read(true).GoodFrames == i + 1U);
  }
  ServiceTc();
  holdTc = false;
  RC_Poll();
  RC_StateTypeDef state = Read(true);
  HOST_ASSERT(state.DmaHalfEvents == 1U && state.DmaFullEvents == 1U && state.DmaIdleEvents == 10U);
  HOST_ASSERT(state.GoodFrames == 10U && state.BadFrames == 0U && state.DmaRestarts == 0U);
  HOST_ASSERT(state.Input.ET08.LeftY == 476 && armCalls == 1U && abortCalls == 0U);
  HOST_ASSERT(state.Input.ET08.SaSb == 0U && state.Input.ET08.SdSc == 2U);
  HOST_ASSERT(state.Input.ET08.Raw[15] == 1024U && state.Input.ET08.RightX == 0);
  /* 连续流没有 IDLE 时由 HT 推进。最后一个部分帧等 IDLE 补齐。 */
  for (unsigned i = 0U; i < 6U; i++) Feed(frame, sizeof(frame));
  RC_Poll();
  HOST_ASSERT(Read(true).GoodFrames == 15U);
  Idle();
  RC_Poll();
  HOST_ASSERT(Read(true).GoodFrames == 16U);

  /* 错误尾部与中断的帧都要丢弃，下一完整帧能恢复。 */
  frame[24] = 1U;
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  HOST_ASSERT(Read(true).BadFrames >= 1U && Read(true).GoodFrames == 16U);
  Et08Frame(frame, 1600U, 0U);
  Feed(frame, 10U);
  Idle();
  RC_Poll();
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  HOST_ASSERT(Read(true).GoodFrames == 17U && Read(true).Input.ET08.LeftY == 576);

  HOST_STEP("失控优先于丢帧，计时回绕后旧数据不能恢复在线");
  /* 丢帧不覆盖控制快照、不刷新时效。failsafe 优先于丢帧。 */
  uint32_t lastGood = Read(true).LastGoodTick;
  tick++;
  Et08Frame(frame, 1700U, 4U);
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  state = Read(true);
  HOST_ASSERT(state.LastGoodTick == lastGood && state.LostFrames == 1U && state.Input.ET08.LeftY == 576);
  Et08Frame(frame, 1700U, 12U);
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  state = Read(false);
  HOST_ASSERT(state.Failsafe && state.LostFrames == 1U && state.Input.ET08.LeftY == 0);
  Et08Frame(frame, 1500U, 0U);
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  HOST_ASSERT(!Read(true).Failsafe);
  tick += 200U;
  HOST_ASSERT(Read(false).Input.ET08.LeftY == 0);

  /* 一帧在 IRQ 处记录既有时间，任务晚于超时才处理时不可复活。 */
  tick = UINT32_MAX - 99U;
  Feed(frame, sizeof(frame));
  Idle();
  tick += 200U;
  RC_Poll();
  HOST_ASSERT(Read(false).GoodFrames == 18U);
}


/** @brief 连续注入 21 帧不同的摇杆值，验证跨越两次 DMA 环尾时每帧只发布一次。 */
static void TestCircularWrap(void)
{
  HOST_STEP("循环 DMA 连收 21 帧 SBUS，第 11、21 帧跨环尾，逐帧核对摇杆和计数");
  Init(DMA_CIRCULAR, RC_ET08);
  uint8_t frame[ET08_FRAME_BYTES];
  for (unsigned i = 1U; i <= 21U; i++)
  {
    tick += 14U;
    Et08Frame(frame, 1024U + i, 0U);
    /* 第一次跨环尾先处理全满，第二次让空闲先到，写指针已回到环首。 */
    holdTc = i == 21U;
    Feed(frame, sizeof(frame));
    Idle();
    RC_Poll();
    RC_StateTypeDef state = Read(true);
    HOST_ASSERT(state.GoodFrames == i && state.Input.ET08.LeftY == (int)i);
    HOST_ASSERT(state.LastGoodTick == tick && state.BadFrames == 0U);
  }
  ServiceTc();
  RC_Poll();
  RC_StateTypeDef state = Read(true);
  HOST_ASSERT(state.DmaHalfEvents == 2U && state.DmaFullEvents == 2U && state.DmaIdleEvents == 21U);
  HOST_ASSERT(state.GoodFrames == 21U && state.RxOverruns == 0U && armCalls == 1U);
}


/** @brief 验证备用协议首段对齐和多帧合并。 */
static void TestCircularDt7(void)
{
  HOST_STEP("DT7 等待首个空闲边界并按 18 字节解码");
  Init(DMA_CIRCULAR, RC_DT7);
  uint8_t frame[DT7_FRAME_BYTES];
  Dt7Frame(frame, 1100U);
  /* 首段可能从帧中开始，必须先以 IDLE 建立对齐。 */
  Feed(frame + 6U, 12U);
  Idle();
  RC_Poll();
  HOST_ASSERT(Read(false).GoodFrames == 0U);
  for (unsigned i = 0U; i < 16U; i++)
  {
    tick += 7U;
    Feed(frame, sizeof(frame));
    RC_Poll();
    HOST_ASSERT(Read(i != 0U).GoodFrames == i); /* HT/TC不能抢先判定 DBUS 边界。 */
    Idle();
    RC_Poll();
    HOST_ASSERT(Read(true).GoodFrames == i + 1U);
  }
  HOST_ASSERT(Read(true).DmaFullEvents == 1U && Read(true).Input.DT7.LeftY == 76);
  Feed(frame, 5U);
  Idle();
  RC_Poll();
  HOST_ASSERT(Read(true).BadFrames == 1U);
  Feed(frame, sizeof(frame));
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  HOST_ASSERT(Read(true).GoodFrames == 18U);
  HOST_ASSERT(armCalls == 1U);
}


/** @brief 验证异常恢复及重试间隔。 */
static void TestRecovery(void)
{
  HOST_STEP("队列满、数据覆盖和串口异步错误恢复");
  Init(DMA_CIRCULAR, RC_ET08);
  uint8_t frame[ET08_FRAME_BYTES];
  Et08Frame(frame, 1500U, 0U);
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  HOST_ASSERT(Read(true).GoodFrames == 1U);

  /* 队列溢出必须先失效输入，丢弃旧数据，不停 DMA。 */
  for (unsigned i = 0U; i < 16U; i++)
  {
    Feed(frame, 1U);
    Idle();
  }
  HOST_ASSERT(Read(false).Input.ET08.LeftY == 0);
  RC_Poll();
  HOST_ASSERT(Read(false).RxOverruns == 1U && armCalls == 1U);
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  HOST_ASSERT(Read(true).GoodFrames == 2U);

  /* 覆盖触发时没有把新环内容当成原始帧。 */
  for (unsigned i = 0U; i < 11U; i++) Feed(frame, sizeof(frame));
  RC_Poll();
  HOST_ASSERT(Read(false).RxOverruns == 2U && Read(false).GoodFrames == 2U);

  Feed(frame, sizeof(frame));
  Idle();
  UART_HandleTypeDef other = {0};
  HAL_UART_ErrorCallback(&other);
  HOST_ASSERT(Read(false).UartErrors == 0U);
  HAL_UART_ErrorCallback(&uart);
  HOST_ASSERT(Read(false).UartErrors == 1U);
  RC_Poll();
  HOST_ASSERT(abortCalls == 1U && dma.State == HAL_DMA_STATE_ABORT && armCalls == 1U);
  tick += 20U;
  RC_Poll();
  HOST_ASSERT(abortCalls == 1U && armCalls == 1U);
  dma.State = HAL_DMA_STATE_READY;
  uart.RxState = HAL_UART_STATE_READY;
  failArm = true;
  RC_Poll();
  HOST_ASSERT(Read(false).DmaRestartFailures == 1U && armCalls == 2U);
  RC_Poll();
  HOST_ASSERT(armCalls == 2U);
  tick += 10U;
  failArm = false;
  RC_Poll();
  HOST_ASSERT(Read(false).DmaRestarts == 1U && armCalls == 3U);
  HOST_ASSERT(Read(false).GoodFrames == 2U && Read(false).RxOverruns == 2U);
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  HOST_ASSERT(Read(true).GoodFrames == 3U && Read(true).DmaRestarts == 1U);

  /* HAL 开始异步错误终止后，ErrorCallback 可能尚未执行。 */
  dma.State = HAL_DMA_STATE_ABORT;
  uart.RxState = HAL_UART_STATE_READY;
  HOST_ASSERT(Read(false).Input.ET08.LeftY == 0);
  tick += 10U;
  RC_Poll();
  HOST_ASSERT(armCalls == 3U);
  HAL_UART_ErrorCallback(&uart);
  dma.State = HAL_DMA_STATE_READY;
  RC_Poll();
  HOST_ASSERT(Read(false).DmaRestarts == 2U && Read(false).UartErrors == 2U);
}


/** @brief 验证复制期间被覆盖的数据不会发布。 */
static void TestOverwriteDuringCopy(void)
{
  HOST_STEP("复制期间 DMA 追上读位置，撤销本批数据");
  Init(DMA_CIRCULAR, RC_ET08);
  uint8_t frame[ET08_FRAME_BYTES];
  Et08Frame(frame, 1500U, 0U);
  Feed(frame, sizeof(frame));
  Idle();
  counterCalls = 0U;
  advanceDuringCopy = true;
  RC_Poll();
  HOST_ASSERT(Read(false).GoodFrames == 0U && Read(false).RxOverruns == 1U);
  ServiceTc();
  holdTc = false;
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  HOST_ASSERT(Read(true).GoodFrames == 1U);
}


/** @brief 验证兼容的普通 DMA 模式下的中断交接和保护。 */
static void TestNormal(void)
{
  HOST_STEP("普通 DMA 在中断续接，任务接收两帧并剔除残帧");
  Init(DMA_NORMAL, RC_ET08);
  uint8_t frame[ET08_FRAME_BYTES];
  Et08Frame(frame, 1500U, 0U);
  Feed(frame, sizeof(frame));
  Feed(frame, sizeof(frame));
  Idle();
  HOST_ASSERT(Read(false).GoodFrames == 0U && armCalls == 2U);
  RC_Poll();
  HOST_ASSERT(Read(true).GoodFrames == 2U && armCalls == 2U);
  Feed(frame, 5U);
  Idle();
  RC_Poll();
  HOST_ASSERT(Read(true).BadFrames == 1U && armCalls == 3U);

  HOST_STEP("普通 DMA 满 51 字节后续接，跨批次拼出完整帧");
  Feed(frame, sizeof(frame));
  Feed(frame, sizeof(frame));
  Feed(frame, 1U);
  Feed(frame + 1, sizeof(frame) - 1U);
  Idle();
  RC_Poll();
  HOST_ASSERT(Read(true).DmaFullEvents == 1U && Read(true).GoodFrames == 5U && armCalls == 5U);

  HOST_STEP("全满事件留下的单字节帧头超过 200 ms 后不能拼上新数据");
  Feed(frame, sizeof(frame));
  Feed(frame, sizeof(frame));
  Feed(frame, 1U);
  RC_Poll();
  HOST_ASSERT(Read(true).GoodFrames == 7U);
  tick += 200U;
  Feed(frame + 1, sizeof(frame) - 1U);
  Idle();
  RC_Poll();
  HOST_ASSERT(Read(false).GoodFrames == 7U);

  HOST_STEP("普通模式软件环装满，丢弃积压并等待新帧");
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  HOST_ASSERT(Read(true).GoodFrames == 8U);
  for (unsigned i = 0; i < 12U; ++i)
  {
    Et08Frame(frame, 1510U + i, 3U);
    Feed(frame, sizeof(frame));
    Idle();
    tick++;
  }
  HOST_ASSERT(!Read(false).Input.ET08.LeftY);
  RC_Poll();
  HOST_ASSERT(Read(false).RxOverruns == 1U);
  HOST_STEP("丢帧后 199 ms 仍保留旧值，200 ms 失效，失控清零和好帧恢复");
  Et08Frame(frame, 1500U, 3U);
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  RC_StateTypeDef state = Read(true);
  HOST_ASSERT(state.Input.ET08.Digital17 && state.Input.ET08.Digital18);
  Et08Frame(frame, 1700U, 4U);
  tick += 199U;
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  HOST_ASSERT(Read(true).Input.ET08.LeftY == 476 && Read(true).LostFrames == 1U);
  tick++;
  HOST_ASSERT(!Read(false).Input.ET08.LeftY);
  Et08Frame(frame, 1400U, 8U);
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  HOST_ASSERT(Read(false).Failsafe);
  Et08Frame(frame, 1400U, 0U);
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  HOST_ASSERT(!Read(true).Failsafe && Read(true).Input.ET08.LeftY == 376);

  HOST_STEP("标志保留位非法时拒绝更新，拨杆通道不匹配时显示未知");
  Et08Frame(frame, 1400U, 0x10U);
  ET08_StateTypeDef sample = {.LeftY = 321};
  HOST_ASSERT(!ET08_Decode(frame, sizeof(frame), &sample) && sample.LeftY == 321);
  HOST_ASSERT(!ET08_Decode(frame, sizeof(frame) - 1U, &sample));
  HOST_ASSERT(!ET08_Decode(NULL, sizeof(frame), &sample));
  Et08Frame(frame, 1400U, 0U);
  frame[6] = (uint8_t)(frame[6] & 0x0FU);
  frame[7] = (uint8_t)((frame[7] & 0x80U) | 0x40U);  /* CH5 = 1024，位于六档中心以外。 */
  HOST_ASSERT(ET08_Decode(frame, sizeof(frame), &sample));
  HOST_ASSERT(sample.Raw[4] == 1024U && sample.SaSb == ET08_SWITCH_UNKNOWN);

  HOST_STEP("普通 DMA 续接失败时撤销快照，恢复后等待新帧");
  failArm = true;
  Feed(frame, sizeof(frame));
  Idle();
  HOST_ASSERT(!Read(false).Input.ET08.LeftY);
  failArm = false;
  RC_Poll();
  HOST_ASSERT(Read(false).DmaRestarts == 1U);
  Feed(frame, sizeof(frame));
  Idle();
  RC_Poll();
  HOST_ASSERT(Read(true).Input.ET08.LeftY == 376);
}


/** @brief 按命令行选择独立上电场景。 */
int main(int argc, char **argv)
{
  HOST_ASSERT(argc == 2);
  if (strcmp(argv[1], "et08") == 0) TestCircularEt08();
  else if (strcmp(argv[1], "wrap") == 0) TestCircularWrap();
  else if (strcmp(argv[1], "dt7") == 0) TestCircularDt7();
  else if (strcmp(argv[1], "recover") == 0) TestRecovery();
  else if (strcmp(argv[1], "overwrite") == 0) TestOverwriteDuringCopy();
  else if (strcmp(argv[1], "normal") == 0) TestNormal();
  else HOST_ASSERT(false);
  printf("UART5 RX DMA %s PASS\n", argv[1]);
  return 0;
}
