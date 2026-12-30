/** @file test_can_bus.c @brief 用两种板角色验证三路 CAN 软件队列、发送事件及 CAN3 会话。 */
#include "Mc02CanBus.h"
#include "Two_Board_Service.h"
#include "../Host_Trace/HostTrace.h"

#define HOST_CYCLES_PER_US 480U  /*!< 本工程 480 MHz 内核每微秒的 DWT 计数。 */
#define RX_CAPACITY (MC02_CAN_RXQ_SIZE - 1U)  /*!< 环形队列预留一个空槽后的可用帧数。 */

static HostCanPort can1, can2, can3;
static FILE *trace;  /*!< 总回归提供的当前板角色曲线文件，单独运行时为空。 */

#if MC02_BOARD_ROLE == 1
static const uint16_t peerId = LINK_ID_B2_TO_B1, localId = LINK_ID_B1_TO_B2;
static const uint8_t peerRole = BOARD2, peerFlags = ST_ONLINE;
static const uint16_t can2Id = MC02_CAN3_MASTER_ID;
#else
static const uint16_t peerId = LINK_ID_B1_TO_B2, localId = LINK_ID_B2_TO_B1;
static const uint8_t peerRole = BOARD1, peerFlags = REQ_STATUS;
static const uint16_t can2Id = 0x201U;
#endif


/** @brief 清空指定模拟端口，按字偏移 start 分配一段仅供布局检查的消息 RAM 地址。 */
static void HostPort_Init(HostCanPort *port, uint32_t start)
{
  memset(port, 0, sizeof *port);
  port->handle.Instance = &port->regs;
  port->handle.msgRam.StandardFilterSA = SRAMCAN_BASE + 4U * start;
  port->handle.msgRam.EndAddress = SRAMCAN_BASE + 4U * (start + 128U);
}


/** @brief 按本工程三路起始偏移重建主机环境，每组场景都从空队列和零时刻开始。 */
static void InitBuses(void)
{
  HostPort_Init(&can1, 0U);
  HostPort_Init(&can2, 853U);
  HostPort_Init(&can3, 1706U);
  HOST_ASSERT(Mc02Can_Init(&can1.handle, &can2.handle, &can3.handle) == HAL_OK);
}


/** @brief 生成一个经典标准数据帧头，id 为标准帧标识符。 */
static FDCAN_RxHeaderTypeDef Header(uint16_t id)
{
  return (FDCAN_RxHeaderTypeDef){.Identifier = id, .DataLength = FDCAN_DLC_BYTES_8,
    .IdType = FDCAN_STANDARD_ID, .RxFrameType = FDCAN_DATA_FRAME, .FDFormat = FDCAN_CLASSIC_CAN};
}


/** @brief 向模拟端口追加帧头和 8 字节载荷，不触发中断。硬件 FIFO0 已满时置丢帧位并返回 false。 */
static bool QueueRx(HostCanPort *port, FDCAN_RxHeaderTypeDef header, const uint8_t data[8])
{
  if (port->fill == HOST_FIFO0_SIZE)
  {
    port->regs.IR |= FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST;
    return false;
  }

  HostRxSlot *slot = &port->fifo[(port->readIndex + port->fill) % HOST_FIFO0_SIZE];
  slot->header = header;
  memcpy(slot->data, data, sizeof slot->data);
  port->fill++;
  return true;
}


/** @brief 向FIFO0放一帧，CAN1/2触发接收回调，CAN3经正式任务轮询搬运。
 * @param[in,out] port 模拟物理端口。
 * @param[in] header 已构造的帧头。
 * @param[in] data 至少8字节的载荷缓冲，本函数立即复制。
 */
static void Receive(HostCanPort *port, FDCAN_RxHeaderTypeDef header, const uint8_t data[8])
{
  HOST_ASSERT(QueueRx(port, header, data));
  if (port == &can3) Mc02Can_Poll();
  else HAL_FDCAN_RxFifo0Callback(&port->handle, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
}


/** @brief 向 port 注入带标记 marker 和结果 type 的事件，等待正式发送轮询取走。 */
static void TxEvent(HostCanPort *port, uint32_t marker, uint32_t type)
{
  HOST_ASSERT(!port->eventReady);
  port->event = (FDCAN_TxEventFifoTypeDef){.MessageMarker = marker, .EventType = type};
  port->eventReady = true;
}


/** @brief 检查未初始化保护、消息 RAM 错误布局、DWT 余数累加及单次回绕。 */
static void TestInit(void)
{
  HOST_STEP("启动前拒绝发送，检查消息 RAM 重叠和越界");
  uint8_t data[8] = {0};
  HOST_ASSERT(!Mc02Can_Send(3U, localId, 8U, data));
  HOST_ASSERT(Mc02Can_Init(NULL, &can2.handle, &can3.handle) == HAL_ERROR);
  HOST_STEP("过滤配置、控制器启动或通知设置失败时停止初始化，修复后重试");
  HostPort_Init(&can1, 0U);
  HostPort_Init(&can3, 1706U);
  /* CAN2 尚未绑定寄存器，模拟过滤配置失败。 */
  HOST_ASSERT(Mc02Can_Init(&can1.handle, &can2.handle, &can3.handle) == HAL_ERROR);
  HostPort_Init(&can2, 853U);
  can2.failStart = true;
  HOST_ASSERT(Mc02Can_Init(&can1.handle, &can2.handle, &can3.handle) == HAL_ERROR);
  can2.failStart = false;
  can2.failNotify = true;
  HOST_ASSERT(Mc02Can_Init(&can1.handle, &can2.handle, &can3.handle) == HAL_ERROR);
  HOST_ASSERT(can3.handle.State == HAL_FDCAN_STATE_RESET && !Mc02Can_Send(3U, localId, 8U, data));

  InitBuses();
  HOST_ASSERT(can1.handle.State == HAL_FDCAN_STATE_BUSY && can2.handle.State == HAL_FDCAN_STATE_BUSY &&
              can3.handle.State == HAL_FDCAN_STATE_BUSY);
  HOST_ASSERT(can1.regs.IE != 0U && can2.regs.IE != 0U && can3.regs.IE == 0U);
  can2.handle.msgRam.StandardFilterSA = can1.handle.msgRam.EndAddress - 4U;
  HOST_ASSERT(!Mc02Can_MessageRamLayoutOk());
  can2.handle.msgRam.StandardFilterSA = can1.handle.msgRam.EndAddress;
  HOST_ASSERT(Mc02Can_MessageRamLayoutOk());
  can3.handle.msgRam.EndAddress = SRAMCAN_BASE + 2561U * 4U;
  HOST_ASSERT(!Mc02Can_MessageRamLayoutOk());

  HOST_STEP("DWT 不足 1 微秒的余数累加，跨 32 位回绕保持连续");
  InitBuses();
  DWT->CYCCNT = 479U;
  HOST_ASSERT(Mc02Can_Micros() == 0U);
  DWT->CYCCNT++;
  HOST_ASSERT(Mc02Can_Micros() == 1U);
  DWT->CYCCNT = UINT32_MAX;
  HOST_ASSERT(Mc02Can_TimeUs64() == UINT32_MAX / HOST_CYCLES_PER_US);
  DWT->CYCCNT = 320U;
  HOST_ASSERT(Mc02Can_TimeUs64() == ((1ULL << 32) + 320U) / HOST_CYCLES_PER_US);
  HOST_ASSERT(hostPrimask == 0U);
}


/** @brief 验证CAN3无接收中断仍由Poll搬运，CAN1/2的接收中断机制保持原样。 */
static void TestCan3Polling(void)
{
  HOST_STEP("CAN3中断关闭，任务轮询取帧；CAN1/2继续使用接收中断");
  InitBuses();
  uint8_t data[8] = {0x02U};
  Mc02CanFrame frame;
  HOST_ASSERT(QueueRx(&can3, Header(peerId), data));
  Mc02Can_TxPoll();
  HOST_ASSERT(can3.fill == 1U && !Mc02Can_TakeRxBus(3U, &frame));
  DWT->CYCCNT = 1000U * HOST_CYCLES_PER_US;
  Mc02Can_Poll();
  HOST_ASSERT(can3.fill == 0U && Mc02Can_TakeRxBus(3U, &frame));
  HOST_ASSERT(frame.id == peerId && frame.rx_us == 1000U);
  HOST_ASSERT(QueueRx(&can1, Header(0x201U), data));
  Mc02Can_Poll();
  HOST_ASSERT(can1.fill == 1U && !Mc02Can_TakeRxBus(1U, &frame));
  HAL_FDCAN_RxFifo0Callback(&can1.handle, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
  HOST_ASSERT(Mc02Can_TakeRxBus(1U, &frame) && can1.fill == 0U);
}


/** @brief 用驱动累计入队数减去已成功取走的帧数 taken，记录当前深度及累计丢帧。 */
static void TraceQueue(unsigned taken, const char *event)
{
  if (trace)
    fprintf(trace, "queue,%u,%u,%u,%s\n", g_mc02_can_stats.rx_frames[0] + taken,
            g_mc02_can_stats.rx_accepted[0] - taken, g_mc02_can_stats.rx_queue_drops[0], event);
}


/** @brief 持续填满 CAN1 后核对先进先出、满队列保留旧帧、回绕补帧及其他总线独立性。 */
static void TestQueue(void)
{
  HOST_STEP("CAN1 填满 63 帧，第 64 帧丢弃，CAN2 和 CAN3 仍可收包");
  InitBuses();
  Mc02CanFrame frame = {.id = 0x555U};
  uint8_t data[8] = {1U};

  HOST_ASSERT(!Mc02Can_TakeRx(&frame) && frame.id == 0x555U);
  HOST_ASSERT(!Mc02Can_TakeRxBus(0U, &frame) && !Mc02Can_TakeRxBus(4U, &frame));
  TraceQueue(0U, "队列为空");
  for (unsigned i = 1; i <= RX_CAPACITY; ++i)
  {
    data[1] = (uint8_t)i;
    DWT->CYCCNT = i * HOST_CYCLES_PER_US;
    Receive(&can1, Header(0x201U), data);
    TraceQueue(0U, i == RX_CAPACITY ? "队列刚好装满" : "收到新帧");
  }
  HOST_ASSERT(g_mc02_can_stats.rx_accepted[0] == 63U && g_mc02_can_stats.rx_queue_drops[0] == 0U);
  data[1] = 0xFFU;
  Receive(&can1, Header(0x201U), data);
  HOST_ASSERT(g_mc02_can_stats.rx_queue_peak[0] == RX_CAPACITY && g_mc02_can_stats.rx_queue_drops[0] == 1U);
  HOST_ASSERT(g_mc02_can_stats.rx_accepted[0] == RX_CAPACITY && !g_mc02_can_stats.rx_fifo_lost[0]);
  TraceQueue(0U, "满队列丢掉新帧");

  Receive(&can3, Header(peerId), data);
  Receive(&can2, Header(can2Id), data);
  HOST_ASSERT(Mc02Can_TakeRxBus(2U, &frame) && frame.bus == 2U && frame.id == can2Id);
  HOST_ASSERT(Mc02Can_TakeRxBus(3U, &frame) && frame.bus == 3U && frame.id == peerId);
  HOST_ASSERT(!g_mc02_can_stats.rx_queue_drops[1] && !g_mc02_can_stats.rx_queue_drops[2]);

  HOST_STEP("取一帧后重新入队，读写指针回绕，按原顺序排空");
  hostPrimask = 1U;
  HOST_ASSERT(!Mc02Can_TakeRxBus(1U, NULL));
  HOST_ASSERT(Mc02Can_TakeRxBus(1U, &frame) && frame.data[1] == 1U && frame.rx_us == 1U);
  HOST_ASSERT(hostPrimask == 1U);
  hostPrimask = 0U;
  TraceQueue(1U, "取出队首");
  data[1] = 0xA5U;
  Receive(&can1, Header(0x201U), data);
  TraceQueue(1U, "腾出的空位可以再次写入");
  for (unsigned i = 2; i <= RX_CAPACITY; ++i)
  {
    HOST_ASSERT(Mc02Can_TakeRxBus(1U, &frame) && frame.bus == 1U && frame.dlc == 8U);
    HOST_ASSERT(frame.data[1] == i && frame.rx_us == i);
    TraceQueue(i, "按顺序取出旧帧");
  }
  HOST_ASSERT(Mc02Can_TakeRx(&frame) && frame.data[1] == 0xA5U);
  HOST_ASSERT(!Mc02Can_TakeRxBus(1U, &frame) && frame.data[1] == 0xA5U && !hostPrimask);
  HOST_ASSERT(g_mc02_can_stats.rx_accepted[0] == RX_CAPACITY + 1U && g_mc02_can_stats.rx_queue_drops[0] == 1U);
  TraceQueue(RX_CAPACITY + 1U, "取出补入帧，队列恢复为空");
}


/** @brief 验证 CAN3 帧格式与角色路由拒收记录，独立模拟读取失败、丢帧标志和总线状态变化。 */
static void TestErrors(void)
{
  HOST_STEP("扩展帧、远程帧、FD 帧、超长 DLC、反向 ID 与短帧均拒收");
  InitBuses();
  uint8_t data[8] = {0x12U, 0x34U};
  Mc02CanFrame frame;
  FDCAN_RxHeaderTypeDef header = Header(peerId);
  header.IdType = FDCAN_EXTENDED_ID;
  Receive(&can3, header, data);
  header = Header(peerId);
  header.RxFrameType = FDCAN_REMOTE_FRAME;
  Receive(&can3, header, data);
  header = Header(peerId);
  header.FDFormat = FDCAN_FD_CAN;
  Receive(&can3, header, data);
  header = Header(peerId);
  header.DataLength = FDCAN_DLC_BYTES_12;
  Receive(&can3, header, data);
  HOST_ASSERT(g_mc02_can_stats.bad_frames[2] == 4U &&
              g_mc02_can_stats.last_rejected_verdict[2] == MC02_CAN_REJECT_FRAME_TYPE);
  Receive(&can3, Header(localId), data);
  HOST_ASSERT(g_mc02_can_stats.last_rejected_verdict[2] == MC02_CAN_REJECT_ID);
  DWT->CYCCNT = 50U * HOST_CYCLES_PER_US;
  const uint32_t shortDlc[] = {FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
    FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5, FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7};
  for (unsigned length = 0; length < LINK_DLC; ++length)
  {
    header.DataLength = shortDlc[length];
    Receive(&can3, header, data);
    HOST_ASSERT(g_mc02_can_stats.last_rejected_verdict[2] == MC02_CAN_REJECT_DLC &&
                g_mc02_can_stats.last_rejected_dlc[2] == length);
  }
  HOST_ASSERT(g_mc02_can_stats.last_rejected_dlc[2] == 7U && g_mc02_can_stats.last_rejected_id[2] == peerId);
  HOST_ASSERT(g_mc02_can_stats.last_rejected_us[2] == 50U && g_mc02_can_stats.last_rejected_data[2][1] == 0x34U);
  HOST_ASSERT(g_mc02_can_stats.rx_rejected[2] == 13U && !Mc02Can_TakeRx(&frame));

  HOST_STEP("未绑定句柄触发的接收和错误回调不影响三路统计");
  FDCAN_HandleTypeDef unknown = {0};
  HAL_FDCAN_RxFifo0Callback(&unknown, FDCAN_IT_RX_FIFO0_MESSAGE_LOST);
  HAL_FDCAN_ErrorStatusCallback(&unknown, FDCAN_IT_BUS_OFF);
  for (unsigned i = 0; i < MC02_CAN_BUS_COUNT; ++i)
  {
    HOST_ASSERT(!g_mc02_can_stats.rx_fifo_lost[i] && !g_mc02_can_stats.bus_offs[i]);
  }

  HOST_STEP("模拟CAN3 FIFO0读取失败，下次任务轮询取回原帧");
  can3.failRead = true;
  Receive(&can3, Header(peerId), data);
  HOST_ASSERT(can3.fill == 1U && !Mc02Can_TakeRx(&frame) && g_mc02_can_stats.rx_frames[2] == 13U);
  Mc02Can_Poll();
  HOST_ASSERT(Mc02Can_TakeRx(&frame) && frame.bus == 3U && frame.data[0] == data[0]);

  HOST_STEP("CAN3 FIFO0积压16帧再溢出，一轮任务按序搬空，硬件与软件丢帧分开统计");
  for (unsigned i = 0; i < HOST_FIFO0_SIZE; ++i)
  {
    data[0] = (uint8_t)i;
    HOST_ASSERT(QueueRx(&can3, Header(peerId), data));
  }
  HOST_ASSERT(!QueueRx(&can3, Header(peerId), data));
  Mc02Can_Poll();
  HOST_ASSERT(can3.fill == 0U && g_mc02_can_stats.rx_queue_peak[2] == HOST_FIFO0_SIZE);
  HOST_ASSERT(!g_mc02_can_stats.rx_queue_drops[2] && g_mc02_can_stats.rx_fifo_lost[2] == 1U);
  for (unsigned i = 0; i < HOST_FIFO0_SIZE; ++i)
  {
    HOST_ASSERT(Mc02Can_TakeRxBus(3U, &frame) && frame.data[0] == i);
  }
  HOST_ASSERT(!Mc02Can_TakeRx(&frame));
  Receive(&can3, Header(peerId), data);
  HOST_ASSERT(Mc02Can_TakeRxBus(3U, &frame) && frame.id == peerId);
  can2.regs.IR = FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST | FDCAN_FLAG_TX_EVT_FIFO_ELT_LOST;
  Mc02Can_Poll();
  Mc02Can_Poll();
  HOST_ASSERT(g_mc02_can_stats.rx_fifo_lost[2] == 1U && g_mc02_can_stats.rx_fifo_lost[1] == 1U);
  HOST_ASSERT(g_mc02_can_stats.tx_event_lost[1] == 1U && !can2.regs.IR && !can3.regs.IR);

  HOST_STEP("总线关闭、错误被动和警告状态解除后保留历史次数");
  can2.regs.PSR = FDCAN_PSR_BO | FDCAN_PSR_EP | FDCAN_PSR_EW;
  HAL_FDCAN_ErrorStatusCallback(&can2.handle, FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ERROR_WARNING);
  HOST_ASSERT(g_mc02_can_stats.bus_off[1] && g_mc02_can_stats.error_passive_active[1] &&
              g_mc02_can_stats.error_warning_active[1] && !g_mc02_can_stats.bus_off[2]);
  can2.regs.PSR = 0U;
  Mc02Can_Poll();
  HOST_ASSERT(!g_mc02_can_stats.bus_off[1] && !g_mc02_can_stats.error_passive_active[1] &&
              !g_mc02_can_stats.error_warning_active[1]);
  HOST_ASSERT(g_mc02_can_stats.bus_offs[1] == 1U && g_mc02_can_stats.error_passive[1] == 1U &&
              g_mc02_can_stats.error_warnings[1] == 1U);
  Mc02Can_ResetStats();
  HOST_ASSERT(!g_mc02_can_stats.bus_offs[1] && !g_mc02_can_stats.rx_frames[2]);
}


/** @brief 检查每路单独跟踪一笔发送，只有总线和标记都匹配时才能回写请求。 */
static void TestTx(void)
{
  HOST_STEP("路由拒绝、硬件队列满、同路忙与跨总线并发");
  InitBuses();
  uint8_t data[8] = {LINK_VERSION};
  Mc02CanTxRequest request = {0}, other = {0};

  HOST_ASSERT(Mc02Can_SendRequest(3U, peerId, 8U, data, &request) == HAL_ERROR);
  HOST_ASSERT(g_mc02_can_stats.tx_rejected[2] == 1U && !request.Pending);
  can3.failWrite = true;
  HOST_ASSERT(Mc02Can_SendRequest(3U, localId, 8U, data, &request) == HAL_ERROR);
  HOST_ASSERT(!request.Pending && !g_mc02_can_stats.tx_pending[2] && g_mc02_can_stats.tx_failed[2] == 1U);
  can3.failWrite = false;
  HOST_ASSERT(Mc02Can_SendRequest(3U, localId, 8U, data, &request) == HAL_OK);
  HOST_ASSERT(request.Pending && request.Bus == 3U && !request.Flags && can3.tx.MessageMarker == 1U);
  HOST_ASSERT(can3.tx.Identifier == localId && can3.tx.DataLength == FDCAN_DLC_BYTES_8 &&
              can3.tx.TxEventFifoControl == FDCAN_STORE_TX_EVENTS && can3.tx.FDFormat == FDCAN_CLASSIC_CAN);
  HOST_ASSERT(Mc02Can_SendRequest(3U, localId, 8U, data, &other) == HAL_BUSY);
  HOST_ASSERT(!other.Pending && g_mc02_can_stats.tx_busy[2] == 1U);
  uint8_t zero[8] = {0};
  HOST_ASSERT(Mc02Can_SendRequest(1U, 0x200U, 8U, zero, &other) == HAL_OK);
  HOST_ASSERT(can1.tx.MessageMarker == can3.tx.MessageMarker);

  HOST_STEP("相同标记分总线处理，错误标记不完成请求，中止后仍发出按成功处理");
  TxEvent(&can1, can1.tx.MessageMarker, FDCAN_TX_EVENT);
  TxEvent(&can3, can3.tx.MessageMarker + 1U, FDCAN_TX_EVENT);
  Mc02Can_TxPoll();
  HOST_ASSERT(!other.Pending && other.Flags == FDCAN_TX_EVENT && request.Pending);
  HOST_ASSERT(g_mc02_can_stats.tx_pending[2] == 1U && !g_mc02_can_stats.tx_completed[2]);
  Mc02Can_Abort(&request);
  HOST_ASSERT(request.Pending && can3.aborts == 1U && !can1.aborts);
  TxEvent(&can3, can3.tx.MessageMarker, FDCAN_TX_IN_SPITE_OF_ABORT);
  DWT->CYCCNT = 100U * HOST_CYCLES_PER_US;
  Mc02Can_Poll();
  HOST_ASSERT(!request.Pending && request.Flags == FDCAN_TX_EVENT && request.DoneUs == 100U);
  HOST_ASSERT(g_mc02_can_stats.last_tx_event_type[2] == FDCAN_TX_IN_SPITE_OF_ABORT);

  HOST_STEP("发送等待 3000 微秒仍在途，3001 微秒释放，迟到事件不能完成下一笔");
  HOST_ASSERT(Mc02Can_SendRequest(3U, localId, 8U, data, &request) == HAL_OK);
  const uint32_t expired = can3.tx.MessageMarker;
  HOST_ASSERT(request.SubmitUs == 100U && !request.DoneUs && !request.Flags);
  DWT->CYCCNT += MC02_CAN_TX_TIMEOUT_US * HOST_CYCLES_PER_US;
  Mc02Can_TxPoll();
  HOST_ASSERT(request.Pending && !g_mc02_can_stats.tx_timeouts[2]);
  DWT->CYCCNT += HOST_CYCLES_PER_US;
  Mc02Can_TxPoll();
  HOST_ASSERT(!request.Pending && !request.Flags && request.DoneUs == 3101U && can3.aborts == 2U);
  HOST_ASSERT(g_mc02_can_stats.tx_timeouts[2] == 1U && !g_mc02_can_stats.tx_pending[2]);
  HOST_ASSERT(Mc02Can_SendRequest(3U, localId, 8U, data, &request) == HAL_OK);
  TxEvent(&can3, expired, FDCAN_TX_EVENT);
  Mc02Can_TxPoll();
  HOST_ASSERT(request.Pending && !request.Flags);
  TxEvent(&can3, can3.tx.MessageMarker, 0U);
  Mc02Can_TxPoll();
  HOST_ASSERT(!request.Pending && !request.Flags && g_mc02_can_stats.tx_failed[2] == 3U);
  HOST_ASSERT(Mc02Can_Send(3U, localId, 8U, data));
  TxEvent(&can3, can3.tx.MessageMarker, FDCAN_TX_EVENT);
  Mc02Can_TxPoll();
  HOST_ASSERT(g_mc02_can_stats.tx_completed[2] == 2U && !g_mc02_can_stats.tx_pending[2]);
}


/** @brief 在 atUs 微秒收到对端序号 seq 的帧，echo 为对端回显的本机序号，badCrc 用于破坏校验。 */
static void PeerFrame(uint32_t atUs, uint8_t seq, uint8_t echo, bool badCrc)
{
  uint8_t data[8];
  HOST_ASSERT(link_encode(peerRole, seq, peerFlags, 0U, 0U, echo, data));
  if (badCrc) data[7] ^= 1U;
  DWT->CYCCNT = atUs * HOST_CYCLES_PER_US;
  Receive(&can3, Header(peerId), data);
}


/** @brief 按服务采样时间 nowUs 推进协议并记录在线和会话状态，返回本轮接受的新帧数。 */
static int PollLink(Link *link, uint32_t nowUs, const char *event)
{
  /* 中断可能发生在主循环读完 nowUs 之后，此时硬件计数器已经走得更远。 */
  if (DWT->CYCCNT < nowUs * HOST_CYCLES_PER_US) DWT->CYCCNT = nowUs * HOST_CYCLES_PER_US;
  int count = TwoBoardService_Poll(link, nowUs);
  if (trace)
    fprintf(trace, "link,%u,%d,%d,%s\n", nowUs, link->peer_online, link->session_valid, event);
  return count;
}


/** @brief 从真实 FIFO0 回调走到板间服务，验证同轮收发次序、时标、超时和新回显重建会话。 */
static void TestLink(void)
{
  HOST_STEP("CAN3 帧入队，先收到回显时只能确认对端在线");
  InitBuses();
  Link link;
  uint32_t counters[5];
  TwoBoardService_Init();
  link_init(&link, MC02_BOARD_ROLE, 0U);
  HOST_ASSERT(PollLink(&link, 20000U, "提交序号 1，等待发送事件") == 0);
  HOST_ASSERT(can3.tx.Identifier == localId && can3.txData[2] == 1U && !link.tx_frames);
  PeerFrame(20400U, 10U, 1U, false);
  HOST_ASSERT(PollLink(&link, 20500U, "回显早于发送确认，仅单向在线") == 1);
  HOST_ASSERT(link.peer_online && !link.session_valid && !link.echo_ok && link.last_rx_us == 20400U);

  HOST_STEP("同一轮先确认 TX Event 再处理回显，重复帧和 CRC 错帧不续期");
  TxEvent(&can3, can3.tx.MessageMarker, FDCAN_TX_EVENT);
  PeerFrame(20900U, 11U, 1U, false);
  HOST_ASSERT(PollLink(&link, 21000U, "本机发送成功，新回显建立会话") == 1);
  HOST_ASSERT(link.tx_frames == 1U && link.session_valid && link.echo_ok && link.echo_tx_us == 21000U);
  PeerFrame(21100U, 11U, 1U, false);
  PeerFrame(21300U, 12U, 1U, true);
  HOST_ASSERT(PollLink(&link, 21500U, "忽略重复帧和 CRC 错帧") == 0);
  HOST_ASSERT(link.rx_bad == 1U && link.rx_duplicates == 1U && link.last_rx_us == 20900U);
  HOST_ASSERT(g_mc02_can_stats.rx_accepted[2] == 4U && link.rx_frames == 2U);

  HOST_STEP("同轮取走多帧，保留到达时标，晚于采样的时标限制到本轮");
  uint8_t data[8] = {1U};
  Receive(&can1, Header(0x201U), data);
  Receive(&can2, Header(can2Id), data);
  PeerFrame(21600U, 12U, 1U, false);
  PeerFrame(21800U, 13U, 1U, false);
  HOST_ASSERT(PollLink(&link, 22000U, "连续处理两帧，保留 CAN1 和 CAN2 数据") == 2);
  HOST_ASSERT(link.rx_last_seq == 13U && link.last_rx_us == 21800U);
  Mc02CanFrame frame;
  HOST_ASSERT(Mc02Can_TakeRx(&frame) && frame.bus == 1U);
  HOST_ASSERT(Mc02Can_TakeRx(&frame) && frame.bus == 2U);
  HOST_ASSERT(!Mc02Can_TakeRx(&frame));
  PeerFrame(23001U, 14U, 1U, false);
  HOST_ASSERT(PollLink(&link, 23000U, "中断晚于主循环采样 1 微秒") == 1);
  HOST_ASSERT(link.last_rx_us == 23000U && !link.rx_stale);

  HOST_STEP("驱动发送超时不提交协议历史，下一周期复用原序号");
  HOST_ASSERT(PollLink(&link, 40000U, "发送序号 2，回显对端最新序号") == 0);
  HOST_ASSERT(can3.txData[2] == 2U && can3.txData[6] == 14U);
  HOST_ASSERT(PollLink(&link, 43001U, "驱动超时，撤销待发记录") == 0);
  HOST_ASSERT(!link.tx_pending_seq && link.tx_frames == 1U && link.tx_next_seq == 2U);
  HOST_ASSERT(PollLink(&link, 60000U, "重试序号 2") == 0 && can3.txData[2] == 2U);
  TxEvent(&can3, can3.tx.MessageMarker, FDCAN_TX_EVENT);
  HOST_ASSERT(PollLink(&link, 61000U, "重试发送成功") == 0);
  TwoBoardService_ReadCounters(NULL);  /* 空输出应直接返回，保留原计数。 */
  TwoBoardService_ReadCounters(counters);
  HOST_ASSERT(counters[0] == 3U && counters[2] == 2U && counters[3] == 1U && link.tx_frames == 2U);

  HOST_STEP("到期同轮先收新帧，排队超过 100 毫秒的旧帧不能阻止掉线");
  PeerFrame(122900U, 15U, 2U, false);
  HOST_ASSERT(PollLink(&link, 123000U, "超时检查前处理新帧，保持在线") == 1);
  HOST_ASSERT(!link.rx_timeouts && link.session_valid && link.last_rx_us == 122900U);
  TxEvent(&can3, can3.tx.MessageMarker, FDCAN_TX_EVENT);
  HOST_ASSERT(PollLink(&link, 124000U, "确认第三次成功发送") == 0);
  PeerFrame(124100U, 16U, 3U, false);
  HOST_ASSERT(PollLink(&link, 224101U, "排队超时，链路断开") == 0);
  HOST_ASSERT(link.rx_stale == 1U && link.rx_timeouts == 1U && link.resync_pending);
  HOST_ASSERT(!link.peer_online && !link.session_valid && !link.echo_ok);

  HOST_STEP("续接序号只恢复在线，新发送完成并收到对应回显才恢复会话");
  HOST_ASSERT(can3.txData[2] == 4U);
  TxEvent(&can3, can3.tx.MessageMarker, FDCAN_TX_EVENT);
  HOST_ASSERT(PollLink(&link, 225000U, "断线后确认本端新发送，等待对端回显") == 0);
  HOST_ASSERT(!link.peer_online && !link.session_valid);
  PeerFrame(235900U, 16U, 2U, false);
  HOST_ASSERT(PollLink(&link, 236000U, "旧回显不能恢复会话") == 1);
  HOST_ASSERT(link.peer_online && !link.session_valid && link.awaiting_session);
  PeerFrame(249900U, 17U, 4U, false);
  HOST_ASSERT(PollLink(&link, 250000U, "新回显确认，双向会话恢复") == 1);
  HOST_ASSERT(link.session_valid && link.echo_ok && !link.resync_pending && !link.awaiting_session);
  HOST_ASSERT(!link_can_act(&link, REQ_DIAL_PERMIT, ST_DIAL_READY));
}


/** @brief 按当前板角色运行全部场景，可选参数为曲线 CSV 文件路径，写入失败返回非零。 */
int main(int argc, char **argv)
{
  if (argc == 2)
  {
    trace = fopen(argv[1], "w");
    if (!trace) return EXIT_FAILURE;
    fprintf(trace, "scene,x,a,b,event\n");
  }

  TestInit();
  TestCan3Polling();
  TestQueue();
  TestErrors();
  TestTx();
  TestLink();
  if (trace && fclose(trace) != 0) return EXIT_FAILURE;
  printf("ok CAN driver and CAN3 service role%d\n", MC02_BOARD_ROLE);
  return EXIT_SUCCESS;
}
