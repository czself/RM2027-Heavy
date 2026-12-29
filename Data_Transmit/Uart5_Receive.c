/** @file Uart5_Receive.c
 *  @brief 由步兵 RC_Control.c 拆出，适配 H723，普通和循环 DMA 均在任务中交付字节。
 */
#include "Uart5_Receive.h"
#include <string.h>

#define RX_DMA_BYTES 256U                /*!< 循环 DMA 和软件字节环的容量，单位为字节，必须为 2 的幂。 */
#define RX_NORMAL_BYTES 51U              /*!< 普通 DMA 每次最多接收 51 字节，可容纳两帧 SBUS 并留出空闲检测余量。 */
#define RX_EVENT_CAPACITY 16U            /*!< 事件环槽数，保留一个空槽用于区分满与空。 */
#define RX_RETRY_MS 10U                  /*!< 两次异常恢复尝试的最小间隔，ms。 */
#define RX_DMA_MASK (RX_DMA_BYTES - 1U)  /*!< 累计字节位置转换为环内下标的掩码。 */

typedef struct
{
  uint32_t End;                             /*!< 事件包含的最后一字节之后的累计位置。 */
  uint32_t Tick;                            /*!< IRQ 记录的接收时刻，ms。 */
  bool Idle;                                /*!< IDLE 提供一个物理批次边界。 */
} RxEvent;

static UART_HandleTypeDef *port;        /*!< 仅板1正式固件绑定 UART5。 */
static volatile Uart5ReceiveStatus stats;
static volatile bool restart, queueOverrun;  /*!< 中断置位，任务处理后复位。 */
static uint8_t buffer[RX_DMA_BYTES] __attribute__((aligned(32)));  /*!< 循环 DMA 直接写，普通模式由中断复制。 */
static uint8_t normalDma[64] __attribute__((aligned(32)));  /*!< 普通模式临时区，独占两条缓存行。 */
static RxEvent queue[RX_EVENT_CAPACITY];
static volatile uint8_t head, tail;     /*!< 中断写入 head，任务推进 tail。 */
static uint32_t completedBytes;          /*!< 循环 DMA 已分发全满中断的累计字节数。 */
static volatile uint32_t queuedEnd, readEnd;  /*!< 中断已提交、任务已取出的累计位置。 */
static uint32_t lastRecoveryTick;
static bool recoveryAttempted;


/** @brief 若启用了 H7 数据缓存，在启动 DMA 或读取接收区前丢弃独占缓存行中的旧值。 */
static void InvalidateRx(void)
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
  if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U)
  {
    if (stats.Circular) SCB_InvalidateDCache_by_Addr((uint32_t *)buffer, sizeof(buffer));
    else SCB_InvalidateDCache_by_Addr((uint32_t *)normalDma, sizeof(normalDma));
  }
#endif
}


/** @brief 仅在 DMA 停止且中断受保护时重置事件队列和读写位置，累计统计保留。 */
static void ResetQueue(void)
{
  head = tail = 0U;
  queueOverrun = false;
  completedBytes = queuedEnd = readEnd = 0U;
}


/** @brief 开始接收到空闲中断，普通模式只在空闲或全满时交接，返回 HAL 启动结果。 */
static HAL_StatusTypeDef Arm(void)
{
  InvalidateRx();
  HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(port, stats.Circular ? buffer : normalDma,
      stats.Circular ? RX_DMA_BYTES : RX_NORMAL_BYTES);
  if (status == HAL_OK && !stats.Circular) __HAL_DMA_DISABLE_IT(port->hdmarx, DMA_IT_HT);
  return status;
}


/** @brief 核对 UART5 及接收 DMA，绑定和首次启动一起完成，失败允许重新初始化。 */
HAL_StatusTypeDef Uart5Receive_Init(UART_HandleTypeDef *uart)
{
  if (port != NULL || uart == NULL || uart->Instance != UART5 || uart->hdmarx == NULL ||
      uart->hdmarx->Init.Direction != DMA_PERIPH_TO_MEMORY ||
      uart->hdmarx->Init.MemDataAlignment != DMA_MDATAALIGN_BYTE ||
      uart->hdmarx->Init.PeriphDataAlignment != DMA_PDATAALIGN_BYTE ||
      uart->hdmarx->Init.MemInc != DMA_MINC_ENABLE ||
      (uart->hdmarx->Init.Mode != DMA_NORMAL && uart->hdmarx->Init.Mode != DMA_CIRCULAR))
    return HAL_ERROR;

  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  port = uart;
  stats = (Uart5ReceiveStatus){.Circular = uart->hdmarx->Init.Mode == DMA_CIRCULAR};
  restart = recoveryAttempted = false;
  ResetQueue();
  HAL_StatusTypeDef status = Arm();
  if (status != HAL_OK) port = NULL;
  __set_PRIMASK(irq);
  return status;
}


/** @brief 空闲回调已在中断内续接，任务看到非忙状态说明接收异常停止。 */
static bool Stopped(void)
{
  return port->RxState != HAL_UART_STATE_BUSY_RX || port->hdmarx->State != HAL_DMA_STATE_BUSY;
}


/** @brief 在短临界区读取累计写位置。全满标志在采样期间变化时重读，失败留到下一轮。 */
static bool WritePosition(uint32_t *position)
{
  if (!stats.Circular)
  {
    *position = queuedEnd;
    return true;
  }
  DMA_HandleTypeDef *dma = port->hdmarx;
  uint32_t tc = __HAL_DMA_GET_TC_FLAG_INDEX(dma);
  for (unsigned attempt = 0U; attempt < 3U; attempt++)
  {
    bool full = __HAL_DMA_GET_FLAG(dma, tc) != RESET;
    uint32_t remaining = __HAL_DMA_GET_COUNTER(dma);
    if (remaining == 0U || remaining > RX_DMA_BYTES ||
        full != (__HAL_DMA_GET_FLAG(dma, tc) != RESET)) continue;
    /* TC 已置位但 HAL 尚未分发回调时，NDTR 已进入下一圈。 */
    *position = completedBytes + (full ? RX_DMA_BYTES : 0U) + RX_DMA_BYTES - remaining;
    return true;
  }
  return false;
}


/** @brief 同抢占优先级的 UART5 和 DMA 中断依次登记批次末尾、时间和空闲边界。 */
static void QueueEvent(uint32_t end, uint32_t tick, bool idle)
{
  uint32_t length = end - queuedEnd;
  /* IDLE 可能先报告同一个位置，迟到的 HT/TC 只记事件计数。 */
  if (length == 0U && !idle) return;
  if (length > RX_DMA_BYTES && queuedEnd - end <= RX_DMA_BYTES && !idle) return;
  uint8_t next = (uint8_t)((head + 1U) % RX_EVENT_CAPACITY);
  if (length > RX_DMA_BYTES || next == tail)
  {
    queueOverrun = true;
    return;
  }
  queue[head] = (RxEvent){.End = end, .Tick = tick, .Idle = idle};
  queuedEnd = end;
  __DMB();
  head = next;
}

/** @brief UART5 或 DMA 中断交接新数据，循环模式只登记位置，普通模式复制后续接。 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
  if (port == NULL || uart != port) return;
  HAL_UART_RxEventTypeTypeDef type = HAL_UARTEx_GetRxEventType(uart);
  uint32_t tick = HAL_GetTick();
  if (type == HAL_UART_RXEVENT_HT) stats.Half++;
  else if (type == HAL_UART_RXEVENT_TC) stats.Full++;
  else stats.Idle++;

  if (stats.Circular)
  {
    if (type == HAL_UART_RXEVENT_TC) completedBytes += RX_DMA_BYTES;
    if (restart || queueOverrun) return;
    if (type == HAL_UART_RXEVENT_HT) QueueEvent(completedBytes + RX_DMA_BYTES / 2U, tick, false);
    else if (type == HAL_UART_RXEVENT_TC) QueueEvent(completedBytes, tick, false);
    else
    {
      uint32_t writer;
      if (size != 0U && size <= RX_DMA_BYTES && WritePosition(&writer))
        QueueEvent(writer - ((writer - size) & RX_DMA_MASK), tick, true);
      else
        queueOverrun = true;
    }
    return;
  }

  /* 普通模式由 HAL 停止本批接收。先复制到软件环，随后立即重新挂接。 */
  if (restart || type == HAL_UART_RXEVENT_HT) return;
  if (!size || size > RX_NORMAL_BYTES || queuedEnd - readEnd + size > RX_DMA_BYTES)
    queueOverrun = true;
  if (!queueOverrun)
  {
    InvalidateRx();
    uint32_t start = queuedEnd & RX_DMA_MASK;
    unsigned first = RX_DMA_BYTES - start;
    if (first > size) first = size;
    memcpy(buffer + start, normalDma, first);
    memcpy(buffer, normalDma + first, size - first);
    QueueEvent(queuedEnd + size, tick, type == HAL_UART_RXEVENT_IDLE);
  }
  if (Arm() != HAL_OK) restart = true;
}


/** @brief 错误由 IRQ 标记，控制任务失效快照并执行恢复。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
  if (port == NULL || uart != port) return;
  stats.Errors++;
  restart = true;
}

/** @brief 放弃被覆盖的区间，记录失步并等待下一份完整数据，DMA 继续运行。 */
static void DropQueue(uint32_t writer)
{
  readEnd = queuedEnd = writer;
  tail = head;
  stats.Overruns++;
  queueOverrun = false;
}

/** @brief 逐批复制后再次检查 DMA 写位置，只有未被覆盖的数据才交给板级任务解码。 */
static bool Drain(Uart5ReceiveHandler handler)
{
  uint8_t bytes[RX_DMA_BYTES];
  /* 一轮至多消费队列容量，单轮复制的有效字节数由 DMA 环限制。 */
  for (unsigned count = 0U; count < RX_EVENT_CAPACITY; count++)
  {
    uint32_t irq = __get_PRIMASK(), writer;
    __disable_irq();
    if (restart || Stopped() || !WritePosition(&writer))
    {
      __set_PRIMASK(irq);
      return !restart && !Stopped();
    }
    if (queueOverrun || writer - readEnd > RX_DMA_BYTES)
    {
      DropQueue(writer);
      __set_PRIMASK(irq);
      return false;
    }
    if (tail == head)
    {
      __set_PRIMASK(irq);
      return true;
    }
    RxEvent event = queue[tail];
    unsigned length = event.End - readEnd;
    if (length > writer - readEnd)
    {
      DropQueue(writer);
      __set_PRIMASK(irq);
      return false;
    }
    __set_PRIMASK(irq);
    unsigned start = readEnd & RX_DMA_MASK;
    unsigned first = RX_DMA_BYTES - start;
    if (first > length) first = length;
    if (stats.Circular) InvalidateRx();
    memcpy(bytes, buffer + start, first);
    memcpy(bytes + first, buffer, length - first);
    __DMB();

    /* IRQ 可以抢占复制，DMA 也在写入。复制后再确认源字节未被覆盖。 */
    __disable_irq();
    if (restart || Stopped() || !WritePosition(&writer))
    {
      __set_PRIMASK(irq);
      return !restart && !Stopped();
    }
    if (queueOverrun || writer - readEnd > RX_DMA_BYTES)
    {
      DropQueue(writer);
      __set_PRIMASK(irq);
      return false;
    }
    tail = (uint8_t)((tail + 1U) % RX_EVENT_CAPACITY);
    readEnd = event.End;
    __set_PRIMASK(irq);
    handler(bytes, length, event.Tick, event.Idle);
  }
  return true;
}

/** @brief 任务按毫秒时标限制恢复频率，等待 HAL 异步停止完成后清队列并重启。 */
static void Recover(uint32_t now)
{
  UART_HandleTypeDef *uart = port;
  if (recoveryAttempted && now - lastRecoveryTick < RX_RETRY_MS) return;
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  if (uart->hdmarx->State == HAL_DMA_STATE_ABORT)
  {
    __set_PRIMASK(irq);
    return;
  }
  lastRecoveryTick = now;
  recoveryAttempted = true;

  /* AbortReceive_IT 只提交停止请求。恢复 IRQ 后允许 HAL 完成停止。 */
  (void)HAL_UART_AbortReceive_IT(uart);
  if (uart->RxState == HAL_UART_STATE_READY && uart->hdmarx->State == HAL_DMA_STATE_READY)
  {
    ResetQueue();
    restart = Arm() != HAL_OK;
    if (restart) stats.Failures++;
    else stats.Restarts++;
  }
  __set_PRIMASK(irq);
}

/** @brief 任务先处理异常恢复，再限量取出批次，发生失步时通知调用方撤销输入。 */
bool Uart5Receive_Poll(Uart5ReceiveHandler handler)
{
  if (port == NULL || handler == NULL) return false;
  if (restart || Stopped())
  {
    restart = true;
    Recover(HAL_GetTick());
    return false;
  }
  return Drain(handler);
}


/** @brief 在短临界区内同时复制中断计数和接收状态。 */
bool Uart5Receive_ReadStatus(Uart5ReceiveStatus *status)
{
  if (!port || !status) return false;
  uint32_t irq = __get_PRIMASK();
  __disable_irq();
  *status = stats;
  bool ready = !restart && !queueOverrun && !Stopped();
  __set_PRIMASK(irq);
  return ready;
}
