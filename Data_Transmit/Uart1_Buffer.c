/**
  * @file    Uart1_Buffer.c
  * @brief   USART1 文本整帧入队和非阻塞中断发送。
  */
#include "Uart1_Buffer.h"
#include "usart.h"
#include <stdarg.h>
#include <stdbool.h>
#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#define UART1_TX_BUFFER_SIZE 4096U       /*!< USART1 发送环形缓冲容量，字节。 */
#define UART1_TEXT_BUFFER_SIZE 512U      /*!< 单条格式化文本最大容量，字节。 */

#define UART1_TX_IRQ_PRIORITY 6U        /*!< 发送中断抢占优先级，低于 CAN 的 5。 */

static uint8_t txBuffer[UART1_TX_BUFFER_SIZE];

static _Atomic uint16_t txHead;  /*!< 仅板级任务发布，指向下一处空位。 */
static _Atomic uint16_t txTail;  /*!< 仅发送中断推进，指向下一待发字节。 */


#if UART1_RX_ENABLE
#ifdef MC02_SINGLE_DAP_BRIDGE
#define UART1_RX_SIZE 2048U /*!< 板2升级桥接收环容量，字节。 */
#else
#define UART1_RX_SIZE 64U                /*!< 专项命令接收环容量，字节，保留一个空槽。 */
#endif
static uint8_t rxBuffer[UART1_RX_SIZE];
static _Atomic unsigned rxHead, rxTail;  /*!< 中断发布写位置，任务更新读位置。 */
static _Atomic unsigned rxFault;          /*!< 失步后任务必须先丢弃积压字节。 */


/** @brief USART1 中断读取一个字节，硬件错误和溢出只记标志，协议解析留在任务。 */
static void ReceiveByte(void)
{
  const uint32_t status = USART1->ISR;
  const bool error = (status & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) != 0U;
  if (error)
  {
    USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
    rxFault = 1U;
  }
  if (!(status & USART_ISR_RXNE_RXFNE)) return;

  const uint8_t data = (uint8_t)USART1->RDR;
  const unsigned head = rxHead;
  const unsigned next = (head + 1U) % UART1_RX_SIZE;
  if (error || next == rxTail)
  {
    rxFault = 1U;
    return;
  }
  rxBuffer[head] = data;
  rxHead = next;
}


/** @brief 任务上下文补读 USART1，覆盖 DAP CDC 映射下 RX 中断未及时触发的情况。 */
static void PollReceive(void)
{
  unsigned count = 0U;
  while ((USART1->ISR & USART_ISR_RXNE_RXFNE) != 0U && count++ < UART1_RX_SIZE)
  {
    ReceiveByte();
  }
}


/** @brief 任务优先处理丢字节事件，防止用故障前后的数据拼成一条指令。 */
int Uart1Buffer_ReadByte(void)
{
  /*
   * 正常路径由 USART1_IRQHandler 收字节。DAP 虚拟串口在部分固件版本
   * 下只可靠触发发送方向的中断，任务轮询补读 RDR，避免命令永远停在
   * 外设寄存器而报告仍然可以持续输出。
   */
  __disable_irq();
  PollReceive();
  if (atomic_exchange(&rxFault, 0U))
  {
    rxTail = rxHead;
    __enable_irq();
    return -2;
  }
  const unsigned tail = rxTail;
  if (tail == rxHead)
  {
    __enable_irq();
    return -1;
  }
  const int data = rxBuffer[tail];
  rxTail = (tail + 1U) % UART1_RX_SIZE;
  __enable_irq();
  return data;
}
#endif


/** @brief 上电时清空队列并配置中断入口，首轮轮询有数据才开启发送中断。 */
void Uart1Buffer_Init(void)
{
  USART1->CR1 &= ~USART_CR1_TXEIE_TXFNFIE;
  txHead = 0U;
  txTail = 0U;

#if UART1_RX_ENABLE
  rxHead = rxTail = rxFault = 0U;
  USART1->RQR = USART_RQR_RXFRQ;
  USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
  USART1->CR1 |= USART_CR1_RXNEIE_RXFNEIE;
#endif
  HAL_NVIC_SetPriority(USART1_IRQn, UART1_TX_IRQ_PRIORITY, 0U);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
}


/**
 * @brief 先复制整条文本再公布写位置，避免中断取到尚未写完的字节。
 * @param[in] text 本次调用期间有效的文本首地址。
 * @param[in] length 待入队的字节数，最多 511 字节，剩余空间不足时整条丢弃。
 */
static void PushText(const char *text, size_t length)
{
  uint16_t head = atomic_load_explicit(&txHead, memory_order_relaxed);
  const uint16_t tail = atomic_load_explicit(&txTail, memory_order_acquire);
  const unsigned used = (head + UART1_TX_BUFFER_SIZE - tail) % UART1_TX_BUFFER_SIZE;

  if (length > UART1_TX_BUFFER_SIZE - 1U - used)
  {
    return;
  }

  for (size_t i = 0U; i < length; ++i)
  {
    txBuffer[head] = (uint8_t)text[i];
    head = (uint16_t)((head + 1U) % UART1_TX_BUFFER_SIZE);
  }

  atomic_store_explicit(&txHead, head, memory_order_release);
}


#ifdef MC02_SINGLE_DAP_BRIDGE
/** @brief 板2桥将一条二进制应答入队。data 在调用期有效，length 为字节数。 */
void Uart1Buffer_WriteBytes(const uint8_t *data, uint16_t length)
{
  if (data) PushText((const char *)data, length);
}
#endif

/** @brief 格式化诊断文本，超长时截断至临时文本缓冲区容量。 */
void Uart1Buffer_Printf(const char *format, ...)
{
  char text[UART1_TEXT_BUFFER_SIZE];

  va_list arguments;

  va_start(arguments, format);

  int length = vsnprintf(text, sizeof text, format, arguments);

  va_end(arguments);

  if (length <= 0)
  {
    return;
  }

  if (length >= (int)sizeof text)
  {
    length = (int)sizeof text - 1;
  }

  PushText(text, (size_t)length);
}


/** @brief 板级任务有数据待发时启用 TXE 中断，不等待发送寄存器。 */
void Uart1Buffer_Poll(void)
{
  if (txHead != txTail && (USART1->CR1 & USART_CR1_TXEIE_TXFNFIE) == 0U)
  {
    USART1->CR1 |= USART_CR1_TXEIE_TXFNFIE;
  }
}


/** @brief USART1 可写时取一个字节，队列空时关闭 TXE 中断，等待任务重新开启。 */
void USART1_IRQHandler(void)
{
#if UART1_RX_ENABLE
  ReceiveByte();
#endif
  if ((USART1->CR1 & USART_CR1_TXEIE_TXFNFIE) == 0U ||
      (USART1->ISR & USART_ISR_TXE_TXFNF) == 0U)
  {
    return;
  }

  uint16_t tail = atomic_load_explicit(&txTail, memory_order_relaxed);
  const uint16_t head = atomic_load_explicit(&txHead, memory_order_acquire);
  if (tail != head)
  {
    USART1->TDR = txBuffer[tail];
    tail = (uint16_t)((tail + 1U) % UART1_TX_BUFFER_SIZE);
    atomic_store_explicit(&txTail, tail, memory_order_release);
  }

  if (tail == head)
  {
    USART1->CR1 &= ~USART_CR1_TXEIE_TXFNFIE;
  }
}
