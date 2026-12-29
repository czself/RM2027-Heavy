/**
  * @file    test_uart_buffer.c
  * @brief   模拟板级任务写入与 USART1 发送中断交错运行。
  */
#include "Uart1_Buffer.h"
#include "usart.h"
#include "../Host_Trace/HostTrace.h"
#include <stdio.h>
#include <string.h>

HostUsart hostUsart1;
static int enabledIrq;  /*!< 最近启用的 NVIC 中断号。 */


/** @brief 核对发送中断优先级低于 CAN，子优先级为零。 */
void HAL_NVIC_SetPriority(int irq, uint32_t priority, uint32_t sub)
{
  HOST_ASSERT(irq == USART1_IRQn && priority == 6U && sub == 0U);
}


/** @brief 记录实际使能的中断号。 */
void HAL_NVIC_EnableIRQ(int irq)
{
  enabledIrq = irq;
}


/** @brief 返回模拟 USART1 是否仍允许发送中断。 */
static int TxEnabled(void)
{
  return (hostUsart1.CR1 & USART_CR1_TXEIE_TXFNFIE) != 0U;
}


/**
 * @brief 不再调用任务轮询，模拟寄存器连续腾空，核对每次只发送一个字节。
 * @param[in] expected 本次预期顺序送出的非空文本，以零结尾。
 * @return 所有字节顺序和数量均正确时返回 1。
 */
static int SendAndCheck(const char *expected)
{
  for (; *expected; ++expected)
  {
    if (!TxEnabled()) return 0;
    hostUsart1.TDR = 0xFFFFU;
    USART1_IRQHandler();
    if (hostUsart1.TDR != (uint8_t)*expected) return 0;
  }
  return 1;
}


/** @brief 验证空闲停中断、忙时返回、任务追加、满队列丢弃和复位。 */
int main(void)
{
  HOST_STEP("串口初始化与忙时返回");
  hostUsart1.CR1 = 1U;
  Uart1Buffer_Init();
  HOST_ASSERT(enabledIrq == USART1_IRQn && hostUsart1.CR1 == 1U);
  hostUsart1.TDR = 0xAA;
  Uart1Buffer_Printf("hello");
  Uart1Buffer_Poll();
  USART1_IRQHandler();
  HOST_ASSERT(hostUsart1.TDR == 0xAA && TxEnabled());
  hostUsart1.ISR = USART_ISR_TXE_TXFNF;

  HOST_STEP("任务休眠时继续发送，发送中追加文本");
  HOST_ASSERT(SendAndCheck("he"));
  Uart1Buffer_Printf("123");
  Uart1Buffer_Poll();
  HOST_ASSERT(SendAndCheck("llo123"));
  HOST_ASSERT(hostUsart1.CR1 == 1U);
  hostUsart1.TDR = 0xAA;
  Uart1Buffer_Poll();
  USART1_IRQHandler();
  HOST_ASSERT(hostUsart1.TDR == 0xAA && !TxEnabled());

  HOST_STEP("四轮报告连续输出，每组只调用一次任务轮询");
  for (unsigned group = 0; group < 12; ++group)
  {
    char report[480];
    memset(report, 'A' + group, sizeof report - 1U);
    report[sizeof report - 1U] = '\0';
    Uart1Buffer_Printf("%s", report);
    Uart1Buffer_Poll();
    HOST_ASSERT(SendAndCheck(report) && !TxEnabled());
  }

  HOST_STEP("填满队列与整条丢弃");
  char block[512];
  memset(block, 'A', 511);
  block[511] = '\0';
  for (unsigned i = 0; i < 8; ++i) Uart1Buffer_Printf("%s", block);
  Uart1Buffer_Printf("12345678"); /* 剩余七字节，不允许截成七字节入队。 */
  Uart1Buffer_Printf("TOOLONG");
  Uart1Buffer_Printf("D");
  Uart1Buffer_Poll();
  for (unsigned i = 0; i < 8; ++i) HOST_ASSERT(SendAndCheck(block));
  HOST_ASSERT(SendAndCheck("TOOLONG") && !TxEnabled());

  HOST_STEP("缓冲回绕与发送中复位");
  Uart1Buffer_Printf("WRAP");
  Uart1Buffer_Poll();
  HOST_ASSERT(SendAndCheck("WRAP") && !TxEnabled());
  Uart1Buffer_Printf("DROP_ON_RESET");
  Uart1Buffer_Poll();
  HOST_ASSERT(TxEnabled());
  Uart1Buffer_Init();
  hostUsart1.TDR = 0xAA;
  Uart1Buffer_Poll();
  USART1_IRQHandler();
  HOST_ASSERT(hostUsart1.TDR == 0xAA && !TxEnabled());
  puts("ok uart1 buffer");
  return 0;
}
