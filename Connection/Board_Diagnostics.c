/**
  * @file    Board_Diagnostics.c
  * @brief   沿用 B1LINK、B2LINK 字段输出，供串口观察和历史日志对照。
  */
#include "Board_Diagnostics.h"
#include "Uart1_Buffer.h"


/** @brief 提示板角色和本板设备总线分配，启动时调用一次。 */
void BoardDiagnostics_ReportStartup(uint8_t role)
{
  if (role == BOARD1)
  {
    Uart1Buffer_Printf("\r\nMC02 BOARD1 READY: CAN1 wheels, CAN2 Damiao, CAN3 link\r\n");
  }
  else
  {
    Uart1Buffer_Printf("\r\nMC02 BOARD2 READY: CAN1 friction, CAN2 upper, CAN3 link\r\n");
  }
}


/** @brief 格式化本角色的链路状态，不修改协议运行状态。 */
void BoardDiagnostics_ReportLink(const Link *link)
{
  if (link->role == BOARD1)
  {
    Uart1Buffer_Printf("B1LINK,%u,flags=0x%02X,fault=%u,echo=%u,rx=%lu,dup=%lu,bad=%lu,to=%lu,tx=%lu\r\n",
        (unsigned)link->peer_online, (unsigned)link->rx_flags,
        (unsigned)link->rx_fault, (unsigned)link->rx_echo,
        (unsigned long)link->rx_frames, (unsigned long)link->rx_duplicates,
        (unsigned long)link->rx_bad, (unsigned long)link->rx_timeouts,
        (unsigned long)link->tx_frames);
  }
  else
  {
    Uart1Buffer_Printf("B2LINK,%u,reqSeq=%u,reqFlags=0x%02X,reqFault=%u,rx=%lu,dup=%lu,bad=%lu,to=%lu,tx=%lu\r\n",
        (unsigned)link->peer_online, (unsigned)link->rx_last_seq,
        (unsigned)link->rx_flags, (unsigned)link->rx_fault,
        (unsigned long)link->rx_frames, (unsigned long)link->rx_duplicates,
        (unsigned long)link->rx_bad, (unsigned long)link->rx_timeouts,
        (unsigned long)link->tx_frames);
  }
}
