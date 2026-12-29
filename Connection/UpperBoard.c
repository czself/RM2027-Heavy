/**
  * @file    UpperBoard.c
  * @brief   板2角色链路调度，当前保持电机运动输出关闭。
  */
#include "UpperBoard.h"
#include "Board_Config.h"

#if RM2027_BOARD_ROLE == RM2027_ROLE_UPPER
#include "Mc02CanBus.h"
#include "Two_Board_Service.h"
#include "Board_Diagnostics.h"

static Link upperLink;


/** @brief 初始化本板链路，上电不申请动作许可。 */
void UpperBoard_Init(void)
{
  link_init(&upperLink, BOARD2, (uint32_t)Mc02Can_TimeUs64());

  link_set_board2_local(&upperLink, 0U, 0U, 0U);

  BoardDiagnostics_ReportStartup(BOARD2);
}


/** @brief 推进 CAN3 发送事务、接收和超时处理。 */
void UpperBoard_Poll(void)
{
  (void)TwoBoardService_Poll(&upperLink, (uint32_t)Mc02Can_TimeUs64());
}


/** @brief 输出本板链路摘要。 */
void UpperBoard_Report(void)
{
  BoardDiagnostics_ReportLink(&upperLink);
}
#endif /* RM2027_BOARD_ROLE */
