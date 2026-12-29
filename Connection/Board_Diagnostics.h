/**
  * @file    Board_Diagnostics.h
  * @brief   重装双板启动提示与链路文本摘要。
  */
#ifndef BOARD_DIAGNOSTICS_H
#define BOARD_DIAGNOSTICS_H              /*!< 防止重复包含。 */

#include "Two_Board.h"

/**
 * @brief 本板初始化时，将角色与总线用途提示排入 USART1 队列。
 * @param[in] role 本板角色，调用者传入 BOARD1 或 BOARD2。
 */
void BoardDiagnostics_ReportStartup(uint8_t role);

/**
 * @brief 板级任务报告节拍调用，读取快照并排入一行 B1LINK 或 B2LINK 文本。
 * @param[in] link 已初始化的本板只读实例，必须非空。
 */
void BoardDiagnostics_ReportLink(const Link *link);

#endif /* BOARD_DIAGNOSTICS_H */
