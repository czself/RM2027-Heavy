/**
  * @file    UpperBoard.h
  * @brief   重装板2上装角色的初始化、轮询与报告接口。
  */
#ifndef UPPER_BOARD_H
#define UPPER_BOARD_H                    /*!< 防止重复包含。 */

/**
 * @brief 由 HeavyBoard_Init 选中板2上装角色后调用，建立本端独立协议状态并排入启动提示。
 */
void UpperBoard_Init(void);

/**
 * @brief 在板级任务的链路服务节拍中传入板2上装的状态与当前微秒时标，推进 CAN3 收发。
 */
void UpperBoard_Poll(void);

/**
 * @brief 从板2上装的协议实例读取诊断字段，将摘要排入 USART1 软件队列。
 */
void UpperBoard_Report(void);

#endif /* UPPER_BOARD_H */
