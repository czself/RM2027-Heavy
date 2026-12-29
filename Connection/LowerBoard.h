/**
  * @file    LowerBoard.h
  * @brief   重装板1底盘角色的初始化、轮询与报告接口。
  */
#ifndef LOWER_BOARD_H
#define LOWER_BOARD_H                    /*!< 防止重复包含。 */

#include "stm32h7xx_hal.h"

/**
 * @brief 由 HeavyBoard_Init 选中板1底盘角色后调用，绑定 SPI2、TIM3 和遥控，建立链路并排入启动提示。
 * @param[in,out] uart 板1常驻的 UART5 句柄，接收启动失败由板级任务重试。
 */
void LowerBoard_Init(UART_HandleTypeDef *uart);

/**
 * @brief 在板级任务的链路服务节拍中传入板1底盘的状态与当前微秒时标，推进 CAN3、遥控、测温和温控保护。
 */
void LowerBoard_Poll(void);

/**
 * @brief 从板1底盘的链路和遥控快照读取诊断字段，将摘要排入 USART1 软件队列。
 */
void LowerBoard_Report(void);

#endif /* LOWER_BOARD_H */
