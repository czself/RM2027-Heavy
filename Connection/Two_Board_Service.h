/**
  * @file    Two_Board_Service.h
  * @brief   CAN3 链路轮询与发送完成计数接口。
  */
#ifndef TWO_BOARD_SERVICE_H
#define TWO_BOARD_SERVICE_H              /*!< 防止重复包含。 */

#include "Two_Board.h"

/**
 * @brief HeavyBoard 上电初始化时调用一次，清空本板 CAN3 在途请求与服务计数。
 */
void TwoBoardService_Init(void);

/**
 * @brief 本板角色在板级任务服务节拍中调用，一轮按发送完成、收包、超时、提交新帧的顺序执行。
 * @param[in,out] link 本板可写协议实例，须已初始化。
 * @param[in] nowUs 本轮开始时的 DWT 微秒时标低 32 位。
 * @return 本轮接受的新帧数，不含重复帧和被拒帧。
 */
int TwoBoardService_Poll(Link *link, uint32_t nowUs);

/**
 * @brief 板级任务读取通信服务累计计数，不清零。
 * @param[out] out 至少五项 uint32_t，依次为提交成功、提交失败、发送完成、发送失败或超时、未知链路 ID。为空时跳过。
 */
void TwoBoardService_ReadCounters(uint32_t out[5]);

#endif /* TWO_BOARD_SERVICE_H */
