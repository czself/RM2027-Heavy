/** @file Uart5_Receive.h
 *  @brief UART5 的 DMA 接收、批次交接和故障统计。
 */
#ifndef UART5_RECEIVE_H
#define UART5_RECEIVE_H                  /*!< 防止重复包含 UART5 接收接口。 */

#include "stm32h7xx_hal.h"
#include <stdbool.h>

typedef struct
{
  bool Circular;                         /*!< 启动时从 DMA 句柄读取的模式。 */
  uint32_t Idle, Half, Full, Errors;     /*!< 中断累计的空闲、半满、全满和错误次数。 */
  uint32_t Restarts, Failures;           /*!< 任务恢复接收时成功、失败的次数。 */
  uint32_t Overruns;                     /*!< 任务丢弃积压批次的次数。 */
} Uart5ReceiveStatus;

/** @brief 任务回调。bytes 仅本次有效，length 为 0 到 256 字节，tick 为中断毫秒时标，idle 表示空闲边界。 */
typedef void (*Uart5ReceiveHandler)(const uint8_t *bytes, unsigned length, uint32_t tick, bool idle);

/**
 * @brief 在 CubeMX 初始化后绑定一次并启动接收。
 * @param[in,out] uart 板1常驻的 UART5 句柄，必须已绑定字节宽度的接收 DMA。
 * @return 成功为 HAL_OK，配置错误、重复启动或 HAL 启动失败返回错误。
 */
HAL_StatusTypeDef Uart5Receive_Init(UART_HandleTypeDef *uart);

/**
 * @brief 由唯一板级任务轮询。每轮至多交出 16 个批次，无数据立即返回。
 * @param[in] handler 同步处理批次的函数，仅本轮有效，不能递归轮询。
 * @return true 表示接收连续，false 表示未就绪、参数无效或接收中断，调用方应丢弃半帧及旧输入。
 */
bool Uart5Receive_Poll(Uart5ReceiveHandler handler);

/**
 * @brief 在同一板级任务内获取当前接收状态。
 * @param[out] status 成功绑定后始终写入累计统计，未绑定或空指针时不写。
 * @return true 表示接收正在运行，积压溢出、异常或参数无效时返回 false。
 */
bool Uart5Receive_ReadStatus(Uart5ReceiveStatus *status);

#endif
