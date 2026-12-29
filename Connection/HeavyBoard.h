/**
  * @file    HeavyBoard.h
  * @brief   重装双 MC02 统一板级应用入口。
  */
#ifndef HEAVY_BOARD_H
#define HEAVY_BOARD_H                    /*!< 防止重复包含。 */

#include "stm32h7xx_hal.h"

/**
 * @brief 在 main 的 USER CODE 2 中调用一次，三路 CAN、USART1 和板1的 UART5 接收 DMA 应已初始化。
 * @param[in] can1 来自 CubeMX 的 FDCAN1 句柄。
 * @param[in] can2 来自 CubeMX 的 FDCAN2 句柄。
 * @param[in] can3 用于板间通信的 FDCAN3 句柄。
 * @return 成功为 HAL_OK。重复调用或 CAN 服务初始化失败为 HAL_ERROR。
 */
HAL_StatusTypeDef HeavyBoard_Init(FDCAN_HandleTypeDef *can1,
                                FDCAN_HandleTypeDef *can2,
                                FDCAN_HandleTypeDef *can3);

/**
 * @brief 板级任务每轮调用。到 1 ms 服务本板链路，到 500 ms 排入诊断摘要，每轮按需开启串口发送中断。
 */
void HeavyBoard_Poll(void);

#endif /* HEAVY_BOARD_H */
