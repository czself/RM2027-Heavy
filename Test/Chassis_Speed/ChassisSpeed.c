/** @file ChassisSpeed.c @brief 将板1速度专项入口接到底盘模块。 */
#include "HeavyBoard.h"
#include "classic/ChassisSpeed.h"

/** @brief 外设就绪后初始化底盘专项。
 * @param[in] can1 已初始化的底盘 CAN1 句柄。
 * @param[in] can2 已初始化的 CAN2 句柄。
 * @param[in] can3 已初始化的 CAN3 句柄。
 * @return 返回底盘模块的初始化状态。
 */
HAL_StatusTypeDef HeavyBoard_Init(FDCAN_HandleTypeDef *can1, FDCAN_HandleTypeDef *can2,
                                 FDCAN_HandleTypeDef *can3)
{
  return ChassisSpeed_Init(can1, can2, can3);
}

/** @brief defaultTask 每轮调用，无参数，推进一次底盘专项。 */
void HeavyBoard_Poll(void)
{
  ChassisSpeed_Poll();
}
