/** @file ChassisSpeed.h @brief 底盘速度专项接口。 */
#ifndef RM2027_CHASSIS_SPEED_H
#define RM2027_CHASSIS_SPEED_H /*!< 底盘速度模块头文件保护。 */

#include "stm32h7xx_hal.h"

/** @brief 绑定四轮反馈和电流输出所用的 CAN 服务，上电进入锁定状态。
 * @param[in] can1 已初始化的底盘 CAN1 句柄。
 * @param[in] can2 已初始化的 CAN2 句柄。
 * @param[in] can3 已初始化的 CAN3 句柄。三个句柄须在任务期间有效。
 * @return 首次初始化成功返回 HAL_OK，重复调用或 CAN 初始化失败返回 HAL_ERROR。
 */
HAL_StatusTypeDef ChassisSpeed_Init(FDCAN_HandleTypeDef *can1, FDCAN_HandleTypeDef *can2,
                                    FDCAN_HandleTypeDef *can3);

/** @brief 专项任务每轮调用，无参数。更新反馈、命令、控制输出与诊断。 */
void ChassisSpeed_Poll(void);

#endif
