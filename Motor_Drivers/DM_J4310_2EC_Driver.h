/**
  * @file    DM_J4310_2EC_Driver.h
  * @brief   DM-J4310-2EC 实例配置与四种经典 CAN 控制接口。
  */
#ifndef DMJ4310_DRIVER_H
#define DMJ4310_DRIVER_H                  /*!< 防止重复包含 DM_J4310_2EC_Driver.h。 */

#include "stm32f4xx_hal.h"
#include "DM_ControlMode.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  CAN_HandleTypeDef *CAN;  /*!< 电机所在总线。 */
  uint16_t MotorID;          /*!< 驱动器配置的 CAN_ID。 */
  uint16_t MasterID;         /*!< 驱动器配置的反馈标准帧 ID。 */
  DM_ControlModeTypeDef ControlMode; /*!< 与电机实际 CTRL_MODE 一致。 */
} DMJ4310_InitTypeDef;

typedef struct
{
  CAN_HandleTypeDef *CAN;  /*!< 已绑定的总线。 */
  uint16_t MotorID;          /*!< 驱动器自身 ID。 */
  uint16_t FeedbackID;       /*!< 反馈帧 ID，取自 MasterID。 */
  uint16_t CommandID;        /*!< 本模式的控制标准帧 ID。 */
  DM_ControlModeTypeDef ControlMode; /*!< 实例实际采用的协议模式。 */
} DMJ4310_HandleTypeDef;

void DMJ4310_StructInit(DMJ4310_InitTypeDef *InitStruct);
HAL_StatusTypeDef DMJ4310_Init(DMJ4310_HandleTypeDef *Motor,
                              const DMJ4310_InitTypeDef *InitStruct);
HAL_StatusTypeDef DMJ4310_PositionVelocityInit(DMJ4310_HandleTypeDef *Motor,
                                              const DMJ4310_InitTypeDef *InitStruct);

HAL_StatusTypeDef DMJ4310_SendMIT(const DMJ4310_HandleTypeDef *Motor,
                                const DM_MITRangeTypeDef *Range,
                                const DM_MITCommandTypeDef *Command);
HAL_StatusTypeDef DMJ4310_SendPositionVelocity(const DMJ4310_HandleTypeDef *Motor,
                                             float PositionRad, float VelocityLimitRadps);
HAL_StatusTypeDef DMJ4310_SendVelocity(const DMJ4310_HandleTypeDef *Motor, float VelocityRadps);
HAL_StatusTypeDef DMJ4310_SendForcePosition(const DMJ4310_HandleTypeDef *Motor,
                                          float PositionRad, float VelocityLimitRadps,
                                          float CurrentLimitRatio);
HAL_StatusTypeDef DMJ4310_Disable(const DMJ4310_HandleTypeDef *Motor);

#ifdef __cplusplus
}
#endif
#endif /* DMJ4310_DRIVER_H */
