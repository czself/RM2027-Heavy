/**
  * @file    DM_J4310_2EC_Driver.c
  * @brief   绑定 DM-J4310-2EC 实例并发送各模式的经典 CAN 控制帧。
  */
#include "DM_J4310_2EC_Driver.h"
#include "DM_CAN_Private.h"

/**
  * @brief  填写 MIT 模式配置默认值，调用者随后填写总线和实物地址。
  * @param  InitStruct 接收默认值的配置结构体。
  * @retval None
  */
void DMJ4310_StructInit(DMJ4310_InitTypeDef *InitStruct)
{
  if (InitStruct != NULL)
  {
    InitStruct->CAN = NULL;
    InitStruct->MotorID = 1U;
    InitStruct->MasterID = 0U;
    InitStruct->ControlMode = DM_MODE_MIT;
  }
}

/**
  * @brief  初始化实例的 CAN 地址。使能命令由应用层单独发送。
  * @param  Motor 调用者分配的实例。
  * @param  InitStruct 与驱动器设置一致的总线和地址。
  * @retval HAL_OK 成功。HAL_ERROR 指针无效或地址无法编码为标准帧。
  */
HAL_StatusTypeDef DMJ4310_Init(DMJ4310_HandleTypeDef *Motor,
                              const DMJ4310_InitTypeDef *InitStruct)
{
  if ((Motor == NULL) || (InitStruct == NULL) || (InitStruct->CAN == NULL) ||
      (InitStruct->MasterID > 0x7FFU))
  {
    return HAL_ERROR;
  }
  DM_ControlModeTypeDef mode = InitStruct->ControlMode;
  if (mode == DM_MODE_DEFAULT)
  {
    mode = DM_MODE_MIT;
  }
  uint16_t commandID = DM_CommandID(mode, InitStruct->MotorID);
  if (commandID == 0xFFFFU)
  {
    return HAL_ERROR;
  }
  Motor->ControlMode = mode;
  Motor->CAN = InitStruct->CAN;
  Motor->MotorID = InitStruct->MotorID;
  Motor->CommandID = commandID;
  Motor->FeedbackID = InitStruct->MasterID;
  return HAL_OK;
}

/**
  * @brief  绑定位置速度模式实例，控制模式需已在驱动器中设置。
  * @param  Motor 调用者分配的实例。
  * @param  InitStruct 与驱动器设置一致的总线和地址。
  * @retval HAL_OK 配置成功，HAL_ERROR 参数无效。
  */
HAL_StatusTypeDef DMJ4310_PositionVelocityInit(DMJ4310_HandleTypeDef *Motor,
                                              const DMJ4310_InitTypeDef *InitStruct)
{
  if (InitStruct == NULL) return HAL_ERROR;
  DMJ4310_InitTypeDef config = {
    .CAN = InitStruct->CAN,
    .MotorID = InitStruct->MotorID,
    .MasterID = InitStruct->MasterID,
    .ControlMode = DM_MODE_POSITION_VELOCITY
  };
  return DMJ4310_Init(Motor, &config);
}

/**
  * @brief  发送 MIT 位置、速度、增益和前馈转矩给定。
  * @param  Motor 已初始化的 MIT 模式实例。
  * @param  Range 该驱动器实际使用的 PMAX、VMAX、TMAX。
  * @param  Command 本次给定，单位及范围见 DM_MITCommandTypeDef。
  * @retval HAL_OK 已入队，HAL_BUSY 邮箱已满，HAL_ERROR 模式、量程或给定无效。
  */
HAL_StatusTypeDef DMJ4310_SendMIT(const DMJ4310_HandleTypeDef *Motor,
                                const DM_MITRangeTypeDef *Range,
                                const DM_MITCommandTypeDef *Command)
{
  if (Motor == NULL || Motor->ControlMode != DM_MODE_MIT)
  {
    return HAL_ERROR;
  }
  uint8_t data[8];
  if (!DM_EncodeMIT(Range, Command, data))
  {
    return HAL_ERROR;
  }
  return DM_SendFrame(Motor->CAN, Motor->CommandID, 8U, data);
}

/**
  * @brief  发送位置目标与运动过程中的速度上限。
  * @param  Motor 已初始化的位置速度模式实例。
  * @param  PositionRad 目标位置，rad。
  * @param  VelocityLimitRadps 速度幅值上限，rad/s，须非负。
  * @retval HAL_OK 已入队，HAL_BUSY 邮箱已满，HAL_ERROR 参数或模式无效。
  */
HAL_StatusTypeDef DMJ4310_SendPositionVelocity(const DMJ4310_HandleTypeDef *Motor,
                                             float PositionRad, float VelocityLimitRadps)
{
  if (Motor == NULL || Motor->ControlMode != DM_MODE_POSITION_VELOCITY ||
      !isfinite(PositionRad) || !isfinite(VelocityLimitRadps) || VelocityLimitRadps < 0.0f)
  {
    return HAL_ERROR;
  }

  uint8_t data[8];
  memcpy(data, &PositionRad, sizeof(PositionRad));
  memcpy(&data[4], &VelocityLimitRadps, sizeof(VelocityLimitRadps));
  return DM_SendFrame(Motor->CAN, Motor->CommandID, 8U, data);
}

/**
  * @brief  发送有符号速度给定。
  * @param  Motor 已初始化的速度模式实例。
  * @param  VelocityRadps 目标速度，rad/s，符号表示方向。
  * @retval HAL_OK 已入队，HAL_BUSY 邮箱已满，HAL_ERROR 参数或模式无效。
  */
HAL_StatusTypeDef DMJ4310_SendVelocity(const DMJ4310_HandleTypeDef *Motor, float VelocityRadps)
{
  if (Motor == NULL || Motor->ControlMode != DM_MODE_VELOCITY || !isfinite(VelocityRadps))
  {
    return HAL_ERROR;
  }

  /* bxCAN HAL 装载两个四字节寄存器，线上有效数据只有前四字节。 */
  uint8_t data[8] = {0};
  memcpy(data, &VelocityRadps, sizeof(VelocityRadps));
  return DM_SendFrame(Motor->CAN, Motor->CommandID, 4U, data);
}

/**
  * @brief  发送力位混控的位置目标、速度上限及转矩电流上限。
  * @param  Motor 已初始化的力位混控实例。
  * @param  PositionRad 目标位置，rad。
  * @param  VelocityLimitRadps 速度幅值上限，0 至 100 rad/s。
  * @param  CurrentLimitRatio 相对最大相电流的比例，0 至 1。
  * @retval HAL_OK 已入队，HAL_BUSY 邮箱已满，HAL_ERROR 参数越界或模式无效。
  */
HAL_StatusTypeDef DMJ4310_SendForcePosition(const DMJ4310_HandleTypeDef *Motor,
                                          float PositionRad, float VelocityLimitRadps,
                                          float CurrentLimitRatio)
{
  if (Motor == NULL || Motor->ControlMode != DM_MODE_FORCE_POSITION ||
      !isfinite(PositionRad) || !(VelocityLimitRadps >= 0.0f && VelocityLimitRadps <= 100.0f) ||
      !(CurrentLimitRatio >= 0.0f && CurrentLimitRatio <= 1.0f))
  {
    return HAL_ERROR;
  }

  /* 限速按百分之一 rad/s 编码，电流比例按万分之一编码，均低字节在前。 */
  uint16_t velocity = (uint16_t)(VelocityLimitRadps * 100.0f);
  uint16_t current = (uint16_t)(CurrentLimitRatio * 10000.0f);
  uint8_t data[8];
  memcpy(data, &PositionRad, sizeof(PositionRad));
  data[4] = (uint8_t)velocity;
  data[5] = (uint8_t)(velocity >> 8);
  data[6] = (uint8_t)current;
  data[7] = (uint8_t)(current >> 8);
  return DM_SendFrame(Motor->CAN, Motor->CommandID, 8U, data);
}

/**
  * @brief  在实例所属模式的地址发送失能命令。
  * @param  Motor 已初始化的电机实例。
  * @retval HAL_OK 已入队，HAL_BUSY 邮箱已满，HAL_ERROR 实例无效或发送失败。
  */
HAL_StatusTypeDef DMJ4310_Disable(const DMJ4310_HandleTypeDef *Motor)
{
  if (Motor == NULL)
  {
    return HAL_ERROR;
  }
  const uint8_t data[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFDU};
  return DM_SendFrame(Motor->CAN, Motor->CommandID, 8U, data);
}
