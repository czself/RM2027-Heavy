/**
  * @file    3508_Driver.c
  * @brief   根据总线和 C620 电调 ID 初始化 M3508 实例。
  */

/* Includes ------------------------------------------------------------------*/
#include "3508_Driver.h"

/* Private defines -----------------------------------------------------------*/
#define M3508_FEEDBACK_ID_BASE      0x200U  /*!< M3508 反馈帧的 CAN ID 基址，加上电机 ID 得到实际反馈 ID。 */
#define M3508_COMMAND_ID_1_TO_4     0x200U  /*!< 向 M3508 的 1～4 号电机发送分组指令的 CAN ID。 */
#define M3508_COMMAND_ID_5_TO_8     0x1FFU  /*!< 向 M3508 的 5～8 号电机发送分组指令的 CAN ID。 */

/**
  * @brief  填写 M3508 初始化参数的默认值。
  * @param  InitStruct 接收默认值的配置结构体。调用者随后填写 CAN 句柄和实物 ID。
  * @retval None
  */
void M3508_StructInit(M3508_InitTypeDef *InitStruct)
{
  if (InitStruct != NULL)
  {
    InitStruct->CAN = NULL;
    InitStruct->MotorID = 1U;
  }
}

/**
  * @brief  绑定总线并计算本电调的反馈标识符、指令组和组内位置。
  * @param  Motor 接收初始化结果的电机实例，由调用者分配。
  * @param  InitStruct 总线句柄及 C620 电调 ID。
  * @retval HAL_OK 实例初始化完成。
  * @retval HAL_ERROR 指针无效或 ID 超出范围，保留实例原有内容。
  */
HAL_StatusTypeDef M3508_Init(M3508_HandleTypeDef *Motor,
                             const M3508_InitTypeDef *InitStruct)
{
  /* 先校验全部参数，再更新实例。 */
  if ((Motor == NULL) || (InitStruct == NULL) || (InitStruct->CAN == NULL) ||
      (InitStruct->MotorID < 1U) || (InitStruct->MotorID > 8U))
  {
    return HAL_ERROR;
  }

  Motor->CAN = InitStruct->CAN;
  Motor->MotorID = InitStruct->MotorID;
  Motor->FeedbackID = M3508_FEEDBACK_ID_BASE + InitStruct->MotorID;

  /* 每组包含四台电调，每台占用连续两个字节。 */
  Motor->CommandID = (InitStruct->MotorID <= 4U) ? M3508_COMMAND_ID_1_TO_4
                                                 : M3508_COMMAND_ID_5_TO_8;
  Motor->CommandOffset = ((InitStruct->MotorID - 1U) % 4U) * 2U;

  return HAL_OK;
}
