/**
  * @file    DM_CAN_Private.h
  * @brief   J4310 与 J4340 共用的控制帧编码和 C 板经典 CAN 发送。
  */
#ifndef DM_CAN_PRIVATE_H
#define DM_CAN_PRIVATE_H                  /*!< 防止重复包含 DM_CAN_Private.h。 */

#include "DM_ControlMode.h"
#include "stm32f4xx_hal.h"
#include <math.h>
#include <string.h>

/* C 板使用小端 IEEE 754 单精度，报文中的浮点字段按原位型复制。 */
_Static_assert(sizeof(float) == 4U, "DM control frames require 32-bit float");

static inline HAL_StatusTypeDef DM_SendFrame(CAN_HandleTypeDef *can, uint16_t id,
                                             uint8_t length, const uint8_t data[8])
{
  if (can == NULL || id > 0x7FFU)
  {
    return HAL_ERROR;
  }

  CAN_TxHeaderTypeDef header = {0};
  header.StdId = id;
  header.IDE = CAN_ID_STD;
  header.RTR = CAN_RTR_DATA;
  header.DLC = length;
  uint32_t mailbox;
  HAL_StatusTypeDef status = HAL_BUSY;

  /* 查询和装载邮箱在同一临界段完成，保留调用者原来的中断状态。 */
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  if (HAL_CAN_GetTxMailboxesFreeLevel(can) > 0U)
  {
    status = HAL_CAN_AddTxMessage(can, &header, data, &mailbox);
  }
  __set_PRIMASK(mask);
  return status;
}

#endif /* DM_CAN_PRIVATE_H */
