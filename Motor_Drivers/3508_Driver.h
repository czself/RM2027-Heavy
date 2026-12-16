/**
  * @file    3508_Driver.h
  * @brief   M3508 电机及其 C620 电调的实例配置接口。
  */

#ifndef M3508_DRIVER_H
#define M3508_DRIVER_H                    /*!< 防止重复包含 3508_Driver.h。 */

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Exported types ------------------------------------------------------------*/
/**
  * @brief  M3508 初始化参数。
  */
typedef struct
{
  CAN_HandleTypeDef *CAN;  /*!< 电调连接的 CAN 外设句柄。 */
  uint8_t MotorID;           /*!< C620 电调 ID，取值为 1 至 8。 */
} M3508_InitTypeDef;

/**
  * @brief  单个 M3508 实例的总线地址。
  */
typedef struct
{
  CAN_HandleTypeDef *CAN;  /*!< 此实例使用的 CAN 外设句柄。 */
  uint8_t MotorID;           /*!< C620 电调 ID。 */
  uint16_t FeedbackID;       /*!< 电调反馈帧的标准标识符。 */
  uint16_t CommandID;        /*!< 四台电调共用的指令帧标准标识符。 */
  uint8_t CommandOffset;     /*!< 本电调电流指令在组帧中的起始字节，取值为 0、2、4 或 6。 */
} M3508_HandleTypeDef;

/* Exported functions --------------------------------------------------------*/
void M3508_StructInit(M3508_InitTypeDef *InitStruct);
HAL_StatusTypeDef M3508_Init(M3508_HandleTypeDef *Motor,
                             const M3508_InitTypeDef *InitStruct);

#ifdef __cplusplus
}
#endif

#endif /* M3508_DRIVER_H */
