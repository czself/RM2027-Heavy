#ifndef HOST_STM32H7XX_HAL_H
#define HOST_STM32H7XX_HAL_H  /*!< 防止重复包含 stm32h7xx_hal.h。 */
#include <stdint.h>
typedef struct { unsigned instance; } FDCAN_HandleTypeDef;
typedef struct { unsigned instance; } UART_HandleTypeDef;
typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2 } HAL_StatusTypeDef;
#endif
