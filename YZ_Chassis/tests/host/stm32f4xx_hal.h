#ifndef YZ_TEST_STM32F4XX_HAL_H
#define YZ_TEST_STM32F4XX_HAL_H
/* Host-only CAN capture boundary. Never on the PlatformIO include path. */
#include <stdint.h>
#include <stddef.h>
typedef struct { unsigned bus; } CAN_HandleTypeDef;
typedef struct { uint32_t StdId, IDE, RTR, DLC; } CAN_TxHeaderTypeDef;
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;
enum { CAN_ID_STD = 0, CAN_RTR_DATA = 0 };
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t mask) { (void)mask; }
static inline unsigned HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *can)
{
    return can ? 1 : 0;
}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *, CAN_TxHeaderTypeDef *,
                                       const uint8_t *, uint32_t *);
#endif
