#ifndef HOST_MC02_CAN_BUS_H
#define HOST_MC02_CAN_BUS_H  /*!< 防止重复包含 Mc02CanBus.h。 */
#include "stm32h7xx_hal.h"
#include <stdbool.h>
#include "Mc02CanProtocol.h" /* 测试沿用正式总线编号和反馈类型。 */
#define FDCAN_TX_EVENT 0x400000U  /*!< 主机测试模拟的 FDCAN 发送完成事件标志。 */
typedef struct {
  uint8_t bus;
  uint16_t id;
  uint8_t dlc;
  uint8_t data[8];
  uint64_t rx_us;
} Mc02CanFrame;
typedef struct {
  uint32_t Flags;
  uint8_t Pending;
  uint8_t Bus;
  uint8_t reserved[2];
  uint64_t SubmitUs;
  uint64_t DoneUs;
} Mc02CanTxRequest;
HAL_StatusTypeDef Mc02Can_Init(FDCAN_HandleTypeDef *, FDCAN_HandleTypeDef *, FDCAN_HandleTypeDef *);
void Mc02Can_Poll(void);
void Mc02Can_TxPoll(void);
bool Mc02Can_TakeRxBus(uint8_t, Mc02CanFrame *);
HAL_StatusTypeDef Mc02Can_SendRequest(uint8_t, uint16_t, uint8_t, const uint8_t *, Mc02CanTxRequest *);
void Mc02Can_Abort(Mc02CanTxRequest *);
uint64_t Mc02Can_TimeUs64(void);
#endif
