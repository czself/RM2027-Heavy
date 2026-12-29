/**
  * @file    Faimly.c
  * @brief   三路 CAN 统一初始化及板角色服务调度。
  */
#include "HeavyBoard.h"
#include "Board_Config.h"
#include "LowerBoard.h"
#include "usart.h"
#include "UpperBoard.h"
#include "Mc02CanBus.h"
#include "Uart1_Buffer.h"
#include "Two_Board_Service.h"

static bool initialized;

static uint32_t lastControlUs;

static uint32_t lastReportUs;


/** @brief 外设由 CubeMX 初始化，本函数绑定应用、共用 CAN 服务和板1遥控输入。
 * @param[in] can1、can2、can3 已初始化并在任务期间有效的三路 CAN 句柄。
 * @return 初始化成功为 HAL_OK，重复调用或 CAN 服务初始化失败为 HAL_ERROR。
 */
HAL_StatusTypeDef HeavyBoard_Init(FDCAN_HandleTypeDef *can1,
                                FDCAN_HandleTypeDef *can2,
                                FDCAN_HandleTypeDef *can3)
{
  if (initialized || Mc02Can_Init(can1, can2, can3) != HAL_OK)
  {
    return HAL_ERROR;
  }

  Uart1Buffer_Init();

  TwoBoardService_Init();

  lastControlUs = 0U;

  lastReportUs = 0U;

#if RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
  LowerBoard_Init(&huart5);
#else
  UpperBoard_Init();
#endif

  initialized = true;

  return HAL_OK;
}


/** @brief 板级任务服务入口，保留原 1 ms 链路拍与 500 ms 文本摘要节拍。 */
void HeavyBoard_Poll(void)
{
  if (!initialized)
  {
    return;
  }

  /* 每轮读取同一个时间基准，服务与报告分别到期，每轮检查是否需要开启串口发送中断。 */
  const uint32_t nowUs = (uint32_t)Mc02Can_TimeUs64();

  if ((uint32_t)(nowUs - lastControlUs) >= BOARD_CONTROL_PERIOD_US)
  {
    lastControlUs = nowUs;

#if RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
    LowerBoard_Poll();
#else
    UpperBoard_Poll();
#endif
  }

  if ((uint32_t)(nowUs - lastReportUs) >= BOARD_REPORT_PERIOD_US)
  {
    lastReportUs = nowUs;

#if RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
    LowerBoard_Report();
#else
    UpperBoard_Report();
#endif
  }

  Uart1Buffer_Poll();
}
