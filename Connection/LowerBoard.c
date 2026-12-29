/**
  * @file    LowerBoard.c
  * @brief   板1角色链路调度，当前保持电机运动输出关闭。
  */
#include "LowerBoard.h"
#include "Board_Config.h"

#if RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
#include "Mc02CanBus.h"
#include "Two_Board_Service.h"
#include "Board_Diagnostics.h"
#include "RC_Control.h"
#include "IMU/ImuService.h"
#include "Uart1_Buffer.h"

static Link lowerLink;
static ImuService imu;                  /*!< 板1独占的身份、测温和恒温保护状态。 */
static RC_InitTypeDef remoteConfig;     /*!< 板1独占的 ET08 配置，启动失败时保留用于重试。 */
static bool remoteStarted;             /*!< 只表示接收已启动，遥控是否在线由 RC_Read 判断。 */


/** @brief 初始化本板链路，上电不申请动作许可。 */
void LowerBoard_Init(UART_HandleTypeDef *uart)
{
  ImuService_Init(&imu, &hspi2, &htim3);

  RC_StructInit(&remoteConfig);
  remoteConfig.UART = uart;
  remoteStarted = RC_Init(&remoteConfig) == HAL_OK;

  link_init(&lowerLink, BOARD1, (uint32_t)Mc02Can_TimeUs64());

  link_set_board1_request(&lowerLink, REQ_STATUS);

  BoardDiagnostics_ReportStartup(BOARD1);
}


/** @brief 推进 CAN3 发送事务、接收和超时处理，再解码遥控数据并推进测温与恒温保护。 */
void LowerBoard_Poll(void)
{
  (void)TwoBoardService_Poll(&lowerLink, (uint32_t)Mc02Can_TimeUs64());
  if (remoteStarted) RC_Poll();
  ImuService_Poll(&imu);
}


/** @brief 每 500 ms 报告链路和遥控状态，首次启动失败时按报告节拍重试，不阻塞 CAN3。 */
void LowerBoard_Report(void)
{
  BoardDiagnostics_ReportLink(&lowerLink);

  if (!remoteStarted)
  {
    remoteStarted = RC_Init(&remoteConfig) == HAL_OK;
    if (!remoteStarted)
    {
      Uart1Buffer_Printf("RC,online=0,init=failed\r\n");
      return;
    }
  }

  RC_StateTypeDef rc = {0};
  bool online = RC_Read(&rc);
  const ET08_StateTypeDef *input = &rc.Input.ET08;
  Uart1Buffer_Printf("RC,online=%u,failsafe=%u,dma=%s,idle=%lu,good=%lu,bad=%lu,lost=%lu,"
      "errors=%lu,overrun=%lu,restart=%lu,fail=%lu,rx=%d,ry=%d,lx=%d,ly=%d,SaSb=%u,SdSc=%u\r\n",
      (unsigned)online, (unsigned)rc.Failsafe, rc.DmaCircular ? "circular" : "normal",
      (unsigned long)rc.DmaIdleEvents, (unsigned long)rc.GoodFrames, (unsigned long)rc.BadFrames,
      (unsigned long)rc.LostFrames, (unsigned long)rc.UartErrors, (unsigned long)rc.RxOverruns,
      (unsigned long)rc.DmaRestarts, (unsigned long)rc.DmaRestartFailures,
      input->RightX, input->RightY, input->LeftX, input->LeftY,
      (unsigned)(online ? input->SaSb : ET08_SWITCH_UNKNOWN),
      (unsigned)(online ? input->SdSc : ET08_SWITCH_UNKNOWN));
}
#endif /* RM2027_BOARD_ROLE */
