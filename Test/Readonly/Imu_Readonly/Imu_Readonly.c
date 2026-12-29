/** @file Imu_Readonly.c
 *  @brief 板1 BMI088 身份与温度联检。仅操作传感器和诊断串口。
 */
#include "HeavyBoard.h"
#include "Board_Config.h"
#include "Uart1_Buffer.h"
#include "IMU/Bmi088.h"
#include <stdbool.h>

#if RM2027_BOARD_ROLE != RM2027_ROLE_LOWER
#error "IMU diagnostic requires board 1"
#endif

static bool initialized; /*!< 串口和采集实例已初始化。 */
static Bmi088 sensor;    /*!< 只读专项独占的 SPI2 采集状态。 */


/** @brief 生成的 main 完成外设初始化后调用一次，不启动定时器或 CAN。
 * @param[in] can1 板级入口的 CAN1 句柄，本专项不使用。
 * @param[in] can2 CAN2 句柄，本专项不使用。 @param[in] can3 CAN3 句柄，本专项不使用。
 * @return 初始化成功为 HAL_OK，重复初始化为 HAL_ERROR。
 */
HAL_StatusTypeDef HeavyBoard_Init(FDCAN_HandleTypeDef *can1, FDCAN_HandleTypeDef *can2,
                                  FDCAN_HandleTypeDef *can3)
{
  (void)can1; (void)can2; (void)can3;
  if (initialized) return HAL_ERROR;
  Uart1Buffer_Init();
  Bmi088_Init(&sensor, &hspi2);
  initialized = true;
  Uart1Buffer_Printf("IMU_RO,board=1,heater=off\r\n");
  return HAL_OK;
}


/** @brief 板级任务每轮推进采集，只有新事件才排入诊断行，专项始终不启动加热。 */
void HeavyBoard_Poll(void)
{
  if (!initialized) return;

  Bmi088Event event = Bmi088_Poll(&sensor);
  if (event == BMI088_READY)
    Uart1Buffer_Printf("IMU,acc=0x%02X,gyro=0x%02X,state=wait_sample,heater=off\r\n",
                       (unsigned)sensor.accId, (unsigned)sensor.gyroId);
  else if (event == BMI088_SAMPLE)
    Uart1Buffer_Printf("IMU,acc=0x%02X,gyro=0x%02X,valid=1,temp_c=%.3f,heater=off\r\n",
                       (unsigned)sensor.accId, (unsigned)sensor.gyroId, sensor.milliC / 1000.0);
  else if (event != BMI088_IDLE)
    Uart1Buffer_Printf("IMU,valid=0,reason=%s,acc=0x%02X,gyro=0x%02X,heater=off\r\n",
                       Bmi088_Reason(event), (unsigned)sensor.accId, (unsigned)sensor.gyroId);

  Uart1Buffer_Poll();
}
