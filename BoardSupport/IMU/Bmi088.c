/** @file Bmi088.c @brief 正式板1与只读专项共用的 SPI2 采集流程。 */
#include "Bmi088.h"
#include <stdbool.h>

#define SPI_TIMEOUT_MS 5U       /*!< 单次短 SPI 事务的软件等待上限，ms。 */

/** @brief 板级任务对单个器件完成一次片选事务，成功或失败后均拉高片选。
 * @param[in,out] context 已初始化的 SPI2 句柄。
 * @param[in] accel true 选加速度计，false 选陀螺仪。
 * @param[in] tx 待发送字节，调用期间有效。
 * @param[out] rx 与 tx 等长的接收区，失败时内容不可使用。
 * @param[in] size 本次全双工传输的字节数。
 * @return true 表示总线事务完成，器件身份另行核对。
 */
static bool Transfer(void *context, bool accel, uint8_t *tx, uint8_t *rx, uint16_t size)
{
  GPIO_TypeDef *port = accel ? ACC_CS_GPIO_Port : GYRO_CS_GPIO_Port;
  const uint16_t pin = accel ? ACC_CS_Pin : GYRO_CS_Pin;
  HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
  HAL_StatusTypeDef result = HAL_SPI_TransmitReceive((SPI_HandleTypeDef *)context, tx, rx, size, SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
  return result == HAL_OK;
}


/** @brief 读取板级毫秒时钟。
 * @param[in] context 总线上下文，本平台的时钟与外设实例无关。
 * @return HAL 毫秒时标。
 */
static uint32_t Millis(void *context)
{
  (void)context;
  return HAL_GetTick();
}


/** @brief 绑定 SPI2 并将两路片选置为空闲高电平。
 * @param[out] sensor 非空采集实例。
 * @param[in,out] spi 已初始化且常驻的 SPI2 句柄。
 */
void Bmi088_Init(Bmi088 *sensor, SPI_HandleTypeDef *spi)
{
  Bmi088_InitWithBus(sensor, (Bmi088Bus){.context = spi, .transfer = Transfer, .millis = Millis});
  HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GYRO_CS_GPIO_Port, GYRO_CS_Pin, GPIO_PIN_SET);
}
